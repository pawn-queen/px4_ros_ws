#include "px4_powerplant_mission_cpp/parameters.hpp"
#include "px4_powerplant_mission_cpp/input_validation.hpp"
#include "px4_powerplant_mission_cpp/depth_sampling.hpp"
#include "px4_powerplant_mission_cpp/ray_evidence_wire.hpp"
#include "px4_powerplant_mission_cpp/ros_support.hpp"
#include "px4_powerplant_mission_cpp/surface_filter.hpp"
#include <deque>
#include <iterator>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/create_timer.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <variant>
#include <set>
#include <visualization_msgs/msg/marker_array.hpp>

namespace powerplant {
using Odom = nav_msgs::msg::Odometry;
using Image = sensor_msgs::msg::Image;
using Scan = sensor_msgs::msg::LaserScan;
using Cloud = sensor_msgs::msg::PointCloud2;
using Info = sensor_msgs::msg::CameraInfo;
class VoxelMapperNode : public ParameterNode {
public:
  VoxelMapperNode() : ParameterNode("powerplant_voxel_mapper") {
    map_epoch_ = steady_ns();
    declare_voxel_mapper_parameters(*this);
    grid_.resolution = d("voxel_resolution_m");
    grid_.hit = d("hit_log_odds");
    grid_.miss = d("miss_log_odds");
    grid_.occupied_threshold = d("occupied_log_odds_threshold");
    grid_.free_threshold = d("free_log_odds_threshold");
    if (!std::isfinite(grid_.resolution) || grid_.resolution <= 0 || d("publish_rate_hz") <= 0 ||
        i("depth_stride_px") <= 0 || i("max_publish_points") < 0)
      throw std::invalid_argument(
          "invalid mapping resolution, rate, stride or publication limit");
    if (i("depth_min_stride_px") < 1 ||
        i("depth_min_stride_px") > i("depth_stride_px") ||
        i("depth_max_rays_per_frame") < 1 ||
        !std::isfinite(d("depth_max_ray_spacing_m")) ||
        d("depth_max_ray_spacing_m") <= 0 ||
        !std::isfinite(d("depth_edge_threshold_m")) ||
        d("depth_edge_threshold_m") < 0 ||
        !std::isfinite(d("depth_min_valid_fraction")) ||
        d("depth_min_valid_fraction") < 0 || d("depth_min_valid_fraction") > 1)
      throw std::invalid_argument("invalid adaptive depth sampling limits");
    const int64_t frames = get_parameter("ray_evidence_max_frames_per_sensor").as_int();
    const int64_t rays = get_parameter("ray_evidence_max_rays_per_frame").as_int();
    const double ray_age = d("ray_evidence_max_age_s");
    if (frames < 1 || rays < 1 || frames > int64_t(maximum_sensor_rays) / 2 / rays ||
        !std::isfinite(ray_age) || ray_age < 1e-9 ||
        ray_age >= double(std::numeric_limits<int64_t>::max()) / 1e9)
      throw std::invalid_argument("invalid ray evidence history limits");
    ray_frame_limit_ = size_t(frames);
    ray_count_limit_ = size_t(rays);
    ray_age_limit_ns_ = int64_t(std::llround(ray_age * 1e9));
    depth_view_angle_rad_ = d("ray_evidence_depth_view_angle_deg") * pi / 180.;
    if (!std::isfinite(depth_view_angle_rad_) || depth_view_angle_rad_ <= 0. ||
        depth_view_angle_rad_ > pi)
      throw std::invalid_argument("invalid depth ray keyframe view angle");
    if (b("ground_filter_enabled"))
      grid_.ground_filter = GroundFilter(d("ground_plane_z_m"),
                                         d("ground_clearance_m"), grid_.resolution);
    grid_.evidence.enabled = b("surface_filter_enabled");
    grid_.evidence.temporal_confirmation = b("occupancy_temporal_filter_enabled");
    grid_.evidence.half_life_s = d("occupancy_evidence_half_life_s");
    grid_.evidence.confirmation_log_odds = d("occupancy_confirmation_log_odds");
    grid_.evidence.ambiguous_weight = d("occupancy_ambiguous_hit_weight");
    grid_.evidence.isolated_weight = d("occupancy_isolated_hit_weight");
    if (grid_.evidence.enabled) {
      grid_.evidence.validate();
      surface_.min_radius_m = d("surface_min_radius_m");
      surface_.max_radius_m = d("surface_max_radius_m");
      surface_.radius_multiplier = d("surface_radius_multiplier");
      surface_.min_span_m = d("surface_min_span_m");
      surface_.cloud_angle_step_rad = d("surface_cloud_angle_step_rad");
      const auto max_points = get_parameter("surface_cloud_max_points").as_int();
      if (max_points < 1 || !std::isfinite(d("cloud_fusion_rate_hz")) ||
          d("cloud_fusion_rate_hz") < 0)
        throw std::invalid_argument("invalid point cloud fusion budget");
      surface_.cloud_max_points = size_t(max_points);
      validate_surface_filter_config(surface_);
    }
    const auto cloud_origin = get_parameter("pointcloud_sensor_origin_flu").as_double_array();
    if (!cloud_origin.empty()) {
      if (cloud_origin.size() != 3 || s("pointcloud_frame") != s("base_frame"))
        throw std::invalid_argument("point cloud origin requires three base-frame coordinates");
      cloud_origin_flu_ = Vec3(cloud_origin[0], cloud_origin[1], cloud_origin[2]);
      if (!cloud_origin_flu_->allFinite())
        throw std::invalid_argument("invalid point cloud origin");
    }
    gate_ = !b("startup_gate_enabled");
    occupied_pub_ =
        create_publisher<Cloud>(s("occupied_voxels_topic"), reliable_qos());
    observed_pub_ =
        create_publisher<Cloud>(s("observed_voxels_topic"), reliable_qos());
    if (b("ray_evidence_enabled"))
      rays_pub_ = create_publisher<Cloud>(s("ray_evidence_topic"),
                                         rclcpp::QoS(2).reliable());
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        s("occupancy_grid_topic"), reliable_qos());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        s("voxel_marker_topic"), reliable_qos());
    status_pub_ = create_publisher<std_msgs::msg::String>(
        s("fusion_status_topic"), reliable_qos());
    subscriptions_.push_back(create_subscription<Odom>(
        s("localized_odom_topic"), reliable_qos(),
        [this](Odom::ConstSharedPtr m) { odom(*m); }));
    subscriptions_.push_back(create_subscription<std_msgs::msg::String>(
        s("localization_status_topic"), reliable_qos(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {
          localization_status(m->data);
        }));
    subscriptions_.push_back(
        create_subscription<Info>(s("depth_camera_info_topic"), sensor_qos(),
                                  [this](Info::ConstSharedPtr m) {
                                    check_clock();
                                    infos_.push_back(m);
                                    if (infos_.size() > 64)
                                      infos_.pop_front();
                                    drain();
                                  }));
    subscriptions_.push_back(create_subscription<Image>(
        s("depth_image_topic"), sensor_qos(),
        [this](Image::ConstSharedPtr m) { queue(m, 0); }));
    subscriptions_.push_back(create_subscription<Cloud>(
        s("pointcloud_topic"), sensor_qos(),
        [this](Cloud::ConstSharedPtr m) { queue(m, 0); }));
    subscriptions_.push_back(create_subscription<Scan>(
        s("laser_scan_topic"), sensor_qos(), [this](Scan::ConstSharedPtr m) {
          if (!std::isfinite(m->time_increment) || m->time_increment < 0)
            return;
          const long double duration =
              std::max(int64_t(0), int64_t(m->ranges.size()) - 1) *
              static_cast<long double>(m->time_increment) * 1e9L;
          if (duration > d("max_sensor_age_s") * 1e9L) {
            ++rejected_sensor_;
            return;
          }
          queue(m, static_cast<int64_t>(std::nearbyint(duration)));
        }));
    // Wall time keeps the health watchdog active while /clock is paused.
    timer_ = create_wall_timer(
        std::chrono::duration<double>(1 / d("publish_rate_hz")),
        [this] { publish_map(); });
  }

private:
  friend struct MapperTestAccess;
  using Measurement = std::variant<Image::ConstSharedPtr, Scan::ConstSharedPtr,
                                   Cloud::ConstSharedPtr>;
  struct Pending {
    Measurement msg;
    int64_t first, last, received, received_steady;
  };
  struct RayFrame {
    int64_t stamp_ns;
    Vec3 anchor_origin;
    Quat anchor_rotation;
    std::vector<SensorRay> rays;
  };
  VoxelGrid grid_;
  std::array<std::deque<RayFrame>, 2> ray_history_;
  size_t ray_frame_limit_ = 0, ray_count_limit_ = 0;
  double depth_view_angle_rad_ = 10. * pi / 180.;
  int64_t ray_age_limit_ns_ = 0, ray_revision_ = 0;
  SurfaceFilterConfig surface_;
  std::optional<Vec3> cloud_origin_flu_;
  JsonValue depth_fusion_, lidar_fusion_, cloud_fusion_;
  std::deque<JsonValue> fusion_samples_;
  int64_t queue_overflow_count_ = 0;
  double last_publish_ms_ = 0.;
  PoseHistory history_;
  std::deque<Info::ConstSharedPtr> infos_;
  std::deque<Pending> pending_;
  std::optional<int64_t> depth_selected_, scan_selected_, cloud_selected_, mapping_start_;
  Vec3 position_ = Vec3::Zero();
  Quat orientation_ = Quat::Identity();
  bool have_pose_ = false, gate_ = false;
  int64_t depth_count_ = 0, lidar_count_ = 0, depth_stamp_ = 0,
          lidar_stamp_ = 0;
  int64_t map_epoch_ = 0, status_sequence_ = 0, last_ros_now_ = 0,
          pose_sample_ = 0, pose_received_ = 0, pose_received_steady_ = 0,
          last_odom_seen_ = 0,
          localization_status_sample_ = 0;
  std::optional<int> px4_reset_counter_;
  int64_t source_epoch_ = 0, source_sequence_ = 0,
          source_received_ = 0, source_received_steady_ = 0,
          source_boundary_sample_ = 0;
  std::set<int64_t> retired_source_epochs_;
  bool pose_quality_valid_ = false, external_health_valid_ = false;
  std::string pose_reason_ = "waiting for valid localization", reset_reason_;
  int64_t rejected_odom_ = 0, rejected_sensor_ = 0;
  JsonValue camera_intrinsics_, depth_last_observation_;
  std::deque<JsonValue> depth_observations_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<Cloud>::SharedPtr occupied_pub_, observed_pub_, rays_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  void clear() {
    grid_.clear();
    depth_count_ = lidar_count_ = depth_stamp_ = lidar_stamp_ = 0;
    camera_intrinsics_ = depth_last_observation_ = JsonValue();
    depth_fusion_ = lidar_fusion_ = cloud_fusion_ = JsonValue();
    depth_observations_.clear();
    for (auto &history : ray_history_)
      history.clear();
    ++ray_revision_;
    fusion_samples_.clear();
    queue_overflow_count_ = 0;
    last_publish_ms_ = 0.;
  }
  bool enabled() {
    if (gate_)
      return true;
    if (!b("startup_gate_enabled"))
      return gate_ = true;
    if (!have_pose_ || position_.z() < d("startup_gate_min_height_m") ||
        tilt(orientation_) > d("startup_gate_max_tilt_rad"))
      return false;
    if (b("startup_gate_clear_on_enable"))
      clear();
    gate_ = true;
    mapping_start_ = history_.samples.back().stamp;
    return true;
  }
  void invalidate_pose(const std::string &reason) {
    pose_quality_valid_ = false;
    pose_reason_ = reason;
    have_pose_ = false;
    history_.samples.clear();
    pending_.clear();
  }
  void reset_epoch(const std::string &reason) {
    ++map_epoch_;
    status_sequence_ = 0;
    reset_reason_ = reason;
    clear();
    invalidate_pose(reason);
    infos_.clear();
    depth_selected_.reset();
    scan_selected_.reset();
    cloud_selected_.reset();
    mapping_start_.reset();
    pose_sample_ = pose_received_ = pose_received_steady_ = last_odom_seen_ = 0;
    gate_ = !b("startup_gate_enabled");
  }
  void check_clock() {
    const int64_t current = ns();
    if (last_ros_now_ > 0 && current < last_ros_now_) {
      reset_epoch("ROS clock moved backwards");
      localization_status_sample_ = 0;
      px4_reset_counter_.reset();
      external_health_valid_ = false;
      source_received_ = source_received_steady_ = 0;
    }
    last_ros_now_ = current;
  }
  std::string localization_reason() const {
    if (!pose_quality_valid_)
      return pose_reason_;
    if (!external_health_valid_)
      return "independent localization health is invalid";
    if (!source_epoch_ ||
        !stamp_reason(source_received_, ns(), d("max_localization_age_s"), 0).empty() ||
        (steady_ns() - source_received_steady_) * 1e-9 > d("max_localization_age_s"))
      return "localization health status is stale";
    auto reason = stamp_reason(pose_sample_, ns(), d("max_localization_age_s"),
                               d("max_future_stamp_skew_s"));
    if (!reason.empty())
      return reason;
    reason = stamp_reason(pose_received_, ns(), d("max_localization_age_s"), 0);
    if (!reason.empty())
      return "localization ROS receipt is stale";
    if (pose_received_steady_ <= 0 ||
        (steady_ns() - pose_received_steady_) * 1e-9 >
            d("max_localization_age_s"))
      return "localization steady receipt is stale (clock or stream paused)";
    return {};
  }
  void localization_status(const std::string &text) {
    check_clock();
    try {
      auto p = parse(text);
      for (const auto *name : {"navigation_sample_ns", "status_stamp_ns",
                               "status_sequence", "localization_epoch"})
        if (!p[name].isInt64())
          throw std::invalid_argument("missing localization health epoch/timestamp");
      const int64_t sample = p["navigation_sample_ns"].asInt64();
      const int64_t epoch = p["localization_epoch"].asInt64(),
                    sequence = p["status_sequence"].asInt64();
      if (epoch <= 0 || sequence <= 0 || !p["uwb_input_healthy"].isBool() ||
          !p["has_independent_position"].isBool())
        throw std::invalid_argument("invalid localization health schema");
      if (retired_source_epochs_.count(epoch) ||
          (epoch == source_epoch_ && sequence <= source_sequence_) ||
          !stamp_reason(p["status_stamp_ns"].asInt64(), ns(), d("max_localization_age_s"),
                        d("max_future_stamp_skew_s")).empty())
        return;
      if (source_epoch_ && source_epoch_ != epoch) {
        retired_source_epochs_.insert(source_epoch_);
        reset_epoch("localization coordinate epoch changed");
      }
      if (source_epoch_ != epoch)
        source_boundary_sample_ = sample;
      source_epoch_ = epoch;
      source_sequence_ = sequence;
      source_received_ = ns();
      source_received_steady_ = steady_ns();
      localization_status_sample_ = sample;
      external_health_valid_ = p["uwb_input_healthy"].asBool() &&
                               p["has_independent_position"].asBool();
      if (!external_health_valid_)
        invalidate_pose("independent localization health is invalid");
    } catch (const std::exception &e) {
      external_health_valid_ = false;
      invalidate_pose("invalid localization health status");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                          "invalid localization health: %s", e.what());
    }
  }
  void odom(const Odom &msg) {
    check_clock();
    int64_t stamp = stamp_ns(msg.header.stamp);
    // Network delay/duplicates do not mean a ROS clock or estimator reset.
    if (stamp < source_boundary_sample_ || stamp <= last_odom_seen_) {
      ++rejected_odom_;
      if (stamp == last_odom_seen_ &&
          !pose_covariance_reason(msg.pose.covariance, d("max_position_variance_m2"),
                                   d("max_orientation_variance_rad2")).empty())
        invalidate_pose("localization quality downgraded at same sample time");
      return;
    }
    std::string reason;
    if (msg.header.frame_id != s("map_frame") ||
        msg.child_frame_id != s("base_frame"))
      reason = "localization frame mismatch";
    else
      reason = stamp_reason(stamp, ns(), d("max_localization_age_s"),
                            d("max_future_stamp_skew_s"));
    if (reason.empty())
      last_odom_seen_ = stamp;
    const auto &p = msg.pose.pose.position;
    const auto &q = msg.pose.pose.orientation;
    StampedPose pose{stamp, {p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}};
    if (reason.empty() &&
        (!pose.position.allFinite() || !pose.orientation.coeffs().allFinite() ||
         pose.orientation.norm() < 1e-9))
      reason = "invalid localization pose";
    if (reason.empty())
      reason = pose_covariance_reason(msg.pose.covariance,
                                      d("max_position_variance_m2"),
                                      d("max_orientation_variance_rad2"));
    if (!reason.empty()) {
      ++rejected_odom_;
      invalidate_pose(reason);
      return;
    }
    pose.orientation.normalize();
    // Only increasing samples reach PoseHistory: its old-packet reset heuristic
    // can no longer mistake a delayed network packet for a time reset.
    history_.add(pose);
    position_ = pose.position;
    orientation_ = pose.orientation;
    pose_sample_ = stamp;
    pose_received_ = ns();
    pose_received_steady_ = steady_ns();
    have_pose_ = pose_quality_valid_ = true;
    pose_reason_.clear();
    drain();
  }
  template <class T> void queue(T msg, int64_t offset) {
    check_clock();
    if (!localization_reason().empty() || !enabled()) {
      ++rejected_sensor_;
      return;
    }
    const int64_t received = ns(), monotonic = steady_ns();
    int64_t first = stamp_ns(msg->header.stamp);
    if (offset < 0 || offset > int64_t(d("max_sensor_age_s") * 1e9) ||
        first <= 0 || first > std::numeric_limits<int64_t>::max() - offset ||
        !stamp_reason(first, received, d("max_sensor_age_s"),
                      d("max_future_stamp_skew_s")).empty() ||
        !stamp_reason(first + offset, received, d("max_sensor_age_s"),
                      d("max_future_stamp_skew_s")).empty() ||
        (mapping_start_ && first < *mapping_start_)) {
      ++rejected_sensor_;
      return;
    }
    auto *previous = &cloud_selected_;
    double rate = 0;
    if constexpr (std::is_same_v<T, Image::ConstSharedPtr>) {
      previous = &depth_selected_;
      rate = d("depth_fusion_rate_hz");
    } else if constexpr (std::is_same_v<T, Scan::ConstSharedPtr>) {
      previous = &scan_selected_;
      rate = d("lidar_fusion_rate_hz");
    } else if (grid_.evidence.enabled) {
      rate = d("cloud_fusion_rate_hz");
    }
    if (*previous &&
        (first <= **previous ||
         (rate > 0 && first - **previous < int64_t(std::nearbyint(1e9 / rate))))) {
      ++rejected_sensor_;
      return;
    }
    if (!history_.samples.empty() && first < history_.samples.front().stamp) {
      ++rejected_sensor_;
      return;
    }
    *previous = first;
    pending_.push_back({msg, first, first + offset, received, monotonic});
    if (pending_.size() > 32) {
      pending_.pop_front();
      ++rejected_sensor_;
      ++queue_overflow_count_;
    }
    drain();
  }
  Info::ConstSharedPtr matching_info(const Image &image) const {
    Info::ConstSharedPtr before, after;
    int64_t t = stamp_ns(image.header.stamp);
    for (const auto &m : infos_) {
      if (m->width != image.width || m->height != image.height ||
          m->header.frame_id != image.header.frame_id ||
          !std::isfinite(m->k[0]) || !std::isfinite(m->k[4]) || m->k[0] <= 0 ||
          m->k[4] <= 0)
        continue;
      int64_t ts = stamp_ns(m->header.stamp);
      if (ts <= t) {
        if (!before || ts > stamp_ns(before->header.stamp))
          before = m;
      } else if (ts <= t + 50000000 &&
                 (!after || ts < stamp_ns(after->header.stamp)))
        after = m;
    }
    return before ? before : after;
  }
  void drain() {
    if (!localization_reason().empty()) {
      pending_.clear();
      return;
    }
    if (history_.samples.empty())
      return;
    std::deque<Pending> waiting;
    while (!pending_.empty()) {
      auto p = pending_.front();
      pending_.pop_front();
      if (!stamp_reason(p.first, ns(), d("max_sensor_age_s"),
                        d("max_future_stamp_skew_s")).empty() ||
          (steady_ns() - p.received_steady) * 1e-9 > d("max_sensor_age_s")) {
        ++rejected_sensor_;
        continue;
      }
      if (p.first < history_.samples.front().stamp)
        continue;
      if (p.last > history_.samples.back().stamp) {
        if (p.first <= history_.samples.back().stamp + 2000000000)
          waiting.push_back(p);
        continue;
      }
      auto pose = history_.at(p.first);
      if (!pose)
        continue;
      try {
        if (auto image = std::get_if<Image::ConstSharedPtr>(&p.msg)) {
          // Topics have no cross-topic delivery order. A newer pose does not
          // prove that calibration will never arrive; keep the bounded sensor
          // sample pending until its matching CameraInfo or expiry.
          if (!matching_info(**image)) {
            waiting.push_back(p);
            continue;
          }
          if (insert_depth(**image, *pose) > 0) {
            ++depth_count_;
            depth_stamp_ = p.first;
          }
        } else if (auto scan = std::get_if<Scan::ConstSharedPtr>(&p.msg)) {
          if (insert_scan(**scan, p.first) > 0) {
            ++lidar_count_;
            lidar_stamp_ = p.last;
          }
        } else
          insert_cloud(*std::get<Cloud::ConstSharedPtr>(p.msg), *pose);
      } catch (const std::exception &e) {
        ++rejected_sensor_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "discarding sensor input: %s", e.what());
      }
    }
    pending_ = std::move(waiting);
  }
  VoxelFusionResult fuse(const Path &origins, const Path &points,
                         const std::vector<SurfaceClass> &classes, int64_t stamp,
                         MappingSource source, std::optional<Vec3> view_origin,
                         int64_t started, double sampling_ms, double geometry_ms,
                         JsonValue &diagnostics) {
    const int64_t fusion_started = steady_ns();
    const auto result = grid_.fuse_frame(origins, points, classes, stamp, source, view_origin);
    const double fusion_ms = (steady_ns() - fusion_started) * 1e-6;
    size_t strong = 0, isolated = 0, ambiguous = 0;
    for (size_t j = 0; j < classes.size(); ++j) {
      if (!grid_.ground_filter.accepts_endpoint(points[j].z()))
        continue;
      const auto kind = classes[j];
      strong += kind == SurfaceClass::strong;
      isolated += kind == SurfaceClass::isolated;
      ambiguous += kind == SurfaceClass::ambiguous;
    }
    diagnostics = object();
    diagnostics["source"] = source == MappingSource::depth ? "depth" :
                            (source == MappingSource::lidar ? "lidar" : "cloud");
    diagnostics["sample_stamp_ns"] = integer(stamp);
    diagnostics["strong_returns"] = integer(strong);
    diagnostics["ambiguous_returns"] = integer(ambiguous);
    diagnostics["isolated_returns"] = integer(isolated);
    diagnostics["ground_returns"] = integer(result.ground_returns);
    diagnostics["occupied_hits"] = integer(result.occupied_hits);
    diagnostics["tentative_hits"] = integer(result.tentative_hits);
    diagnostics["candidate_limit_drops"] = integer(result.candidate_limit_drops);
    diagnostics["free_cells"] = integer(result.free_cells);
    diagnostics["reliable_hits"] = integer(result.reliable_hits);
    diagnostics["reliable_free_cells"] = integer(result.reliable_free_cells);
    diagnostics["sampling_ms"] = sampling_ms;
    diagnostics["geometry_ms"] = geometry_ms;
    diagnostics["ray_fusion_ms"] = fusion_ms;
    diagnostics["processing_ms"] = (steady_ns() - started) * 1e-6;
    fusion_samples_.push_back(diagnostics);
    if (fusion_samples_.size() > 32)
      fusion_samples_.pop_front();
    return result;
  }
  SensorRay make_sensor_ray(const Vec3 &origin, const Vec3 &endpoint,
                            int64_t stamp, MappingSource source, SurfaceClass surface,
                            bool ray_clear, double start, double limit) const {
    SensorRay ray;
    ray.origin = ray.free_begin = ray.free_end = origin;
    ray.endpoint = endpoint;
    ray.stamp_ns = stamp;
    ray.source = source;
    ray.surface = surface;
    const Vec3 direction = endpoint - origin;
    const double length = direction.norm();
    if (!direction.allFinite() || !std::isfinite(length) || length <= 0.)
      return ray;
    ray.has_hit = grid_.ground_filter.accepts_endpoint(endpoint.z());
    const bool trusted_prefix = !grid_.evidence.enabled || !ray.has_hit ||
                                surface == SurfaceClass::strong;
    // Preserve the open endpoint after float32 wire quantization.
    const double wire_margin = 4 * std::numeric_limits<float>::epsilon() *
                               std::max({1., origin.norm(), endpoint.norm()});
    const double stop = std::min(limit, 1. - wire_margin / length);
    if (ray_clear && trusted_prefix && stop > start) {
      ray.free_begin = origin + direction * start;
      ray.free_end = origin + direction * stop;
      ray.has_free = grid_.ground_filter.clip_ray(ray.free_begin, ray.free_end) &&
                     (ray.free_end - ray.free_begin).norm() > wire_margin;
    }
    return ray;
  }

  void remember_rays(std::vector<SensorRay> rays, MappingSource source,
                     const Vec3 &origin, const Quat &rotation) {
    if (rays.empty())
      return;
    const int64_t stamp = rays.back().stamp_ns;
    // The strict map accepts the sensor-clock skew configured by the operator.
    // A positive age is required for prediction, so never export future rows.
    if (stamp > ns())
      return;
    if (rays.size() > ray_count_limit_) {
      std::vector<SensorRay> sampled;
      sampled.reserve(ray_count_limit_);
      for (size_t j = 0; j < ray_count_limit_; ++j) {
        const size_t index = ray_count_limit_ == 1
                                 ? rays.size() / 2
                                 : j * (rays.size() - 1) / (ray_count_limit_ - 1);
        sampled.push_back(std::move(rays[index]));
      }
      rays = std::move(sampled);
    }
    auto &history = ray_history_[source == MappingSource::depth ? 0 : 1];
    // Keep distinct camera coverage during a sweep. For the 360 degree scan,
    // rotating in the same laser plane need not evict a different height.
    // The depth keyframe angle is configurable (viewpoint keyframes, ADR-0005
    // revision 4) so a full initial rotation fits the frame budget.
    const double cos_half_view_angle = std::cos(.5 * depth_view_angle_rad_);
    constexpr double cos_view_angle = .984807753012208;
    const double view_baseline = .5 * grid_.resolution;
    const auto same_view = [&](const RayFrame &frame) {
      if ((frame.anchor_origin - origin).squaredNorm() > view_baseline * view_baseline)
        return false;
      if (source == MappingSource::depth)
        return std::abs(rotation.dot(frame.anchor_rotation)) >= cos_half_view_angle;
      return (rotation * Vec3::UnitZ()).dot(frame.anchor_rotation * Vec3::UnitZ()) >=
             cos_view_angle;
    };
    // Keep the original view anchor when refreshing its samples. Otherwise a
    // slow sweep can replace its whole history by meeting the angle threshold
    // on each consecutive frame, even when total rotation is large.
    const auto matching = std::find_if(history.rbegin(), history.rend(), same_view);
    Vec3 anchor_origin = origin;
    Quat anchor_rotation = rotation;
    if (matching != history.rend()) {
      anchor_origin = matching->anchor_origin;
      anchor_rotation = matching->anchor_rotation;
      history.erase(std::prev(matching.base()));
    }
    history.push_back({stamp, anchor_origin, anchor_rotation, std::move(rays)});
    if (history.size() > ray_frame_limit_)
      history.pop_front();
    ++ray_revision_;
  }

  void remember_depth_rays(const cv::Mat &depth, const DepthSamplingConfig &sampling,
                           const DepthSamplingResult &selected, const Path &points,
                           const std::vector<SurfaceClass> &classes, const Vec3 &origin,
                           const Quat &rotation, int64_t stamp, bool ray_clear,
                           double fx, double fy, double cx, double cy) {
    if (points.empty())
      return;
    const DepthRayEdges edges(depth, sampling);
    const size_t count = std::min(points.size(), ray_count_limit_);
    std::vector<SensorRay> rays;
    rays.reserve(count);
    for (size_t j = 0; j < count; ++j) {
      const size_t index = count == 1 ? points.size() / 2
                                      : j * (points.size() - 1) / (count - 1);
      const auto &pixel = selected.pixels[index];
      const auto support = edges.at(pixel, fx, fy, cx, cy);
      auto ray = make_sensor_ray(origin, points[index], stamp, MappingSource::depth,
                                 classes[index], ray_clear, sampling.min_range / pixel.depth,
                                 support.depth_limit_m / pixel.depth);
      ray.depth_edge = support.depth_edge;
      ray.depth_jump_m = support.depth_jump_m;
      ray.free_support_slope = support.free_support_slope;
      // Project the selected leaf spacing to this return. The retention budget
      // increases the approximate separation after spatial subsampling.
      ray.lateral_gap_m = pixel.depth * pixel.spacing_px / std::min(fx, fy) *
                          std::sqrt(double(points.size()) / count);
      if (ray.has_hit || ray.has_free)
        rays.push_back(std::move(ray));
    }
    remember_rays(std::move(rays), MappingSource::depth, origin, rotation);
  }

  SensorRaySnapshot ray_snapshot(int64_t stamp) {
    size_t count = 0;
    for (auto &history : ray_history_) {
      while (!history.empty() && stamp - history.front().stamp_ns > ray_age_limit_ns_) {
        history.pop_front();
        ++ray_revision_;
      }
      for (const auto &frame : history)
        count += frame.rays.size();
    }
    SensorRaySnapshot out{map_epoch_, ray_revision_, stamp, {}};
    out.rays.reserve(count);
    for (const auto &history : ray_history_)
      for (const auto &frame : history)
        out.rays.insert(out.rays.end(), frame.rays.begin(), frame.rays.end());
    return out;
  }

  size_t insert_depth(const Image &msg, const StampedPose &pose) {
    const int64_t started = steady_ns();
    auto depth = depth_image(msg);
    auto info = matching_info(msg);
    if (!info)
      return 0;
    if (info && !rectified_pinhole_info(*info))
      throw std::invalid_argument("depth requires full rectified image and matching pinhole CameraInfo");
    double fx = info ? info->k[0] : d("camera_fx"),
           fy = info ? info->k[4] : d("camera_fy");
    double cx = info ? info->k[2] : d("camera_cx"),
           cy = info ? info->k[5] : d("camera_cy");
    if (!std::isfinite(cx) || !std::isfinite(cy))
      throw std::invalid_argument("invalid depth principal point");
    DepthSamplingConfig sampling;
    sampling.adaptive = b("depth_adaptive_sampling_enabled");
    sampling.min_stride = i("depth_min_stride_px");
    sampling.max_stride = i("depth_stride_px");
    sampling.max_rays = i("depth_max_rays_per_frame");
    sampling.ray_spacing = d("depth_max_ray_spacing_m");
    sampling.edge_threshold = d("depth_edge_threshold_m");
    sampling.min_range = d("min_depth_range_m");
    sampling.max_range = d("max_depth_range_m");
    const auto selected = sample_depth(depth, fx, fy, sampling);
    const double sampling_ms = (steady_ns() - started) * 1e-6;
    Path points;
    points.reserve(selected.pixels.size());
    std::vector<SurfaceClass> classes;
    classes.reserve(selected.pixels.size());
    std::set<int> yaw_sectors;
    constexpr int coverage_sector_count = 72;
    const Vec3 origin = pose.position + pose.orientation * v("camera_translation_flu");
    const auto rotation = pose.orientation * mount_rotation(v("camera_rotation_rpy_rad"));
    const bool ray_clear = b("ray_clear_enabled");
    std::optional<DepthSurfaceFilter> filter;
    for (const auto &pixel : selected.pixels) {
      double z = pixel.depth;
      Vec3 body(z, -(pixel.x - cx) * z / fx, -(pixel.y - cy) * z / fy);
      points.push_back(origin + rotation * body);
    }
    const int64_t geometry_started = steady_ns();
    if (grid_.evidence.enabled)
      filter.emplace(depth, fx, fy, cx, cy, sampling.min_range, sampling.max_range, surface_);
    for (size_t j = 0; j < points.size(); ++j) {
      const bool above_ground = grid_.ground_filter.accepts_endpoint(points[j].z());
      classes.push_back(filter && above_ground ? filter->classify(selected.pixels[j])
                                               : SurfaceClass::strong);
    }
    const double geometry_ms = (steady_ns() - geometry_started) * 1e-6;
    for (size_t j = 0; j < points.size(); ++j) {
      const Vec3 &endpoint = points[j];
      const Vec3 direction = endpoint - origin;
      const bool above_ground = grid_.ground_filter.accepts_endpoint(endpoint.z());
      bool qualifies = above_ground && classes[j] == SurfaceClass::strong;
      if (!above_ground && ray_clear) {
        Vec3 clipped_origin = origin, clipped_endpoint = endpoint;
        qualifies = grid_.ground_filter.clip_ray(clipped_origin, clipped_endpoint);
      }
      if (qualifies && direction.head<2>().squaredNorm() > 1e-18) {
        const double angle = wrap_pi(std::atan2(direction.y(), direction.x()));
        yaw_sectors.insert(std::clamp(
            int(std::floor((angle + pi) / (2 * pi) * coverage_sector_count)),
            0, coverage_sector_count - 1));
      }
    }
    const auto fusion = fuse(ray_clear ? Path{origin} : Path{}, points, classes,
                             stamp_ns(msg.header.stamp), MappingSource::depth, origin,
                             started, sampling_ms, geometry_ms, depth_fusion_);
    if (rays_pub_ && b("ray_evidence_enabled")) {
      try {
        remember_depth_rays(depth, sampling, selected, points, classes, origin, rotation,
                            stamp_ns(msg.header.stamp), ray_clear, fx, fy, cx, cy);
      } catch (const std::exception &error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "discarding depth ray evidence: %s", error.what());
      }
    }
    if (!fusion.usable())
      return 0;
    // Bounds use pixel edges and the measured principal point. Asymmetric
    // crops/calibrations must not silently become a centred nominal FOV.
    const double hmin = std::atan2(cx - (depth.cols - .5), fx),
                 hmax = std::atan2(cx + .5, fx),
                 vmin = std::atan2(cy - (depth.rows - .5), fy),
                 vmax = std::atan2(cy + .5, fy);
    const bool calibrated = info && !info->header.frame_id.empty();
    camera_intrinsics_ = object();
    camera_intrinsics_["fx"] = fx;
    camera_intrinsics_["fy"] = fy;
    camera_intrinsics_["cx"] = cx;
    camera_intrinsics_["cy"] = cy;
    camera_intrinsics_["width"] = depth.cols;
    camera_intrinsics_["height"] = depth.rows;
    camera_intrinsics_["frame"] = msg.header.frame_id;
    camera_intrinsics_["stamp_ns"] = integer(info ? stamp_ns(info->header.stamp) : 0);
    camera_intrinsics_["camera_info_valid"] = calibrated;
    camera_intrinsics_["horizontal_min_angle_rad"] = hmin;
    camera_intrinsics_["horizontal_max_angle_rad"] = hmax;
    camera_intrinsics_["vertical_min_angle_rad"] = vmin;
    camera_intrinsics_["vertical_max_angle_rad"] = vmax;
    camera_intrinsics_["horizontal_fov_rad"] = hmax - hmin;
    camera_intrinsics_["vertical_fov_rad"] = vmax - vmin;
    auto observation = object();
    observation["sample_id"] = integer(depth_count_ + 1);
    observation["sample_stamp_ns"] = integer(stamp_ns(msg.header.stamp));
    observation["position_enu_m"] = vector_json(pose.position, 6);
    observation["yaw_enu_rad"] = yaw(pose.orientation);
    observation["tilt_rad"] = tilt(pose.orientation);
    const Vec3 forward = pose.orientation * Vec3::UnitX();
    observation["pitch_rad"] = std::atan2(forward.z(), forward.head<2>().norm());
    observation["valid_pixel_fraction"] = selected.valid_fraction;
    observation["sampled_pixel_count"] = integer(selected.pixels.size());
    observation["candidate_ray_count"] = integer(selected.candidate_rays);
    observation["budget_limited"] = selected.budget_limited;
    observation["camera_frame"] = msg.header.frame_id;
    observation["camera_info_stamp_ns"] = integer(info ? stamp_ns(info->header.stamp) : 0);
    observation["camera_info_valid"] = calibrated;
    observation["width"] = depth.cols;
    observation["height"] = depth.rows;
    observation["horizontal_min_angle_rad"] = hmin;
    observation["horizontal_max_angle_rad"] = hmax;
    observation["vertical_min_angle_rad"] = vmin;
    observation["vertical_max_angle_rad"] = vmax;
    observation["coverage_sector_count"] = coverage_sector_count;
    observation["coverage_qualified"] =
        selected.valid_fraction >= d("depth_min_valid_fraction");
    observation["valid_yaw_sectors"] = array();
    if (observation["coverage_qualified"].asBool())
      for (int sector : yaw_sectors)
        observation["valid_yaw_sectors"].append(sector);
    depth_last_observation_ = observation;
    depth_observations_.push_back(std::move(observation));
    if (depth_observations_.size() > 32)
      depth_observations_.pop_front();
    return fusion.reliable_hits + fusion.reliable_free_cells;
  }
  size_t insert_scan(const Scan &msg, int64_t stamp) {
    const int64_t started = steady_ns();
    if (!std::isfinite(msg.angle_min) || !std::isfinite(msg.angle_increment) ||
        !std::isfinite(msg.range_min) || !std::isfinite(msg.range_max) ||
        msg.range_min < 0 || msg.range_max <= msg.range_min)
      throw std::invalid_argument("invalid laser scan geometry");
    const bool ray_clear = b("ray_clear_enabled");
    const bool retain_rays = rays_pub_ && b("ray_evidence_enabled");
    Path points, origins;
    std::vector<SensorRay> rays;
    points.reserve(msg.ranges.size());
    if (ray_clear)
      origins.reserve(msg.ranges.size());
    if (retain_rays)
      rays.reserve(std::min(msg.ranges.size(), ray_count_limit_));
    std::vector<SurfaceClass> classes;
    classes.reserve(msg.ranges.size());
    const int64_t geometry_started = steady_ns();
    const auto labels = grid_.evidence.enabled
                            ? classify_scan_surface(msg.ranges, msg.angle_increment,
                                                    msg.range_min, msg.range_max, surface_)
                            : std::vector<SurfaceClass>{};
    const double geometry_ms = (steady_ns() - geometry_started) * 1e-6;
    int64_t increment = std::nearbyint(msg.time_increment * 1e9);
    auto translation = v("lidar_translation_flu");
    const auto mounting = mount_rotation(v("lidar_rotation_rpy_rad"));
    for (size_t j = 0; j < msg.ranges.size(); ++j) {
      double r = msg.ranges[j];
      if (!std::isfinite(r) || r < msg.range_min || r > msg.range_max)
        continue;
      const int64_t ray_stamp = stamp + int64_t(j) * increment;
      auto pose = history_.at(ray_stamp);
      if (!pose)
        return 0;
      double angle = msg.angle_min + j * double(msg.angle_increment);
      const Vec3 origin = pose->position + pose->orientation * translation;
      if (ray_clear)
        origins.push_back(origin);
      points.push_back(pose->position +
                       pose->orientation *
                           (mounting * Vec3(r * std::cos(angle), r * std::sin(angle), 0) +
                            translation));
      classes.push_back(labels.empty() ? SurfaceClass::strong : labels[j]);
      if (retain_rays && r > 0.) {
        auto ray = make_sensor_ray(origin, points.back(), ray_stamp, MappingSource::lidar,
                                   classes.back(), ray_clear, msg.range_min / r, 1.);
        ray.plane_normal = pose->orientation * (mounting * Vec3::UnitZ());
        ray.lateral_gap_m = r * std::abs(msg.angle_increment);
        if (ray.has_hit || ray.has_free)
          rays.push_back(std::move(ray));
      }
    }
    const auto first_pose = history_.at(stamp);
    std::optional<Vec3> view_origin;
    if (first_pose)
      view_origin = first_pose->position + first_pose->orientation * translation;
    const auto fusion = fuse(origins, points, classes, stamp, MappingSource::lidar,
                             view_origin, started, 0., geometry_ms, lidar_fusion_);
    if (retain_rays && view_origin)
      remember_rays(std::move(rays), MappingSource::lidar, *view_origin,
                    first_pose->orientation * mounting);
    return fusion.reliable_hits + fusion.reliable_free_cells;
  }
  void insert_cloud(const Cloud &msg, const StampedPose &pose) {
    const int64_t started = steady_ns();
    auto frame = msg.header.frame_id.empty() ? s("pointcloud_frame")
                                             : msg.header.frame_id;
    if (frame != s("pointcloud_frame") ||
        (frame != s("map_frame") && frame != s("base_frame")))
      return;
    const bool filter = grid_.evidence.enabled;
    const size_t budget = filter ? surface_.cloud_max_points
                                 : std::numeric_limits<size_t>::max();
    const auto samples = read_cloud(msg, false, budget);
    const double sampling_ms = (steady_ns() - started) * 1e-6;
    const bool in_map = frame == s("map_frame");
    std::optional<Vec3> view_origin;
    if (!in_map && cloud_origin_flu_)
      view_origin = pose.position + pose.orientation * *cloud_origin_flu_;
    Path points, relative;
    points.reserve(samples.size());
    if (filter)
      relative.reserve(samples.size());
    for (const auto &p : samples) {
      Vec3 v(p[0], p[1], p[2]);
      if (!v.allFinite())
        continue;
      points.push_back(in_map ? v : Vec3(pose.position + pose.orientation * v));
      if (filter)
        relative.push_back(view_origin ? Vec3(v - *cloud_origin_flu_) : v);
    }
    const int64_t geometry_started = steady_ns();
    const auto classes = filter ? classify_cloud_surface(relative, surface_, view_origin.has_value())
                                : std::vector<SurfaceClass>(points.size(), SurfaceClass::strong);
    const double geometry_ms = (steady_ns() - geometry_started) * 1e-6;
    const bool ray_clear = view_origin.has_value() && b("ray_clear_enabled");
    if (!filter && !std::isfinite(grid_.ground_filter.cutoff_z()) && !ray_clear) {
      grid_.insert_points(points);
      return;
    }
    fuse(ray_clear ? Path{*view_origin} : Path{}, points, classes,
         stamp_ns(msg.header.stamp), MappingSource::cloud, view_origin,
         started, sampling_ms, geometry_ms, cloud_fusion_);
    cloud_fusion_["budget_limited"] = uint64_t(msg.width) * msg.height > budget;
  }
  void publish_map() {
    const int64_t started = steady_ns();
    check_clock();
    std_msgs::msg::Header h;
    h.stamp = now();
    h.frame_id = s("map_frame");
    const std::string health_reason = localization_reason();
    bool active = health_reason.empty() && enabled();
    grid_.expire_candidates(stamp_ns(h.stamp));
    auto snapshot = grid_.snapshot(size_t(i("max_publish_points")));
    Cloud observed = cloud_message(h, snapshot.points);
    if (active) {
      auto occupied = grid_.occupied_points(size_t(i("max_publish_points")));
      std::vector<std::array<float, 4>> points;
      for (const auto &p : occupied)
        points.push_back({float(p.x()), float(p.y()), float(p.z()), 1});
      occupied_pub_->publish(cloud_message(h, points, false));
      observed_pub_->publish(observed);
      publish_grid(h);
      visualization_msgs::msg::Marker marker;
      marker.header = h;
      marker.ns = "occupied_voxels";
      marker.id = 0;
      marker.type = marker.CUBE_LIST;
      marker.action = marker.ADD;
      marker.scale.x = marker.scale.y = marker.scale.z =
          d("voxel_resolution_m");
      marker.color.g = .55;
      marker.color.b = .9;
      marker.color.a = .45;
      for (const auto &p : occupied) {
        geometry_msgs::msg::Point q;
        q.x = p.x();
        q.y = p.y();
        q.z = p.z();
        marker.points.push_back(q);
      }
      visualization_msgs::msg::MarkerArray markers;
      markers.markers.push_back(std::move(marker));
      marker_pub_->publish(markers);
    }
    auto status = object();
    status["map_stamp_ns"] = integer(stamp_ns(h.stamp));
    status["map_epoch"] = integer(map_epoch_);
    status["status_sequence"] = integer(++status_sequence_);
    status["epoch_reset_reason"] = reset_reason_;
    status["localization_healthy"] = health_reason.empty();
    status["localization_reason"] = health_reason;
    status["pose_last_sample_stamp_ns"] = integer(pose_sample_);
    status["pose_last_received_stamp_ns"] = integer(pose_received_);
    status["pose_steady_receipt_age_s"] =
        pose_received_steady_ ? number((steady_ns() - pose_received_steady_) * 1e-9) : JsonValue();
    status["rejected_odom_count"] = integer(rejected_odom_);
    status["rejected_sensor_count"] = integer(rejected_sensor_);
    status["observed_cloud_fingerprint"] = cloud_fingerprint(observed);
    if (active && snapshot.complete && rays_pub_ && b("ray_evidence_enabled")) {
      try {
        const auto evidence = ray_snapshot(stamp_ns(h.stamp));
        auto ray_cloud = encode_ray_evidence(h, evidence, status_sequence_);
        const auto fingerprint = cloud_fingerprint(ray_cloud);
        rays_pub_->publish(ray_cloud);
        status["ray_evidence_revision"] = integer(evidence.revision);
        status["ray_evidence_count"] = integer(evidence.rays.size());
        status["ray_evidence_fingerprint"] = fingerprint;
      } catch (const std::exception &error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "discarding ray evidence publication: %s", error.what());
      }
    }
    status["camera_intrinsics"] = camera_intrinsics_;
    status["depth_last_observation"] = depth_last_observation_;
    const double first_layer = grid_.ground_filter.first_layer_z();
    status["ground_filter_enabled"] = std::isfinite(first_layer);
    status["ground_cutoff_z_m"] =
        std::isfinite(first_layer) ? number(grid_.ground_filter.cutoff_z()) : JsonValue();
    status["ground_first_voxel_layer_z_m"] =
        std::isfinite(first_layer) ? number(first_layer) : JsonValue();
    status["surface_filter_enabled"] = grid_.evidence.enabled;
    status["occupancy_temporal_filter_enabled"] =
        grid_.evidence.enabled && grid_.evidence.temporal_confirmation;
    status["tentative_voxel_count"] = integer(grid_.candidate_count());
    status["last_depth_fusion"] = depth_fusion_;
    status["last_lidar_fusion"] = lidar_fusion_;
    status["last_cloud_fusion"] = cloud_fusion_;
    status["recent_fusion_samples"] = array();
    for (const auto &sample : fusion_samples_)
      status["recent_fusion_samples"].append(sample);
    status["mapper_queue_overflow_count"] = integer(queue_overflow_count_);
    status["previous_map_publish_ms"] = last_publish_ms_;
    status["depth_observations"] = array();
    for (const auto &observation : depth_observations_)
      status["depth_observations"].append(observation);
    status["map_revision"] = integer(grid_.revision);
    status["mapping_enabled"] = active;
    status["voxel_resolution_m"] = grid_.resolution;
    status["observed_bounds_key"] = JsonValue();
    if (snapshot.bounds) {
      auto bounds = array();
      for (const auto &k : *snapshot.bounds)
        for (int v : k)
          bounds.append(v);
      status["observed_bounds_key"] = bounds;
    }
    status["observed_voxel_count"] = integer(snapshot.observed);
    status["observed_voxels_point_count"] = integer(snapshot.points.size());
    status["free_voxel_count"] = integer(snapshot.free);
    status["occupied_voxel_count"] = integer(snapshot.occupied);
    status["uncertain_voxel_count"] = integer(snapshot.uncertain);
    status["observed_voxels_complete"] = snapshot.complete && active;
    status["depth_fused_count"] = integer(depth_count_);
    status["lidar_fused_count"] = integer(lidar_count_);
    status["depth_last_sample_stamp_ns"] = integer(depth_stamp_);
    status["lidar_last_sample_stamp_ns"] = integer(lidar_stamp_);
    publish_json(status_pub_, status);
    last_publish_ms_ = (steady_ns() - started) * 1e-6;
  }
  std::optional<Grid2D> projection_grid() const {
    double low = d("grid_z_min_m"), high = d("grid_z_max_m");
    if (b("use_flight_height_grid_band") && have_pose_) {
      // The projection follows the aircraft, including takeoff/scan below the
      // task ROI. Static display bands must not remove its actual observations.
      double l = position_.z() - std::max(0.0, d("grid_z_band_below_m"));
      double u = position_.z() + std::max(0.0, d("grid_z_band_above_m"));
      if (u > l) {
        low = l;
        high = u;
      }
    }
    std::optional<std::array<double, 4>> bounds;
    if (b("use_fixed_grid_bounds")) {
      bounds = std::array<double, 4>{d("grid_min_x_m"), d("grid_min_y_m"),
                                     d("grid_max_x_m"), d("grid_max_y_m")};
      // Keep the configured view as a minimum extent; a local task crop cannot
      // exclude a fresh scan anchor. The added cells remain unknown unless the
      // voxel map contains real evidence.
      if (have_pose_) {
        (*bounds)[0] = std::min((*bounds)[0], position_.x() - 1.0);
        (*bounds)[1] = std::min((*bounds)[1], position_.y() - 1.0);
        (*bounds)[2] = std::max((*bounds)[2], position_.x() + 1.0);
        (*bounds)[3] = std::max((*bounds)[3], position_.y() + 1.0);
      }
    }
    return grid_.project(low, high, bounds);
  }
  void publish_grid(const std_msgs::msg::Header &h) {
    auto grid = projection_grid();
    if (!grid)
      return;
    nav_msgs::msg::OccupancyGrid m;
    m.header = h;
    m.info.resolution = grid->resolution;
    m.info.width = grid->width;
    m.info.height = grid->height;
    m.info.origin.position.x = grid->x;
    m.info.origin.position.y = grid->y;
    m.info.origin.orientation.w = 1;
    m.data = std::move(grid->data);
    grid_pub_->publish(m);
  }
};
} // namespace powerplant
#ifndef POWERPLANT_MAPPER_TESTING
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<powerplant::VoxelMapperNode>());
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

#endif
