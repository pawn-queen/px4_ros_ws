#include "px4_powerplant_mission_cpp/input_validation.hpp"
#include "px4_powerplant_mission_cpp/airborne_admission.hpp"
#include "px4_powerplant_mission_cpp/mission_motion_proof.hpp"
#include "px4_powerplant_mission_cpp/planning_index.hpp"
#include "px4_powerplant_mission_cpp/motion_runtime.hpp"
#include "px4_powerplant_mission_cpp/offboard.hpp"
#include "px4_powerplant_mission_cpp/surface_frontier.hpp"
#include "px4_powerplant_mission_cpp/scan_action.hpp"
#include "px4_powerplant_mission_cpp/swing_scan.hpp"
#include "px4_powerplant_mission_cpp/first_leg_candidate.hpp"
#include "px4_powerplant_mission_cpp/continuation_evidence.hpp"
#include "px4_powerplant_mission_cpp/ray_evidence.hpp"
#include "px4_powerplant_mission_cpp/switch_point.hpp"
#include "px4_powerplant_mission_cpp/safe_region.hpp"
#include <algorithm>
#include <tuple>
#include <utility>
namespace powerplant {
namespace {
// Time kept free after a retreat leg so the return global deadline cannot stop
// the retreat mid-leg; the executor still needs its settle and completion tick.
constexpr double kReturnRetreatDeadlineMarginS = 2.0;

Keys nearby_failed_keys(const Keys &missing, const Vec3 &station, double resolution) {
  std::vector<Key> ordered(missing.begin(), missing.end());
  const size_t count = std::min<size_t>(ordered.size(), 256);
  std::partial_sort(ordered.begin(), ordered.begin() + count, ordered.end(),
                    [&](const Key &a, const Key &b) {
    return std::pair{(center(a, resolution) - station).squaredNorm(), a} <
           std::pair{(center(b, resolution) - station).squaredNorm(), b};
  });
  return Keys(ordered.begin(), ordered.begin() + count);
}

double ray_view_gain(const PredictionCell &cell, const Vec3 &point,
                     const Vec3 &origin, double resolution) {
  if (std::isfinite(cell.lidar_height_gap_m) &&
      cell.free_evidence == 0. &&
      std::abs(origin.z() - point.z()) < std::abs(cell.lidar_source_origin.z() - point.z()))
    return .5;
  if (!cell.depth_edge || cell.source_ray_index == std::numeric_limits<size_t>::max() ||
      (origin - cell.source_origin).norm() < resolution)
    return 0.;
  const Vec3 prior = cell.source_origin - point, view = origin - point;
  const double norms = prior.norm() * view.norm();
  return norms > 1e-12 && prior.dot(view) <= std::cos(10. * pi / 180.) * norms
             ? .5 : 0.;
}

JsonValue scan_prediction_fields(const PredictionSnapshot &snapshot, double threshold,
                                 bool calibration_cells = false) {
  auto fields = object();
  fields["map_revision"] = integer(snapshot.map_revision);
  fields["ray_revision"] = integer(snapshot.ray_revision);
  fields["ray_epoch"] = integer(snapshot.ray_epoch);
  fields["evaluated_at_ns"] = integer(snapshot.evaluated_at_ns);
  fields["checked_cells"] = integer(snapshot.cells.size());
  size_t predicted = 0, depth_edges = 0, height_gaps = 0, connected = 0;
  double minimum_probability = 1.;
  std::vector<double> probabilities;
  probabilities.reserve(snapshot.cells.size());
  for (const auto &[key, cell] : snapshot.cells) {
    predicted += cell.connected_to_observed_free &&
                 cell.obstacle_probability <= threshold;
    if (cell.connected_to_observed_free) {
      ++connected;
      minimum_probability = std::min(minimum_probability,
                                     cell.obstacle_probability);
      probabilities.push_back(cell.obstacle_probability);
    }
    depth_edges += cell.depth_edge;
    height_gaps += std::isfinite(cell.lidar_height_gap_m);
  }
  fields["predicted_cells"] = integer(predicted);
  fields["connected_cells"] = integer(connected);
  fields["min_obstacle_probability"] =
      connected ? number(minimum_probability, 6) : JsonValue();
  if (!probabilities.empty()) {
    std::sort(probabilities.begin(), probabilities.end());
    fields["median_obstacle_probability"] =
        number(probabilities[probabilities.size() / 2], 6);
  } else {
    fields["median_obstacle_probability"] = JsonValue();
  }
  fields["depth_edges"] = integer(depth_edges);
  fields["lidar_height_gaps"] = integer(height_gaps);
  fields["resolution_m"] = number(snapshot.resolution, 6);
  if (calibration_cells) {
    // Offline false-free calibration: every evaluated cell with its bound and
    // connectivity, so thresholds can be scored against collision truth.
    auto cells = array();
    size_t vertical = 0;
    for (const auto &[key, cell] : snapshot.cells) {
      vertical += cell.lidar_vertical_extrapolated;
      if (cells.size() >= 512)
        continue;
      auto row = array();
      row.append(integer(key[0]));
      row.append(integer(key[1]));
      row.append(integer(key[2]));
      row.append(number(cell.obstacle_probability, 6));
      row.append(integer(cell.connected_to_observed_free ? 1 : 0));
      row.append(integer(int64_t(cell.independent_views)));
      cells.append(row);
    }
    fields["calibration_cells"] = cells;
    fields["lidar_vertical_cells"] = integer(vertical);
  }
  return fields;
}

JsonValue plan_profile_json(const PlanResult &result) {
  auto fields = object();
  if (!result.profile)
    return fields;
  const auto &p = *result.profile;
  fields["queue_s"] = number(p.queue_s, 4);
  fields["total_s"] = number(p.total_s, 4);
  fields["topology_s"] = number(p.topology_s, 4);
  fields["frontier_s"] = number(p.frontier_s, 4);
  fields["access_s"] = number(p.access_s, 4);
  fields["route_evidence_s"] = number(p.route_evidence_s, 4);
  fields["first_leg_s"] = number(p.first_leg_s, 4);
  fields["observation_s"] = number(p.observation_s, 4);
  fields["certified_time_s"] = number(p.certified_time_s, 4);
  fields["certified_time_calls"] = integer(int64_t(p.certified_time_calls));
  fields["certified_time_cache_hits"] = integer(int64_t(p.certified_time_cache_hits));
  fields["unpruned_reselections"] = integer(int64_t(p.unpruned_reselections));
  fields["authorize_box_calls"] = integer(int64_t(p.authorize_box_calls));
  fields["authorize_box_voxels"] = integer(int64_t(p.authorize_box_voxels));
  fields["reverse_backup_adopted"] = integer(int64_t(p.reverse_backup_adopted));
  fields["reverse_backup_rejected"] = integer(int64_t(p.reverse_backup_rejected));
  return fields;
}

bool recent_ray_prediction(const PredictionSnapshot *snapshot, int64_t epoch,
                           int64_t now) {
  return snapshot && snapshot->ray_epoch == epoch &&
         snapshot->evaluated_at_ns > 0 && now >= snapshot->evaluated_at_ns &&
         now - snapshot->evaluated_at_ns <= 4000000000LL;
}
} // namespace

TaskRoi OffboardMissionNode::task_roi() const {
  TaskRoi roi;
  const std::array<std::string, 3> axes = {"x", "y", "z"};
  for (int axis = 0; axis < 3; ++axis) {
    roi.minimum[axis] = d("explore_min_" + axes[axis] + "_m");
    roi.maximum[axis] = d("explore_max_" + axes[axis] + "_m");
  }
  if (!roi.valid())
    throw std::invalid_argument("task ROI must have finite, increasing bounds");
  const std::array<double, 3> policy = {d("roi_access_max_duration_s"),
      d("roi_access_margin_m"), d("roi_access_revisit_penalty_s")};
  if (!std::isfinite(policy[0]) || !std::isfinite(policy[1]) ||
      !std::isfinite(policy[2]) || policy[0] <= 0 || policy[1] < 0 || policy[2] < 0)
    throw std::invalid_argument("invalid task ROI access policy");
  if (!configured_task_roi_ || *configured_task_roi_ != roi ||
      configured_roi_access_policy_ != policy) {
    configured_task_roi_ = roi;
    configured_roi_access_policy_ = policy;
    ++task_roi_revision_;
  }
  return roi;
}
TaskRoi OffboardMissionNode::roi_access_region() const {
  auto region = task_roi();
  const auto origin = home_ ? home_ : position_;
  if (origin) {
    region.minimum = region.minimum.cwiseMin(*origin);
    region.maximum = region.maximum.cwiseMax(*origin);
  }
  return region.expanded(d("roi_access_margin_m"));
}
void OffboardMissionNode::update_roi_access_budget() {
  const auto now = steady_ns();
  if (roi_access_last_steady_ > 0 && now >= roi_access_last_steady_)
    roi_access_elapsed_s_ += (now - roi_access_last_steady_) * 1e-9;
  roi_access_last_steady_ = active_ && phase_ == Phase::Explore &&
                                   roi_mode_ == TaskRoiMode::Access ? now : 0;
}
void OffboardMissionNode::set_roi_mode(TaskRoiMode mode) {
  update_roi_access_budget();
  roi_mode_ = mode;
  roi_access_last_steady_ = active_ && phase_ == Phase::Explore &&
                                   mode == TaskRoiMode::Access ? steady_ns() : 0;
}
void OffboardMissionNode::record_roi_count(size_t count, int64_t revision) {
  // Only current-task-ROI counts are comparable. A task ROI change retires
  // the old progress clock instead of letting a stale count trigger Access.
  if (revision != task_roi_revision_)
    return;
  if (roi_count_revision_ != revision) {
    roi_progress_stamp_ns_ = 0;
    roi_progress_count_ = 0;
  }
  // One local leg usually removes a few hundred voxels from a 6e5-voxel ROI;
  // that is not measurable ROI progress. Reset the stall clock only after at
  // least one percent of the last progress count has been resolved.
  const size_t progress_step =
      std::max<size_t>(1, roi_progress_count_ / 100);
  if (count == 0) {
    roi_progress_stamp_ns_ = 0;
    roi_progress_count_ = 0;
  } else if (roi_progress_stamp_ns_ == 0 || roi_progress_count_ == 0 ||
             count + progress_step <= roi_progress_count_) {
    roi_progress_stamp_ns_ = ns();
    roi_progress_count_ = count;
  }
  roi_unknown_remaining_ = count;
  roi_count_revision_ = revision;
}
void OffboardMissionNode::reset_roi_task() {
  roi_mode_ = TaskRoiMode::Work;
  roi_access_elapsed_s_ = 0;
  roi_access_last_steady_ = 0;
  roi_unknown_remaining_ = 0;
  roi_count_revision_ = 0;
  roi_progress_stamp_ns_ = 0;
  roi_progress_count_ = 0;
  roi_bottleneck_cells_.clear();
  roi_bottleneck_exclude_.clear();
  roi_bottleneck_anchor_.reset();
  roi_bottleneck_observed_.clear();
  roi_bottleneck_attempts_ = 0;
  roi_bottleneck_stamp_ns_ = 0;
  roi_recent_observations_.clear();
}
ExplorationConfig OffboardMissionNode::config() const {
  ExplorationConfig c;
  c.clearance_radius_m = d("explore_clearance_radius_m");
  c.max_search_radius_m = d("explore_max_search_radius_m");
  c.sensor_range_m = d("explore_sensor_range_m");
  c.max_local_path_m = d("explore_local_path_length_m");
  c.rolling_continuation = phase_ == Phase::Explore && airborne_admission_enabled() &&
      b("explore_rolling_continuation_enabled");
  c.cruise_speed_mps = d("explore_cruise_speed_mps");
  c.return_speed_mps = d("explore_return_speed_mps");
  c.reserve_s = d("explore_return_reserve_s");
  c.max_position_variance_m2 = d("explore_max_position_variance_m2");
  c.current_yaw_rad = yaw_;
  c.yaw_rate_radps =
      std::min(d("explore_view_yaw_rate_radps"), d("max_yaw_rate_radps"));
  c.viewpoint_dwell_s = d("explore_viewpoint_dwell_s");
  c.max_candidates = i("explore_max_candidates");
  c.max_frontier_targets = i("explore_max_frontier_targets");
  c.yaw_bins = i("explore_yaw_bins");
  c.candidate_spacing_m = d("explore_candidate_spacing_m");
  c.min_goal_distance_m = d("explore_min_goal_distance_m");
  c.information_weight = d("explore_information_weight");
  c.surface_weight = d("explore_surface_weight");
  c.travel_time_weight = d("explore_travel_time_weight");
  c.clearance_weight = d("explore_clearance_weight");
  c.localization_weight = d("explore_localization_weight");
  c.reserve_weight = d("explore_reserve_weight");
  c.task_roi = task_roi();
  // ROI_ACCESS is normally entered because the local planner is making no
  // measured ROI progress, not only because a particular planner failure was
  // returned. Local frontier plans can otherwise keep succeeding forever.
  const bool roi_count_current = roi_count_revision_ == task_roi_revision_;
  const bool roi_incomplete = roi_count_current && roi_unknown_remaining_ > 0;
  const bool access_available =
      roi_access_elapsed_s_ < d("roi_access_max_duration_s");
  const bool access_stalled = roi_incomplete && roi_progress_stamp_ns_ > 0 &&
      age(roi_progress_stamp_ns_) >= d("roi_access_stall_s");
  if (roi_mode_ == TaskRoiMode::Access) {
    // Complete ROI coverage ends access; otherwise the mode persists until
    // the dedicated budget is exhausted.
    c.roi_mode = roi_count_current && roi_unknown_remaining_ == 0
                     ? TaskRoiMode::Work
                     : TaskRoiMode::Access;
    roi_access_trigger_.clear();
  } else if (phase_ == Phase::Explore && roi_incomplete && access_available &&
             access_stalled) {
    c.roi_mode = TaskRoiMode::Access;
    roi_access_trigger_ = "roi_progress_stalled";
  } else {
    c.roi_mode = TaskRoiMode::Work;
    roi_access_trigger_.clear();
  }
  c.access_region = roi_access_region();
  c.roi_access_margin_m = d("roi_access_margin_m");
  c.roi_revisit_penalty_s = d("roi_access_revisit_penalty_s");
  c.min_return_margin_s = d("explore_min_return_margin_s");
  c.roi_recent_observations = roi_recent_observations_;
  c.roi_bottleneck_targets = roi_bottleneck_cells_;
  c.roi_bottleneck_exclude = roi_bottleneck_exclude_;
  c.roi_bottleneck_anchor = roi_bottleneck_anchor_;
  c.roi_bottleneck_target_radius_m =
      d("roi_bottleneck_target_radius_m");
  c.roi_bottleneck_probe =
      roi_mode_ == TaskRoiMode::Access && roi_bottleneck_cells_.empty() &&
      roi_bottleneck_observed_.empty() &&
      roi_bottleneck_attempts_ <
          size_t(std::max(1, i("roi_bottleneck_max_attempts"))) &&
      roi_access_elapsed_s_ >= d("roi_access_stall_s");
  c.camera_translation_flu = v("camera_translation_flu");
  c.camera_rotation_rpy_rad = v("camera_rotation_rpy_rad");
  c.cruise_speed_mps =
      std::min(c.cruise_speed_mps, d("motion_max_horizontal_velocity_mps"));
  c.return_speed_mps =
      std::min(c.return_speed_mps, d("motion_max_horizontal_velocity_mps"));
  const double ev = d("motion_tracking_velocity_tolerance_mps") +
                    d("motion_sigma_multiplier") *
                        std::sqrt(d("motion_max_velocity_variance_m2ps2"));
  c.reserve_s +=
      d("motion_landing_reserve_s") + d("motion_reaction_time_s") +
      std::max(
          {std::sqrt(2.) * (d("motion_max_horizontal_velocity_mps") + ev) /
               d("motion_brake_horizontal_mps2"),
           (d("motion_max_vertical_velocity_mps") + ev) /
               d("motion_brake_vertical_mps2"),
           d("motion_yaw_rate_radps") / d("motion_yaw_acceleration_radps2")});
  const auto limits = motion_limits();
  const double horizon = d("explore_local_path_length_m"),
               settle = d("motion_settle_dwell_s");
  c.path_time_s = [limits, horizon,
                   settle](const Path &path, double initial, double goal,
                           bool face_path) -> std::optional<double> {
    if (path.empty() || path.size() > 8192 || !std::isfinite(horizon) ||
        horizon <= 0 || !std::isfinite(settle) || settle < 0 ||
        !std::isfinite(initial) || !std::isfinite(goal))
      return {};
    try {
      Path compact;
      for (const auto &p : path) {
        if (!p.allFinite())
          return {};
        if (!compact.empty() && (p - compact.back()).norm() < 1e-9)
          continue;
        if (compact.size() > 1) {
          const Vec3 a = compact.back() - compact[compact.size() - 2],
                     b = p - compact.back();
          if (a.dot(b) > 0 && a.cross(b).norm() < 1e-9 * a.norm() * b.norm())
            compact.pop_back();
        }
        compact.push_back(p);
      }
      if (compact.size() == 1) {
        const double duration = motion_path_time_s(
            compact, initial, face_path ? initial : goal, limits);
        return duration > 0 ? duration + settle : 0;
      }
      double total = 0, heading = initial, available = horizon;
      size_t pieces = 0;
      for (size_t j = 1; j < compact.size(); ++j) {
        Vec3 begin = compact[j - 1];
        while ((compact[j] - begin).norm() > 1e-9) {
          if (++pieces > 8192)
            return {};
          // Match local_segment's greedy arc-length horizon. A turn consumes
          // the remainder of the SAME local horizon; it does not start a new
          // equal subdivision of the following straight run. Every retained
          // corner and clipped local endpoint incurs the measured-settle gate.
          if (available <= 1e-6)
            available = horizon;
          const Vec3 delta = compact[j] - begin;
          const double length = delta.norm();
          if (!delta.allFinite() || !std::isfinite(length) || length <= 0)
            return {};
          const bool finishes_run = length <= available + 1e-9;
          Vec3 end = compact[j];
          if (!finishes_run)
            end = begin + delta * (available / length);
          const Vec3 travel = end - begin;
          // Return yaw follows each horizontal leg. A vertical leg preserves
          // the preceding yaw, as select_target() does, rather than moving a
          // later turn into an earlier long vertical leg for free.
          const double next = face_path
                                  ? (travel.head<2>().norm() > 1e-9
                                         ? std::atan2(travel.y(), travel.x())
                                         : heading)
                                  : goal;
          total += motion_path_time_s({begin, end}, heading, next, limits) + settle;
          if (!std::isfinite(total))
            return {};
          heading = next;
          available = finishes_run ? std::max(0., available - length) : horizon;
          begin = end;
        }
      }
      return total;
    } catch (...) {
      return {};
    }
  };

  c.visited_yaw_masks = visited_views_;
  if (fused_camera_ && fused_camera_->valid()) {
    c.camera_calibrated = fused_camera_->from_camera_info;
    c.camera_yaw_min_rad = fused_camera_->yaw_min();
    c.camera_yaw_max_rad = fused_camera_->yaw_max();
    c.camera_pitch_min_rad = fused_camera_->pitch_min();
    c.camera_pitch_max_rad = fused_camera_->pitch_max();
    c.camera_horizontal_fov_rad = c.camera_yaw_max_rad - c.camera_yaw_min_rad;
    c.camera_vertical_fov_rad = c.camera_pitch_max_rad - c.camera_pitch_min_rad;
  }
  return c;
}
const PlanningMap &OffboardMissionNode::planning_map() const {
  std::optional<Bounds> column;
  std::vector<double> signature;
  const double resolution = maps_.map.resolution;
  if (home_ && b("takeoff_region_confirmed")) {
    const double radius = d("takeoff_region_radius_m"),
                 height = d("takeoff_region_height_m"),
                 contact = d("explore_clearance_radius_m");
    if (!std::isfinite(radius) || !std::isfinite(height) || radius <= 0 || height <= 0)
      throw std::invalid_argument("invalid confirmed column dimensions");
    column = Bounds{key(*home_ - Vec3(radius, radius, contact), resolution),
                    key(*home_ + Vec3(radius, radius, height), resolution)};
    signature = {home_->x(), home_->y(), home_->z(), radius, height, contact};
  }
  if (navigation_map_ && navigation_map_observation_ == maps_.observation_revision &&
      navigation_map_epoch_ == maps_.map_epoch &&
      navigation_map_free_count_ == maps_.map.free.size() &&
      navigation_map_occupied_count_ == maps_.map.occupied.size() &&
      navigation_map_->resolution == resolution &&
      navigation_observed_bounds_ == maps_.observed_bounds &&
      navigation_column_signature_ == signature)
    return *navigation_map_;
  auto view = std::make_shared<PlanningMap>(maps_.map);
  auto evidence_extent = maps_.observed_bounds;
  if (column) {
    if (!evidence_extent)
      evidence_extent = column;
    else
      for (int axis = 0; axis < 3; ++axis) {
        (*evidence_extent)[0][axis] = std::min((*evidence_extent)[0][axis], (*column)[0][axis]);
        (*evidence_extent)[1][axis] = std::max((*evidence_extent)[1][axis], (*column)[1][axis]);
      }
  }
  const auto bounds = observed_navigation_bounds(*view, evidence_extent, 1);
  if (bounds)
    view->bounds = *bounds;
  else {
    const auto origin = position_.value_or(Vec3::Zero());
    view->bounds = {key(origin - Vec3::Ones() * resolution, resolution),
                    key(origin + Vec3::Ones() * resolution, resolution)};
  }
  // This revision describes domain configuration, not every sensor update.
  if (!navigation_map_ || navigation_map_epoch_ != maps_.map_epoch ||
      navigation_map_->resolution != resolution ||
      navigation_column_signature_ != signature)
    ++navigation_domain_revision_;
  navigation_map_ = std::move(view);
  navigation_map_observation_ = maps_.observation_revision;
  navigation_map_epoch_ = maps_.map_epoch;
  navigation_map_free_count_ = maps_.map.free.size();
  navigation_map_occupied_count_ = maps_.map.occupied.size();
  navigation_column_bounds_ = column;
  navigation_observed_bounds_ = maps_.observed_bounds;
  navigation_column_signature_ = std::move(signature);
  return *navigation_map_;
}
bool OffboardMissionNode::map_fresh() const {
  return maps_.fresh(ns(), d("explore_max_map_age_s"));
}
double OffboardMissionNode::remaining_flight() const {
  // Flight-time budget: wall time must not shorten it on a slower-than-real-time
  // simulation. A frozen clock is caught by the localization freshness checks
  // long before this budget would matter.
  double remaining =
      std::max(0.0, d("explore_max_duration_s") - age(mission_started_));
  if (battery_connected_ && age(battery_stamp_) >= 0 &&
      age(battery_stamp_) <= d("explore_battery_max_age_s") &&
      std::isfinite(battery_time_) && battery_time_ > 0)
    remaining = std::min(remaining, battery_time_);
  return remaining;
}
bool OffboardMissionNode::battery_low() const {
  return battery_connected_ && age(battery_stamp_) >= 0 &&
         age(battery_stamp_) <= d("explore_battery_max_age_s") &&
         std::isfinite(battery_fraction_) && battery_fraction_ >= 0 &&
         battery_fraction_ <= d("explore_min_battery_fraction");
}
bool OffboardMissionNode::remaining_path_safe() const {
  // The fallback landing leg (GLOSSARY) is certified to the surveyed column;
  // its route stays known-free even when the map's freshness lapses mid-return
  // (stage4-r25). The path_is_known_free check below still runs on the map
  // content, so an occupied cell still vetoes.
  if ((!map_fresh() && !return_retreat_to_column_) || !position_)
    return false;
  if (phase_ == Phase::Explore && !waypoints_.empty() && motion_) {
    // The executor's live admitted leg is authoritative: it was authorized
    // with the EXPLORE nominal swept envelope and is re-checked every cycle.
    // Re-applying the strict known-free corridor here contradicted that
    // certificate after a prepared-leg adoption (R89: adopted step to y=8.625,
    // mission declared the route blocked, stop certificate failed mid-leg).
    const auto report = motion_->report();
    if (report.valid && report.mode == MotionMode::Tracking &&
        report.admission_generation == motion_generation_ &&
        (report.admission_goal_enu - waypoints_.back()).norm() <= 1e-6)
      return true;
  }
  const bool probe_leg = committed_leg_ && committed_leg_->probe &&
      committed_leg_->prediction && !waypoints_.empty() &&
      (waypoints_.front() - committed_leg_->route.back()).norm() <= 1e-6;
  Path path{*position_};
  for (size_t j = waypoint_; j < waypoints_.size(); ++j)
    path.push_back(waypoints_[j]);
  if (probe_leg) {
    // Same short prefix + retreat evidence as the executor: observed free,
    // confirmed column or approved predicted-free cells; occupied always
    // vetoes. This replaces the strict remote-goal check only for the
    // committed probe leg.
    path.push_back(committed_leg_->origin);
    const auto domain = motion_domain();
    return path_is_probe_authorized(path, domain, *committed_leg_->prediction,
                                    committed_leg_->config,
                                    &committed_leg_->tolerated_keys);
  }
  return path_is_known_free(planning_domain_map(), path, config());
}
bool OffboardMissionNode::set_local_route(const Path &path, double limit) {
  waypoints_.clear();
  waypoint_ = 0;
  goal_ids_.clear();
  if (!position_ || path.empty() || !std::isfinite(limit) || limit <= 0) {
    explore_wait_ = "MOTION_PLAN_UNAVAILABLE: INVALID_LOCAL_ROUTE";
    return false;
  }
  Path actual{*position_};
  for (size_t j = 1; j < path.size(); ++j)
    if ((path[j] - actual.back()).norm() >= 1e-6)
      actual.push_back(path[j]);
  const bool robust = airborne_admission_enabled();
  if (robust)
    actual = compact_airborne_route(actual);
  const double lateral =
      std::min(.25, std::max(0., d("explore_clearance_radius_m")) / 2.);
  auto local = robust ? straight_local_step(actual, limit, lateral)
                      : local_segment(actual, limit);
  if (!robust) {
    auto checked = build_motion_plan(
        motion_domain(), motion_state(), local,
        phase_ == Phase::Explore ? explore_yaw_ : yaw_, motion_limits());
    if (!checked.plan) {
      explore_wait_ = "MOTION_PLAN_UNAVAILABLE: " + checked.reason;
      return false;
    }
    local = checked.plan->route;
  }
  if (local.size() < 2) {
    explore_wait_ = "MOTION_PLAN_UNAVAILABLE: EMPTY_LOCAL_ROUTE";
    return false;
  }
  if (phase_ == Phase::Explore) {
    // Stage4-r29 diagnosis: the ROI-access local step collapsed to ~0.24 m.
    // Log the planned route and the chosen local step so the truncation
    // (path points vs. straight_local_step) is attributable.
    auto fields = object();
    fields["path_points"] = integer(int64_t(actual.size()));
    fields["local_points"] = integer(int64_t(local.size()));
    fields["step_m"] = number((local.back() - local.front()).norm(), 3);
    auto head = array();
    for (size_t i = 0; i < local.size() && i < 4; ++i)
      head.append(vector_json(local[i], 3));
    fields["local_head_enu_m"] = head;
    event("explore_local_route", fields);
  }
  if (phase_ == Phase::Return) {
    auto fields = object();
    fields["path_points"] = integer(int64_t(actual.size()));
    fields["local_points"] = integer(int64_t(local.size()));
    fields["step_m"] = number((local.back() - local.front()).norm(), 3);
    auto head = array();
    for (size_t i = 0; i < local.size() && i < 4; ++i)
      head.append(vector_json(local[i], 3));
    fields["local_head_enu_m"] = head;
    event("return_local_route", fields);
  }
  route_origin_ = *position_;

  if (local.size() > 1)
    waypoints_.assign(local.begin() + 1, local.end());
  reset_setpoint();
  waypoint_ = 0;
  viewpoint_entered_ = 0;
  viewpoint_aligned_since_ = 0;
  goal_ids_.clear();
  publish_path();
  return true;
}
void OffboardMissionNode::submit_plan(Phase phase, const Path &goals,
                                      const std::vector<int> &ids) {
  if (!position_)
    return;
  refresh_motion_geometry();
  auto map = planning_domain_map();
  auto c = config();
  const bool initial_scan = phase == Phase::Explore && targeted_initial_scan_enabled();
  const auto initial_anchor = initial_scan ? scan_original_anchor_ : std::nullopt;
  const auto attempted_scan_poses = initial_scan ? initial_scan_attempted_ :
      std::vector<TargetedObservationPose>{};
  const double scan_yaw_rate = d("initial_scan_yaw_rate_radps");
  if (phase == Phase::Explore && explore_global_search_)
    c.max_search_radius_m = std::max(
        c.max_search_radius_m, (double(map.free.size()) + 1) * map.resolution);
  if (phase == Phase::Explore && explore_widened_search_) {
    // A blocked frontier must not look like "ROI unreachable": widen the
    // candidate cap and radius once before returning (stage4-r74).
    c.max_search_radius_m = std::max(
        c.max_search_radius_m, (double(map.free.size()) + 1) * map.resolution);
    c.max_candidates = std::max<int>(c.max_candidates, 384);
  }
  Vec3 start = *position_, home = home_air().value_or(start);
  if (b("explore_progress_enabled")) {
    if (phase == Phase::Explore) {
      const auto roi = task_roi();
      if (roi.valid())
        c.progress_target = nearest_surface_frontier(map, roi, start);
    } else if (phase == Phase::Target) {
      double best = std::numeric_limits<double>::infinity();
      for (const auto &patch : inspection_.patches()) {
        if (!patch.required || patch.covered || !patch.stable)
          continue;
        const double d = (patch.position - start).norm();
        if (d < best) {
          best = d;
          c.progress_target = patch.position;
        }
      }
    }
    c.progress_weight = d("explore_progress_weight");
    c.progress_max_step_m = c.max_local_path_m;
  }
  int64_t revision = maps_.observation_revision;
  double remaining = remaining_flight(), variance = xy_variance_;
  double growth =
      std::max(0.0, d("explore_localization_variance_growth_m2_per_m"));
  const int64_t epoch = maps_.map_epoch, camera_revision = camera_revision_;
  const int64_t domain_revision = navigation_domain_revision_,
                roi_revision = task_roi_revision_;
  const bool access_available = roi_access_elapsed_s_ < d("roi_access_max_duration_s");
  KeyMap<double> surfaces;
  if (target_ && i("inspection_required_photos") > int(captured_.size()))
    surfaces[key(target_->position, map.resolution)] =
        i("inspection_required_photos") - captured_.size();
  auto previous_topology = topology_;
  const bool rebuild_topology =
      b("explore_topology_enabled") &&
      (!topology_ || topology_->map_epoch != epoch ||
       age(topology_built_) >= d("topology_rebuild_interval_s"));
  auto guide = std::make_shared<TopologyGuide>();
  guide->snapshot = topology_;
  guide->retained_region_id = selected_region_id_;
  guide->configuration.core_extra_clearance_m =
      d("topology_core_extra_clearance_m");
  guide->configuration.switch_margin = d("topology_switch_hysteresis");
  while (!recent_regions_.empty() && age(recent_regions_.front().first) > 30)
    recent_regions_.pop_front();
  for (const auto &entry : recent_regions_)
    ++guide->recent_observations[entry.second];
  auto inspection_session = inspection_;
  InspectionCamera rgb_camera;
  if (!rgb_infos_.empty())
    rgb_camera = inspection_camera(*rgb_infos_.back(), true);
  const auto domain = motion_domain();
  const auto current_state = motion_state();
  auto state = motion_
      ? motion_->planning_state(current_state, uint64_t(mission_started_))
      : current_state;
  // Certify from the strict HOLD reference the dispatch will use, not from an
  // extrapolated measured sample: a certificate proved from a different start
  // pose rejects the same leg when the executor re-prepares it.
  const auto planning_hold = motion_ ? motion_->report() : MotionUpdate{};
  const bool hold_start = motion_ && planning_hold.valid && planning_hold.stopped &&
      planning_hold.mode == MotionMode::Hold;
  if (initial_scan || hold_start) {
    start = planning_hold.sample.position_enu;
    state.position_enu = start;
    state.yaw_rad = planning_hold.sample.yaw_rad;
    c.current_yaw_rad = state.yaw_rad;
  }
  auto limits = motion_limits();
  limits.robust_airborne_admission = airborne_admission_enabled() || initial_scan;
  const double nominal_sweep_margin = d("motion_nominal_sweep_margin_m");
  // stage4-r83: read on the mission thread; the planner job cannot access ROS
  // parameters. Applies to EXPLORE (including initial-scan) ranking only.
  const bool explore_nominal_outbound_ranking =
      b("explore_nominal_outbound_ranking_enabled");
  const double minimum_leg = d("target_acceptance_m") + map.resolution;
  // The initial scan requires a meaningful first leg; a bounded re-probe after
  // a failed exploration plan may accept a shorter recovery step (r46 stalled
  // when no >=1.0 m candidate existed at the post-first-leg station).
  // Prefer a >=1.0 m first leg; after two failed headings accept the proved
  // shorter departure rather than waiting out the scan with no exploration at
  // all (r52 had only a below-minimum candidate plus UNKNOWN returns).
  const bool allow_first_leg_short_fallback =
      explore_reprobe_attempts_ > 0 || initial_scan_probe_retries_ >= 2;
  const double first_leg_min_departure =
      allow_first_leg_short_fallback
          ? std::min(.4, d("first_leg_min_departure_m"))
          : d("first_leg_min_departure_m");
  const double first_leg_min_horizontal = d("first_leg_min_horizontal_m");
  const double settle = d("motion_settle_dwell_s");
  const double observation_wait = c.viewpoint_dwell_s + d("initial_scan_heading_timeout_s");
  auto retry = std::exchange(admission_retry_, std::nullopt);
  const double capture_cost =
      d("inspection_capture_timeout_s") * i("inspection_max_view_attempts");
  const bool prediction_probe = b("prediction_probe_enabled");
  const bool reverse_backup_enabled = b("first_leg_reverse_backup_enabled");
  const auto pc = prediction_config();
  if (prediction_probe && !initial_scan &&
      pc.model == PredictionModel::RayKernel &&
      b("prediction_probe_selection_enabled")) {
    c.retain_probe_steps = true;
    c.prefer_probe = explore_force_probe_;
    c.max_probe_steps = size_t(std::max(1, i("prediction_probe_candidate_limit")));
    c.probe_scan_attempts = probe_scan_attempts_;
    c.failed_cell_counts = failed_cell_counts_;
  }
  const bool use_ray_evidence =
      !initial_scan || b("first_leg_in_scan_prediction_enabled");
  const auto rays = domain.map_fresh && use_ray_evidence ? maps_.ray_evidence() : nullptr;
  plan_submitted_ns_ = ns();
  planning_ = true;
  planning_phase_ = phase;
  const int64_t submit_ros_ns = ns(), submit_steady_ns = steady_ns();
  planner_.submit([map = std::move(map), c, start, home, phase, revision,
                   remaining, variance, growth, epoch, camera_revision,
                   submit_ros_ns, submit_steady_ns,
                   surfaces = std::move(surfaces), goals, ids, guide,
                   rebuild_topology, previous_topology, inspection_session,
                   rgb_camera, domain, state, limits,
                   capture_cost, domain_revision, roi_revision, minimum_leg,
                   first_leg_min_departure, first_leg_min_horizontal,
                   allow_first_leg_short_fallback,
                   settle, observation_wait,
                   nominal_sweep_margin, explore_nominal_outbound_ranking,
                   retry = std::move(retry), initial_scan, initial_anchor, attempted_scan_poses,
                   scan_yaw_rate, reverse_backup_enabled,
                   access_available, prediction_probe, pc, rays](const auto &token) mutable {
    PlanResult out;
    // Plan profile (GLOSSARY): finished on every exit, including early returns.
    struct ProfileGuard {
      std::shared_ptr<PlanResult::Profile> profile;
      int64_t start_ns;
      MotionProofCounters start;
      ~ProfileGuard() {
        const auto &now = motion_proof_counters();
        profile->total_s = double(powerplant::steady_ns() - start_ns) * 1e-9;
        profile->authorize_box_calls = now.authorize_box_calls - start.authorize_box_calls;
        profile->authorize_box_voxels = now.authorize_box_voxels - start.authorize_box_voxels;
      }
    } profile_guard{out.profile, powerplant::steady_ns(), motion_proof_counters()};
    auto &profile = *out.profile;
    profile.queue_s = std::max(0., double(profile_guard.start_ns - submit_steady_ns) * 1e-9);
    const auto since = [](int64_t start_ns) {
      return double(powerplant::steady_ns() - start_ns) * 1e-9;
    };
    out.phase = phase;
    out.revision = revision;
    out.map_epoch = epoch;
    out.camera_revision = camera_revision;
    out.navigation_domain_revision = domain_revision;
    out.task_roi_revision = roi_revision;
    out.variance = variance;
    out.variance_growth = growth;
    out.configuration = c;
    out.bounds = map.bounds;
    out.source_start = start;
    out.home = home;
    Cancel cancelled = [token] { return token->load(); };
    const double input_age_s = std::max(
        state.sample_stamp_ns > 0 && submit_ros_ns >= state.sample_stamp_ns
            ? double(submit_ros_ns - state.sample_stamp_ns) * 1e-9 : 0.,
        state.receipt_steady_ns > 0 && submit_steady_ns >= state.receipt_steady_ns
            ? double(submit_steady_ns - state.receipt_steady_ns) * 1e-9 : 0.);
    try {
      // Candidate timing also rejects nominal sweep geometry. The executor
      // separately maintains the reaction/stopping certificate at 50Hz.
      const auto time_only = c.path_time_s;
      std::vector<AirborneRouteTime::FirstLeg> approaches;
      Keys tried_prefixes;
      Keys explained_prefixes;
      // Certified-time memo (GLOSSARY): within this job every other input of
      // airborne_route_time is fixed, so equal routes and yaws give equal
      // proofs. A cancelled proof throws and is never stored.
      CertifiedTimeMemo certified_memo;
      auto certified_time = [&](const Path &route, double initial, double goal, bool face) {
        const uint64_t hits_before = certified_memo.hits();
        auto proof = certified_memo.get(route, initial, goal, face, [&] {
          auto ranking_limits = limits;
          ranking_limits.collect_admission_blockage = false;
          // The timed opening leg is handed to the runtime's exact prepare
          // path, which uses the full navigation-age allowance. Rank with that
          // same allowance before preserving a departure for rolling execution.
          const double proof_age_s = c.rolling_continuation ? -1. : input_age_s;
          const int64_t proof_start_ns = powerplant::steady_ns();
          ++profile.certified_time_calls;
          auto computed = airborne_route_time(domain, state, route, initial, goal, face,
                                              ranking_limits, c.max_local_path_m,
                                              minimum_leg, settle, cancelled, proof_age_s);
          profile.certified_time_s += since(proof_start_ns);
          return computed;
        });
        profile.certified_time_cache_hits += certified_memo.hits() - hits_before;
        return proof;
      };
      // Return-evidence proofs use the nominal swept envelope: the plan's
      // return footprint is an advisory pre-check (the executor re-proves and
      // flies the return strictly in the RETURN phase). With the strict stop
      // envelope every newly observed plant surface inside the return braking
      // tail invalidated the plan (stage4-r34: 4 stopping_envelope evidence
      // rejections) and rejected every scan-pose retreat.
      // One nominal-limits value shared by the outbound ranking proof, the
      // return proof, and the post-selection evidence, so they cannot drift.
      auto nominal_sweep_limits = limits;
      nominal_sweep_limits.collect_admission_blockage = false;
      nominal_sweep_limits.nominal_swept_envelope = true;
      nominal_sweep_limits.nominal_sweep_margin_m = nominal_sweep_margin;
      auto nominal_return_limits = nominal_sweep_limits;
      // stage4-r58: the initial-scan first-leg return evidence may cross
      // unknown air near the takeoff hover; r57 rejected all 10 candidate
      // returns with UNKNOWN_MOTION_ENVELOPE. Occupied cells still veto.
      MotionSafetyDomain return_domain = domain;
      return_domain.allow_unknown_motion_envelope = initial_scan;
      const auto nominal_return_time = [&](const Path &route, double yaw) {
        return airborne_route_time(return_domain, state, route, yaw, yaw, true,
                                   nominal_return_limits, c.max_local_path_m,
                                   minimum_leg, settle, cancelled,
                                   c.rolling_continuation ? -1. : input_age_s);
      };
      // stage4-r83: the EXPLORE outbound ranking proof uses the same nominal
      // swept envelope as evidence() and the executor's tracking legs. The
      // strict proofs that gate the actual departure (retry, initial-scan
      // prefix, no-route first leg, fast path) keep using certified_time.
      const auto nominal_outbound_time = [&](const Path &route, double initial,
                                             double goal) {
        return airborne_route_time(domain, state, route, initial, goal, false,
                                   nominal_sweep_limits, c.max_local_path_m,
                                   minimum_leg, settle, cancelled,
                                   c.rolling_continuation ? -1. : input_age_s);
      };
      const auto retain_blockage = [&](const Path &route, double initial, double yaw, bool face) {
        if (out.observation || route.size() < 2 || explained_prefixes.size() >= 6 ||
            !explained_prefixes.insert(key(route[1], map.resolution / 2.)).second)
          return;
        auto proof = airborne_route_time(domain, state, route, initial, yaw, face, limits,
                                         c.max_local_path_m, minimum_leg, settle, cancelled,
                                         input_age_s);
        if (!proof.first_leg_blockage || !proof.first_leg_blockage->unknown_only)
          return;
        const auto &keys = proof.first_leg_blockage->unknown_keys;
        out.observation = PlanResult::Observation{route, yaw, Keys(keys.begin(), keys.end()), {}};
      };
      // First-leg return evidence. The first-leg reverse backup (GLOSSARY)
      // retraces the outbound leg to the start inside the confirmed takeoff
      // column and joins home there; it is proved by the same strict
      // certificate. Only when it is unavailable does the known-free search
      // supply the return, so the accepted set can only grow.
      const auto first_leg_return = [&](const Vec3 &departure, double yaw) {
        const auto reverse = reverse_backup_enabled
            ? first_leg_reverse_backup(domain.column, start, departure, home)
            : Path{};
        if (!reverse.empty()) {
          auto proof = nominal_return_time(reverse, yaw);
          if (proof.duration_s && proof.footprint) {
            ++profile.reverse_backup_adopted;
            return proof;
          }
          ++profile.reverse_backup_rejected;
          ++out.admission_rejections["first-leg reverse backup " +
              (proof.failure_reason.empty() ? std::string("unavailable") : proof.failure_reason)];
        }
        return nominal_return_time(plan_known_free_path(map, departure, home, c, cancelled),
                                   yaw);
      };
      if (retry && retry->blocked_route.size() > 1) {
        retry->blocked_route.front() = start;
        const auto &goal = retry->blocked_route[1];
        const auto proof = certified_time({start, goal}, state.yaw_rad, retry->yaw_rad, phase == Phase::Return);
        if (retry->missing.empty() && proof.duration_s && proof.first_leg &&
            (proof.first_leg->goal - start).norm() > 1e-6 && phase != Phase::Return) {
          const auto &first = *proof.first_leg;
          const auto back = first_leg_return(first.goal, first.yaw_rad);
          if (back.duration_s && first.duration_s + *back.duration_s + c.reserve_s <= remaining) {
            out.approach = PlanResult::Approach{first.goal, first.yaw_rad,
                first.duration_s + *back.duration_s + c.reserve_s, back.footprint,
                first.duration_scale, proof.footprint};
            if (initial_scan)
              out.initial_departure = out.approach;
            return out;
          }
        }
        if (proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE")
          retain_blockage({start, goal}, state.yaw_rad, retry->yaw_rad, phase == Phase::Return);
      }
      c.path_time_s = [&](
                          const Path &route, double initial, double goal,
                          bool face) -> std::optional<double> {
        if (limits.robust_airborne_admission) {
          // Return-side path times (face=true: the plan's return path and the
          // ROI access cost path) use the nominal envelope, matching the
          // relaxed return footprint. stage4-r83: EXPLORE outbound ranking
          // uses the same nominal swept envelope as evidence() and the
          // executor; the strict proofs that gate the actual departure are
          // separate call sites and stay strict. The initial scan keeps the
          // strict ranking: its departure certificate is strict, and a
          // nominally ranked frontier can be undepartable (R84: selected first
          // leg below the horizontal-progress gate).
          const bool nominal_outbound =
              !face && phase == Phase::Explore && !initial_scan &&
              explore_nominal_outbound_ranking;
          auto proof = face ? nominal_return_time(route, goal)
                            : nominal_outbound
                                  ? nominal_outbound_time(route, initial, goal)
                                  : certified_time(route, initial, goal, false);
          // A single-leg request must be certified all the way to its goal.
          // airborne_route_time shortens a leg that fails admission, and its
          // duration then describes a shorter route than the caller records.
          if (proof.duration_s && route.size() == 2 && proof.first_leg &&
              (proof.first_leg->goal - route.back()).norm() > 1e-6)
            proof.duration_s.reset();
          if (!proof.duration_s) {
            const std::string category = proof.first_leg ? "later-leg " : "first-leg ";
            const std::string direction = face ? "return " : "outbound ";
            ++out.admission_rejections[direction + category + proof.failure_reason];
            // stage4-r80 diagnostic: attribute an outbound first-leg UNKNOWN
            // rejection to nominal body sweep / braking stop / admission margin.
            // The ranking proof above has collect_admission_blockage off, so a
            // bounded second proof with it on supplies the nominal/stop/margin
            // split for a few failed candidates.
            if (!face && proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE" &&
                !proof.first_leg && out.outbound_diagnostic_samples < 8 &&
                route.size() >= 2) {
              // Attribute with the same envelope as the ranking proof so the
              // nominal/stop/margin counts match the rejection category.
              auto diag_limits =
                  nominal_outbound ? nominal_sweep_limits : limits;
              diag_limits.collect_admission_blockage = true;
              auto diag = airborne_route_time(
                  domain, state, route, initial, goal, face, diag_limits,
                  c.max_local_path_m, minimum_leg, settle, cancelled,
                  c.rolling_continuation ? -1. : input_age_s);
              if (diag.first_leg_blockage) {
                out.outbound_nominal_unknown +=
                    diag.first_leg_blockage->nominal_unknown_keys.size();
                out.outbound_stop_unknown +=
                    diag.first_leg_blockage->stop_unknown_keys.size();
                out.outbound_margin_unknown +=
                    diag.first_leg_blockage->margin_unknown_keys.size();
                ++out.outbound_diagnostic_samples;
              }
            }
          }
          const bool outbound = !route.empty() && (route.front() - start).norm() <= 1e-6 && !face;
          if (!proof.duration_s && outbound && approaches.size() < 6) {
            auto first = proof.first_leg;
            if (!first || (first->goal - start).norm() < minimum_leg) {
              // A voxel route often begins with a short snap to its first
              // cell centre. Prove a useful straight prefix before giving
              // up on this candidate because the far portion is blocked.
              const auto short_route = local_segment(route,
                  std::min(c.max_local_path_m, minimum_leg + map.resolution));
              if (short_route.size() > 1 && tried_prefixes.size() < 12 &&
                  (short_route.back() - start).norm() >= minimum_leg &&
                  tried_prefixes.insert(key(short_route.back(), map.resolution / 2.)).second) {
                const auto short_proof = certified_time({start, short_route.back()}, initial, goal, false);
                first = short_proof.first_leg;
                if (short_proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE")
                  retain_blockage({start, short_route.back()}, initial, goal, false);
              }
            }
            if (first && (first->goal - start).norm() >= minimum_leg &&
                std::none_of(approaches.begin(), approaches.end(), [&](const auto &entry) {
                  return (entry.goal - first->goal).norm() < map.resolution / 2.;
                }))
              approaches.push_back(*first);
          }
          if (!proof.first_leg && proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE" &&
              (!face || phase == Phase::Return) && !route.empty() &&
              (route.front() - start).norm() <= 1e-6)
            retain_blockage(route, initial, goal, face);
          return proof.duration_s;
        }
        // Facing a return leg can only lengthen its time law. Proving the
        // fastest no-yaw translation conservatively includes its slower sweep.
        if (!complete_and_local_motion_are_authorized(
                domain, state, route, initial, face ? initial : goal,
                limits, c.max_local_path_m, cancelled))
          return {};
        return time_only(route, initial, goal, face);
      };
      if (phase == Phase::Explore) {
        int64_t stage_ns = powerplant::steady_ns();
        if (rebuild_topology)
          guide->snapshot = build_topology(map, c.clearance_radius_m, epoch,
                                           revision, guide->configuration,
                                           previous_topology, cancelled);
        profile.topology_s = since(stage_ns);
        if (guide->snapshot) {
          c.topology_guide = guide;
          out.topology = guide->snapshot;
        }

        auto variance_at = [&](const Key &k) {
          return variance + growth * (center(k, map.resolution) - start).norm();
        };
        if (prediction_probe && pc.model == PredictionModel::LegacyDistance) {
          auto snapshot = std::make_shared<const PredictionSnapshot>(
              build_prediction_snapshot(map, start, pc, revision, cancelled));
          c.probe_admits = [snapshot, domain, pc](const Path &path) {
            return path_is_probe_authorized(path, domain, *snapshot, pc);
          };
        }
        stage_ns = powerplant::steady_ns();
        // Candidate pruning (GLOSSARY) skips path_time_s side effects of
        // rejected candidates. Those side effects (approaches, the retained
        // blockage and the rejection counts) are consumed only when no route
        // results: always in the initial scan, and otherwise when the selected
        // view fails its route evidence. The second case is detected below and
        // the selection is repeated unpruned from the same starting state.
        const auto rejections_before = out.admission_rejections;
        const auto approaches_before = approaches;
        const auto tried_before = tried_prefixes;
        const auto explained_before = explained_prefixes;
        const auto observation_before = out.observation;
        const auto roi_mode_before = c.roi_mode;
        bool pruned = !initial_scan;
        auto select = [&](bool prune) {
          c.prune_candidates = prune;
          c.roi_mode = roi_mode_before;
          auto decision =
              plan_frontier_detailed(map, start, home, remaining, variance, c,
                                     surfaces, variance_at, {}, cancelled);
          // A local task can be beyond the first scan. Seek a real observed
          // frontier toward it, without replacing a failed safety/budget check
          // by a global-unknown reward or by a pre-known goal inside the ROI.
          if (!decision.plan && decision.roi_unknown_remaining > 0 &&
              (decision.failure == PlanningFailure::RoiUnknownRemaining ||
               decision.failure == PlanningFailure::NoLocalCandidate)) {
            if (access_available) {
              c.roi_mode = TaskRoiMode::Access;
              const int64_t access_ns = powerplant::steady_ns();
              decision = plan_frontier_detailed(map, start, home, remaining,
                            variance, c, surfaces, variance_at, {}, cancelled);
              profile.access_s += since(access_ns);
            } else {
              decision.failure = PlanningFailure::RoiNotReachable;
              decision.detail = "ROI_ACCESS_BUDGET_EXHAUSTED";
            }
          }
          return decision;
        };
        auto decision = select(pruned);
        // A pruned no-plan result may have discarded exactly the unknown-only
        // candidates the probe path needs. Re-run once without pruning so the
        // bounded probe backfill sees them.
        if (!initial_scan && c.retain_probe_steps && !decision.plan) {
          auto unpruned = select(false);
          if (unpruned.plan || !unpruned.probe_steps.empty())
            decision = std::move(unpruned);
        }
        profile.frontier_s = since(stage_ns) - profile.access_s;
        const auto evidence = [&](const ExplorationPlan &view) {
          // The outbound certificate is the EXPLORE tracking-leg nominal
          // envelope (GLOSSARY, stage4-r27): the same envelope the executor
          // proves and uses for the per-cycle box. With the strict stop
          // envelope here every newly observed plant surface inside the
          // braking tail invalidated the plan (stage4-r31: 10
          // stopping_envelope evidence rejections). The return proof stays
          // strict.
          // The same nominal-limits value the outbound ranking uses
          // (stage4-r83), so ranking and evidence cannot drift.
          const double proof_age_s = c.rolling_continuation ? -1. : input_age_s;
          auto go = airborne_route_time(domain, state, view.full_path_xyz,
                                        state.yaw_rad, view.goal_yaw_rad, false,
                                        nominal_sweep_limits, c.max_local_path_m,
                                        minimum_leg, settle, cancelled, proof_age_s);
          return std::pair(
              std::move(go),
              nominal_return_time(view.return_path_xyz, view.goal_yaw_rad));
        };
        std::optional<std::pair<AirborneRouteTime, AirborneRouteTime>> proofs;
        if (limits.robust_airborne_admission && decision.plan) {
          stage_ns = powerplant::steady_ns();
          proofs = evidence(*decision.plan);
          profile.route_evidence_s = since(stage_ns);
          if (pruned && !(proofs->first.duration_s && proofs->second.duration_s)) {
            out.admission_rejections = rejections_before;
            approaches = approaches_before;
            tried_prefixes = tried_before;
            explained_prefixes = explained_before;
            out.observation = observation_before;
            pruned = false;
            ++profile.unpruned_reselections;
            const double access_before = profile.access_s;
            stage_ns = powerplant::steady_ns();
            decision = select(false);
            profile.frontier_s += since(stage_ns) - (profile.access_s - access_before);
            proofs.reset();
            if (decision.plan)
              proofs = evidence(*decision.plan);
          }
        }
        out.roi_mode = decision.roi_mode;
        out.roi_unknown_remaining = decision.roi_unknown_remaining;
        out.frontier = std::move(decision.plan);
        out.failure = decision.failure;
        out.detail = decision.detail;
        out.frontier_count = decision.frontier_count;
        out.candidate_count = decision.candidate_count;
        if (proofs && out.frontier) {
          const auto &view = *out.frontier;
          const auto &[go, back] = *proofs;
          if (go.duration_s && back.duration_s) {
            out.explore_route_evidence = PlanResult::RouteEvidence{*go.duration_s, *back.duration_s,
                                                                 go.footprint, back.footprint};
            if (c.rolling_continuation && go.first_leg &&
                (go.first_leg->goal - start).norm() >= minimum_leg &&
                (view.step_xyz - view.goal_xyz).norm() > map.resolution)
              out.rolling_departure = PlanResult::Approach{
                  go.first_leg->goal, go.first_leg->yaw_rad, go.first_leg->duration_s,
                  back.footprint, go.first_leg->duration_scale, go.footprint,
                  go.first_leg_footprint};
            if (initial_scan && go.first_leg && (go.first_leg->goal - start).norm() >= map.resolution)
              approaches.insert(approaches.begin(), *go.first_leg);
          } else
            out.frontier.reset();
        }
        // Planner-side ray-kernel probe closed loop. This is additive: with
        // the flag off, probe_steps is empty and the strict path above is
        // unchanged. Probe candidates are only evaluated when no strict
        // frontier survived.
        if ((!out.frontier || c.prefer_probe) && !initial_scan &&
            c.retain_probe_steps && prediction_probe &&
            pc.model == PredictionModel::RayKernel && rays &&
            !decision.probe_steps.empty()) {
          const auto snapshot = std::make_shared<const PredictionSnapshot>(
              build_prediction_snapshot(map, start, pc, revision, cancelled,
                                        rays, submit_ros_ns));
          std::optional<PlanResult::Observation> observation;
          size_t evaluated = 0, rejected = 0;
          size_t nominal_blind = 0, stop_blind = 0, margin_blind = 0;
          for (const auto &candidate : decision.probe_steps) {
            if (cancelled())
              break;
            ++evaluated;
            ProbeStepAssessment assessment = assess_probe_step(
                domain, state, candidate, limits,
                {candidate.plan.step_xyz, start}, *snapshot, pc,
                c.probe_scan_attempts, c.failed_cell_counts, cancelled,
                input_age_s);
            if (assessment.strict.blockage) {
              nominal_blind +=
                  assessment.strict.blockage->nominal_unknown_keys.size();
              stop_blind += assessment.strict.blockage->stop_unknown_keys.size();
              margin_blind +=
                  assessment.strict.blockage->margin_unknown_keys.size();
            }
            if (assessment.outcome == ProbeStepOutcome::Probe) {
              out.frontier = candidate.plan;
              out.rolling_departure.reset();
              out.failure = PlanningFailure::None;
              out.detail.clear();
              out.explore_route_evidence = PlanResult::RouteEvidence{
                  assessment.probe.probe.plan->duration_s,
                  assessment.probe.backup.plan->duration_s, std::nullopt,
                  std::nullopt};
              PlanResult::ProbeLeg leg;
              leg.step = std::move(assessment.probe);
              leg.observation_missing = std::move(assessment.observation_missing);
              leg.blindness = std::move(assessment.outbound);
              leg.candidates_evaluated = evaluated;
              leg.candidates_rejected = rejected;
              out.probe_leg = std::move(leg);
              break;
            }
            if (assessment.outcome == ProbeStepOutcome::Observe &&
                !observation) {
              PlanResult::Observation obs;
              obs.blocked_route = {start, candidate.plan.step_xyz};
              obs.yaw_rad = candidate.plan.goal_yaw_rad;
              obs.missing = assessment.observation_missing;
              observation = std::move(obs);
            } else if (assessment.outcome == ProbeStepOutcome::Reject) {
              ++rejected;
              out.admission_rejections["probe: " + assessment.reason]++;
            }
          }
          if (!out.frontier && !out.probe_leg && observation)
            out.observation = std::move(observation);
          if (out.probe_leg)
            out.probe_leg->candidates_rejected = rejected;
          out.probe_candidates_total = decision.probe_steps.size();
          out.probe_candidates_evaluated = evaluated;
          out.probe_candidates_rejected = rejected;
          out.probe_nominal_blind = nominal_blind;
          out.probe_stop_blind = stop_blind;
          out.probe_margin_blind = margin_blind;
        }
      } else if (phase == Phase::Return) {
        out.path = plan_known_free_path(map, start, home, c, cancelled);
        if (!out.path.empty() && !c.path_time_s(out.path, c.current_yaw_rad,
                                                c.current_yaw_rad, true))
          out.path.clear();
      } else {
        out.inspection_model_revision = inspection_session.model_revision();
        auto views = inspection_session.candidate_views(map, start, home, c,
                                                        rgb_camera, cancelled);
        if (c.progress_target && c.progress_weight > 0 && c.progress_max_step_m > 0) {
          const double d_now =
              (c.progress_target->head<2>() - start.head<2>()).norm();
          for (auto &view : views) {
            const double d_view =
                (c.progress_target->head<2>() - view.position.head<2>()).norm();
            view.score += c.progress_weight *
                          std::clamp(d_now - d_view, 0., c.progress_max_step_m);
          }
          std::sort(views.begin(), views.end(),
                    [](const auto &a, const auto &b) { return a.score > b.score; });
        }
        for (const auto &view : views) {
          // The return is only proved for a view whose outbound proof holds.
          auto go =
              c.path_time_s(view.path, c.current_yaw_rad, view.yaw_rad, false);
          if (!go)
            continue;
          auto back =
              c.path_time_s(view.return_path, view.yaw_rad, view.yaw_rad, true);
          if (!back)
            continue;
          // Budget decides what can be executed this flight, not which
          // reachable modeled patches count toward its coverage obligation.
          out.inspection_classification_views.push_back(view);
          if (*go + *back + c.reserve_s + capture_cost <= remaining) {
            if (limits.robust_airborne_admission) {
              const auto outbound = certified_time(view.path, state.yaw_rad, view.yaw_rad, false);
              const auto returning = certified_time(view.return_path, view.yaw_rad, view.yaw_rad, true);
              out.inspection_route_evidence.emplace(view.view_id,
                  PlanResult::RouteEvidence{*go, *back, outbound.footprint, returning.footprint});
            }
            out.inspection_views.push_back(view);
          }
        }
      }
      out.bottleneck_probed = c.roi_bottleneck_probe && c.task_roi;
      if (out.bottleneck_probed)
        out.bottleneck = roi_access_bottleneck(map, start, home, *c.task_roi,
                                               c, cancelled,
                                               &out.bottleneck_reason);
      const int64_t first_leg_ns = powerplant::steady_ns();
      if (initial_scan && out.frontier && approaches.empty()) {
        const auto &view = *out.frontier;
        const auto prefix = local_segment(view.full_path_xyz,
                                          std::min(c.max_local_path_m, minimum_leg + map.resolution));
        if (prefix.size() > 1 &&
            (prefix.back() - start).norm() >= first_leg_min_departure &&
            (prefix.back() - start).head<2>().norm() >=
                first_leg_min_horizontal) {
          const auto local = certified_time({start, prefix.back()}, state.yaw_rad,
                                            view.goal_yaw_rad, false);
          if (local.first_leg && (local.first_leg->goal - start).norm() >= map.resolution)
            approaches.insert(approaches.begin(), *local.first_leg);
          else if (local.failure_reason == "UNKNOWN_MOTION_ENVELOPE")
            retain_blockage({start, prefix.back()}, state.yaw_rad, view.goal_yaw_rad, false);
        }
      }
      // P2: when ROI_ACCESS cannot produce a frontier, spend the next
      // observation attempt on the unknown cells that blocked the route.
      if (c.roi_mode == TaskRoiMode::Access &&
          !c.roi_bottleneck_targets.empty()) {
        // A valid local frontier or a previously retained blockage is not
        // progress toward the ROI. The bounded bottleneck observation wins
        // this planning turn.
        out.observation = PlanResult::Observation{};
        out.observation->blocked_route = {start};
        out.observation->yaw_rad = state.yaw_rad;
        out.observation->missing = c.roi_bottleneck_targets;
        out.frontier.reset();
        out.path.clear();
        out.inspection_views.clear();
        out.approach.reset();
        out.initial_departure.reset();
        out.rolling_departure.reset();
      }
      const bool no_route = (initial_scan || !out.frontier) &&
          out.path.empty() && out.inspection_views.empty();
      if (no_route && phase != Phase::Return) {
        // A first-leg candidate ends on the known-free boundary. Keep the
        // departure goal one admitted tracking error plus one map margin and
        // voxel inside that boundary, so the dispatch re-proof from the
        // measured hold still certifies instead of touching unknown air.
        const double backoff = std::max(0., limits.tracking_position_tolerance_m) +
            std::max(0., limits.map_margin_m) + map.resolution;
        // The return first qualifies while its envelope stays over the
        // surveyed column: that is where the first-leg column-top alignment is
        // valid. A return that leaves the column is only admissible when its
        // own certificate covers observed-free cells, so it is retained as a
        // fallback and a column-contained return always wins.
        std::optional<PlanResult::Approach> fallback;
        std::optional<PlanResult::Approach> short_fallback;
        for (const auto &approach : approaches) {
          const auto departure = first_leg_departure_goal(
              start, approach.goal, backoff, map.resolution);
          if (!departure) {
            ++out.admission_rejections["first leg too short to back off"];
            continue;
          }
          // stage4-r56: a frontier first leg must make horizontal progress.
          // A purely vertical approach (r55: 0.07 m horizontal, 0.23 m down)
          // is a valid 3D departure but exposes no new frontier space, so the
          // next plan immediately fails. Reject it and try another approach.
          if ((*departure - start).head<2>().norm() < first_leg_min_horizontal) {
            ++out.admission_rejections[
                "first leg below minimum horizontal progress"];
            continue;
          }
          // stage4-r45: prefer a departure at or above the configured minimum;
          // keep a proved shorter departure only as a fallback so a station
          // that admits nothing longer does not wait out the scan deadline
          // with no plan at all (r47).
          const bool below_min =
              (*departure - start).norm() < first_leg_min_departure;
          if (below_min && !allow_first_leg_short_fallback) {
            ++out.admission_rejections["first leg below minimum departure"];
            continue;
          }
          // The short outbound leg is proved first; its failure rejects the
          // candidate without the longer return proof.
          auto outbound = certified_time({start, *departure}, state.yaw_rad, approach.yaw_rad, false);
          if (!outbound.duration_s || !outbound.first_leg ||
              (outbound.first_leg->goal - *departure).norm() > 1e-6) {
            ++out.admission_rejections["outbound certificate unavailable"];
            continue;
          }
          auto back = first_leg_return(*departure, approach.yaw_rad);
          if (!back.duration_s || !back.footprint) {
            ++out.admission_rejections["return certificate unavailable"];
            continue;
          }
          if (*outbound.duration_s + *back.duration_s + c.reserve_s > remaining) {
            ++out.admission_rejections["outbound and return over remaining budget"];
            continue;
          }
          auto candidate = PlanResult::Approach{*departure, approach.yaw_rad,
              *outbound.duration_s + *back.duration_s + c.reserve_s, back.footprint,
              outbound.first_leg->duration_scale, outbound.footprint,
              outbound.first_leg_footprint};
          if (below_min) {
            ++out.admission_rejections["first leg below minimum departure"];
            if (!short_fallback)
              short_fallback = candidate;
            continue;
          }
          if (first_leg_return_preferred(domain, back)) {
            out.approach = candidate;
            break;
          }
          if (!fallback)
            fallback = candidate;
        }
        if (!out.approach && fallback) {
          ++out.admission_rejections["return leaves surveyed column"];
          out.approach = fallback;
        }
        if (!out.approach && short_fallback) {
          ++out.admission_rejections["first leg below minimum departure (fallback)"];
          out.approach = short_fallback;
        }
      }
      if (initial_scan && out.approach)
        out.initial_departure = out.approach;
      profile.first_leg_s = since(first_leg_ns);
      if (c.roi_mode == TaskRoiMode::Access &&
          !c.roi_bottleneck_targets.empty()) {
        // The synthesized bottleneck observation must not be displaced by a
        // first-leg approach retained during the no-route pass.
        out.approach.reset();
        out.initial_departure.reset();
        out.rolling_departure.reset();
      }
      const int64_t observation_ns = powerplant::steady_ns();
      if (out.observation && no_route && !out.approach) {
        auto &observation = *out.observation;
        auto hold = state;
        hold.position_enu = start;
        hold.velocity_enu.setZero();
        hold.yaw_rate_radps = 0.;
        if (rays && pc.model == PredictionModel::RayKernel && domain.map) {
          const auto prediction = build_prediction_snapshot(
              *domain.map, start, pc, revision, cancelled, rays, submit_ros_ns);
          observation.ray_prediction = std::make_shared<const PredictionSnapshot>(
              prediction.materialize(nearby_failed_keys(observation.missing, start,
                                                        map.resolution), cancelled));
          if (prediction_probe && phase == Phase::Explore &&
              observation.blocked_route.size() > 1) {
            auto probe_limits = limits;
            probe_limits.robust_airborne_admission = true;
            const auto shadow = build_probe_plan(
                domain, state, {start, observation.blocked_route[1]},
                observation.yaw_rad, probe_limits, prediction, pc, cancelled, input_age_s);
            out.probe_shadow_reason = shadow.plan
                ? "strict backup branch unavailable"
                : shadow.reason;
            out.probe_shadow_candidate_passed = shadow.plan.has_value();
            if (shadow.prediction_evidence)
              out.probe_shadow_predicted_cells = shadow.prediction_evidence->cells.size();
          }
        }
        const auto poses = targeted_observation_poses(
            map, c, start, hold.yaw_rad, observation.missing, cancelled,
            c.roi_bottleneck_anchor ? c.roi_bottleneck_anchor : initial_anchor,
            [&](const Key &key, const Vec3 &origin) {
              if (observation.ray_prediction)
                if (const auto *cell = observation.ray_prediction->find_cell(key))
                  return ray_view_gain(*cell, center(key, map.resolution), origin,
                                       map.resolution);
              return 0.;
            });
        out.predicted_scan_poses = poses.size();
        auto scan_limits = limits;
        scan_limits.collect_admission_blockage = false;
        // The observation approach is an EXPLORE tracking leg: certify it with
        // the same nominal swept envelope (GLOSSARY, stage4-r27) the executor
        // proves for the per-cycle box. stage4-r29/r31: every scan-pose
        // approach was rejected by the strict envelope around a bottleneck
        // that sits next to unknown ROI cells (outbound first-leg
        // UNKNOWN_MOTION_ENVELOPE).
        scan_limits.nominal_swept_envelope = true;
        scan_limits.nominal_sweep_margin_m = nominal_sweep_margin;
        if (initial_scan)
          scan_limits.max_yaw_rate_radps = std::min(scan_limits.max_yaw_rate_radps, scan_yaw_rate);
        std::array<unsigned, 3> trials{};
        for (const auto &pose : poses) {
          ++out.observation_pose_attempts;
          // targeted_observation_poses() can place the sensor over unknown
          // air; there is no certified observation there. Only attempt poses
          // whose station is known free.
          if (!map.free.count(key(pose.position, map.resolution))) {
            ++out.observation_pose_unknown;
            continue;
          }
          if (std::any_of(attempted_scan_poses.begin(), attempted_scan_poses.end(), [&](const auto &attempt) {
                return (pose.position - attempt.position).norm() <= map.resolution / 2. &&
                    std::abs(wrap_pi(pose.yaw_rad - attempt.yaw_rad)) < .02;
              }))
            continue;
          const Vec3 offset = pose.position - start;
          auto &trial = trials[offset.head<2>().norm() > map.resolution / 2. ? 2 :
                              std::abs(offset.z()) > map.resolution / 2. ? 1 : 0];
          if (trial >= 4)
            continue;
          ++trial;
          auto scan = prepare_airborne_leg(domain, hold, pose.position, pose.yaw_rad,
                                           scan_limits, 0., cancelled, build_motion_plan_nominal);
          if (!scan.plan) {
            ++out.admission_rejections[
                scan.reason.empty() ? "observation motion proof rejected"
                                    : scan.reason];
            continue;
          }
          ++out.scan_motion_proofs;
          // The retreat can differ from the blocked route that motivated this
          // scan. For a bottleneck observation the global home path may be
          // unavailable from the new station even though the station is
          // certified free; retreat to the source HOLD first, then home.
          auto from_scan = plan_known_free_path(map, pose.position, home, c, cancelled);
          if (from_scan.empty() && !c.roi_bottleneck_targets.empty() &&
              (pose.position - start).norm() > map.resolution / 2.) {
            auto to_start = plan_known_free_path(map, pose.position, start, c,
                                                  cancelled);
            auto start_home = plan_known_free_path(map, start, home, c, cancelled);
            if (!to_start.empty() && !start_home.empty()) {
              from_scan = std::move(to_start);
              from_scan.insert(from_scan.end(), start_home.begin() + 1,
                               start_home.end());
            }
          }
          auto back = nominal_return_time(from_scan, pose.yaw_rad);
          const double cost = scan.plan->duration_s + settle + observation_wait;
          if (back.duration_s) {
            ++out.scan_retreat_proofs;
            if (cost + *back.duration_s + c.reserve_s <= remaining)
              observation.candidates.push_back({pose, cost, *back.duration_s, back.footprint,
                                                scan.plan->reference_duration_scale});
          }
        }
      } else {
        out.observation.reset();
      }
      if (out.observation)
        out.observation_candidate_count = out.observation->candidates.size();
      profile.observation_s = since(observation_ns);
    } catch (const PlanningCancelled &) {
      throw;
    } catch (const std::exception &e) {
      out.error = e.what();
      out.failure = PlanningFailure::InvalidInput;
      out.detail = e.what();
    }
    return out;
  });
}
bool OffboardMissionNode::plan_changes_relevant(
    const PlanResult &result, std::string *why) const {
  (void)planning_map();
  (void)task_roi();
  const auto reject = [why](const char *reason) {
    if (why)
      *why = reason;
    return true;
  };
  if (result.map_epoch != maps_.map_epoch)
    return reject("map_epoch");
  if (result.camera_revision != camera_revision_)
    return reject("camera_revision");
  if (result.navigation_domain_revision != navigation_domain_revision_)
    return reject("navigation_domain_revision");
  if (result.task_roi_revision != task_roi_revision_)
    return reject("task_roi_revision");
  if (!home_air() || (result.home - *home_air()).norm() > 1e-6)
    return reject("home_moved");
  // The snapshot variance bounds the risk estimate; it is not an equality
  // constraint. Requiring no growth at all rejected every plan while the EKF
  // covariance jittered, which a multi-second plan on a slower host makes
  // certain. stage4-r57 A/B relaxation: planning takes 5-10 s and the executor
  // re-checks the current sigma/admission; allow 50% (or 0.01 m^2) growth
  // before discarding an otherwise valid plan. r56 discarded its first post-
  // first-leg plan on a 10% excursion and then found no replacement.
  if (xy_variance_ > result.variance + std::max(0.01, .5 * result.variance))
    return reject("variance_grew");
  if (result.variance_growth !=
      std::max(0.0, d("explore_localization_variance_growth_m2_per_m")))
    return reject("variance_growth_changed");
  auto c = config();
  const auto &old = result.configuration;
  if (old.clearance_radius_m != c.clearance_radius_m ||
      old.cruise_speed_mps != c.cruise_speed_mps ||
      old.return_speed_mps != c.return_speed_mps ||
      old.yaw_rate_radps != c.yaw_rate_radps ||
      old.viewpoint_dwell_s != c.viewpoint_dwell_s ||
      old.reserve_s != c.reserve_s || old.sensor_range_m != c.sensor_range_m ||
      (old.camera_translation_flu - c.camera_translation_flu).norm() > 1e-9 ||
      (old.camera_rotation_rpy_rad - c.camera_rotation_rpy_rad).norm() > 1e-9 ||
      old.max_local_path_m != c.max_local_path_m ||
      old.rolling_continuation != c.rolling_continuation ||
      (c.rolling_continuation && old.min_goal_distance_m != c.min_goal_distance_m) ||
      old.yaw_bins != c.yaw_bins ||

      old.max_position_variance_m2 != c.max_position_variance_m2 ||
      old.information_weight != c.information_weight ||
      old.surface_weight != c.surface_weight ||
      old.travel_time_weight != c.travel_time_weight ||
      old.clearance_weight != c.clearance_weight ||
      old.localization_weight != c.localization_weight ||
      old.reserve_weight != c.reserve_weight ||
      old.min_return_margin_s != c.min_return_margin_s)
    return reject("configuration_changed");
  if (result.frontier) {
    const Key goal = key(result.frontier->goal_xyz, maps_.map.resolution);
    const int bin =
        int(std::llround((wrap_pi(result.frontier->goal_yaw_rad) + pi) /
                         (2 * pi) * c.yaw_bins)) %
        c.yaw_bins;
    auto seen = c.visited_yaw_masks.find(goal);
    if (seen != c.visited_yaw_masks.end() &&
        (seen->second & (uint64_t(1) << bin)))
      return reject("already_visited_view");
  }
  if (result.revision == maps_.observation_revision)
    return false;
  if (result.explore_route_evidence &&
      (!admission_evidence_still_valid(result.revision, result.explore_route_evidence->outbound_footprint) ||
       !admission_evidence_still_valid(result.revision, result.explore_route_evidence->return_footprint)))
    return reject("stopping_envelope_evidence_changed");
  if (!result.frontier && (result.approach || result.observation))
    return false; // Adoption checks each candidate's certified retreat.
  if (!result.frontier)
    return reject("global_failure_without_region");
  Keys changed;
  if (!maps_.changes_since(result.revision, changed))
    return reject("map_delta_unavailable");
  const auto &plan = *result.frontier;
  const double pad =
      c.clearance_radius_m + std::sqrt(3.0) * maps_.map.resolution;
  // Invalidate only when a new occupied cell actually intersects the proved
  // outbound/return (or probe/backup) safety envelopes. A padded point near
  // the far viewpoint or route is not itself a collision and caused R73's
  // change_near_goal/change_near_path replan loop.
  std::vector<MotionSafetyBox> outbound_boxes, return_boxes;
  if (result.probe_leg) {
    if (result.probe_leg->step.probe.plan)
      outbound_boxes = result.probe_leg->step.probe.plan->safety_boxes;
    if (result.probe_leg->step.backup.plan)
      return_boxes = result.probe_leg->step.backup.plan->safety_boxes;
  } else if (result.explore_route_evidence) {
    if (result.explore_route_evidence->outbound_footprint)
      outbound_boxes.push_back(*result.explore_route_evidence->outbound_footprint);
    if (result.explore_route_evidence->return_footprint)
      return_boxes.push_back(*result.explore_route_evidence->return_footprint);
  }
  auto near_path = [&](const Vec3 &point, const Path &path) {
    for (size_t i = 1; i < path.size(); ++i) {
      const Vec3 delta = path[i] - path[i - 1];
      const double t = delta.squaredNorm() > 1e-12
                           ? std::clamp((point - path[i - 1]).dot(delta) /
                                            delta.squaredNorm(),
                                        0.0, 1.0)
                           : 0;
      if ((point - path[i - 1] - t * delta).norm() <= pad)
        return true;
    }
    return false;
  };
  const double resolution = maps_.map.resolution;
  const double epsilon = 1e-9 * std::max(1.0, resolution);
  const auto hits = [&](const Key &k, const std::vector<MotionSafetyBox> &boxes) {
    const Vec3 lo =
        Vec3(double(k[0]), double(k[1]), double(k[2])) * resolution;
    const Vec3 hi = lo + Vec3::Constant(resolution);
    for (const auto &box : boxes)
      if (motion_box_intersects_cell(box, lo, hi, epsilon))
        return true;
    return false;
  };
  for (const auto &k : changed) {
    // A newly-observed FREE cell only adds corridor/goal evidence: the map is
    // monotonic (unknown -> free or unknown -> occupied), so only a newly
    // OCCUPIED cell can invalidate a plan. The runtime re-proves the leg
    // against the current map on pickup, so this task-level pre-filter need
    // not be stricter. stage4-r24 stalled exploration on change_near_path /
    // change_near_goal rejections caused by free-cell updates alone.
    if (maps_.map.free.count(k) && !maps_.map.occupied.count(k))
      continue;
    const Vec3 point = center(k, resolution);
    if (!outbound_boxes.empty() || !return_boxes.empty()) {
      if (hits(k, outbound_boxes))
        return reject("change_near_path");
      if (hits(k, return_boxes))
        return reject("change_near_return_path");
      continue;
    }
    // Fallback for a legacy plan without proved footprints: keep the old
    // padded local-path check, but never reject on the far viewpoint alone.
    if (near_path(point, plan.full_path_xyz))
      return reject("change_near_path");
    if (near_path(point, plan.return_path_xyz))
      return reject("change_near_return_path");
  }
  return false;
}
void OffboardMissionNode::refresh_view_memory() {
  if (visited_views_revision_ == maps_.observation_revision)
    return;
  Keys changed;
  if (!maps_.changes_since(visited_views_revision_, changed))
    visited_views_.clear();
  else {
    const double range = d("explore_sensor_range_m") +
                         v("camera_translation_flu").norm() +
                         std::sqrt(3.0) * maps_.map.resolution;
    for (auto it = visited_views_.begin(); it != visited_views_.end();) {
      bool invalid = false;
      const Vec3 view = center(it->first, maps_.map.resolution);
      for (const auto &k : changed)
        if ((center(k, maps_.map.resolution) - view).norm() <= range) {
          invalid = true;
          break;
        }
      if (invalid)
        it = visited_views_.erase(it);
      else
        ++it;
    }
  }
  visited_views_revision_ = maps_.observation_revision;
}
namespace {
// Split the retained route at a certified endpoint. The endpoint can be
// inside a segment when the planner reached its local distance limit.
struct RouteSplit {
  Path prefix;
  Path suffix;
};

std::optional<RouteSplit> split_at_route_point(const Path &path,
                                              const Vec3 &point) {
  for (size_t i = 1; i < path.size(); ++i) {
    const Vec3 delta = path[i] - path[i - 1];
    const double squared = delta.squaredNorm();
    if (squared <= 1e-12)
      continue;
    const double fraction = std::clamp((point - path[i - 1]).dot(delta) / squared,
                                       0., 1.);
    if ((path[i - 1] + fraction * delta - point).norm() > 1e-6)
      continue;
    RouteSplit split;
    split.prefix.assign(path.begin(), path.begin() + i);
    if ((split.prefix.back() - point).norm() > 1e-6)
      split.prefix.push_back(point);
    split.suffix.push_back(point);
    const size_t start = (path[i] - point).norm() <= 1e-6 ? i + 1 : i;
    split.suffix.insert(split.suffix.end(), path.begin() + start, path.end());
    return split;
  }
  return {};
}
}  // namespace

bool OffboardMissionNode::update_rolling_explore() {
  constexpr std::array extensions{1.0, .5, .25};
  if (!rolling_explore_route_)
    return false;
  if (waypoints_.empty() || !motion_ || airborne_observation_ ||
      initial_scan_handoff_ || !b("explore_rolling_continuation_enabled")) {
    rolling_explore_route_.reset();
    return false;
  }
  auto &route = *rolling_explore_route_;
  const auto progress = motion_->rolling_report();
  if (route.pending && progress.result_id == route.pending->id) {
    auto fields = object();
    fields["continuation_id"] = integer(int64_t(progress.result_id));
    fields["parent_serial"] = integer(int64_t(route.pending->parent_execution_serial));
    fields["execution_serial"] = integer(int64_t(progress.execution_serial));
    fields["generation"] = integer(int64_t(motion_generation_));
    fields["goal_enu_m"] = vector_json(route.pending->goal, 6);
    fields["reason"] = progress.reason;
    if (progress.accepted) {
      route.continued = true;
      route.onward = std::move(route.pending_onward);
      route.return_path = route.pending->return_path;
      // The runtime has already spliced onto this physical endpoint. Move the
      // mission's commanded identity with it so later diagnostics and the
      // next prepared plan target the endpoint actually being flown. Keep
      // motion_target_ in step as well: the rolling chain stays under the
      // generation of its parent leg, and incrementing the generation here
      // would stop the runtime reporting admission for the successor.
      route.command_goal = progress.goal;
      route.command_yaw = route.pending->goal_yaw;
      route.command_duration_scale = 1.;
      motion_target_ = route.command_goal;
      motion_target_yaw_ = route.command_yaw;
      route_origin_ = waypoints_.back();
      waypoints_ = {progress.goal};
      waypoint_ = 0;
      fields["position_enu_m"] = vector_json(*position_, 6);
      fields["splice_stamp_ns"] = integer(progress.splice_ros_ns);
      fields["splice_reference_enu_m"] = vector_json(progress.splice_position, 6);
      fields["measured_velocity_enu_mps"] = vector_json(progress.measured_velocity, 6);
      fields["speed_mps"] = progress.measured_velocity.norm();
      event("explore_rolling_accepted", fields);
      publish_path();
    } else {
      event("explore_rolling_rejected", fields);
      // A smaller extension can carry its complete stop envelope inside the
      // known corridor. Context changes and expired splices use the old tail.
      if (progress.reason.find("UNKNOWN_MOTION_ENVELOPE") == std::string::npos &&
          progress.reason != "MOTION_ROLLING_DYNAMICS_LIMIT")
        route.next_candidate = extensions.size();
    }
    route.pending.reset();
  }

  const auto report = motion_->report();
  if (route.continued && report.valid &&
      (report.mode == MotionMode::Braking ||
       (report.mode == MotionMode::Hold &&
        report.reason.rfind("MOTION_BRAKE_COMPLETE", 0) == 0))) {
    auto fields = object();
    fields["reason"] = report.reason;
    fields["goal_enu_m"] = vector_json(waypoints_.back(), 6);
    event("explore_rolling_interrupted", fields);
    rolling_explore_route_.reset();
    waypoints_.clear();
    explore_plan_stamp_ = 0;
    explore_wait_ = report.reason;
    stop_motion(explore_wait_);
    return true;
  }
  if (route.continued && report.valid && report.mode == MotionMode::Hold &&
      report.admission_generation && *report.admission_generation == motion_generation_ &&
      (report.admission_goal_enu - waypoints_.back()).norm() <= 1e-6 &&
      report.reason == "MOTION_GOAL_REACHED")
    return true;
  if (!progress.execution_serial || !report.valid ||
      report.mode != MotionMode::Tracking || !report.admission_generation ||
      *report.admission_generation != motion_generation_ ||
      (report.admission_goal_enu - waypoints_.back()).norm() > 1e-6)
    return false;
  if (route.attempted_parent != progress.execution_serial) {
    route.attempted_parent = progress.execution_serial;
    route.next_candidate = 0;
  }
  if (route.pending || route.next_candidate == extensions.size() ||
      route.onward.size() < 2 || !explore_goal_ ||
      (waypoints_.back() - *explore_goal_).norm() <= d("target_acceptance_m"))
    return route.continued || bool(route.pending);

  const double lateral = std::min(.25, d("explore_clearance_radius_m") / 2.);
  const auto step = straight_local_step(
      route.onward, d("explore_local_path_length_m") * extensions[route.next_candidate++],
      lateral);
  if (step.size() < 2 || (step.back() - step.front()).norm() < .2)
    return route.continued;
  auto split = split_at_route_point(route.onward, step.back());
  if (!split)
    return route.continued;
  auto request = std::make_shared<MotionRollingRequest>();
  request->id = ++rolling_request_sequence_;
  request->parent_execution_serial = progress.execution_serial;
  request->submitted_ros_ns = ns();
  request->goal = step.back();
  request->goal_yaw = route.command_yaw;
  request->return_path.assign(split->prefix.rbegin(), split->prefix.rend());
  request->return_path.insert(request->return_path.end(), route.return_path.begin() + 1,
                             route.return_path.end());
  const auto planning = config();
  const auto return_budget = planning.path_time_s(
      request->return_path, request->goal_yaw, request->goal_yaw, true);
  if (!return_budget)
    return route.continued;
  request->return_budget_s = *return_budget;
  request->remaining_s = remaining_flight() - planning.reserve_s;
  // Carry fresh prediction evidence with the successor. The runtime still
  // tries the strict moving-start proof first; this evidence is consulted
  // only when unknown space vetoes the successor or its measured seam.
  if (b("prediction_probe_enabled") && !prediction_disabled_station_ &&
      map_fresh() && position_) {
    const auto &map = planning_domain_map();
    if (map.resolution > 0) {
      const auto pc = prediction_config();
      const auto rays = pc.model == PredictionModel::RayKernel
                            ? maps_.ray_evidence() : nullptr;
      request->prediction = std::make_shared<const PredictionSnapshot>(
          build_prediction_snapshot(map, *position_, pc,
                                    maps_.observation_revision, {}, rays, ns()));
      request->prediction_config = pc;
    }
  }
  route.pending_onward = std::move(split->suffix);
  route.pending = request;
  auto fields = object();
  fields["continuation_id"] = integer(int64_t(request->id));
  fields["parent_serial"] = integer(int64_t(request->parent_execution_serial));
  fields["goal_enu_m"] = vector_json(request->goal, 6);
  event("explore_rolling_submitted", fields);
  return true;
}

bool OffboardMissionNode::try_explore_reprobe(const PlanResult &result) {
  // stage4-r45: r44 committed to a 0.48 m first leg at the first coverage-ok
  // scan heading, then could not certify any next step. Before giving up,
  // return to the scan at the current station and evaluate first-leg
  // candidates again (the fast path covers all headings). Bounded: only
  // before any viewpoint was selected and at most twice per mission.
  constexpr unsigned kMaxExploreReprobes = 2;
  if (explore_viewpoints_selected_ != 0 ||
      explore_reprobe_attempts_ >= kMaxExploreReprobes || !position_ ||
      !motion_ || !motion_stopped() || !map_fresh() || !takeoff_strict_ready())
    return false;
  auto fields = object();
  fields["reason"] = planning_failure_name(result.failure);
  fields["detail"] = result.detail;
  fields["attempt"] = integer(int64_t(explore_reprobe_attempts_ + 1));
  fields["station_enu_m"] = vector_json(*position_, 6);
  ++explore_reprobe_attempts_;
  waypoints_.clear();
  waypoint_ = 0;
  explore_goal_.reset();
  initial_scan_handoff_.reset();
  return_decision_.reset();
  admission_stay_ = {};
  admission_budget_goal_.reset();
  last_admission_scan_pose_.reset();
  enter_scan(*position_);
  event("explore_reprobe_started", fields);
  return phase_ == Phase::Scan;
}

bool OffboardMissionNode::try_explore_frontier_anchor(const PlanResult &result) {
  // stage4-r57/r63: move along a known-free path toward an observed surface
  // frontier when the planner finds no certifiable local step. The surface
  // frontier returned by nearest_surface_frontier() is an UNKNOWN cell, so it
  // cannot be the goal of plan_known_free_path(); pick a safe FREE approach
  // cell near it instead. This does not authorize unknown cells.
  constexpr unsigned kMaxAnchorSteps = 2;
  const auto unavailable = [&](const char *why,
                               const std::optional<Vec3> &anchor = std::nullopt) {
    auto fields = object();
    fields["reason"] = why;
    fields["plan_failure"] = planning_failure_name(result.failure);
    if (anchor)
      fields["anchor_enu_m"] = vector_json(*anchor, 6);
    if (position_)
      fields["position_enu_m"] = vector_json(*position_, 6);
    event("explore_frontier_anchor_unavailable", fields);
    return false;
  };
  if (explore_frontier_anchor_attempts_ >= kMaxAnchorSteps)
    return unavailable("attempts exhausted");
  if (!position_ || !motion_)
    return unavailable("no state");
  if (!motion_stopped())
    return unavailable("not stopped");
  if (!map_fresh())
    return unavailable("map stale");
  if (!takeoff_strict_ready())
    return unavailable("not strict");
  const auto map = planning_domain_map();
  const auto c = config();
  const auto anchor = nearest_surface_frontier(map, task_roi(), *position_, 1.5);
  if (!anchor)
    return unavailable("no surface frontier");
  if (!anchor->allFinite())
    return unavailable("invalid surface frontier", anchor);
  // The anchor is unknown. Collect safe FREE cells around it; the nearest
  // safe free cell is the approach point that a known-free path can reach.
  struct Approach {
    double to_anchor = 0., to_current = 0.;
    Vec3 point = Vec3::Zero();
  };
  std::vector<Approach> approaches;
  const double max_range = std::max(1.0, std::min(6.0, c.sensor_range_m));
  const double max_range2 = max_range * max_range;
  const auto safe_key = [&](const Key &k) {
    if (!map.free.count(k) || map.occupied.count(k) || !inside(k, map.bounds))
      return false;
    if (map.index && map.index->matches(map.resolution, c.clearance_radius_m))
      return map.index->is_safe(k, map.bounds);
    const Vec3 p = center(k, map.resolution);
    return path_is_known_free(map, {p, p}, c);
  };
  for (const auto &k : map.free) {
    const Vec3 p = center(k, map.resolution);
    const double d2 = (p - *anchor).squaredNorm();
    if (d2 > max_range2 || !safe_key(k))
      continue;
    approaches.push_back({std::sqrt(d2), (p - *position_).norm(), p});
  }
  if (approaches.empty())
    return unavailable("no safe free approach cell", anchor);
  std::sort(approaches.begin(), approaches.end(),
            [](const Approach &a, const Approach &b) {
              if (a.to_anchor != b.to_anchor)
                return a.to_anchor < b.to_anchor;
              return a.to_current < b.to_current;
            });
  const size_t tries = std::min<size_t>(approaches.size(), 6);
  for (size_t i = 0; i < tries; ++i) {
    const auto &approach = approaches[i];
    auto path = plan_known_free_path(map, *position_, approach.point, c);
    if (path.size() < 2)
      continue;
    if (!set_local_route(path, c.max_local_path_m))
      continue;
    ++explore_frontier_anchor_attempts_;
    explore_yaw_ = yaw_;
    explore_goal_.reset();
    auto fields = object();
    fields["reason"] = planning_failure_name(result.failure);
    fields["anchor_enu_m"] = vector_json(*anchor, 6);
    fields["approach_enu_m"] = vector_json(approach.point, 6);
    fields["anchor_distance_m"] = number(approach.to_anchor, 3);
    fields["distance_m"] = number((approach.point - *position_).norm(), 3);
    fields["step_m"] = number((waypoints_.back() - *position_).norm(), 3);
    fields["attempt"] = integer(int64_t(explore_frontier_anchor_attempts_));
    event("explore_frontier_anchor_route", fields);
    return true;
  }
  return unavailable("no known-free approach path", anchor);
}

void OffboardMissionNode::prepare_explore() {
  if (!position_)
    return;
  update_roi_access_budget();
  if (roi_mode_ == TaskRoiMode::Access &&
      roi_access_elapsed_s_ >= d("roi_access_max_duration_s")) {
    explore_failure_ = PlanningFailure::RoiNotReachable;
    auto fields = object();
    fields["reason"] = "ROI_ACCESS_BUDGET_EXHAUSTED";
    fields["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
    fields["roi_unknown_remaining"] = integer(roi_unknown_remaining_);
    event("roi_access_exhausted", fields);
    roi_bottleneck_cells_.clear();
    request_return("ROI_ACCESS_BUDGET_EXHAUSTED: local task ROI remains unconfirmed", false);
    return;
  }
  if (target_recent()) {
    enter_target();
    return;
  }
  if (!map_fresh()) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::WaitingForMap;
    explore_wait_ = "waiting for complete, fresh 3D voxel snapshot";
    return;
  }
  if (!localization_ready() ||
      xy_variance_ > d("explore_max_position_variance_m2")) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::LocalizationPoor;
    explore_wait_ = "waiting for reliable exploration localization";
    return;
  }
  if (!camera_ready()) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::CalibrationUnavailable;
    explore_wait_ =
        "waiting for matched CameraInfo from a successfully fused depth image";
    return;
  }
  if (!home_air()) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::Blocked;
    explore_wait_ = "home position unavailable";
    return;
  }
  refresh_view_memory();
  auto c = config();
  const double remaining = remaining_flight();
  if (battery_low() || remaining <= c.reserve_s) {
    explore_failure_ = PlanningFailure::ReturnReserveLow;
    enter_return("return reserve reached");
    return;
  }
  // A probe switch-point/contradiction/expiry stop schedules a strict
  // core-stop backup. Dispatch it before any other replanning path.
  if (probe_backup_pending_ && try_probe_backup())
    return;
  // The executor owns live swept-volume checks for this short trajectory.
  // A task-level centreline test must not revoke a separately proved splice.
  if (update_rolling_explore())
    return;
  // Probe switch point: once the remaining outbound path is within the
  // distance needed to stop (latency + braking + clearance), any cell that is
  // still only predicted means the required observation did not arrive in
  // time; execute the prepared stop branch instead of continuing.
  if (!waypoints_.empty() && committed_leg_ && committed_leg_->probe &&
      committed_leg_->prediction) {
    double remaining_path = 0.;
    Vec3 from = *position_;
    for (size_t j = waypoint_; j < waypoints_.size(); ++j) {
      remaining_path += (waypoints_[j] - from).norm();
      from = waypoints_[j];
    }
    const double state_age =
        odom_sample_ > 0 && ns() >= odom_sample_
            ? double(ns() - odom_sample_) * 1e-9 : 0.;
    const auto switch_point = compute_switch_point(
        speed_, remaining_path, std::max(0., d("motion_reaction_time_s")) +
                                     std::max(0., state_age),
        d("motion_brake_horizontal_mps2"),
        d("motion_tracking_position_tolerance_m"));
    if (switch_point.valid && switch_point.progress_m <= 0.) {
      const auto domain = motion_domain();
      bool unconfirmed = false;
      const double resolution =
          domain.map && domain.map->resolution > 0 ? domain.map->resolution : .25;
      const double step = resolution * .5;
      Vec3 previous = *position_;
      for (size_t j = waypoint_; j < waypoints_.size() && !unconfirmed; ++j) {
        const Vec3 target = waypoints_[j];
        const double length = (target - previous).norm();
        const int samples = std::max(1, int(std::ceil(length / step)));
        for (int k = 0; k <= samples && !unconfirmed; ++k) {
          const Vec3 p =
              previous + (target - previous) * (double(k) / double(samples));
          const Key key = powerplant::key(p, resolution);
          const Vec3 lo =
              Vec3(double(key[0]), double(key[1]), double(key[2])) * resolution;
          const Vec3 hi = lo + Vec3::Constant(resolution);
          const bool occupied = domain.map && domain.map->occupied.count(key);
          const bool column = domain.column &&
                              column_contains_cell(*domain.column, lo, hi);
          const bool declared = domain.safe_region &&
                                domain.safe_region->contains(lo, hi);
          const bool free = domain.map && domain.map->free.count(key);
          if (occupied || (!column && !declared && !free))
            unconfirmed = true;
        }
        previous = target;
      }
      if (unconfirmed) {
        auto fields = object();
        fields["remaining_path_m"] = number(remaining_path, 6);
        fields["progress_m"] = number(switch_point.progress_m, 6);
        fields["stop_distance_m"] = number(switch_point.stop_distance_m, 6);
        fields["speed_mps"] = number(speed_, 6);
        fields["state_age_s"] = number(state_age, 6);
        event("probe_switch_point_stop", fields);
        explore_wait_ = "probe switch point reached without observation";
        waypoints_.clear();
        if (committed_leg_ && committed_leg_->probe && explore_probe_leg_)
          probe_backup_pending_ = *explore_probe_leg_;
        committed_leg_.reset();
        explore_probe_leg_.reset();
        stop_motion(explore_wait_);
        return;
      }
    }
  }
  bool blocked = !waypoints_.empty() && !remaining_path_safe();
  if (blocked) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::Blocked;
    explore_wait_ = "local route blocked; replanning";
    event("explore_path_blocked");
  }
  if (!waypoints_.empty() && viewpoint_entered_ && !blocked)
    return;
  if (!motion_stopped()) {
    // One request is enough; repeating it with the jittering measurement keeps
    // restarting the stop and drives a needless reference oscillation.
    if (waypoints_.empty() && !motion_brake_requested_)
      stop_motion("replan from verified stop");
    return;
  }
  if (planning_) {
    auto result = planner_.take();
    if (!result) {
      if (waypoints_.empty())
        explore_wait_ = "planning next safe frontier viewpoint";
      return;
    }
    planning_ = false;
    if (result->phase != phase_)
      return;
    if (!roi_bottleneck_observed_.empty()) {
      const auto map = planning_domain_map();
      const size_t resolved =
          resolved_unknown_cells(map, roi_bottleneck_observed_);
      Keys unresolved;
      for (const auto &k : roi_bottleneck_observed_)
        if (!map.free.count(k) && !map.occupied.count(k))
          unresolved.insert(k);
      auto fields = object();
      fields["attempt"] = integer(int64_t(roi_bottleneck_attempts_));
      fields["observed"] = integer(int64_t(roi_bottleneck_observed_.size()));
      fields["resolved"] = integer(int64_t(resolved));
      fields["unresolved"] = integer(int64_t(unresolved.size()));
      fields["map_revision"] = integer(maps_.observation_revision);
      event("roi_bottleneck_observation_finished", fields);
      roi_bottleneck_observed_.clear();
      if (unresolved.empty()) {
        roi_bottleneck_cells_.clear();
      } else {
        // Observed but unresolved: do not replay the same cells from the same
        // station. Exclude them and let the next probe pick another frontier;
        // if none remains the normal Work relocation/max-attempt path takes
        // over.
        roi_bottleneck_exclude_.insert(unresolved.begin(), unresolved.end());
        roi_bottleneck_cells_.clear();
        roi_bottleneck_anchor_.reset();
        auto retry = object();
        retry["reason"] = "ROI_BOTTLENECK_RETRY_OTHER_FRONTIER";
        retry["unresolved"] = integer(int64_t(unresolved.size()));
        retry["attempts"] = integer(int64_t(roi_bottleneck_attempts_));
        retry["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
        event("roi_bottleneck_retry_other_frontier", retry);
        if (roi_bottleneck_attempts_ >=
            size_t(std::max(1, i("roi_bottleneck_max_attempts")))) {
          auto relocate = object();
          relocate["reason"] = "ROI_BOTTLENECK_RELOCATE_WORK";
          relocate["attempts"] = integer(int64_t(roi_bottleneck_attempts_));
          relocate["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
          event("roi_bottleneck_relocate_work", relocate);
          roi_bottleneck_exclude_.clear();
          set_roi_mode(TaskRoiMode::Work);
        }
      }
    }
    record_roi_count(result->roi_unknown_remaining,
                     result->task_roi_revision);
    if (result->bottleneck_probed && !result->bottleneck &&
        age(roi_bottleneck_stamp_ns_) >= 2.0) {
      auto fields = object();
      fields["reason"] = "ROI_BOTTLENECK_NONE";
      fields["roi_mode"] = task_roi_mode_name(result->roi_mode);
      fields["map_revision"] = integer(maps_.observation_revision);
      fields["frontier_count"] = integer(int64_t(result->frontier_count));
      fields["roi_unknown_remaining"] = integer(result->roi_unknown_remaining);
      fields["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
      fields["diagnostic"] = result->bottleneck_reason;
      event("roi_bottleneck_probe_empty", fields);
      roi_bottleneck_stamp_ns_ = ns();
    }
    if (result->bottleneck && result->roi_mode == TaskRoiMode::Access &&
        !airborne_observation_ && roi_bottleneck_cells_.empty() &&
        roi_bottleneck_observed_.empty() &&
        roi_bottleneck_attempts_ <
            size_t(std::max(1, i("roi_bottleneck_max_attempts"))) &&
        age(roi_bottleneck_stamp_ns_) >= 2.0) {
      auto fields = object();
      fields["reason"] = "ROI_ROUTE_BOTTLENECK";
      fields["roi_mode"] = task_roi_mode_name(TaskRoiMode::Access);
      fields["unknown_count"] =
          integer(int64_t(result->bottleneck->unknown_cells.size()));
      fields["distance_m"] = number(result->bottleneck->distance_m, 3);
      fields["roi_distance_m"] = number(result->bottleneck->roi_distance_m, 3);
      fields["centroid_enu_m"] = vector_json(result->bottleneck->centroid, 6);
      fields["map_revision"] = integer(maps_.observation_revision);
      fields["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
      auto cells = array();
      size_t emitted = 0;
      for (const auto &k : result->bottleneck->unknown_cells) {
        if (emitted++ >= 16)
          break;
        cells.append(key_json(k));
      }
      fields["unknown_cells"] = cells;
      event("roi_bottleneck", fields);
      if (roi_bottleneck_cells_ != result->bottleneck->unknown_cells)
        roi_bottleneck_attempts_ = 0;
      roi_bottleneck_cells_ = result->bottleneck->unknown_cells;
      roi_bottleneck_anchor_ = result->bottleneck->has_observation_anchor
                                  ? std::optional<Vec3>(
                                        result->bottleneck->observation_anchor)
                                  : std::nullopt;
      roi_bottleneck_stamp_ns_ = ns();
      // The next submission must be the bottleneck observation, not a stale
      // local plan that was already in flight.
      explore_plan_stamp_ = 0;
      explore_global_search_ = false;
      auto requested = object();
      requested["reason"] = "ROI_BOTTLENECK_PLAN_REQUESTED";
      requested["unknown_count"] =
          integer(int64_t(roi_bottleneck_cells_.size()));
      requested["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
      event("roi_bottleneck_plan_requested", requested);
    }
    if (result->configuration.roi_bottleneck_targets.size() > 0) {
      auto fields = object();
      fields["reason"] = "ROI_BOTTLENECK_PLAN_RESULT";
      fields["targets"] = integer(int64_t(
          result->configuration.roi_bottleneck_targets.size()));
      fields["frontier"] = result->frontier ? 1 : 0;
      fields["observation"] = result->observation ? 1 : 0;
      fields["observation_candidates"] =
          integer(int64_t(result->observation_candidate_count));
      fields["predicted_scan_poses"] =
          integer(int64_t(result->predicted_scan_poses));
      fields["observation_pose_attempts"] =
          integer(int64_t(result->observation_pose_attempts));
      fields["observation_pose_unknown"] =
          integer(int64_t(result->observation_pose_unknown));
      fields["scan_motion_proofs"] =
          integer(int64_t(result->scan_motion_proofs));
      fields["scan_retreat_proofs"] =
          integer(int64_t(result->scan_retreat_proofs));
      fields["failure"] = planning_failure_name(result->failure);
      fields["detail"] = result->detail;
      if (!result->admission_rejections.empty()) {
        auto reasons = object();
        for (const auto &[reason, count] : result->admission_rejections)
          reasons[reason] = integer(count);
        fields["admission_rejections"] = reasons;
      }
      event("roi_bottleneck_plan_result", fields);
    }
    // stage4-r83: emit the outbound blockage attribution before the rejected
    // plan early return so failing planning turns also report it.
    if (result->outbound_diagnostic_samples > 0) {
      auto diag = object();
      diag["samples"] = integer(int64_t(result->outbound_diagnostic_samples));
      diag["nominal_unknown"] = integer(int64_t(result->outbound_nominal_unknown));
      diag["stop_unknown"] = integer(int64_t(result->outbound_stop_unknown));
      diag["margin_unknown"] = integer(int64_t(result->outbound_margin_unknown));
      event("explore_outbound_blockage", diag);
    }
    std::string reject_reason;
    if (!result->frontier && !result->approach)
      note_airborne_blockage();
    if (plan_changes_relevant(*result, &reject_reason)) {
      ++rejected_plan_results_;
      explore_plan_stamp_ = 0;
      waypoints_.clear();
      rolling_explore_route_.reset();
      // A rejected strict plan is exactly when the planner-side probe should
      // get a chance: force the next planning pass to prefer a probe frontier.
      explore_force_probe_ = true;
      explore_wait_ = "planning dependencies changed; recomputing viewpoint";
      auto fields = object();
      fields["reason"] = reject_reason;
      fields["planner_result"] = planning_failure_name(result->failure);
      fields["detail"] = result->detail;
      if (!result->admission_rejections.empty()) {
        auto reasons = object();
        for (const auto &[reason, count] : result->admission_rejections)
          reasons[reason] = integer(count);
        fields["admission_rejections"] = reasons;
      }
      fields["plan_latency_s"] = std::max(0.0, (ns() - plan_submitted_ns_) * 1e-9);
      fields["frontier_count"] = integer(int64_t(result->frontier_count));
      fields["candidate_count"] = integer(int64_t(result->candidate_count));
      fields["map_revision_delta"] =
          integer(maps_.observation_revision - result->revision);
      fields["rejected_total"] = integer(int64_t(rejected_plan_results_));
      fields["plan_profile"] = plan_profile_json(*result);
      event("explore_plan_rejected", fields);
      return;
    }
    if (result->topology) {
      topology_ = result->topology;
      topology_built_ = ns();
    }
    record_probe_shadow(*result);
    if (result->probe_candidates_evaluated > 0) {
      auto probe_fields = object();
      probe_fields["candidates"] =
          integer(int64_t(result->probe_candidates_total));
      probe_fields["evaluated"] =
          integer(int64_t(result->probe_candidates_evaluated));
      probe_fields["rejected"] =
          integer(int64_t(result->probe_candidates_rejected));
      probe_fields["probe_selected"] = result->probe_leg.has_value();
      probe_fields["nominal_blind"] = integer(int64_t(result->probe_nominal_blind));
      probe_fields["stop_blind"] = integer(int64_t(result->probe_stop_blind));
      probe_fields["margin_blind"] = integer(int64_t(result->probe_margin_blind));
      event("explore_probe_candidate_evaluated", probe_fields);
    }
    explore_force_probe_ = false;
    explore_revision_ = maps_.observation_revision;
    if (!result->frontier) {
      if (begin_airborne_approach(*result))
        return;
      if (!roi_bottleneck_cells_.empty() && begin_scan_action(*result)) {
        auto fields = object();
        fields["reason"] = "ROI_BOTTLENECK_PITCH_ROLL_OBSERVATION";
        fields["unknown_count"] =
            integer(int64_t(roi_bottleneck_cells_.size()));
        fields["attempt"] = integer(int64_t(roi_bottleneck_attempts_ + 1));
        fields["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
        event("roi_bottleneck_observation_started", fields);
        roi_bottleneck_observed_ = roi_bottleneck_cells_;
        ++roi_bottleneck_attempts_;
        roi_bottleneck_cells_.clear();
        return;
      }
      if (begin_airborne_observation(*result)) {
        if (!roi_bottleneck_cells_.empty()) {
          auto fields = object();
          fields["reason"] = "ROI_BOTTLENECK_OBSERVATION";
          fields["unknown_count"] = integer(int64_t(roi_bottleneck_cells_.size()));
          fields["attempt"] = integer(int64_t(roi_bottleneck_attempts_ + 1));
          fields["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
          fields["map_revision"] = integer(maps_.observation_revision);
          event("roi_bottleneck_observation_started", fields);
          roi_bottleneck_observed_ = roi_bottleneck_cells_;
          ++roi_bottleneck_attempts_;
          roi_bottleneck_cells_.clear();
        }
        return;
      }
      // The ROI-route bottleneck can sit beyond observation range from the
      // current station: the scan poses generated around its safe approach
      // cell then have no certifiable straight approach and the stationary
      // attitude sweep finds no valid attitude (stage4-r29/r31:
      // observation_candidates 0, scan_action_skipped no_valid_attitude).
      // Step toward that anchor through the normal known-free local route
      // first; once inside sensor range the observation is attempted again.
      if (!roi_bottleneck_cells_.empty() && roi_bottleneck_anchor_ &&
          (*position_ - *roi_bottleneck_anchor_).norm() >
              std::max(1., config().sensor_range_m)) {
        const auto anchor_path = plan_known_free_path(
            planning_domain_map(), *position_, *roi_bottleneck_anchor_, config());
        if (set_local_route(anchor_path, config().max_local_path_m)) {
          auto fields = object();
          fields["anchor_enu_m"] = vector_json(*roi_bottleneck_anchor_, 6);
          fields["distance_m"] =
              number((*position_ - *roi_bottleneck_anchor_).norm(), 3);
          fields["unknown_count"] =
              integer(int64_t(roi_bottleneck_cells_.size()));
          event("roi_bottleneck_anchor_route", fields);
          return;
        }
      }
      if (!roi_bottleneck_cells_.empty()) {
        auto fields = object();
        fields["reason"] = "ROI_BOTTLENECK_OBSERVATION_UNAVAILABLE";
        fields["unknown_count"] =
            integer(int64_t(roi_bottleneck_cells_.size()));
        fields["observation_candidates"] =
            integer(int64_t(result->observation_candidate_count));
        fields["predicted_scan_poses"] =
            integer(int64_t(result->predicted_scan_poses));
        fields["observation_pose_attempts"] =
            integer(int64_t(result->observation_pose_attempts));
        fields["observation_pose_unknown"] =
            integer(int64_t(result->observation_pose_unknown));
        fields["scan_motion_proofs"] =
            integer(int64_t(result->scan_motion_proofs));
        fields["scan_retreat_proofs"] =
            integer(int64_t(result->scan_retreat_proofs));
        fields["planner_result"] = planning_failure_name(result->failure);
        fields["detail"] = result->detail;
        fields["bottleneck_reason"] = result->bottleneck_reason;
        fields["map_revision"] = integer(maps_.observation_revision);
        if (!result->admission_rejections.empty()) {
          auto reasons = object();
          for (const auto &[reason, count] : result->admission_rejections)
            reasons[reason] = integer(count);
          fields["admission_rejections"] = reasons;
        }
        event("roi_bottleneck_observation_unavailable", fields);
        roi_bottleneck_exclude_.insert(roi_bottleneck_cells_.begin(),
                                       roi_bottleneck_cells_.end());
        ++roi_bottleneck_attempts_;
        roi_bottleneck_cells_.clear();
        if (roi_bottleneck_attempts_ >=
            size_t(std::max(1, i("roi_bottleneck_max_attempts")))) {
          auto relocate = object();
          relocate["reason"] = "ROI_BOTTLENECK_RELOCATE_WORK";
          relocate["attempts"] = integer(int64_t(roi_bottleneck_attempts_));
          relocate["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
          event("roi_bottleneck_relocate_work", relocate);
          roi_bottleneck_exclude_.clear();
          roi_bottleneck_anchor_.reset();
          set_roi_mode(TaskRoiMode::Work);
        }
      }
      waypoints_.clear();
      explore_failure_ = result->failure;
      explore_wait_ = result->detail;
      auto fields = object();
      fields["reason"] = planning_failure_name(result->failure);
      fields["detail"] = result->detail;
      fields["frontier_count"] = integer(result->frontier_count);
      fields["candidate_count"] = integer(result->candidate_count);
      if (result->observation) {
        fields["unknown_stop_cells"] = integer(result->observation->missing.size());
        fields["certified_scan_candidates"] = integer(result->observation->candidates.size());
      }
      if (!result->admission_rejections.empty()) {
        auto reasons = object();
        for (const auto &[reason, count] : result->admission_rejections)
          reasons[reason] = integer(count);
        fields["admission_rejections"] = reasons;
      }
      fields["plan_latency_s"] = std::max(0.0, (ns() - plan_submitted_ns_) * 1e-9);
      fields["plan_profile"] = plan_profile_json(*result);
      event("explore_plan_unavailable", fields);
      if (result->failure == PlanningFailure::NoLocalCandidate &&
          !explore_global_search_) {
        explore_global_search_ = true;
        explore_plan_stamp_ = 0;
        explore_wait_ =
            "no local view; retrying the full permitted known-free component";
        return;
      }
      // stage4-r57: when there is no plan at all, a bounded known-free step
      // toward the nearest surface frontier is a safer recovery than returning
      // or re-scanning. It is still the R54 replan-at-station policy; it only
      // changes where the next plan starts if the current cell is a dead end.
      if (!result->frontier && explore_viewpoints_selected_ == 0 &&
          result->failure != PlanningFailure::FrontierExhausted &&
          result->failure != PlanningFailure::ReturnReserveLow &&
          try_explore_frontier_anchor(*result))
        return;
      // stage4-r54 control: restore the R42 behaviour. A failed plan is
      // retried at the same station; only the station/global deadline may
      // return. Do not re-enter HOVER_SCAN on the first failure: r42 recovered
      // from plan rejections by replanning in place, while r53's re-probe
      // replaced that with a ~70 s rescan and never selected a viewpoint.
      if (result->failure == PlanningFailure::FrontierExhausted)
        enter_return("local task ROI has no remaining unknown voxels");
      else if ((result->failure == PlanningFailure::RoiNotReachable ||
                result->failure == PlanningFailure::RoiUnknownRemaining) &&
               !explore_widened_search_ && !result->detail.empty() &&
               result->detail.find("budget_rejections=0") != std::string::npos) {
        // Fronts remain but all bounded candidates were blocked by unknown
        // envelopes: widen the search once instead of returning immediately.
        explore_widened_search_ = true;
        explore_global_search_ = true;
        explore_plan_stamp_ = 0;
        explore_wait_ = "ROI candidate cap reached; widening the search";
        auto widen = object();
        widen["reason"] = result->detail;
        event("explore_search_widened", widen);
        return;
      } else if (result->failure == PlanningFailure::RoiNotReachable ||
                 result->failure == PlanningFailure::RoiUnknownRemaining)
        request_return(std::string(planning_failure_name(result->failure)) +
                       ": local task ROI remains incomplete; " + result->detail, true);
      else if (result->failure == PlanningFailure::ReturnReserveLow)
        enter_return("no feasible observation with return reserve");
      else if (result->failure == PlanningFailure::NoLocalCandidate &&
               explore_global_search_)
        request_return("NO_LOCAL_CANDIDATE: bounded view policy found no "
                       "executable observation; map is not declared complete", true);
      return;
    }
    const auto &plan = *result->frontier;
    if (result->probe_leg) {
      const auto &probe = result->probe_leg->step;
      const double needed = probe.probe.plan->duration_s +
                            probe.backup.plan->duration_s + c.reserve_s;
      std::string evidence_error;
      if (!probe.prediction ||
          !probe_plan_evidence_valid(*probe.probe.plan, *probe.prediction,
                                     probe.config, ns(),
                                     probe.evidence_horizon_s,
                                     &evidence_error) ||
          !std::isfinite(needed) || remaining < needed ||
          !probe.backup.plan->route.front().allFinite()) {
        ++rejected_plan_results_;
        explore_wait_ = "probe frontier rejected at adoption: " +
                        (evidence_error.empty() ? std::string("budget")
                                                : evidence_error);
        explore_plan_stamp_ = 0;
        return;
      }
      const Path route{*position_, probe.probe.plan->route.back()};
      if (route.size() < 2 || (route.back() - *position_).norm() <= 1e-6) {
        ++rejected_plan_results_;
        explore_wait_ = "probe frontier has an empty local step";
        explore_plan_stamp_ = 0;
        return;
      }
      waypoints_ = {route.back()};
      waypoint_ = 0;
      route_origin_ = probe.probe.plan->route.front();
      explore_yaw_ = plan.goal_yaw_rad;
      explore_goal_ = plan.goal_xyz;
      selected_region_id_ = plan.selected_region_id;
      motion_brake_requested_ = false;
      committed_leg_ = CommittedLegEvidence{
          probe.probe.plan->route,
          probe.probe.plan->route.front(),
          true,
          probe.prediction,
          probe.config,
          probe.evidence_expires_ns,
          probe.map_epoch,
          probe.map_revision,
          probe.backup_route,
          probe.backup_stop,
          probe.predicted_keys,
          probe.tolerated_keys};
      explore_probe_leg_ = probe;
      explore_probe_target_ = probe.probe.plan->route.back();
      explore_probe_yaw_ = probe.probe.plan->goal_yaw_rad;
      explore_probe_built_ns_ = ns();
      explore_force_probe_ = false;
      ++explore_viewpoints_selected_;
      publish_path();
      auto fields = object();
      fields["first_goal_enu_m"] = vector_json(waypoints_.front(), 6);
      fields["view_goal_enu_m"] = vector_json(plan.goal_xyz, 6);
      fields["probe"] = true;
      fields["predicted_cells"] = integer(int64_t(probe.predicted_keys.size()));
      fields["tolerated_cells"] = integer(int64_t(probe.tolerated_keys.size()));
      fields["evidence_horizon_s"] = number(probe.evidence_horizon_s, 3);
      fields["backup_stop_enu_m"] = vector_json(probe.backup_stop, 6);
      event("explore_viewpoint_selected", fields);
      return;
    }
    auto from_current = [&](const Path &route) {
      Path path{*position_};
      if (route.size() > 1)
        path.insert(path.end(), route.begin() + 1, route.end());
      return path;
    };
    auto full = from_current(plan.full_path_xyz);
    const auto outbound = c.path_time_s(full, yaw_, plan.goal_yaw_rad, false);
    const auto returning = c.path_time_s(
        plan.return_path_xyz, plan.goal_yaw_rad, plan.goal_yaw_rad, true);
    const bool robust = airborne_admission_enabled();
    const double out = outbound ? std::max(*outbound + c.viewpoint_dwell_s,
                                         robust ? plan.outbound_time_s : 0.) : inf;
    const double back = returning ? std::max(*returning, robust ? plan.return_time_s : 0.) : inf;
    const double needed = out + back + c.reserve_s;
    if (plan.roi_mode == TaskRoiMode::Access) {
      const auto local = local_segment(full, c.max_local_path_m);
      const auto local_time = c.path_time_s(local, yaw_, plan.goal_yaw_rad, false);
      if (!local_time || *local_time + c.viewpoint_dwell_s >
              d("roi_access_max_duration_s") - roi_access_elapsed_s_) {
        ++rejected_plan_results_;
        explore_failure_ = PlanningFailure::RoiNotReachable;
        request_return("ROI_ACCESS_BUDGET_EXHAUSTED: next safe local leg cannot fit", false);
        return;
      }
    }
    double predicted_variance = xy_variance_;
    const double growth =
        std::max(0.0, d("explore_localization_variance_growth_m2_per_m"));
    for (const auto &point : full)
      predicted_variance =
          std::max(predicted_variance,
                   xy_variance_ + growth * (point - *position_).norm());
    for (const auto &point : plan.return_path_xyz)
      predicted_variance =
          std::max(predicted_variance,
                   xy_variance_ + growth * (point - *position_).norm());
    if (predicted_variance > c.max_position_variance_m2) {
      ++rejected_plan_results_;
      explore_failure_ = PlanningFailure::LocalizationPoor;
      explore_plan_stamp_ = 0;
      waypoints_.clear();
      explore_wait_ = "latest go/return localization quality exceeds limit";
      return;
    }
    if (plan.full_path_xyz.size() < 2 || plan.return_path_xyz.empty() ||
        remaining < needed ||
        !path_is_known_free(planning_domain_map(), full, c) ||
        !path_is_known_free(planning_domain_map(), plan.return_path_xyz, c)) {
      ++rejected_plan_results_;
      waypoints_.clear();
      explore_plan_stamp_ = 0;
      explore_failure_ = remaining < needed ? PlanningFailure::ReturnReserveLow
                                            : PlanningFailure::Blocked;
      explore_wait_ =
          "latest go/return corridor or observation time budget changed";
      return;
    }
    if (result->revision != maps_.observation_revision)
      ++reused_plan_results_;
    explore_yaw_ = plan.goal_yaw_rad;
    rolling_explore_route_.reset();
    const auto &opening = result->rolling_departure;
    auto onward = c.rolling_continuation && opening
        ? split_at_route_point(plan.continuation_path_xyz, plan.step_xyz) : std::nullopt;
    if (onward && onward->suffix.size() > 1 && !plan.return_path_xyz.empty() &&
        (opening->goal - *position_).norm() <= c.max_local_path_m +
            d("motion_tracking_position_tolerance_m")) {
      RollingExploreRoute route;
      route.onward = std::move(onward->suffix);
      route.return_path = plan.return_path_xyz;
      // The planner may certify a shorter first stop on the way to its
      // local endpoint. Re-check that connector with the first successor.
      if ((route.onward.front() - opening->goal).norm() > 1e-6)
        route.onward.insert(route.onward.begin(), opening->goal);
      if ((route.return_path.front() - opening->goal).norm() > 1e-6)
        route.return_path.insert(route.return_path.begin(), opening->goal);
      route.command_goal = opening->goal;
      route.command_yaw = opening->yaw_rad;
      route.command_duration_scale = opening->duration_scale;
      explore_yaw_ = opening->yaw_rad;
      if (set_local_route({*position_, opening->goal},
                          (*position_ - opening->goal).norm())) {
        rolling_explore_route_ = std::move(route);
        auto fields = object();
        fields["first_goal_enu_m"] = vector_json(waypoints_.back(), 6);
        fields["view_goal_enu_m"] = vector_json(plan.goal_xyz, 6);
        event("explore_rolling_route_ready", fields);
      }
    }
    if (!rolling_explore_route_ && !set_local_route(full, c.max_local_path_m)) {
      ++rejected_plan_results_;
      explore_failure_ = PlanningFailure::Blocked;
      explore_plan_stamp_ = 0;
      stop_motion(explore_wait_);
      auto fields = object();
      fields["reason"] = explore_wait_;
      event("explore_motion_unavailable", fields);
      return;
    }
    // A route was just adopted; a leftover settle brake would silently keep
    // the executor in HOLD and the mission would wait forever for the leg.
    motion_brake_requested_ = false;
    selected_region_id_ = plan.selected_region_id;
    const TaskRoiMode previous_roi_mode = roi_mode_;
    set_roi_mode(plan.roi_mode);
    record_roi_count(plan.roi_unknown_remaining, result->task_roi_revision);
    if (previous_roi_mode != plan.roi_mode) {
      auto access = object();
      access["from"] = task_roi_mode_name(previous_roi_mode);
      access["to"] = task_roi_mode_name(plan.roi_mode);
      access["trigger"] = plan.roi_mode == TaskRoiMode::Access
                              ? (roi_access_trigger_.empty()
                                     ? "planner_fallback"
                                     : roi_access_trigger_)
                              : "plan_mode_changed";
      access["roi_unknown_remaining"] =
          integer(plan.roi_unknown_remaining);
      access["roi_access_elapsed_s"] = number(roi_access_elapsed_s_, 3);
      event(plan.roi_mode == TaskRoiMode::Access ? "roi_access_started"
                                                 : "roi_access_finished",
            access);
    }
    roi_access_trigger_.clear();
    if (plan.roi_mode == TaskRoiMode::Work) {
      roi_bottleneck_cells_.clear();
      roi_bottleneck_exclude_.clear();
    }
    explore_goal_ = plan.goal_xyz;
    explore_score_ = plan.score;
    explore_failure_ = PlanningFailure::None;
    explore_global_search_ = false;
    explore_wait_.clear();
    auto fields = object();
    fields["goal_enu"] = vector_json(plan.goal_xyz);
    fields["step_enu"] = vector_json(plan.step_xyz);
    fields["frontier_key"] = key_json(plan.frontier_key);
    fields["visible_unknown_voxels"] = plan.visible_unknown_count;
    fields["roi_mode"] = task_roi_mode_name(plan.roi_mode);
    fields["visible_roi_unknown_voxels"] = plan.visible_roi_unknown_count;
    fields["access_visible_unknown_voxels"] = plan.access_visible_unknown_count;
    fields["roi_unknown_remaining"] = integer(plan.roi_unknown_remaining);
    fields["roi_access_cost_s"] = plan.roi_access_cost_s;
    fields["surface_gain"] = plan.surface_gain;
    fields["outbound_time_s"] = out;
    fields["return_time_s"] = back;
    fields["rotation_time_s"] = plan.rotation_time_s;
    fields["observation_time_s"] = plan.observation_time_s;
    fields["return_margin_s"] = remaining - needed;
    fields["clearance_m"] = plan.clearance_m;
    fields["score"] = plan.score;
    fields["localization_variance_m2"] = plan.localization_variance_m2;
    fields["reused_after_distant_change"] =
        result->revision != maps_.observation_revision;
    fields["plan_latency_s"] = std::max(0.0, (ns() - plan_submitted_ns_) * 1e-9);
    fields["plan_profile"] = plan_profile_json(*result);
    ++explore_viewpoints_selected_;
    event("explore_viewpoint_selected", fields);
    return;
  }
  const bool changed = maps_.observation_revision != explore_revision_,
             elapsed =
                 age(explore_plan_stamp_) >= d("explore_min_replan_interval_s");
  if (!waypoints_.empty() && (!changed || !elapsed))
    return;
  if (!elapsed && explore_plan_stamp_ && !blocked)
    return;
  explore_plan_stamp_ = ns();
  explore_wait_ = "planning next safe frontier viewpoint";
  submit_plan(Phase::Explore);
}
bool OffboardMissionNode::try_probe_backup() {
  if (phase_ != Phase::Explore || !probe_backup_pending_ || !position_ ||
      !motion_ || probe_backup_attempts_ >= 2 || !motion_stopped() ||
      !map_fresh())
    return false;
  ++probe_backup_attempts_;
  const auto &pending = *probe_backup_pending_;
  MotionPlanResult backup;
  if (pending.probe.plan &&
      (*position_ - pending.probe.plan->route.back()).norm() <=
          d("target_acceptance_m")) {
    backup = pending.backup;
  } else {
    auto domain = motion_domain();
    auto limits = motion_limits();
    limits.robust_airborne_admission = true;
    backup = build_core_stop_plan(
        domain, motion_state(), {*position_, pending.backup_stop},
        pending.probe.plan ? pending.probe.plan->goal_yaw_rad : yaw_, limits);
  }
  auto fields = object();
  fields["built"] = backup.plan.has_value();
  fields["reason"] = backup.reason;
  fields["backup_stop_enu_m"] = vector_json(pending.backup_stop, 6);
  event("explore_probe_backup_dispatched", fields);
  if (!backup.plan || backup.plan->route.size() < 2) {
    probe_backup_pending_.reset();
    return false;
  }
  waypoints_.assign(backup.plan->route.begin() + 1, backup.plan->route.end());
  waypoint_ = 0;
  route_origin_ = backup.plan->route.front();
  explore_probe_leg_.reset();
  committed_leg_.reset();
  probe_backup_pending_.reset();
  motion_brake_requested_ = false;
  explore_wait_.clear();
  publish_path();
  return true;
}

bool OffboardMissionNode::try_return_retreat() {
  // The recovery budget belongs to RETURN: a retreat exists to recover a
  // return, never to extend a stale station in EXPLORE or TARGET.
  if (phase_ != Phase::Return || !position_ || return_retreat_active_ ||
      return_retreat_attempts_ >= kReturnRecoveryBudget)
    return false;
  // Health must have recovered: a retreat leg is only certified against the
  // current map, so spending the last budget on a stale map cannot recover
  // the return. The admission window (30 s) has already elapsed when this is
  // reached from a deadline fallback (GLOSSARY: return recovery budget).
  if (!map_fresh())
    return false;
  // Validate with the executor's own admission (stage4-r7): with envelope
  // admission on, the runtime re-proves the leg through prepare_airborne_leg
  // under robust limits, which add the terminal interval and input-age margin.
  // A non-robust proof here passed a leg the executor then rejected.
  auto limits = motion_limits();
  limits.robust_airborne_admission = airborne_admission_enabled();
  const auto domain = motion_domain();
  // Prove with the runtime's own uncertainty budget (stage4-r9): the mission's
  // raw covariance certified a retreat the executor re-proved with its
  // conservative observed/accepted sigma floors and rejected as
  // UNKNOWN_MOTION_ENVELOPE. plan_known_free_path and the planning seam use the
  // same read-only budget for exactly this reason.
  const auto current_state = motion_state();
  const auto state = motion_
      ? motion_->planning_state(current_state, uint64_t(mission_started_))
      : current_state;
  const double minimum_leg = limits.robust_airborne_admission && domain.map
      ? d("target_acceptance_m") + domain.map->resolution : 0.;
  const double tolerance = return_retreat_tolerance();
  for (auto it = proven_stops_.rbegin(); it != proven_stops_.rend(); ++it) {
    if ((it->first - *position_).norm() <= tolerance)
      continue;
    // A stop whose retreat leg the executor already rejected is not retried:
    // the same proof would be rejected again and only spends the budget.
    if (return_retreat_stop_rejected(it->first))
      continue;
    auto retreat = limits.robust_airborne_admission
        ? prepare_airborne_leg(domain, state, it->first, it->second, limits,
                               minimum_leg, {}, build_motion_plan_nominal)
        : build_motion_plan(domain, state, {*position_, it->first}, it->second,
                            limits);
    if (!retreat.plan || retreat.plan->route.size() < 2)
      continue;
    // A shortened leg ends short of the stop; the retreat target is the end
    // that was actually proved, so completion is judged against it.
    const Vec3 target = retreat.plan->route.back();
    if ((target - *position_).norm() <= tolerance)
      continue;
    // Do not start a retreat the return global deadline would stop mid-leg;
    // try a nearer proven stop instead.
    if (!return_retreat_fits_deadline(retreat.plan->duration_s))
      continue;
    ++return_retreat_attempts_;
    return_retreat_active_ = true;
    return_retreat_target_ = target;
    return_retreat_proven_stop_ = it->first;
    return_retreat_yaw_ = retreat.plan->goal_yaw_rad;
    waypoints_.assign(retreat.plan->route.begin() + 1, retreat.plan->route.end());
    waypoint_ = 0;
    publish_path();
    return_plan_stamp_ = 0;
    // The retreat is a new leg, but its admission window opens when that leg
    // stops (finish_airborne_leg). Nothing here may reset the monotonic return
    // global deadline.
    auto p = object();
    p["target_enu_m"] = vector_json(target, 6);
    p["proven_stop_enu_m"] = vector_json(it->first, 6);
    p["shortened"] = (target - it->first).norm() > 1e-6;
    p["attempt"] = integer(return_retreat_attempts_);
    p["duration_s"] = number(retreat.plan->duration_s, 3);
    if (return_deadline_ns_)
      p["deadline_remaining_s"] = number((return_deadline_ns_ - ns()) * 1e-9, 3);
    event("return_retreat_started", p);
    return true;
  }
  return false;
}
double OffboardMissionNode::return_retreat_tolerance() const {
  return std::max(.15, d("target_acceptance_m"));
}
bool OffboardMissionNode::return_retreat_fits_deadline(double duration_s) const {
  // Without a global deadline the flight-time budget bounds the return.
  if (!return_deadline_ns_)
    return true;
  if (!std::isfinite(duration_s) || duration_s < 0)
    return false;
  const double needed = duration_s + kReturnRetreatDeadlineMarginS;
  return ns() + int64_t(std::ceil(needed * 1e9)) < return_deadline_ns_;
}
bool OffboardMissionNode::return_retreat_stop_rejected(const Vec3 &proven_stop) const {
  const double tolerance = return_retreat_tolerance();
  for (const auto &rejected : return_retreat_rejected_stops_)
    if ((rejected - proven_stop).norm() <= tolerance)
      return true;
  return false;
}

bool OffboardMissionNode::corridor_path_authorized(const Path &path) const {
  if (!return_corridor_ || path.size() < 2)
    return false;
  const auto &map = maps_.map;
  const double resolution = map.resolution;
  if (!(resolution > 0))
    return false;
  // A rolling splice can leave the recorded boxes slightly behind the flown
  // polyline; accept unknown cells within the body footprint of the corridor
  // route as well (the aircraft physically swept that space).
  const auto limits = motion_limits();
  const double corridor_radius = limits.body_radius_m + limits.map_margin_m +
                                 limits.nominal_sweep_margin_m + resolution;
  const auto near_corridor = [&](const Vec3 &p) {
    const auto &route = return_corridor_->route;
    for (size_t i = 1; i < route.size(); ++i) {
      const Vec3 a = route[i - 1], d = route[i] - route[i - 1];
      const double squared = d.squaredNorm();
      const double u = squared > 1e-12
                           ? std::clamp((p - a).dot(d) / squared, 0., 1.)
                           : 0.;
      if ((p - (a + u * d)).norm() <= corridor_radius)
        return true;
    }
    return false;
  };
  const double sample_step = resolution * .25;
  for (size_t j = 1; j < path.size(); ++j) {
    const Vec3 delta = path[j] - path[j - 1];
    const double length = delta.norm();
    if (!std::isfinite(length))
      return false;
    const int steps = std::max(1, int(std::ceil(length / sample_step)));
    for (int s = 0; s <= steps; ++s) {
      const Vec3 p = path[j - 1] + delta * (double(s) / double(steps));
      const Key k = key(p, resolution);
      // Occupied evidence vetoes everywhere, including inside the corridor.
      if (map.occupied.count(k))
        return false;
      if (map.free.count(k) && inside(k, map.bounds))
        continue;
      // Unknown: admissible only inside a recorded nominal swept box, or
      // within the body footprint of the flown corridor polyline. The executor
      // applies the box test to the whole body sweep.
      const Vec3 cell_min =
          Vec3(double(k[0]), double(k[1]), double(k[2])) * resolution;
      if (return_corridor_->contains(cell_min,
                                     cell_min + Vec3::Constant(resolution)))
        continue;
      if (near_corridor(cell_min + Vec3::Constant(resolution * .5)))
        continue;
      return false;
    }
  }
  return true;
}

Path OffboardMissionNode::corridor_return_path(std::string *reason) const {
  const auto fail = [&](const char *why) {
    if (reason)
      *reason = why;
    return Path{};
  };
  // stage4-r64: reverse the executed EXPLORE route and follow it home. The
  // returned path is only the route; the executor's RETURN certificate
  // supplies the nominal swept envelope and the corridor unknown exemption.
  if (!return_corridor_ || return_corridor_->route.size() < 2 || !position_)
    return fail("RETURN_CORRIDOR_EMPTY");
  Path reversed(return_corridor_->route.rbegin(),
                return_corridor_->route.rend());
  // Project the current position onto the reversed polyline and keep only the
  // suffix ahead of that projection. The previous implementation connected to
  // reversed.front() every time: once the vehicle moved past that endpoint
  // toward reversed[1], the next replan pulled it back to the endpoint, then
  // the following replan sent it out again (stage4-r67/r69: the return leg
  // oscillated around the last outbound point until the deadline).
  size_t segment = 0;
  double best = inf;
  for (size_t i = 0; i + 1 < reversed.size(); ++i) {
    const Vec3 a = reversed[i], b = reversed[i + 1], d = b - a;
    const double squared = d.squaredNorm();
    const double u = squared > 1e-12
                         ? std::clamp((*position_ - a).dot(d) / squared, 0., 1.)
                         : 0.;
    const double distance = (*position_ - (a + u * d)).norm();
    if (distance < best) {
      best = distance;
      segment = i;
    }
  }
  Path tail;
  for (size_t i = segment + 1; i < reversed.size(); ++i)
    tail.push_back(reversed[i]);
  if (tail.empty())
    return fail("RETURN_CORRIDOR_TAIL_EMPTY");
  Path path{*position_};
  if ((path.front() - tail.front()).norm() <= d("target_acceptance_m")) {
    path.insert(path.end(), tail.begin(), tail.end());
  } else {
    // stage4-r88: validate with the same corridor exemption the executor uses.
    // The vehicle normally stops on the executed corridor, so the direct
    // segment to the next corridor point is covered by a recorded nominal
    // swept box. Keep that cheap check first: an unconditional A* took over two
    // seconds on the mission thread and starved the ROS callbacks enough to
    // fault RETURN on stale navigation/PX4 status (stage4-r65). If the direct
    // segment is not covered, let the asynchronous return planner look for a
    // strict known-free route instead of blocking this thread.
    const Path direct{*position_, tail.front()};
    if (!corridor_path_authorized(direct))
      return fail("RETURN_CORRIDOR_CONNECTOR_BLOCKED");
    path.insert(path.end(), tail.begin(), tail.end());
  }
  if (path.size() < 2 || !corridor_path_authorized(path))
    return fail("RETURN_CORRIDOR_PATH_BLOCKED");
  return path;
}

void OffboardMissionNode::prepare_return() {
  if (!position_ || !return_goal_)
    return;
  if (return_retreat_active_) {
    if (motion_stopped() && return_retreat_target_ &&
        (*return_retreat_target_ - *position_).norm() <=
            return_retreat_tolerance()) {
      return_retreat_active_ = false;
      return_retreat_target_.reset();
      return_retreat_proven_stop_.reset();
      waypoints_.clear();
      waypoint_ = 0;
      return_plan_stamp_ = 0;
      event("return_retreat_complete");
      if (return_retreat_to_column_) {
        // Fallback landing leg (GLOSSARY): the leg ends inside the confirmed
        // takeoff column, the only ground area whose descent was surveyed.
        return_retreat_to_column_ = false;
        if (inside_confirmed_column_for_landing()) {
          auto p = object();
          p["reason"] = "fallback landing leg reached the confirmed takeoff column";
          if (position_)
            p["position_enu_m"] = vector_json(*position_, 6);
          event("return_column_landing", p);
          enter_landing("no certified return; fallback landing leg inside confirmed takeoff column");
          return;
        }
      }
    } else if (motion_stopped() && waypoint_ >= waypoints_.size()) {
      // Stopped with no retreat route left but away from its target: the
      // retreat cannot finish by waiting (stage4-r7 hung here). Release it
      // and fall through to normal return replanning.
      abandon_return_retreat("retreat route ended away from its target");
    } else {
      return;
    }
  }
  if (reached(*return_goal_) && motion_stopped()) {
    // Require a short verified stop at the return target before landing: the
    // stop is part of the return evidence and must not collapse into the same
    // tick as the landing command.
    if (!return_stopped_since_)
      return_stopped_since_ = steady_ns();
    if ((steady_ns() - return_stopped_since_) * 1e-9 >=
        d("return_stop_dwell_s")) {
      enter_landing(return_reason_.empty() ? "return home complete"
                                           : return_reason_);
    }
    return;
  }
  return_stopped_since_ = 0;
  if (!map_fresh()) {
    waypoints_.clear();
    explore_wait_ = "waiting for fresh 3D map to return";
    note_airborne_blockage();
    return;
  }
  if (!waypoints_.empty() && !remaining_path_safe()) {
    waypoints_.clear();
    auto p = object();
    p["map_revision"] = integer(maps_.revision);
    event("return_path_blocked", p);
  }
  if (!motion_stopped()) {
    if (waypoints_.empty())
      stop_motion("return replanning");
    return;
  }
  if (planning_) {
    auto result = planner_.take();
    if (!result) {
      if (waypoints_.empty())
        explore_wait_ = "planning known-free 3D return path";
      return;
    }
    planning_ = false;
    if (result->phase != phase_)
      return;
    const int64_t domain_revision_before = navigation_domain_revision_;
    const int64_t roi_revision_before = task_roi_revision_;
    (void)planning_map();
    (void)task_roi();
    if (result->map_epoch != maps_.map_epoch ||
        result->navigation_domain_revision != navigation_domain_revision_ ||
        result->task_roi_revision != task_roi_revision_) {
      ++rejected_plan_results_;
      auto stale = object();
      stale["result_map_epoch"] = integer(result->map_epoch);
      stale["current_map_epoch"] = integer(maps_.map_epoch);
      stale["result_domain_revision"] =
          integer(result->navigation_domain_revision);
      stale["domain_revision_before"] = integer(domain_revision_before);
      stale["current_domain_revision"] = integer(navigation_domain_revision_);
      stale["result_roi_revision"] = integer(result->task_roi_revision);
      stale["roi_revision_before"] = integer(roi_revision_before);
      stale["current_roi_revision"] = integer(task_roi_revision_);
      event("return_plan_stale", stale);
      return_plan_stamp_ = 0;
      return;
    }
    return_revision_ = maps_.observation_revision;
    // stage4-r64: prefer the executed outbound route reversed to home. The
    // planner's path is only a fallback when the corridor is unusable.
    const size_t planner_path_points = result->path.size();
    auto corridor_path = corridor_return_path();
    const size_t corridor_path_points = corridor_path.size();
    if (!corridor_path.empty())
      result->path = std::move(corridor_path);
    auto choice = object();
    choice["planner_path_points"] = integer(int64_t(planner_path_points));
    choice["corridor_path_points"] = integer(int64_t(corridor_path_points));
    choice["final_path_points"] = integer(int64_t(result->path.size()));
    event("return_route_choice", choice);
    Path check{*position_};
    if (!result->path.empty())
      check.insert(check.end(), result->path.begin() + 1, result->path.end());
    if (result->path.empty() ||
        (!path_is_known_free(planning_domain_map(), check, config()) &&
         !corridor_path_authorized(check))) {
      if (begin_airborne_observation(*result))
        return;
      note_airborne_blockage();
      // Bounded strict retreat: no fully certified return route from here.
      if (try_return_retreat())
        return;
      waypoints_.clear();
      explore_wait_ = "no known-free 3D return path; holding";
      if (result->revision != maps_.observation_revision)
        return_plan_stamp_ = 0;
      auto p = object();
      p["map_revision"] = integer(maps_.revision);
      p["plan_profile"] = plan_profile_json(*result);
      event("return_path_unavailable", p);
      return;
    }
    if (!set_local_route(result->path, config().max_local_path_m)) {
      ++rejected_plan_results_;
      return_plan_stamp_ = 0;
      stop_motion(explore_wait_);
      auto fields = object();
      fields["reason"] = explore_wait_;
      event("return_motion_unavailable", fields);
      return;
    }
    explore_wait_.clear();
    auto ready = object();
    ready["path_points"] = integer(int64_t(result->path.size()));
    ready["waypoints"] = integer(int64_t(waypoints_.size()));
    if (!waypoints_.empty())
      ready["first_goal_enu_m"] = vector_json(waypoints_.front(), 6);
    double path_length = 0.;
    for (size_t i = 1; i < result->path.size(); ++i)
      path_length += (result->path[i] - result->path[i - 1]).norm();
    ready["path_length_m"] = number(path_length, 3);
    event("return_route_ready", ready);
    return;
  }
  if (!waypoints_.empty() && maps_.observation_revision == return_revision_)
    return;
  if (age(return_plan_stamp_) < d("explore_min_replan_interval_s"))
    return;
  // stage4-r88: prefer the executed outbound corridor. It is the route actually
  // flown, the executor authorizes unknown cells inside its recorded nominal
  // swept boxes (occupied still vetoes), and adopting it here avoids the strict
  // return planner job (14 s on the 682k-voxel map), which blocked the mission
  // thread long enough to starve navigation and fault RETURN.
  {
    std::string corridor_reason;
    auto corridor = corridor_return_path(&corridor_reason);
    // The corridor ends at the first executed leg's start, which can sit a few
    // decimetres off the return target. Finish exactly at home_air so the
    // verified stop lands inside the acceptance window (R91 stopped 0.43 m out
    // and the acceptance saw only a 0.03 s stop). The final segment stays
    // inside the confirmed takeoff column.
    if (corridor.size() >= 2 && return_goal_ &&
        (corridor.back() - *return_goal_).norm() > .1 &&
        (corridor.back().head<2>() - return_goal_->head<2>()).norm() <=
            d("takeoff_region_radius_m")) {
      corridor.push_back(*return_goal_);
    }
    if (corridor.size() >= 2) {
      // R92: re-issuing a corridor leg that already ends at the measured
      // position keeps restarting the hover, so the verified 0.3 s stop at the
      // return target never completes (0.232 s observed). Hold here instead and
      // let the reached+stopped dwell branch above fire.
      if ((corridor.back() - *position_).norm() <=
          d("target_acceptance_m") * .5) {
        if (!motion_brake_requested_)
          stop_motion("return target reached");
        return;
      }
      return_plan_stamp_ = ns();
      if (set_local_route(corridor, config().max_local_path_m)) {
        return_revision_ = maps_.observation_revision;
        explore_wait_.clear();
        auto ready = object();
        ready["path_points"] = integer(int64_t(corridor.size()));
        ready["waypoints"] = integer(int64_t(waypoints_.size()));
        if (!waypoints_.empty())
          ready["first_goal_enu_m"] = vector_json(waypoints_.front(), 6);
        event("return_corridor_ready", ready);
        return;
      }
      corridor_reason = "RETURN_CORRIDOR_LOCAL_ROUTE";
    }
    auto miss = object();
    miss["reason"] = corridor_reason;
    miss["corridor_points"] = integer(
        return_corridor_ ? int64_t(return_corridor_->route.size()) : 0);
    miss["corridor_boxes"] = integer(
        return_corridor_ ? int64_t(return_corridor_->boxes.size()) : 0);
    if (position_)
      miss["position_enu_m"] = vector_json(*position_, 6);
    event("return_corridor_unavailable", miss);
  }
  return_plan_stamp_ = ns();
  submit_plan(Phase::Return);
  if (waypoints_.empty())
    explore_wait_ = "planning known-free 3D return path";
}
void OffboardMissionNode::prepare_target() {
  if (phase_ != Phase::Target)
    return;
  const auto coverage = inspection_.coverage_report();
  if (coverage.complete &&
      inspection_classified_revision_ == inspection_.model_revision() &&
      coverage.required_area_m2 >= d("inspection_min_modeled_area_m2")) {
    finish_inspection("qualified coverage threshold reached");
    return;
  }
  if (!map_fresh()) {
    waypoints_.clear();
    stop_motion("inspection map stale");
    return;
  }
  if (photo_pending_)
    return;
  if (!waypoints_.empty() && !remaining_path_safe()) {
    waypoints_.clear();
    inspection_view_.reset();
    stop_motion("inspection path changed");
  }
  if (!motion_stopped())
    return;
  if (planning_) {
    auto result = planner_.take();
    if (!result)
      return;
    planning_ = false;
    if (result->phase != phase_)
      return;
    (void)planning_map();
    (void)task_roi();
    if (result->map_epoch != maps_.map_epoch ||
        result->camera_revision != camera_revision_ ||
        result->navigation_domain_revision != navigation_domain_revision_ ||
        result->task_roi_revision != task_roi_revision_)
      return;
    if (result->inspection_model_revision != inspection_.model_revision()) {
      target_plan_stamp_ = 0;
      return;
    }
    if (result->inspection_views.empty() &&
        (begin_airborne_approach(*result) || begin_airborne_observation(*result)))
      return;
    inspection_.classify_views(result->inspection_classification_views);
    inspection_classified_revision_ = inspection_.model_revision();
    if (result->inspection_views.empty()) {
      if (result->revision != maps_.observation_revision) {
        target_plan_stamp_ = 0;
        return;
      }
      finish_inspection(
          "no remaining reachable surface view with return reserve");
      return;
    }
    for (const auto &view : result->inspection_views) {
      if (inspection_.uncovered_area(view.visible_patch_ids) <= 0 ||
          (!attempted_inspection_views_.count(view.view_id) &&
           attempted_inspection_views_.size() >=
               size_t(i("inspection_max_viewpoints"))))
        continue;
      auto current = config();
      auto go = current.path_time_s(view.path, yaw_, view.yaw_rad, false);
      auto back = current.path_time_s(view.return_path, view.yaw_rad,
                                      view.yaw_rad, true);
      double outbound_s = go.value_or(inf), return_s = back.value_or(inf);
      if (airborne_admission_enabled()) {
        const auto evidence = result->inspection_route_evidence.find(view.view_id);
        if (evidence == result->inspection_route_evidence.end() ||
            !admission_evidence_still_valid(result->revision, evidence->second.outbound_footprint) ||
            !admission_evidence_still_valid(result->revision, evidence->second.return_footprint))
          continue;
        outbound_s = std::max(outbound_s, evidence->second.outbound_s);
        return_s = std::max(return_s, evidence->second.return_s);
      }
      if (outbound_s + return_s + current.reserve_s +
                  d("inspection_capture_timeout_s") *
                      i("inspection_max_view_attempts") >
              remaining_flight())
        continue;
      if (!inspection_.view_available(view.view_id) ||
          !path_is_known_free(planning_domain_map(), view.path, config()) ||
          !path_is_known_free(planning_domain_map(), view.return_path,
                              config()))
        continue;
      if (airborne_admission_enabled()) {
        if (!set_local_route(view.path, current.max_local_path_m)) {
          if (!reached(view.position))
            continue;
          waypoints_ = {view.position};
        }
        admission_approach_ = (waypoints_.back() - view.position).norm() > 1e-6;
      } else {
        auto checked = build_motion_plan(motion_domain(), motion_state(), view.path,
                                         view.yaw_rad, motion_limits());
        if (!checked.plan)
          continue;
        route_origin_ = *position_;
        waypoints_.assign(checked.plan->route.begin() + 1, checked.plan->route.end());
        if (waypoints_.empty())
          waypoints_.push_back(view.position);
      }
      if (!admission_approach_)
        attempted_inspection_views_.insert(view.view_id);
      inspection_view_ = view;
      goal_ids_.clear();
      goal_ids_[waypoints_.size() - 1] = view.view_id;
      waypoint_ = 0;
      inspection_aligned_since_ = 0;
      target_revision_ = maps_.observation_revision;
      publish_path();
      return;
    }
    finish_inspection("remaining inspection candidates blocked, exhausted or "
                      "below return budget");
    return;
  }
  if (!waypoints_.empty())
    return;
  if (age(target_plan_stamp_) < d("replan_interval_s"))
    return;
  target_plan_stamp_ = ns();
  submit_plan(Phase::Target);
}
std::pair<Path, std::vector<int>> OffboardMissionNode::remaining_goals() const {
  Path goals;
  std::vector<int> ids;
  if (waypoints_.empty()) {
    for (size_t j = 0; j < navigation_goals_.size(); ++j)
      if (!captured_.count(navigation_ids_[j])) {
        goals.push_back(navigation_goals_[j]);
        ids.push_back(navigation_ids_[j]);
      }
  } else {
    for (const auto &[index, id] : goal_ids_)
      if (index >= waypoint_ && index < waypoints_.size() &&
          !captured_.count(id)) {
        goals.push_back(waypoints_[index]);
        ids.push_back(id);
      }
  }
  return {goals, ids};
}

bool OffboardMissionNode::airborne_admission_enabled() const {
  return b("motion_envelope_admission_enabled") &&
      (phase_ == Phase::Explore || phase_ == Phase::Target || phase_ == Phase::Return);
}

bool OffboardMissionNode::targeted_initial_scan_enabled() const {
  return phase_ == Phase::Scan && b("motion_envelope_admission_enabled") &&
      b("motion_targeted_initial_scan_enabled");
}

static void add_first_leg_geometry(JsonValue &fields, const PlanResult::Approach &depart) {
  if (!depart.first_leg_footprint)
    return;
  fields["first_leg_box_min"] = vector_json(depart.first_leg_footprint->minimum, 6);
  fields["first_leg_box_max"] = vector_json(depart.first_leg_footprint->maximum, 6);
}

static double admission_input_age_s(const MotionState &state, int64_t ros_now,
                                    int64_t steady_now) {
  return std::max(
      state.sample_stamp_ns > 0 && ros_now >= state.sample_stamp_ns
          ? double(ros_now - state.sample_stamp_ns) * 1e-9 : 0.,
      state.receipt_steady_ns > 0 && steady_now >= state.receipt_steady_ns
          ? double(steady_now - state.receipt_steady_ns) * 1e-9 : 0.);
}

static JsonValue initial_intent_fields(const PlanResult::Approach &depart, uint64_t generation) {
  auto fields = object();
  fields["intent"] = "first_leg";
  fields["goal_enu_m"] = vector_json(depart.goal, 6);
  fields["yaw_rad"] = number(depart.yaw_rad, 6);
  fields["reference_duration_scale"] = number(depart.duration_scale, 6);
  fields["generation"] = integer(generation);
  add_first_leg_geometry(fields, depart);
  return fields;
}

static std::optional<MotionSafetyBox> union_safety_boxes(
    const std::vector<MotionSafetyBox> &boxes) {
  if (boxes.empty())
    return std::nullopt;
  Vec3 lo = boxes.front().minimum, hi = boxes.front().maximum;
  for (const auto &box : boxes) {
    lo = lo.cwiseMin(box.minimum);
    hi = hi.cwiseMax(box.maximum);
  }
  MotionSafetyBox out;
  out.minimum = lo;
  out.maximum = hi;
  out.reference_minimum = lo;
  out.reference_maximum = hi;
  out.rounded = false;
  out.horizontal_radius_m = 0.;
  return out;
}

void OffboardMissionNode::record_probe_shadow(const PlanResult &result) {
  if (result.probe_shadow_reason.empty())
    return;
  auto fields = object();
  fields["reason"] = result.probe_shadow_reason;
  fields["candidate_passed"] = result.probe_shadow_candidate_passed;
  fields["predicted_cells"] = integer(result.probe_shadow_predicted_cells);
  fields["map_revision"] = integer(result.revision);
  event("probe_prediction_shadow", fields);
}

void OffboardMissionNode::reset_scan_ray_prediction() {
  scan_predictor_.cancel();
  scan_prediction_.reset();
  scan_prediction_targets_.clear();
  scan_prediction_stamp_ns_ = 0;
  scan_prediction_ray_revision_ = -1;
  scan_prediction_running_ = false;
}

Keys OffboardMissionNode::calibration_excluded() const {
  Keys out = calibration_reported_;
  out.insert(calibration_deferred_.begin(), calibration_deferred_.end());
  return out;
}

void OffboardMissionNode::update_scan_ray_prediction() {
  const auto pc = prediction_config();
  const bool calibration = b("prediction_calibration_log_enabled");
  const bool first_leg = b("first_leg_in_scan_prediction_enabled") &&
                         phase_ != Phase::Explore;
  if (pc.model != PredictionModel::RayKernel || !position_ || !map_fresh() ||
      !(first_leg || calibration))
    return;
  if (auto result = scan_predictor_.take()) {
    scan_prediction_running_ = false;
    if (result->calibration_exhausted)
      calibration_deferred_.clear();
    if (recent_ray_prediction(&result->snapshot, maps_.map_epoch, ns())) {
      auto fields = scan_prediction_fields(result->snapshot, pc.cell_threshold,
                                           b("prediction_calibration_log_enabled"));
      fields["queried_cells"] = integer(result->queried_cells);
      fields["processing_ms"] = number(result->processing_ms, 3);
      fields["rotating"] = result->rotating;
      fields["attitude_scan_active"] = result->attitude_scan_active;
      fields["tilt_rad"] = number(result->tilt_rad, 6);
      fields["coverage_fraction"] = number(scan_coverage_.fraction(), 6);
      fields["calibration_only"] = result->calibration_only;
      if (result->calibration_only) {
        fields["calibration_deferred_cells"] = integer(
            result->queried_keys.size() - std::min(result->queried_keys.size(),
                                                   result->snapshot.cells.size()));
        fields["calibration_reported_total"] = integer(
            calibration_reported_.size() + result->snapshot.cells.size());
      }
      event("scan_prediction", fields);
      if (result->calibration_only) {
        for (const auto &[k, cell] : result->snapshot.cells)
          calibration_reported_.insert(k);
        for (const auto &k : result->queried_keys)
          if (!result->snapshot.cells.count(k))
            calibration_deferred_.insert(k);
      } else {
        scan_prediction_ = std::move(result->snapshot);
      }
    }
  }
  const auto rays = maps_.ray_evidence();
  const auto now = steady_ns();
  if (scan_prediction_running_ || !rays ||
      rays->revision == scan_prediction_ray_revision_ ||
      now - scan_prediction_stamp_ns_ < 1000000000LL)
    return;
  const auto domain = motion_domain();
  if (!domain.map)
    return;
  scan_prediction_stamp_ns_ = now;
  scan_prediction_ray_revision_ = rays->revision;
  scan_prediction_running_ = true;
  // Prospective departure at the scan anchor. This reference is used only to
  // find which unknown cells a first leg would query while the aircraft turns.
  auto departure = motion_state();
  departure.position_enu = first_leg ? scan_anchor_.value_or(*position_) : *position_;
  departure.velocity_enu.setZero();
  departure.yaw_rate_radps = 0.;
  departure.healthy = motion_health_reason().empty();
  auto limits = motion_limits();
  limits.robust_airborne_admission = true;
  const double max_step = first_leg ? d("explore_local_path_length_m") : 0.;
  const auto station = departure.position_enu;
  const auto evaluation = ns();
  scan_predictor_.submit([domain, departure, limits, max_step,
                         targets = first_leg ? scan_prediction_targets_ : Keys{},
                         station, pc, calibration,
                         reported = calibration ? calibration_excluded() : Keys{},
                         rays, evaluation, rotating = rotating_,
                         attitude_scan_active = attitude_scan_active_,
                         tilt_rad = tilt(orientation_)](const auto &token) mutable {
    Cancel cancel = [token] { return token->load(); };
    const auto started = steady_ns();
    ScanRayResult result;
    result.rotating = rotating;
    result.attitude_scan_active = attitude_scan_active;
    result.tilt_rad = tilt_rad;
    try {
      if (targets.empty() && max_step > 0.) {
        const auto candidates = first_leg_candidates(
            station, *domain.map, departure.yaw_rad, 8, {std::min(max_step, 2.)});
        for (size_t j = 0; j < std::min<size_t>(candidates.size(), 4); ++j) {
          const auto check = build_motion_plan(domain, departure, {candidates[j].goal},
                                               departure.yaw_rad, limits, cancel);
          if (check.blockage && check.blockage->unknown_only) {
            const auto &keys = check.blockage->unknown_keys;
            targets = Keys(keys.begin(), keys.end());
            break;
          }
        }
      }
      targets = nearby_failed_keys(targets, station, domain.map->resolution);
      // Calibration-only sample when no first leg needs prediction (e.g. the
      // declared region left nothing unknown on the path). Logged, not used.
      if (targets.empty() && calibration) {
        targets = calibration_unknown_keys(*domain.map, station, 5.,
                                           domain.safe_region.value_or(DeclaredSafeRegion{}),
                                           reported, 512);
        result.calibration_only = !targets.empty();
        // calibration_unknown_keys falls back to excluded keys once no fresh
        // key remains; that marks the pool as exhausted for this station.
        result.calibration_exhausted =
            std::all_of(targets.begin(), targets.end(),
                        [&](const Key &k) { return reported.count(k) > 0; });
        if (result.calibration_only)
          result.queried_keys = targets;
      }
      result.queried_cells = targets.size();
      if (!targets.empty())
        result.snapshot = build_prediction_snapshot(*domain.map, station, pc,
            domain.revision, cancel, rays, evaluation).materialize(targets, cancel);
    } catch (const std::exception &) {
      return ScanRayResult{};
    }
    result.processing_ms = (steady_ns() - started) * 1e-6;
    return result;
  });
}

bool OffboardMissionNode::update_targeted_initial_scan(bool coverage_ok) {
  // A/B switch: the old behavior waits for full coverage before accepting a
  // first leg; the fast path accepts a strictly proved short leg early.
  const bool fast_path = b("first_leg_fast_path_enabled");
  // The certified descent changes the hold but not the map/coverage state.
  // Re-enter the scan at the new hold so the targeted poses and their
  // certificates see a coverage state equivalent to the C baseline.
  if (update_attitude_scan_sweep())
    return true;
  // A deferred attitude-scan start is retried every tick until the hover is
  // inside the start margin or the bounded wait skips it.
  if (attitude_scan_start_pending_since_ && !initial_scan_handoff_ &&
      begin_attitude_scan_sweep())
    return true;
  // SITL scan validation only: the current powerplant scenario authorizes the
  // first leg, so the rejected-leg sweep never runs. The scan-check profile
  // forces the sweep to exercise the swing before the first-leg check. Wait
  // for the same settled hover the ordinary first-leg check waits for; a
  // sweep started 0.6 s after the strict handoff faults on the takeoff
  // controller's settling transient (stage4-r10).
  if (b("initial_scan_force_attitude_sweep") && !initial_scan_handoff_ &&
      !attitude_scan_sweep_ && !attitude_scan_done_ && !attitude_scan_aborted_ &&
      !scan_action_active_ && hover_since_ &&
      age(hover_since_) >= d("initial_scan_hover_s") &&
      begin_attitude_scan_sweep())
    return true;
  // A pending first-leg handoff owns the transition to EXPLORE. Without this
  // guard the scan continued rotating/waiting while the handoff waited for the
  // strict stop, and the scan deadline could fire first ("holding stable
  // hover for lidar contour").
  if (initial_scan_handoff_)
    return true;
  if (scan_action_active_) {
    const bool running = swing_scan_active_
        ? swing_scan_segment_running()
        : age(scan_action_started_) < d("motion_attitude_scan_dwell_s");
    if (running)
      return true;
    scan_action_active_ = false;
    stop_swing_scan_segment();
    attitude_offset_ = {};
    attitude_scan_active_ = false;
    sync_attitude_command();
    explore_plan_stamp_ = 0;
    auto fields = object();
    fields["cell_enu_m"] = vector_json(scan_action_cell_, 6);
    const auto key = powerplant::key(scan_action_cell_, maps_.map.resolution);
    fields["cell_key"] = key_json(key);
    fields["map_revision"] = integer(maps_.observation_revision);
    fields["cell_observed"] = maps_.map.occupied.count(key) ? "occupied" :
                              maps_.map.free.count(key) ? "free" : "unknown";
    event("scan_action_finished", fields);
    return true;
  }
  // Short strict first leg: a 0.5-2 m step inside the confirmed column /
  // observed free with a certified return. This is the Q19 fast path's
  // concrete leg; the handoff still re-proves it from the exact strict HOLD.
  // Prepare the short leg as soon as the executor holds a strict reference;
  // the handoff still waits for the stopped state before dispatch, so this
  // only removes the wait for the scan to settle first.
  if (fast_path && !initial_scan_handoff_ && !scan_action_active_ && position_ &&
      age(short_leg_stamp_) >= 1000000000LL) {
    short_leg_stamp_ = steady_ns();
    const auto hold = motion_->report();
    if (hold.valid && hold.mode == MotionMode::Hold &&
        hold.certificate_kind == MotionCertificateKind::AirborneStrict) {
      const auto domain = motion_domain();
      const auto limits = motion_limits();
      MotionState hold_state = motion_state();
      hold_state.position_enu = hold.sample.position_enu;
      hold_state.velocity_enu = hold.sample.velocity_enu;
      hold_state.yaw_rad = hold.sample.yaw_rad;
      hold_state.yaw_rate_radps = hold.sample.yaw_rate_radps;
      const Vec3 hold_position = hold.sample.position_enu;
      auto candidates = first_leg_candidates(
          hold_position, planning_domain_map(), hold.sample.yaw_rad, 8,
          {.5, 1., 2.}, 1.);
      // Evaluate a bounded set and keep the leg with the shortest total
      // duration. Using the current yaw avoids a long in-place rotation that
      // otherwise dominates a 0.5 m hop (the 37 s budget seen in SITL).
      double best_cost = std::numeric_limits<double>::infinity();
      double best_score = -std::numeric_limits<double>::infinity();
      PlanResult::Approach best_approach;
      int best_frontier_cells = 0;
      bool have_best = false;
      double selected_min = 0.;
      const auto evaluate = [&](double min_departure, bool &found) {
        int evaluated = 0;
        for (const auto &candidate : candidates) {
          if (evaluated++ >= 8)
            break;
          const Vec3 delta = candidate.goal - hold_position;
          if (delta.head<2>().norm() <
              std::max({.2, min_departure,
                        d("first_leg_min_horizontal_m")}))
            continue;
          // The fast path exists to reach a frontier, not merely to fly the
          // cheapest short leg. r48 chose a lateral 0.49 m leg with no
          // frontier evidence and then had nothing to explore.
          if (candidate.frontier_cells <= 0)
            continue;
          const double direction_yaw = std::atan2(delta.y(), delta.x());
          if (std::abs(wrap_pi(direction_yaw - hold.sample.yaw_rad)) > .6)
            continue;
          const Path out_path{hold_position, candidate.goal};
          auto outbound = build_motion_plan(domain, hold_state, out_path,
                                            hold.sample.yaw_rad, limits);
          if (!outbound.plan || outbound.plan->legs.empty())
            continue;
          MotionState return_state = hold_state;
          return_state.position_enu = candidate.goal;
          return_state.velocity_enu.setZero();
          const Path return_path{candidate.goal, hold_position};
          auto retreat = build_motion_plan(domain, return_state, return_path,
                                           hold.sample.yaw_rad, limits);
          if (!retreat.plan)
            continue;
          const auto outbox = union_safety_boxes(outbound.plan->safety_boxes);
          const auto retbox = union_safety_boxes(retreat.plan->safety_boxes);
          if (!outbox || !retbox)
            continue;
          const double cost =
              outbound.plan->duration_s + retreat.plan->duration_s;
          // Prefer the strongest frontier candidate; use duration only to break
          // ties. This keeps the early fast-path leg pointed at unknown space
          // instead of a cheap lateral hop (r48).
          if (candidate.score < best_score ||
              (candidate.score == best_score && cost >= best_cost))
            continue;
          best_score = candidate.score;
          best_cost = cost;
          best_frontier_cells = candidate.frontier_cells;
          have_best = true;
          selected_min = min_departure;
          best_approach.goal = candidate.goal;
          best_approach.yaw_rad = hold.sample.yaw_rad;
          best_approach.duration_scale = 1.;
          best_approach.outbound_footprint = outbox;
          best_approach.return_footprint = retbox;
          best_approach.first_leg_footprint = outbox;
          best_approach.required_s =
              cost + 2. * d("motion_reaction_time_s") + 5.;
        }
        found = have_best;
      };
      // Prefer a leg at or above the configured minimum; if the station does
      // not admit one, fall back to the longest available short leg rather
      // than waiting out the scan deadline with no plan at all (r47).
      const double preferred = explore_reprobe_attempts_ > 0
          ? std::min(.4, d("first_leg_min_departure_m"))
          : d("first_leg_min_departure_m");
      bool found = false;
      evaluate(preferred, found);
      if (!found && preferred > .4)
        evaluate(.4, found);
      if (have_best) {
        initial_scan_handoff_ = InitialScanHandoff{
            best_approach, hold_position, hold.sample.yaw_rad, maps_.map_epoch,
            maps_.observation_revision, localization_epoch_, camera_revision_,
            hold.authorization_revision, std::nullopt};
        rotating_ = false;
        hover_since_ = 0;
        stop_motion("short strict first leg ready: settling");
        auto fields = object();
        fields["goal_enu_m"] = vector_json(best_approach.goal, 6);
        fields["required_s"] = number(best_approach.required_s, 6);
        fields["total_s"] = number(best_cost, 6);
        fields["minimum_departure_m"] = number(selected_min, 3);
        fields["frontier_cells"] = integer(best_frontier_cells);
        fields["score"] = number(best_score, 6);
        fields["yaw_error_rad"] = number(std::abs(wrap_pi(
            std::atan2(best_approach.goal.y() - hold_position.y(),
                       best_approach.goal.x() - hold_position.x()) -
            hold.sample.yaw_rad)), 6);
        event("initial_short_leg_selected", fields);
        return true;
      }
    }
  }
  if (coverage_ok && rotating_) {
    rotating_ = false;
    hover_since_ = 0;
    stop_motion("settle before checking actual exploration departure");
  }
  if (planning_) {
    // Request the certified stop once. Re-issuing it every tick with a fresh
    // measured position bumps the motion generation, so the runtime can never
    // settle and the result always arrives with a stale stopped context.
    if (!motion_brake_requested_)
      stop_motion("holding while the first exploration leg is checked");
    auto result = planner_.take();
    if (!result)
      return true;
    planning_ = false;
    scan_wait_ = result->detail;
    const auto hold = motion_->report();
    // The planner samples the measured pose while the executor holds a
    // reference, so the two differ by the admitted tracking error. Compare
    // within that bound instead of demanding one identical sample; the leg is
    // re-planned and prepared from the exact strict HOLD before dispatch.
    const double anchor_tolerance_m =
        std::max(0., d("motion_tracking_position_tolerance_m"));
    const double anchor_yaw_tolerance_rad = .1;
    const double anchor_offset_m =
        (hold.sample.position_enu - result->source_start).norm();
    const double anchor_yaw_offset = std::abs(
        wrap_pi(hold.sample.yaw_rad - result->configuration.current_yaw_rad));
    // The dispatched leg is gated later by handle_initial_scan_handoff, which
    // waits for motion_stopped() and prepares from the exact strict HOLD. The
    // planner result only has to describe this same hold; requiring its settle
    // flag here rejects results that arrive while the scan is still damping.
    const bool context_stopped = hold.valid &&
        hold.mode == MotionMode::Hold &&
        hold.certificate_kind == MotionCertificateKind::AirborneStrict;
    const bool context_revisions = result->map_epoch == maps_.map_epoch &&
        result->camera_revision == camera_revision_ &&
        result->navigation_domain_revision == navigation_domain_revision_ &&
        result->task_roi_revision == task_roi_revision_;
    const bool context_anchor = anchor_offset_m <= anchor_tolerance_m &&
        anchor_yaw_offset <= anchor_yaw_tolerance_rad;
    const bool context = context_stopped && context_revisions && context_anchor;
    if (context_revisions && result->observation) {
      auto targets = nearby_failed_keys(result->observation->missing, result->source_start,
                                        maps_.map.resolution);
      if (targets != scan_prediction_targets_) {
        reset_scan_ray_prediction();
        scan_prediction_targets_ = std::move(targets);
      }
      if (result->observation->ray_prediction) {
        auto ray_fields = scan_prediction_fields(*result->observation->ray_prediction,
                                                 prediction_config().cell_threshold,
                                                 b("prediction_calibration_log_enabled"));
        ray_fields["rotating"] = rotating_;
        ray_fields["attitude_scan_active"] = attitude_scan_active_;
        event("scan_prediction", ray_fields);
      }
    }
    if (context_revisions)
      record_probe_shadow(*result);
    const bool outbound_evidence = result->initial_departure &&
        admission_evidence_still_valid(result->revision,
                                       result->initial_departure->outbound_footprint);
    const bool return_evidence = result->initial_departure &&
        admission_evidence_still_valid(result->revision,
                                       result->initial_departure->return_footprint);
    const bool budget_ok = !result->initial_departure ||
        remaining_flight() >= result->initial_departure->required_s;
    // Coverage is a mapping-progress metric, not a departure gate: a strictly
    // certified short first leg (outbound + stop + retreat) is enough to leave
    // the scan early. This is a deliberate relaxation of the old full-coverage
    // gate; the strict three-proof admission is unchanged.
    if (!initial_scan_handoff_ && context && result->initial_departure &&
        budget_ok && outbound_evidence && return_evidence) {
      initial_scan_handoff_ = InitialScanHandoff{*result->initial_departure, result->source_start,
          hold.sample.yaw_rad, maps_.map_epoch, maps_.observation_revision, localization_epoch_,
          camera_revision_, hold.authorization_revision, std::move(result->frontier)};
      if (rotating_) {
        rotating_ = false;
        hover_since_ = 0;
        stop_motion("first exploration leg ready: settling");
      }
      scan_wait_ = "waiting for exact first exploration leg preflight";
      return true;
    }
    auto fields = object();
    fields["intent"] = "first_leg";
    fields["authorized"] = false;
    fields["coverage_ok"] = coverage_ok;
    fields["context_valid"] = context;
    fields["context_stopped"] = context_stopped;
    fields["context_revisions"] = context_revisions;
    fields["context_anchor"] = context_anchor;
    fields["anchor_offset_m"] = number(anchor_offset_m, 6);
    fields["anchor_yaw_rad"] = number(anchor_yaw_offset, 6);
    fields["plan_latency_s"] = std::max(0.0, (ns() - plan_submitted_ns_) * 1e-9);
    fields["plan_profile"] = plan_profile_json(*result);
    fields["outbound_evidence_valid"] = outbound_evidence;
    fields["return_evidence_valid"] = return_evidence;
    fields["first_leg_budget_ok"] = budget_ok;
    if (result->initial_departure) {
      fields["required_s"] = number(result->initial_departure->required_s, 6);
      fields["remaining_s"] = number(remaining_flight(), 6);
    }
    fields["reason"] = !context ? "admission context changed" :
        !coverage_ok ? "coverage not complete" :
        !result->initial_departure ? (result->detail.empty()
            ? "first leg or certified retreat unavailable" : result->detail) :
        !budget_ok ? "first leg over remaining budget" :
        !outbound_evidence ? "outbound certificate invalidated by map changes" :
        !return_evidence ? "return certificate invalidated by map changes" :
        (result->detail.empty() ? "last-minute admission rejection" : result->detail);
    fields["initial_missing"] = integer(result->observation ? result->observation->missing.size() : 0);
    if (result->observation) {
      auto cells = array();
      for (const auto &key : result->observation->missing) {
        if (cells.size() >= 4096)
          break;
        cells.append(vector_json(center(key, maps_.map.resolution), 3));
      }
      fields["missing_cells"] = cells;
      fields["missing_resolution_m"] = number(maps_.map.resolution, 6);
    }
    fields["predicted_scan_poses"] = integer(result->predicted_scan_poses);
    fields["scan_motion_proofs"] = integer(result->scan_motion_proofs);
    fields["scan_retreat_proofs"] = integer(result->scan_retreat_proofs);
    auto rejections = object();
    for (const auto &[reason, count] : result->admission_rejections)
      rejections[reason] = integer(count);
    fields["admission_rejections"] = rejections;
    if (result->initial_departure)
      add_first_leg_geometry(fields, *result->initial_departure);
    fields["navigation_age_s"] = number(
        admission_input_age_s(motion_state(), ns(), steady_ns()), 6);
    event("initial_scan_intent_checked", fields);
    // stage4-r58: a failed first-leg probe at one heading gets a bounded retry
    // at the next stopped scan heading. This is the same one-shot latch; it is
    // reset only after a failure and at most four times.
    if (coverage_ok && !initial_scan_handoff_ &&
        initial_scan_probe_retries_ < 4) {
      ++initial_scan_probe_retries_;
      initial_scan_probe_used_ = false;
      explore_plan_stamp_ = 0;
      auto retry = object();
      retry["attempt"] = integer(int64_t(initial_scan_probe_retries_));
      retry["reason"] = fields["reason"];
      retry["yaw_rad"] = number(yaw_, 6);
      event("initial_scan_probe_retry", retry);
    }
    if (coverage_ok && begin_initial_scan_descent())
      return true;
    if (context && begin_scan_action(*result))
      return true;
    if (context && begin_airborne_observation(*result))
      return true;
    if (coverage_ok && begin_attitude_scan_sweep())
      return true;
    if (!coverage_ok)
      return false;
  }
  // The first leg is checked at every stopped scan heading; full coverage is
  // no longer a prerequisite when the fast path is enabled.
  if ((!fast_path && !coverage_ok) || initial_scan_probe_used_ || rotating_ ||
      !hover_since_ || age(hover_since_) < d("initial_scan_hover_s"))
    return false;
  const auto hold = motion_->report();
  if (!motion_stopped() || !hold.valid || !hold.stopped ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict) {
    scan_wait_ = "waiting for strict HOLD before checking the actual first leg";
    return coverage_ok;
  }
  if (age(explore_plan_stamp_) >= d("explore_min_replan_interval_s")) {
    initial_scan_probe_used_ = true;
    explore_plan_stamp_ = ns();
    stop_motion("holding while the first exploration leg is checked");
    submit_plan(Phase::Explore);
    scan_wait_ = "checking the actual first exploration leg";
  }
  return coverage_ok || planning_;
}

void OffboardMissionNode::reject_initial_scan_handoff(const std::string &reason) {
  auto fields = initial_intent_fields(initial_scan_handoff_->departure, motion_generation_);
  fields["authorized"] = false;
  fields["reason"] = reason;
  fields["navigation_age_s"] = number(
      admission_input_age_s(motion_state(), ns(), steady_ns()), 6);
  const auto rejection_report = motion_->report();
  fields["prepared_handed_over"] = rejection_report.prepared_handed_over;
  fields["prepared_certified_sigma_m"] =
      number(rejection_report.prepared_certified_sigma_m, 6);
  fields["prepared_checked_sigma_m"] =
      number(rejection_report.prepared_checked_sigma_m, 6);
  const auto &preflight_report = motion_->report();
  fields["preflight_anchor_enu_m"] = vector_json(
      initial_scan_handoff_ ? initial_scan_handoff_->anchor : Vec3::Zero(), 6);
  fields["preflight_target_enu_m"] = vector_json(motion_target_, 6);
  fields["preflight_map_revision"] = integer(maps_.observation_revision);
  fields["preflight_admission_start_enu_m"] =
      vector_json(preflight_report.admission_start_enu, 6);
  fields["preflight_admission_goal_enu_m"] =
      vector_json(preflight_report.admission_goal_enu, 6);
  if (preflight_report.admission_blockage) {
    fields["preflight_unknown_cell_count"] =
        integer(int64_t(preflight_report.admission_blockage->unknown_keys.size()));
    auto preflight_cells = array();
    for (const auto &key : preflight_report.admission_blockage->unknown_keys) {
      if (preflight_cells.size() >= 32)
        break;
      preflight_cells.append(vector_json(center(key, maps_.map.resolution), 3));
    }
    fields["preflight_unknown_cells_enu_m"] = preflight_cells;
  }
  fields["preflight_input_generation"] =
      integer(int64_t(preflight_report.admission_input_generation));
  fields["preflight_motion_generation"] = integer(int64_t(motion_generation_));
  event("initial_scan_intent_checked", fields);
  initial_scan_handoff_.reset();
  phase_ = Phase::Scan;
  waypoints_.clear();
  admission_approach_ = false;
  explore_goal_.reset();
  scan_wait_ = reason;
  explore_plan_stamp_ = ns();
  // stage4-r83: a departure that the strict certificate refuses must not hold
  // this heading until the deadline (R83: one intent check in 170 s). Clear the
  // one-shot check flag and re-check at another heading; the scan deadline and
  // the rotation/hover cadence bound the retries, and each heading sees a newer
  // map. This does not consume the planner-probe retry budget (R87 exhausted
  // four handoff rejections in 30 s while the map was still growing).
  if (reason.rfind("MOTION_PLAN_UNAVAILABLE:", 0) == 0) {
    initial_scan_probe_used_ = false;
    auto retry = object();
    retry["reason"] = reason;
    retry["yaw_rad"] = number(yaw_, 6);
    event("initial_scan_handoff_retry", retry);
  }
  stop_motion(reason);
}

bool OffboardMissionNode::handle_initial_scan_handoff() {
  if (!initial_scan_handoff_)
    return false;
  const auto report = motion_->report();
  const auto &intent = *initial_scan_handoff_;
  // Same admitted tracking bound the planner anchor uses: the executor holds a
  // reference while the planner saw a measurement. Dispatch still re-plans and
  // prepares from the exact strict HOLD.
  const double anchor_tolerance_m =
      std::max(0., d("motion_tracking_position_tolerance_m"));
  constexpr double anchor_yaw_tolerance_rad = .1;
  if (phase_ == Phase::Explore && report.admission_generation &&
      *report.admission_generation == motion_generation_)
    initial_scan_handoff_->dispatched = true;
  if (intent.dispatched)
    return false;
  if (!(age(scan_entered_) < d("initial_scan_timeout_s")) ||
      intent.map_epoch != maps_.map_epoch || intent.localization_epoch != localization_epoch_ ||
      intent.camera_revision != camera_revision_ || intent.authorization_revision != report.authorization_revision ||
      remaining_flight() < intent.departure.required_s ||
      !admission_evidence_still_valid(intent.map_revision, intent.departure.outbound_footprint) ||
      !admission_evidence_still_valid(intent.map_revision, intent.departure.return_footprint) ||
      (report.mode == MotionMode::Hold &&
       ((report.sample.position_enu - intent.anchor).norm() > anchor_tolerance_m ||
        std::abs(wrap_pi(report.sample.yaw_rad - intent.anchor_yaw)) > anchor_yaw_tolerance_rad))) {
    reject_initial_scan_handoff("first exploration leg certificate context changed");
    return true;
  }
  // Only a failure produced for the current input generation may reject the
  // verified departure. A stale UNKNOWN from the previous (longer) target was
  // blocking every retry even though the short leg itself never failed.
  if (motion_permit_ && (motion_target_ - intent.departure.goal).norm() <= 1e-6 &&
      report.admission_input_generation == motion_generation_ &&
      report.mode == MotionMode::Hold &&
      report.reason.rfind("MOTION_PLAN_UNAVAILABLE:", 0) == 0) {
    reject_initial_scan_handoff(report.reason);
    return true;
  }
  if (phase_ != Phase::Scan)
    return false;
  const auto [data_ready, data_reason] = scan_data_ready();
  if (!data_ready || !camera_ready()) {
    reject_initial_scan_handoff(data_ready ? "camera evidence changed" : data_reason);
    return true;
  }
  const auto [stop, reason] = safety_required(intent.departure.goal);
  if (stop) {
    reject_initial_scan_handoff(reason);
    return true;
  }
  if (!motion_stopped())
    return true;
  motion_brake_requested_ = false;
  update_motion_input(intent.departure.goal, intent.departure.yaw_rad, true, "first exploration leg preflight");
  if (!report.valid || !report.stopped || report.mode != MotionMode::Hold ||
      report.certificate_kind != MotionCertificateKind::AirborneStrict ||
      !report.admission_prepared_generation || *report.admission_prepared_generation != motion_generation_)
    return true;

  auto fields = initial_intent_fields(intent.departure, motion_generation_);
  fields["authorized"] = true;
  fields["reason"] = "exact first leg prepared from strict HOLD";
  fields["navigation_age_s"] = number(
      admission_input_age_s(motion_state(), ns(), steady_ns()), 6);
  event("initial_scan_intent_checked", fields);
  fields["coverage_fraction"] = scan_coverage_.fraction();
  fields["accepted_observations"] = integer(scan_accepted_observations_);
  fields["known_grid_cells"] = integer(grid_known_);
  if (takeoff_hover_steady_ns_)
    fields["first_leg_ready_s"] =
        number((steady_ns() - takeoff_hover_steady_ns_) * 1e-9, 6);
  event("initial_scan_complete", fields);
  auto accepted = std::move(*initial_scan_handoff_);
  enter_explore();
  initial_scan_handoff_ = std::move(accepted);
  const auto &departure = initial_scan_handoff_->departure;
  waypoints_ = {departure.goal};
  route_origin_ = initial_scan_handoff_->anchor;
  explore_yaw_ = departure.yaw_rad;
  if (const auto &view = initial_scan_handoff_->viewpoint) {
    explore_goal_ = view->goal_xyz;
    selected_region_id_ = view->selected_region_id;
    set_roi_mode(view->roi_mode);
  }
  admission_approach_ = !explore_goal_ || (*explore_goal_ - departure.goal).norm() > 1e-6;
  publish_path();
  // The scan's settle brake must not suppress the leg we just verified.
  motion_brake_requested_ = false;
  update_motion_input(departure.goal, departure.yaw_rad, true, "verified first exploration leg");
  return true;
}

void OffboardMissionNode::note_airborne_blockage() {
  if (airborne_admission_enabled() && !admission_stay_.started_ns)
    admission_stay_.started_ns = ns();
}

bool OffboardMissionNode::admission_evidence_still_valid(
    int64_t revision, const std::optional<MotionSafetyBox> &footprint) const {
  if (!map_fresh())
    return false;
  if (!footprint || revision == maps_.observation_revision)
    return true;
  Keys changed;
  if (!maps_.changes_since(revision, changed))
    return false;
  const double resolution = maps_.map.resolution;
  for (const auto &cell : changed) {
    if (maps_.map.free.count(cell) && !maps_.map.occupied.count(cell))
      continue;
    const Vec3 p = center(cell, resolution);
    if ((p.array() + resolution / 2. + 1e-9 >= footprint->minimum.array()).all() &&
        (p.array() - resolution / 2. - 1e-9 <= footprint->maximum.array()).all())
      return false;
  }
  return true;
}

bool OffboardMissionNode::begin_initial_scan_descent() {
  if (initial_scan_descent_attempted_)
    return false;
  initial_scan_descent_attempted_ = true;
  const double drop = d("initial_scan_descent_m");
  auto fields = object();
  fields["drop_m"] = number(drop, 6);
  const auto hold = motion_->report();
  if (!(drop > 0.) || !hold.valid || !hold.stopped ||
      hold.mode != MotionMode::Hold ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict) {
    fields["accepted"] = false;
    fields["reason"] = drop > 0. ? "no strict HOLD" : "descent disabled";
    event("initial_scan_certified_descent", fields);
    return false;
  }
  const Vec3 start = hold.sample.position_enu;
  const Vec3 lower = start - Vec3(0., 0., drop);
  const double age = admission_input_age_s(motion_state(), ns(), steady_ns());
  fields["age_s"] = number(age, 6);
  auto plan = build_motion_plan(motion_domain(), motion_state(), {start, lower},
                                hold.sample.yaw_rad, motion_limits(), {}, age);
  if (!plan.plan) {
    fields["accepted"] = false;
    fields["reason"] = plan.reason;
    event("initial_scan_certified_descent", fields);
    return false;
  }
  if (plan.plan->duration_s + d("motion_landing_reserve_s") > remaining_flight()) {
    fields["accepted"] = false;
    fields["reason"] = "insufficient return reserve for descent";
    event("initial_scan_certified_descent", fields);
    return false;
  }
  fields["accepted"] = true;
  fields["duration_s"] = number(plan.plan->duration_s, 6);
  if (!plan.plan->safety_boxes.empty()) {
    MotionSafetyBox box = plan.plan->safety_boxes.front();
    for (const auto &other : plan.plan->safety_boxes) {
      box.minimum = box.minimum.cwiseMin(other.minimum);
      box.maximum = box.maximum.cwiseMax(other.maximum);
    }
    fields["box_min"] = vector_json(box.minimum, 6);
    fields["box_max"] = vector_json(box.maximum, 6);
  }
  event("initial_scan_certified_descent", fields);
  // Execute the descent through an explicit local route/plan, not only by
  // changing the runtime target: the strict executor only follows an accepted
  // plan/generation.
  const Path descent_route{start, lower};
  if (!set_local_route(descent_route, std::max(.05, (lower - start).norm()))) {
    fields["accepted"] = false;
    fields["accepted"] = false;
    fields["reason"] = "descent local route rejected: " + explore_wait_;
    fields["descent_route_rejected"] = true;
    event("initial_scan_certified_descent", fields);
    return false;
  }
  scan_anchor_ = lower;
  // The targeted scan poses are anchored at the original scan anchor. After
  // the certified descent the new hold is the anchor, so update it too;
  // otherwise the lower scan band (and its certified candidates) is lost.
  scan_original_anchor_ = lower;
  ++scan_moves_;
  scan_move_started_ = ns();
  rotating_ = false;
  hover_since_ = 0;
  update_motion_input(lower, hold.sample.yaw_rad, true, "certified initial-scan descent");
  initial_scan_descent_target_ = lower;
  scan_wait_ = "certified initial-scan descent";
  return true;
}

bool OffboardMissionNode::begin_scan_action(PlanResult &result) {
  if (scan_action_active_ || attitude_scan_aborted_ || !position_ || !motion_ ||
      !result.observation)
    return false;
  // Diagnostic only: report the first gate that blocks a scan action, once per change.
  const auto skip = [&](const char *reason, int64_t candidates = -1) {
    if (scan_action_skip_reason_ != reason) {
      scan_action_skip_reason_ = reason;
      auto fields = object();
      fields["reason"] = reason;
      fields["missing_cells"] = integer(int64_t(result.observation->missing.size()));
      if (candidates >= 0)
        fields["candidate_cells"] = integer(candidates);
      event("scan_action_skipped", fields);
    }
    return false;
  };
  const auto hold = motion_->report();
  if (!hold.valid || hold.mode != MotionMode::Hold ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict)
    return skip("hold_not_strict");
  if (!hold.stopped)
    return skip("hold_not_stopped");
  if (!map_fresh())
    return skip("map_stale");
  std::vector<Vec3> cells;
  cells.reserve(std::min<size_t>(result.observation->missing.size(), 64));
  auto ray_prediction = result.observation->ray_prediction.get();
  const auto now = ns();
  if (!recent_ray_prediction(ray_prediction, maps_.map_epoch, now))
    ray_prediction = nullptr;
  if (scan_prediction_ && recent_ray_prediction(&*scan_prediction_, maps_.map_epoch, now) &&
      (!ray_prediction || scan_prediction_->evaluated_at_ns > ray_prediction->evaluated_at_ns))
    ray_prediction = &*scan_prediction_;
  const bool use_ray_priority =
      b("first_leg_in_scan_prediction_enabled") &&
      prediction_config().model == PredictionModel::RayKernel;
  if (!use_ray_priority)
    ray_prediction = nullptr;
  if (use_ray_priority &&
      (!scan_ray_attempt_origin_ ||
       (*position_ - *scan_ray_attempt_origin_).norm() >= maps_.map.resolution)) {
    scan_ray_attempt_origin_ = *position_;
    scan_ray_attempts_.clear();
  }
  const auto missing = use_ray_priority
      ? nearby_failed_keys(result.observation->missing, *position_, maps_.map.resolution)
      : result.observation->missing;
  std::vector<Key> ordered(missing.begin(), missing.end());
  const auto priority = [&](const Key &key) {
    const auto *cell = ray_prediction ? ray_prediction->find_cell(key) : nullptr;
    return std::tuple{cell && cell->depth_edge,
                      cell ? -cell->obstacle_probability : -1.,
                      (center(key, maps_.map.resolution) - *position_).squaredNorm(), key};
  };
  if (use_ray_priority)
    std::sort(ordered.begin(), ordered.end(), [&](const auto &a, const auto &b) {
      return priority(a) < priority(b);
    });
  for (const auto &key : ordered) {
    if (cells.size() >= 64)
      break;
    if (use_ray_priority) {
      if (maps_.map.free.count(key) || maps_.map.occupied.count(key))
        continue;
      const auto attempts = scan_ray_attempts_.find(key);
      if (attempts != scan_ray_attempts_.end() && attempts->second >= 2)
        continue;
    }
    cells.push_back(center(key, maps_.map.resolution));
  }
  const double max_tilt = d("motion_attitude_scan_max_deg") * pi / 180.;
  const double view_half_fov = d("motion_attitude_scan_view_half_fov_deg") * pi / 180.;
  const auto action = choose_scan_action(
      *position_, yaw_, cells, max_tilt, .6, [&](const Vec3 &point) {
        const auto key = powerplant::key(point, maps_.map.resolution);
        const auto *cell = ray_prediction ? ray_prediction->find_cell(key) : nullptr;
        if (!cell)
          return 0.;
        if (cell->depth_edge && cell->free_evidence == 0.)
          return -.3; // A second attitude at this origin may see the same silhouette.
        return std::isfinite(cell->lidar_height_gap_m) && cell->free_evidence == 0. ? .25 : 0.;
      }, view_half_fov);
  if (cells.empty())
    return skip("no_candidates", 0);
  if (!action.valid)
    return skip("no_valid_attitude", int64_t(cells.size()));
  scan_action_skip_reason_.clear();
  attitude_offset_ = {};
  if (b("motion_swing_scan_enabled")) {
    // Fore-aft swing toward the failed cell (GLOSSARY): the acceleration of a
    // bounded position oscillation produces the selected pitch tilt. A swing
    // whose single envelope is not certified is skipped, never executed.
    Vec3 axis(action.cell.x() - position_->x(), action.cell.y() - position_->y(), 0.);
    if (axis.norm() < 1e-6)
      axis = Vec3(std::cos(action.yaw_rad), std::sin(action.yaw_rad), 0.);
    else
      axis.normalize();
    if (!start_swing_scan_segment(axis, std::abs(action.pitch_rad), action.yaw_rad)) {
      attitude_scan_active_ = false;
      sync_attitude_command();
      return skip("swing_scan_rejected", int64_t(cells.size()));
    }
  } else {
    attitude_offset_.roll_rad = action.roll_rad;
    attitude_offset_.pitch_rad = action.pitch_rad;
  }
  attitude_scan_active_ = true;
  scan_action_active_ = true;
  scan_action_started_ = ns();
  scan_action_cell_ = action.cell;
  sync_attitude_command();
  const auto action_key = powerplant::key(action.cell, maps_.map.resolution);
  if (use_ray_priority)
    ++scan_ray_attempts_[action_key];
  if (probe_scan_attempts_.size() < 1024)
    ++probe_scan_attempts_[action_key];
  auto fields = object();
  fields["cell_enu_m"] = vector_json(action.cell, 6);
  fields["cell_key"] = key_json(action_key);
  fields["pitch_rad"] = number(action.pitch_rad, 6);
  fields["roll_rad"] = number(action.roll_rad, 6);
  fields["yaw_error_rad"] = number(std::abs(wrap_pi(action.yaw_rad - yaw_)), 6);
  fields["missing_cells"] = integer(int64_t(cells.size()));
  if (ray_prediction) {
    if (const auto *cell = ray_prediction->find_cell(action_key)) {
      fields["ray_revision"] = integer(ray_prediction->ray_revision);
      fields["ray_obstacle_upper"] = number(cell->obstacle_probability, 6);
      fields["ray_independent_views"] = integer(cell->independent_views);
      fields["ray_free_evidence"] = number(cell->free_evidence, 6);
      fields["ray_occupied_evidence"] = number(cell->occupied_evidence, 6);
      fields["ray_depth_edge"] = cell->depth_edge;
      fields["ray_depth_jump_m"] = number(cell->depth_jump_m, 6);
      if (cell->source_stamp_ns > 0) {
        fields["ray_source_stamp_ns"] = integer(cell->source_stamp_ns);
        fields["ray_source_origin_enu_m"] = vector_json(cell->source_origin, 6);
        fields["ray_source_endpoint_enu_m"] = vector_json(cell->source_endpoint, 6);
      }
      if (std::isfinite(cell->nearest_ray_gap_m))
        fields["ray_gap_m"] = number(cell->nearest_ray_gap_m, 6);
      if (std::isfinite(cell->newest_observation_age_s))
        fields["ray_age_s"] = number(cell->newest_observation_age_s, 6);
      if (std::isfinite(cell->lidar_height_gap_m))
        fields["lidar_height_gap_m"] = number(cell->lidar_height_gap_m, 6);
    }
  }
  event("scan_action_started", fields);
  return true;
}

bool OffboardMissionNode::update_bottleneck_scan_action() {
  if (!scan_action_active_)
    return false;
  const bool running = swing_scan_active_
      ? swing_scan_segment_running()
      : age(scan_action_started_) < d("motion_attitude_scan_dwell_s");
  if (running)
    return true;
  scan_action_active_ = false;
  stop_swing_scan_segment();
  attitude_offset_ = {};
  attitude_scan_active_ = false;
  sync_attitude_command();
  explore_plan_stamp_ = 0;
  auto fields = object();
  fields["cell_enu_m"] = vector_json(scan_action_cell_, 6);
  const auto key = powerplant::key(scan_action_cell_, maps_.map.resolution);
  fields["cell_key"] = key_json(key);
  fields["map_revision"] = integer(maps_.observation_revision);
  fields["cell_observed"] = maps_.map.occupied.count(key) ? "occupied" :
                            maps_.map.free.count(key) ? "free" : "unknown";
  event("roi_bottleneck_scan_finished", fields);
  return true;
}

bool OffboardMissionNode::begin_attitude_scan_sweep() {
  if (attitude_scan_sweep_ || attitude_scan_done_ || attitude_scan_aborted_ ||
      !b("motion_attitude_scan_enabled") || !motion_ || !position_)
    return false;
  // Start precondition (step C): a stopped strict HOLD whose measured error is
  // inside the abort limits with margin. Otherwise wait a bounded time for the
  // hover to settle and then skip the scan; never start already at the limit.
  // A result that lands mid-rotation does not open a wait: holding the tick
  // would freeze the rotation step logic. A later stopped heading retries.
  if (rotating_ && !attitude_scan_start_pending_since_)
    return false;
  {
    const double fraction = std::clamp(d("motion_attitude_scan_abort_fraction"), 0., 1.);
    // The start margin is relative to the scan's own abort bound. The swing
    // scan aborts against its own tracking bounds (0.5 m / 1.5 m/s), not the
    // hover certificate: using the hover's 0.1 m tolerance made the margin
    // 0.025 m and the hover noise (~0.05 m) skipped the sweep flakily
    // (stage4-r17). The static offset path keeps the hover margin.
    const bool swing_start = b("motion_swing_scan_enabled");
    const double position_limit = swing_start
        ? std::max(0., d("motion_swing_scan_position_tolerance_m"))
        : fraction * std::max(0., d("motion_tracking_position_tolerance_m"));
    const double velocity_limit = swing_start
        ? std::max(0., d("motion_swing_scan_velocity_tolerance_mps"))
        : fraction * std::max(0., d("motion_tracking_velocity_tolerance_mps"));
    const auto hold = motion_->report();
    const char *block = !motion_stopped() || !hold.valid || !hold.stopped ||
            hold.mode != MotionMode::Hold ||
            hold.certificate_kind != MotionCertificateKind::AirborneStrict
        ? "ATTITUDE_SCAN_START_NOT_STOPPED"
        : attitude_scan_start_block_reason(
              *position_, velocity_enu_, hold.sample.position_enu,
              hold.sample.velocity_enu, position_limit, velocity_limit);
    if (*block) {
      const bool first = !attitude_scan_start_pending_since_;
      if (first)
        attitude_scan_start_pending_since_ = ns();
      const bool expired = age(attitude_scan_start_pending_since_) >
          kAttitudeScanStartWaitS;
      if (first || expired) {
        auto fields = object();
        fields["reason"] = block;
        fields["position_error_m"] =
            number((*position_ - hold.sample.position_enu).norm(), 6);
        fields["velocity_error_mps"] =
            number((velocity_enu_ - hold.sample.velocity_enu).norm(), 6);
        event(expired ? "attitude_scan_start_skipped" : "attitude_scan_start_deferred", fields);
      }
      if (expired) {
        // Same latch as an abort: this hover did not settle inside margin.
        attitude_scan_start_pending_since_ = 0;
        attitude_scan_done_ = true;
        return false;
      }
      scan_wait_ = "holding for attitude-scan start margin";
      return true; // Holding counts as the scan owning this tick.
    }
    attitude_scan_start_pending_since_ = 0;
  }
  const double step = d("motion_attitude_scan_step_deg") * pi / 180.;
  const double maximum = d("motion_attitude_scan_max_deg") * pi / 180.;
  attitude_scan_offsets_.clear();
  auto append = [&](double amplitude) {
    attitude_scan_offsets_.push_back({amplitude, 0.});
    attitude_scan_offsets_.push_back({-amplitude, 0.});
    attitude_scan_offsets_.push_back({0., amplitude});
    attitude_scan_offsets_.push_back({0., -amplitude});
  };
  double amplitude = step;
  for (; amplitude <= maximum + 1e-9; amplitude += step)
    append(amplitude);
  // Include the requested upper limit even when it is not an exact multiple
  // of the step (e.g. 45 deg with a 10 deg step).
  if (attitude_scan_offsets_.size() < 4) {
    append(maximum);
  } else {
    const double last = attitude_scan_offsets_[attitude_scan_offsets_.size() - 4].roll_rad;
    if (last < maximum - 1e-9)
      append(maximum);
  }
  attitude_scan_index_ = 0;
  attitude_scan_segment_started_ = 0;
  attitude_scan_sweep_ = true;
  // The actual PX4 publisher selects attitude mode from this flag; the old
  // heartbeat() that set it had no caller. With the swing scan the static
  // attitude command stays off and the first segment starts on the next tick.
  attitude_scan_active_ = true;
  sync_attitude_command();
  if (b("motion_swing_scan_enabled"))
    begin_next_attitude_scan_segment();
  event("attitude_scan_sweep_started");
  return true;
}

bool OffboardMissionNode::update_attitude_scan_sweep() {
  if (!attitude_scan_sweep_)
    return false;
  if (!attitude_scan_segment_started_) {
    if (begin_next_attitude_scan_segment())
      return true;
    finish_attitude_scan_sweep();
    return true;
  }
  if (swing_scan_segment_running())
    return true;
  // The current segment is over. A next segment exists: stop and advance. The
  // last segment must finish directly so the swing keeps its relaxed tracking
  // bounds until the residual motion stops (stage4-r18 faulted the strict HOLD
  // certificate 0.086 s after the sweep cleared).
  if (attitude_scan_index_ + 1 < attitude_scan_offsets_.size()) {
    stop_swing_scan_segment();
    ++attitude_scan_index_;
    attitude_scan_segment_started_ = 0;
    if (begin_next_attitude_scan_segment())
      return true;
  }
  finish_attitude_scan_sweep();
  return true;
}

bool OffboardMissionNode::begin_next_attitude_scan_segment() {
  const bool swing = b("motion_swing_scan_enabled");
  while (attitude_scan_index_ < attitude_scan_offsets_.size()) {
    const AttitudeOffset offset = attitude_scan_offsets_[attitude_scan_index_];
    bool started = false;
    if (swing) {
      // Fore-aft swing (GLOSSARY): a pitch offset swings along the heading, a
      // roll offset along the lateral axis. The swing covers both signs.
      const bool pitch = std::abs(offset.pitch_rad) > 0.;
      const double tilt = pitch ? offset.pitch_rad : offset.roll_rad;
      const Vec3 axis = pitch
          ? Vec3(std::cos(yaw_), std::sin(yaw_), 0.)
          : Vec3(-std::sin(yaw_), std::cos(yaw_), 0.);
      started = start_swing_scan_segment(axis, tilt, yaw_);
    } else {
      attitude_offset_ = offset;
      sync_attitude_command();
      started = true;
    }
    if (started) {
      attitude_scan_segment_started_ = ns();
      auto fields = object();
      fields["index"] = integer(attitude_scan_index_);
      fields["roll_rad"] = number(attitude_offset_.roll_rad, 6);
      fields["pitch_rad"] = number(attitude_offset_.pitch_rad, 6);
      if (swing) {
        fields["swing_amplitude_m"] = number(swing_scan_spec_.amplitude_m, 6);
        fields["swing_period_s"] = number(swing_scan_spec_.period_s, 6);
        fields["swing_duration_s"] = number(swing_scan_spec_.duration_s, 6);
        fields["swing_tilt_rad"] = number(swing_scan_design_tilt_rad(swing_scan_spec_), 6);
      }
      event("attitude_scan_segment_started", fields);
      return true;
    }
    // The swing envelope was not certified at this hover: skip the segment.
    ++attitude_scan_index_;
  }
  return false;
}

void OffboardMissionNode::finish_attitude_scan_sweep() {
  // Keep the swing's relaxed tracking bounds until the vehicle is stopped AND
  // inside the strict HOLD position tolerance. The reference is already clamped
  // to the anchor, but the strict HOLD certificate uses 0.1 m (not the swing's
  // 0.5 m), and a 20 deg swing leaves the vehicle ~0.3 m from the anchor: it
  // faults 0.1 s after the sweep clears (stage4-r18/r19). update_attitude_scan
  // _sweep keeps owning the tick until then.
  if (swing_scan_active_) {
    const bool position_ok = position_ &&
        (*position_ - swing_scan_spec_.anchor_enu).norm() <=
            d("motion_tracking_position_tolerance_m") + 1e-3;
    if (!motion_stopped() || !position_ok)
      return;
  }
  attitude_offset_ = {};
  swing_scan_active_ = false;
  swing_scan_spec_ = {};
  swing_scan_started_steady_ns_ = 0;
  attitude_scan_sweep_ = false;
  attitude_scan_done_ = true;
  attitude_scan_active_ = false;
  sync_attitude_command();
  update_motion_input(motion_target_, motion_target_yaw_, false,
                      "attitude scan sweep finished");
  event("attitude_scan_sweep_finished");
  explore_plan_stamp_ = 0;
}

bool OffboardMissionNode::swing_scan_segment_running() const {
  if (swing_scan_active_)
    return swing_scan_started_steady_ns_ > 0 &&
        (steady_ns() - swing_scan_started_steady_ns_) * 1e-9 <
            swing_scan_spec_.duration_s + d("motion_attitude_scan_dwell_s");
  return attitude_scan_segment_started_ != 0 &&
      age(attitude_scan_segment_started_) < d("motion_attitude_scan_dwell_s");
}

void OffboardMissionNode::stop_swing_scan_segment() {
  if (!swing_scan_active_)
    return;
  swing_scan_active_ = false;
  swing_scan_spec_ = {};
  swing_scan_started_steady_ns_ = 0;
  sync_attitude_command();
  // Clear the runtime's swing reference; the input re-issues the static HOLD.
  // The scan owns the motion, so no leg may be dispatched from it.
  update_motion_input(motion_target_, motion_target_yaw_, false,
                      "swing scan finished");
}

bool OffboardMissionNode::start_swing_scan_segment(const Vec3 &axis_enu,
                                                   double tilt_rad,
                                                   double yaw_rad) {
  if (!position_ || !motion_)
    return false;
  // Anchor the swing on the HOLD reference, not the measured position. The
  // measured position carries the hover drift; anchoring on it made the swing
  // end ~0.1 m away from the HOLD reference, so clearing the swing re-applied
  // the strict 0.1 m certificate at a point the vehicle had not reached
  // (stage4-r18..r20).
  const Vec3 anchor = motion_target_.allFinite() ? motion_target_ : *position_;
  const auto spec = swing_scan_spec_for_tilt(
      anchor, axis_enu, yaw_rad, tilt_rad, d("motion_swing_scan_period_s"),
      d("motion_swing_scan_duration_s"), d("motion_swing_scan_max_amplitude_m"));
  // The swing's own tracking bounds (GLOSSARY: swing envelope), not the strict
  // hover certificate: they are part of the one envelope certified below and
  // are sent to the executor for the duration of the swing.
  auto limits = motion_limits();
  limits.tracking_position_tolerance_m =
      d("motion_swing_scan_position_tolerance_m");
  limits.tracking_velocity_tolerance_mps =
      d("motion_swing_scan_velocity_tolerance_mps");
  std::optional<MotionSafetyBox> envelope;
  std::string reason;
  bool authorized = false;
  if (!spec) {
    reason = "swing amplitude or geometry outside the certified bound";
  } else if (!std::isfinite(limits.tracking_position_tolerance_m) ||
             limits.tracking_position_tolerance_m <= 0. ||
             !std::isfinite(limits.tracking_velocity_tolerance_mps) ||
             limits.tracking_velocity_tolerance_mps <= 0.) {
    reason = "swing tracking bounds must be finite and positive";
  } else {
    // Verify only the actual swept volume (GLOSSARY: swing envelope, r14), not
    // a worst-point stop: the body footprint over anchor +/- amplitude, with no
    // peak-speed, reaction-time or braking displacement.
    envelope = swing_scan_swept_box(*spec, limits, motion_state());
    if (!envelope)
      reason = "swing swept box is not finite";
    else
      authorized = motion_box_is_authorized(motion_domain(), *envelope,
                                            limits.max_check_voxels, &reason);
    if (!authorized && reason.empty())
      reason = "MOTION_ENVELOPE_UNAUTHORIZED";
  }
  if (!spec || !envelope || !authorized) {
    auto fields = object();
    fields["reason"] = reason;
    fields["tilt_rad"] = number(tilt_rad, 6);
    if (spec) {
      fields["amplitude_m"] = number(spec->amplitude_m, 6);
      fields["period_s"] = number(spec->period_s, 6);
      fields["duration_s"] = number(spec->duration_s, 6);
    }
    if (envelope) {
      fields["swept_box_minimum_enu_m"] = vector_json(envelope->minimum, 6);
      fields["swept_box_maximum_enu_m"] = vector_json(envelope->maximum, 6);
    }
    event("swing_scan_rejected", fields);
    return false;
  }
  swing_scan_spec_ = *spec;
  swing_scan_active_ = true;
  swing_scan_started_steady_ns_ = steady_ns();
  attitude_offset_ = {};
  // The swing owns the HOLD reference; the static attitude command must stay
  // inactive even if attitude_scan_active_ is set by the scan state machine.
  sync_attitude_command();
  auto fields = object();
  fields["anchor_enu_m"] = vector_json(spec->anchor_enu, 6);
  fields["axis_enu"] = vector_json(spec->axis_enu, 6);
  fields["amplitude_m"] = number(spec->amplitude_m, 6);
  fields["period_s"] = number(spec->period_s, 6);
  fields["duration_s"] = number(spec->duration_s, 6);
  fields["design_tilt_rad"] = number(swing_scan_design_tilt_rad(*spec), 6);
  fields["peak_speed_mps"] = number(swing_scan_peak_speed_mps(*spec), 6);
  fields["swept_box_minimum_enu_m"] = vector_json(envelope->minimum, 6);
  fields["swept_box_maximum_enu_m"] = vector_json(envelope->maximum, 6);
  event("swing_scan_started", fields);
  // Publish the swing reference to the runtime with the same HOLD target. The
  // scan owns the motion: with permit=true the runtime prepared a short leg to
  // the target and briefly switched to TRACKING, leaving the swing reference
  // and the measured state 0.3 m/s apart within 0.8 s (stage4-r10).
  update_motion_input(motion_target_, motion_target_yaw_, false,
                      "swing scan reference");
  return true;
}

void OffboardMissionNode::sync_attitude_command() {
  // Executor thread only. The MotionRuntime control thread reads this snapshot
  // under the same lock instead of the mission fields themselves.
  const double fraction = std::clamp(d("motion_attitude_scan_abort_fraction"), 0., 1.);
  std::lock_guard<std::mutex> lock(attitude_command_mutex_);
  auto &command = attitude_command_;
  // The control thread raises the abort flag under this lock; an odometry
  // update arriving before tick() consumes it must not re-arm the scan.
  // The swing scan (GLOSSARY) moves the runtime's HOLD reference through the
  // ordinary position setpoint, so the static attitude command must never be
  // armed when the swing scan is enabled — not even in the brief gap between
  // two segments, where it briefly re-armed and the tight 0.05 m hover limit
  // fired ATTITUDE_SCAN_POSITION_ERROR (stage4-r14, 20 deg segment).
  command.active = attitude_scan_active_ && !b("motion_swing_scan_enabled") &&
                   position_.has_value() &&
                   !attitude_scan_aborted_ && !attitude_scan_abort_pending_ &&
                   fraction > 0.;
  command.offset = attitude_offset_;
  command.config = attitude_controller_config_;
  command.position_enu = position_.value_or(Vec3::Constant(NAN));
  command.velocity_enu = velocity_enu_;
  command.navigation_steady_ns = odom_steady_;
  command.position_limit_m =
      fraction * std::max(0., d("motion_tracking_position_tolerance_m"));
  command.velocity_limit_mps =
      fraction * std::max(0., d("motion_tracking_velocity_tolerance_mps"));
  command.max_navigation_age_s =
      std::min(d("max_localization_age_s"), d("motion_input_timeout_s"));
  if (command.active)
    command.abort_reason.clear();
}

bool OffboardMissionNode::clear_attitude_scan() {
  const bool was_active = attitude_scan_active_ || attitude_scan_sweep_ ||
                          scan_action_active_ || swing_scan_active_;
  attitude_scan_active_ = false;
  scan_action_active_ = false;
  attitude_scan_sweep_ = false;
  attitude_offset_ = {};
  attitude_scan_index_ = 0;
  attitude_scan_segment_started_ = 0;
  attitude_scan_start_pending_since_ = 0;
  swing_scan_active_ = false;
  swing_scan_spec_ = {};
  swing_scan_started_steady_ns_ = 0;
  sync_attitude_command();
  return was_active;
}

void OffboardMissionNode::consume_attitude_scan_abort() {
  if (!attitude_scan_abort_pending_)
    return;
  std::string reason;
  double position_error = 0., velocity_error = 0.;
  {
    std::lock_guard<std::mutex> lock(attitude_command_mutex_);
    reason = attitude_command_.abort_reason;
    position_error = attitude_command_.abort_position_error_m;
    velocity_error = attitude_command_.abort_velocity_error_mps;
  }
  // Latch for the rest of the mission: the same hover would drift again.
  attitude_scan_aborted_ = true;
  attitude_scan_abort_pending_ = false;
  attitude_scan_done_ = true;
  const bool was_active = clear_attitude_scan();
  explore_plan_stamp_ = 0;
  if (!was_active)
    return;
  auto fields = object();
  fields["reason"] = reason;
  fields["position_error_m"] = number(position_error, 6);
  fields["velocity_error_mps"] = number(velocity_error, 6);
  event("attitude_scan_aborted", fields);
}

bool OffboardMissionNode::begin_airborne_observation(PlanResult &result) {
  const bool initial = targeted_initial_scan_enabled();
  if ((!airborne_admission_enabled() && !initial) || !result.observation || !motion_)
    return false;
  note_airborne_blockage();
  const auto hold = motion_->report();
  if (!hold.valid || !hold.stopped || hold.mode != MotionMode::Hold ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict ||
      !motion_stopped() || !map_fresh() ||
      (*position_ - result.source_start).norm() > maps_.map.resolution / 2.)
    return false;
  auto &observation = *result.observation;
  const auto usable = [&](const auto &item) {
    const auto same_pose = [&](const TargetedObservationPose &previous) {
      return (item.pose.position - previous.position).norm() <= maps_.map.resolution / 2. &&
          std::abs(wrap_pi(item.pose.yaw_rad - previous.yaw_rad)) <= .02;
    };
    const bool repeated = initial ?
        std::any_of(initial_scan_attempted_.begin(), initial_scan_attempted_.end(), same_pose) :
        last_admission_scan_pose_ && same_pose(*last_admission_scan_pose_);
    const bool unchanged = (item.pose.position - hold.sample.position_enu).norm() <= 1e-6 &&
        std::abs(wrap_pi(item.pose.yaw_rad - hold.sample.yaw_rad)) <= .02;
    if (repeated || unchanged ||
        !admission_evidence_still_valid(result.revision, item.return_footprint))
      return false;
    if (initial)
      return scan_moves_ < std::min(4, i("initial_scan_max_moves")) &&
          item.required_s <= d("initial_scan_timeout_s") - age(scan_entered_) &&
          item.required_s <= remaining_flight() - config().reserve_s - item.return_s;
    return admission_stay_.can_try(ns(), remaining_flight(), item.return_s,
                                   config().reserve_s, item.required_s);
  };
  auto candidate = observation.candidates.end();
  auto stationary_candidate = observation.candidates.end();
  double best_gain = 0., best_stationary_gain = 0.;
  const bool use_ray_gain = recent_ray_prediction(observation.ray_prediction.get(),
                                                  maps_.map_epoch, ns());
  const double half_cell = maps_.map.resolution / 2.;
  for (auto item = observation.candidates.begin(); item != observation.candidates.end(); ++item) {
    const double gain = (item->pose.visible_count + .25 * item->pose.potential_count +
                         (use_ray_gain ? item->pose.ray_gain : 0.)) / item->required_s;
    if (!usable(*item))
      continue;
    const Vec3 offset = item->pose.position - hold.sample.position_enu;
    const bool stationary = offset.head<2>().norm() <= half_cell &&
                            std::abs(offset.z()) <= half_cell;
    if (stationary && gain > best_stationary_gain) {
      stationary_candidate = item;
      best_stationary_gain = gain;
    }
    if (gain > best_gain) {
      candidate = item;
      best_gain = gain;
    }
  }
  // A translated observation updates the map mid-scan, which changes the
  // motion domain and makes the executor brake before depth evidence arrives.
  // Prefer a stationary yaw view when one can see the bottleneck; the moving
  // fallback remains available for the initial scan and for targets that need
  // parallax.
  if (!initial && stationary_candidate != observation.candidates.end())
    candidate = stationary_candidate;
  if (candidate == observation.candidates.end())
    return false;

  const size_t selected = size_t(candidate - observation.candidates.begin());
  const Vec3 offset = candidate->pose.position - hold.sample.position_enu;
  const std::string action = offset.head<2>().norm() > half_cell ? "lateral" :
      std::abs(offset.z()) > half_cell ? "height" : "yaw";
  airborne_observation_.emplace(ActiveAirborneObservation{
      std::move(observation), selected, 0, latest_depth_observation_id_, maps_.map_epoch,
      localization_epoch_, int64_t(hold.authorization_revision), camera_revision_,
      maps_.observation_revision, maps_.observation_revision, 0, 0, 0, action});
  waypoints_.clear();
  admission_approach_ = false;
  const auto &scan = airborne_observation_->plan.candidates[selected];
  if (initial) {
    ++scan_moves_;
    initial_scan_attempted_.push_back(scan.pose);
    scan_wait_ = "targeted " + airborne_observation_->action + " observation";
    return true;
  }
  last_admission_scan_pose_ = scan.pose;
  auto fields = object();
  fields["initial_missing"] = integer(airborne_observation_->plan.missing.size());
  fields["attempt"] = integer(admission_stay_.attempts + 1);
  fields["goal_enu_m"] = vector_json(scan.pose.position);
  fields["yaw_rad"] = number(scan.pose.yaw_rad, 6);
  fields["return_margin_s"] = number(remaining_flight() - config().reserve_s - scan.return_s, 6);
  fields["action"] = airborne_observation_->action;
  fields["selected_candidate"] = integer(int64_t(selected));
  fields["visible_count"] = integer(int64_t(scan.pose.visible_count));
  fields["potential_count"] = integer(int64_t(scan.pose.potential_count));
  fields["required_s"] = number(scan.required_s, 3);
  event("motion_admission_scan_started", fields);
  return true;
}

bool OffboardMissionNode::begin_airborne_approach(const PlanResult &result) {
  if (!airborne_admission_enabled() || !result.approach || !motion_ || !motion_stopped() ||
      !admission_evidence_still_valid(result.revision, result.approach->return_footprint))
    return false;
  const auto &approach = *result.approach;
  const auto hold = motion_->report();
  if (remaining_flight() < approach.required_s || !hold.valid || !hold.stopped ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict ||
      (*position_ - result.source_start).norm() > maps_.map.resolution / 2.)
    return false;
  admission_approach_ = set_local_route({*position_, approach.goal}, config().max_local_path_m);
  if (admission_approach_) {
    explore_yaw_ = approach.yaw_rad;
    if (phase_ == Phase::Target)
      inspection_view_.reset();
  }
  return admission_approach_;
}

bool OffboardMissionNode::update_airborne_observation(const MotionUpdate &report) {
  auto &observation = *airborne_observation_;
  const auto &scan = observation.plan.candidates[observation.candidate];
  const bool initial = targeted_initial_scan_enabled();
  const bool expired = initial ? !(age(scan_entered_) < d("initial_scan_timeout_s")) :
      admission_stay_.remaining_s(ns()) <= 0.;
  const auto [stop, reason] = safety_required(scan.pose.position);
  const bool context_valid = !expired && observation.map_epoch == maps_.map_epoch &&
      observation.localization_epoch == localization_epoch_ &&
      observation.camera_revision == camera_revision_ &&
      observation.authorization_revision == int64_t(report.authorization_revision) &&
      admission_evidence_still_valid(observation.return_proof_revision, scan.return_footprint) &&
      remaining_flight() > config().reserve_s + scan.return_s;
  if (context_valid)
    observation.return_proof_revision = maps_.observation_revision;
  const bool rejected = observation.generation && report.mode == MotionMode::Hold &&
      report.reason.rfind("MOTION_PLAN_UNAVAILABLE:", 0) == 0 &&
      (motion_target_ - scan.pose.position).norm() <= 1e-6 &&
      std::abs(wrap_pi(motion_target_yaw_ - scan.pose.yaw_rad)) < .02;
  const bool strict_hold = report.valid && report.stopped && report.mode == MotionMode::Hold &&
      report.certificate_kind == MotionCertificateKind::AirborneStrict;
  if (context_valid && !rejected && !stop && !observation.aborting) {
    if (motion_stopped())
      motion_brake_requested_ = false;
    safety(false, "");
    if (!observation.generation && (!strict_hold || !motion_stopped()))
      return true;
    update_motion_input(scan.pose.position, scan.pose.yaw_rad, true, "targeted observation");
    if (!observation.generation) {
      observation.generation = motion_generation_;
      if (initial) {
        auto fields = object();
        fields["generation"] = integer(observation.generation);
        fields["action"] = observation.action;
        fields["goal_enu_m"] = vector_json(scan.pose.position, 6);
        fields["yaw_rad"] = number(scan.pose.yaw_rad, 6);
        fields["reference_duration_scale"] = number(scan.duration_scale, 6);
        fields["attempt"] = integer(scan_moves_);
        event("initial_scan_targeted_action_started", fields);
      }
    }
    const bool admitted = report.admission_generation &&
        *report.admission_generation == observation.generation;
    if (admitted && report.mode == MotionMode::Tracking && !observation.tracking_sample_ns)
      observation.tracking_sample_ns = report.admission_sample_stamp_ns;
    const bool settled = admitted && strict_hold &&
        motion_stopped() && reached(scan.pose.position, maps_.map.resolution / 2.) &&
        std::abs(wrap_pi(yaw_ - scan.pose.yaw_rad)) <= d("yaw_acceptance_rad");
    if (!settled)
      return true;
    if (!observation.aligned_ns) {
      observation.aligned_ns = ns();
      observation.stop_sample_ns = report.admission_sample_stamp_ns;
    }
  } else {
    observation.aborting = true;
    const std::string abort_reason = expired ? "targeted observation deadline" :
        rejected ? report.reason : reason.empty() ? "targeted observation invalidated" : reason;
    safety(true, abort_reason);
    stop_motion(abort_reason);
    if (!strict_hold || !motion_stopped())
      return true;
  }

  const int64_t now = ns();
  const int64_t dwell = int64_t(d("explore_viewpoint_dwell_s") * 1e9);
  const Vec3 travel = report.admission_goal_enu - report.admission_start_enu;
  const auto match = std::find_if(admission_depth_evidence_.rbegin(), admission_depth_evidence_.rend(),
      [&](const FusedDepthEvidence &frame) {
        if (frame.id <= observation.observation_id || frame.sequence > maps_.committed_status_sequence())
          return false;
        const bool endpoint = frame.sample_ns >= observation.aligned_ns + dwell &&
            (frame.position - scan.pose.position).norm() <= maps_.map.resolution / 2. &&
            std::abs(wrap_pi(frame.yaw_rad - scan.pose.yaw_rad)) <= d("yaw_acceptance_rad");
        const bool in_motion = observation.tracking_sample_ns > 0 &&
            frame.sample_ns >= observation.tracking_sample_ns &&
            frame.sample_ns <= observation.stop_sample_ns;
        if (!in_motion)
          return endpoint && stamp_reason(frame.sample_ns, now, d("initial_scan_max_sensor_age_s"),
                                          d("max_future_stamp_skew_s")).empty();
        const double fraction = travel.squaredNorm() > 1e-12 ?
            std::clamp((frame.position - report.admission_start_enu).dot(travel) / travel.squaredNorm(), 0., 1.) : 0.;
        const Vec3 nearest = report.admission_start_enu + fraction * travel;
        return (frame.position - nearest).norm() <= d("initial_scan_max_position_error_m");
      });
  const bool fresh_observation = !observation.aborting && match != admission_depth_evidence_.rend();
  size_t freed = 0, occupied = 0;
  if (fresh_observation && maps_.observation_revision > observation.start_map_revision) {
    Keys changed;
    if (maps_.changes_since(observation.start_map_revision, changed)) {
      for (const auto &cell : observation.plan.missing) {
        if (!changed.count(cell))
          continue;
        occupied += maps_.map.occupied.count(cell);
        freed += maps_.map.free.count(cell) && !maps_.map.occupied.count(cell);
      }
    }
  }
  if (!observation.aborting && !freed && !occupied &&
      age(observation.aligned_ns) < d("initial_scan_heading_timeout_s") + d("explore_viewpoint_dwell_s"))
    return true;
  if (probe_scan_attempts_.size() < 1024)
    for (const auto &cell : observation.plan.missing)
      ++probe_scan_attempts_[cell];
  if (!initial)
    admission_stay_.record_result(freed > 0 && occupied == 0);
  auto fields = object();
  fields["generation"] = integer(observation.generation);
  fields["action"] = observation.action;
  fields["new_free"] = integer(freed);
  fields["new_occupied"] = integer(occupied);
  fields["attempt"] = integer(initial ? scan_moves_ : admission_stay_.attempts);
  fields["stop_sample_ns"] = integer(observation.stop_sample_ns);
  fields["observation_sample_ns"] = fresh_observation ? integer(match->sample_ns) : JsonValue();
  if (fresh_observation) {
    fields["observation_position_enu_m"] = vector_json(match->position, 6);
    fields["observation_yaw_rad"] = number(match->yaw_rad, 6);
    fields["tilt_rad"] = number(match->tilt_rad, 6);
    if (match->pitch_rad)
      fields["pitch_rad"] = number(*match->pitch_rad, 6);
  }
  fields["reason"] = observation.aborting ? "scan stopped" :
      occupied ? "occupied" : freed ? "new free evidence" : "no usable evidence";
  if (!initial || observation.generation)
    event(initial ? "initial_scan_targeted_action_finished" : "motion_admission_scan_finished", fields);

  if (freed && !occupied) {
    admission_retry_.emplace();
    admission_retry_->blocked_route = std::move(observation.plan.blocked_route);
    admission_retry_->yaw_rad = observation.plan.yaw_rad;
  }
  if (initial) {
    scan_anchor_ = report.sample.position_enu;
    rotating_ = false;
    hover_since_ = 0;
  }
  airborne_observation_.reset();
  explore_plan_stamp_ = target_plan_stamp_ = return_plan_stamp_ = 0;
  return false;
}

bool OffboardMissionNode::finish_airborne_leg(const MotionUpdate &report, const Vec3 &requested) {
  if (waypoints_.empty())
    return false;
  if (!report.valid || !report.stopped || report.mode != MotionMode::Hold ||
      !report.admission_generation || *report.admission_generation != motion_generation_ ||
      (report.sample.position_enu - report.admission_goal_enu).norm() > 1e-6 ||
      !reached(report.admission_goal_enu))
    return false;

  const bool moved = (report.admission_goal_enu - report.admission_start_enu).norm() > 1e-6;
  if (moved && phase_ == Phase::Explore &&
      *report.admission_generation != stopped_admission_generation_) {
    // Record the executed outbound leg and its nominal swept box. RETURN can
    // then reuse this corridor (unknown cells inside a box are admissible;
    // occupied cells remain vetoed).
    Path leg{report.admission_start_enu};
    for (size_t j = std::min<size_t>(waypoint_, waypoints_.size());
         j < waypoints_.size(); ++j)
      leg.push_back(waypoints_[j]);
    if (leg.size() < 2 ||
        (leg.back() - report.admission_goal_enu).norm() > 1e-6)
      leg.push_back(report.admission_goal_enu);
    Vec3 lo = leg.front(), hi = leg.front();
    for (const auto &p : leg) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    auto box_limits = motion_limits();
    box_limits.nominal_swept_envelope = true;
    box_limits.nominal_sweep_margin_m = d("motion_nominal_sweep_margin_m");
    box_limits.short_leg_limit_enabled = false;
    const auto box =
        motion_nominal_body_box(lo, hi, motion_state(), box_limits);
    if (!return_corridor_)
      return_corridor_ = std::make_shared<ReturnCorridor>();
    return_corridor_->boxes.push_back(box);
    if (return_corridor_->route.empty())
      return_corridor_->route = leg;
    else if ((return_corridor_->route.back() - leg.front()).norm() <= 1e-6)
      return_corridor_->route.insert(return_corridor_->route.end(),
                                     leg.begin() + 1, leg.end());
    else
      return_corridor_->route.insert(return_corridor_->route.end(),
                                     leg.begin(), leg.end());
    return_corridor_->map_epoch = maps_.map_epoch;
    return_corridor_->map_revision = maps_.observation_revision;
  }
  if (moved && *report.admission_generation != stopped_admission_generation_) {
    stopped_admission_generation_ = *report.admission_generation;
    auto fields = object();
    fields["generation"] = integer(stopped_admission_generation_);
    fields["start_enu_m"] = vector_json(report.admission_start_enu, 6);
    fields["goal_enu_m"] = vector_json(report.admission_goal_enu, 6);
    fields["yaw_rad"] = number(report.sample.yaw_rad, 6);
    fields["stop_sample_ns"] = integer(report.admission_sample_stamp_ns);
    fields["reference_duration_scale"] = number(report.reference_duration_scale, 6);
    if (takeoff_hover_steady_ns_)
      fields["since_takeoff_hover_s"] =
          number((steady_ns() - takeoff_hover_steady_ns_) * 1e-9, 6);
    event("motion_admission_leg_stopped", fields);
    note_admission_leg_stopped();
  }
  if ((report.admission_goal_enu - requested).norm() > 1e-6) {
    rolling_explore_route_.reset();
    ++motion_generation_;
    return false;
  }
  rolling_explore_route_.reset();
  if (initial_scan_handoff_ && initial_scan_handoff_->dispatched)
    initial_scan_handoff_.reset();
  if (admission_approach_ && waypoint_ + 1 == waypoints_.size()) {
    waypoints_.clear();
    admission_approach_ = false;
    inspection_view_.reset();
    return false;
  }
  return true;
}

void OffboardMissionNode::note_admission_leg_stopped() {
  // A moved leg stopped at its goal: a new station, so the old window closes
  // and the next blockage opens a fresh one (GLOSSARY: admission window).
  admission_stay_.started_ns = 0;
  explore_station_restarts_ = 0;
  explore_force_probe_ = false;
  explore_widened_search_ = false;
  if (probe_scan_attempts_.size() > 1024)
    probe_scan_attempts_.clear();
  if (phase_ == Phase::Explore) {
    // EXPLORE unknown-cell observations are a target-level budget: another
    // leg to the same selected goal keeps it, a new goal resets it.
    const double tolerance = std::max(1e-6, maps_.map.resolution);
    if (!explore_goal_ || !admission_budget_goal_ ||
        (*explore_goal_ - *admission_budget_goal_).norm() > tolerance) {
      admission_stay_.attempts = 0;
      admission_stay_.consecutive_without_progress = 0;
      admission_budget_goal_ = explore_goal_;
    }
  } else {
    // RETURN always flies to the same target (home); its observation budget
    // stays per station.
    admission_stay_.attempts = 0;
    admission_stay_.consecutive_without_progress = 0;
    admission_budget_goal_.reset();
  }
  last_admission_scan_pose_.reset();
}

bool OffboardMissionNode::update_admission_deadline() {
  return update_admission_deadline(motion_ ? motion_->report() : MotionUpdate{});
}

bool OffboardMissionNode::update_admission_deadline(const MotionUpdate &report) {
  if (!airborne_admission_enabled() || !admission_stay_.started_ns ||
      admission_stay_.remaining_s(ns()) > 0.)
    return false;
  // One deadline handling per station: after enter_return() the normal return
  // path owns the mission. Without this guard every tick re-emitted the
  // fallback event and re-entered the same branch.
  if (admission_deadline_stay_ns_ != admission_stay_.started_ns) {
    admission_deadline_stay_ns_ = admission_stay_.started_ns;
    admission_deadline_handled_ = false;
  }
  if (admission_deadline_handled_)
    return false;
  if (!airborne_observation_ && report.mode == MotionMode::Tracking &&
      report.admission_generation && *report.admission_generation == motion_generation_)
    return false; // A leg is in flight; its stop opens the next window.
  if (!airborne_observation_ && report.valid && report.stopped && report.mode == MotionMode::Hold &&
      report.admission_generation && *report.admission_generation == motion_generation_ &&
      (report.admission_start_enu - report.admission_goal_enu).norm() > 1e-6 &&
      (report.sample.position_enu - report.admission_goal_enu).norm() < 1e-6 &&
      reached(report.admission_goal_enu))
    return false; // Record the completed leg before evaluating any new station.
  if (report.valid && (report.mode == MotionMode::Tracking || report.mode == MotionMode::Braking)) {
    stop_motion("motion admission station deadline; finish the certified stop");
    return true;
  }
  // A station deadline is a planning/observation stall, not automatically a
  // reason to abandon exploration. Try a bounded probe/replan at the same
  // station before the existing return fallback.
  if (phase_ == Phase::Explore && explore_station_restarts_ < 2 &&
      remaining_flight() > config().reserve_s + 30.) {
    ++explore_station_restarts_;
    admission_stay_.started_ns = 0;
    admission_stay_.attempts = 0;
    admission_stay_.consecutive_without_progress = 0;
    admission_deadline_handled_ = true;
    waypoints_.clear();
    rolling_explore_route_.reset();
    committed_leg_.reset();
    explore_goal_.reset();
    admission_budget_goal_.reset();
    explore_plan_stamp_ = 0;
    explore_force_probe_ = true;
    explore_wait_ = "station deadline; probe/replan at station";
    auto restart = object();
    restart["reason"] = "motion admission station deadline";
    restart["restart"] = integer(int64_t(explore_station_restarts_));
    restart["remaining_s"] = number(remaining_flight(), 3);
    event("explore_station_restart", restart);
    return false;
  }
  // Only now does this window have an outcome. Latching before the deferrals
  // or the stop request consumed the window on a stop-only tick and the
  // fallback never ran (stage4-r8).
  admission_deadline_handled_ = true;
  const std::string reason = "motion admission station deadline exhausted";
  auto fields = object();
  fields["reason"] = reason;
  fields["attempts"] = integer(admission_stay_.attempts);
  fields["retreat_attempts"] = integer(return_retreat_attempts_);
  fields["map_fresh"] = map_fresh();
  if (return_deadline_ns_)
    fields["return_deadline_remaining_s"] =
        number((return_deadline_ns_ - ns()) * 1e-9, 3);
  event("motion_admission_fallback", fields);
  if (phase_ == Phase::Target)
    finish_inspection(reason);
  else if (phase_ == Phase::Explore)
    request_return(reason, true);
  else if (return_goal_ && reached(*return_goal_) && motion_stopped() && report.valid &&
           report.mode == MotionMode::Hold &&
           report.certificate_kind == MotionCertificateKind::AirborneStrict) {
    // The normal return dwell and authorization own descent at home.
    airborne_observation_.reset();
    admission_stay_ = {};
    prepare_return();
  } else {
    // A retreat leg that is still queued owns the return (moving legs were
    // stopped above). A retreat with no route left was rejected or abandoned:
    // before stage4-r7 this branch returned here forever and the vehicle hung
    // in HOLD, so the dead retreat is released and the bounded retry follows.
    if (return_retreat_active_ && !waypoints_.empty())
      return true;
    if (return_retreat_active_)
      abandon_return_retreat("admission deadline with no retreat route");
    if (try_return_retreat())
      return true;
    if (inside_confirmed_column_for_landing()) {
      // Vertical descent inside the surveyed takeoff column is the same
      // evidence the normal return uses at home; take it instead of a fault.
      auto p = object();
      p["reason"] = reason;
      if (position_)
        p["position_enu_m"] = vector_json(*position_, 6);
      event("return_column_landing", p);
      enter_landing(reason + "; no certified return, landing inside confirmed takeoff column");
      return true;
    }
    // Not a certified landing site yet: certify one leg to the nearest point
    // inside the takeoff column and descend there (GLOSSARY: return column
    // landing). Landing in place outside the column can hit structures the map
    // never covers.
    if (try_column_landing_leg())
      return true;
    fault(reason + "; no certified return, configured PX4 takeover required");
  }
  return true;
}

bool OffboardMissionNode::update_return_deadline() {
  // The return global deadline is monotonic: it is set once in enter_return()
  // and no brake, retreat, replanned leg or executor rejection moves it.
  if (phase_ != Phase::Return || !return_deadline_ns_ ||
      return_deadline_handled_ || ns() < return_deadline_ns_)
    return false;
  // At home the normal return dwell and landing authorization own the descent.
  if (return_goal_ && reached(*return_goal_))
    return false;
  // Finish a certified stop before the bounded fallback (once stopped the next
  // tick takes it; latching now would skip the fallback, stage4-r8).
  if (!motion_stopped()) {
    stop_motion("return global deadline; finish the certified stop");
    return true;
  }
  return_deadline_handled_ = true;
  const std::string reason = "return global deadline exhausted";
  auto fields = object();
  fields["reason"] = reason;
  fields["deadline_s"] = number(d("return_deadline_s"), 3);
  fields["retreat_attempts"] = integer(return_retreat_attempts_);
  fields["map_fresh"] = map_fresh();
  if (position_)
    fields["position_enu_m"] = vector_json(*position_, 6);
  event("return_deadline_fallback", fields);
  if (return_retreat_active_)
    abandon_return_retreat(reason);
  if (inside_confirmed_column_for_landing()) {
    // Same evidence the admission-deadline fallback uses: vertical descent
    // inside the surveyed takeoff column instead of a PX4 takeover fault.
    auto p = object();
    p["reason"] = reason;
    if (position_)
      p["position_enu_m"] = vector_json(*position_, 6);
    event("return_column_landing", p);
    enter_landing(reason +
                  "; no certified return within the return deadline, landing inside confirmed takeoff column");
    return true;
  }
  // Same fallback landing leg as the admission-deadline chain.
  if (try_column_landing_leg())
    return true;
  fault(reason +
        "; no certified return within the return deadline, configured PX4 takeover required");
  return true;
}

void OffboardMissionNode::abandon_return_retreat(const std::string &why) {
  if (!return_retreat_active_)
    return;
  return_retreat_active_ = false;
  return_retreat_to_column_ = false;
  // An executor rejection is about the proven stop itself, not about the leg
  // ending; retrying the same stop spends the bounded recovery budget on the
  // same certificate (stage4-r9 spent both attempts on one stop).
  if (why.rfind("executor rejected retreat leg", 0) == 0 &&
      return_retreat_proven_stop_) {
    return_retreat_rejected_stops_.push_back(*return_retreat_proven_stop_);
    if (return_retreat_rejected_stops_.size() > 8)
      return_retreat_rejected_stops_.erase(return_retreat_rejected_stops_.begin());
  }
  return_retreat_proven_stop_.reset();
  auto p = object();
  p["reason"] = why;
  if (return_retreat_target_)
    p["target_enu_m"] = vector_json(*return_retreat_target_, 6);
  p["attempt"] = integer(return_retreat_attempts_);
  p["rejected_stops"] = integer(int64_t(return_retreat_rejected_stops_.size()));
  return_retreat_target_.reset();
  waypoints_.clear();
  waypoint_ = 0;
  return_plan_stamp_ = 0;
  event("return_retreat_abandoned", p);
}

bool OffboardMissionNode::inside_confirmed_column_for_landing() const {
  return position_ && home_ && inside_confirmed_column(*position_);
}

bool OffboardMissionNode::inside_confirmed_column(const Vec3 &position) const {
  if (!home_)
    return false;
  const auto domain = motion_domain();
  if (!domain.column || !domain.column->confirmed)
    return false;
  const auto &column = *domain.column;
  const double body = std::max(0., d("motion_body_radius_m"));
  const double horizontal = (position.head<2>() - column.center_enu.head<2>()).norm();
  return std::isfinite(horizontal) && horizontal + body <= column.radius_m &&
         position.z() <= column.z_max_m && position.z() >= column.z_min_m;
}

bool OffboardMissionNode::try_column_landing_leg() {
  // Fallback landing leg (GLOSSARY: return column landing): when no certified
  // return or retreat exists, the only ground area whose full descent was
  // surveyed is the confirmed takeoff column. Certify one leg to the nearest
  // point inside it and descend there; landing in place outside the column can
  // hit structures the map never covers (stage4-r9/r12 hit the power plant at
  // z ~1.95 m, below the mapped band).
  if (phase_ != Phase::Return || !position_ || return_retreat_active_ ||
      column_landing_attempted_ || !motion_)
    return false;
  const auto domain = motion_domain();
  if (!domain.column || !domain.column->confirmed)
    return false;
  const auto &column = *domain.column;
  const double body = std::max(0., d("motion_body_radius_m"));
  const double margin = std::max(0., d("motion_map_margin_m"));
  const double radius = column.radius_m - body - margin;
  if (!(radius > 0.) || !std::isfinite(radius))
    return false;
  const Eigen::Vector2d horizontal =
      position_->head<2>() - column.center_enu.head<2>();
  const double distance = horizontal.norm();
  if (!std::isfinite(distance))
    return false;
  Vec3 target = *position_;
  if (distance > radius)
    target.head<2>() = column.center_enu.head<2>() + horizontal * (radius / distance);
  target.z() = std::clamp(target.z(), column.z_min_m, column.z_max_m);
  const auto reject = [&](const std::string &why) {
    column_landing_attempted_ = true; // One attempt per return, success or not.
    auto fields = object();
    fields["reason"] = why;
    fields["target_enu_m"] = vector_json(target, 6);
    fields["column_center_enu_m"] = vector_json(column.center_enu, 6);
    fields["column_radius_m"] = number(column.radius_m, 3);
    fields["distance_to_column_m"] = number(distance, 3);
    if (position_)
      fields["position_enu_m"] = vector_json(*position_, 6);
    event("return_column_landing_leg_rejected", fields);
    return false;
  };
  if ((target - *position_).norm() <= return_retreat_tolerance())
    return reject("already an admissible landing site");
  auto limits = motion_limits();
  limits.robust_airborne_admission = airborne_admission_enabled();
  const auto state = motion_->planning_state(motion_state(), uint64_t(mission_started_));
  const double minimum_leg = limits.robust_airborne_admission && domain.map
      ? d("target_acceptance_m") + domain.map->resolution : 0.;
  auto leg = limits.robust_airborne_admission
      ? prepare_airborne_leg(domain, state, target, yaw_, limits, minimum_leg, {},
                             build_motion_plan_nominal)
      : build_motion_plan(domain, state, {*position_, target}, yaw_, limits);
  if (!leg.plan || leg.plan->route.size() < 2)
    return reject("no certified leg: " +
                  (leg.reason.empty() ? std::string("MOTION_PLAN_UNAVAILABLE")
                                      : leg.reason));
  const Vec3 proved = leg.plan->route.back();
  if ((proved - *position_).norm() <= return_retreat_tolerance())
    return reject("proved endpoint collapses onto the current position");
  if (!inside_confirmed_column(proved))
    return reject("proved endpoint is outside the confirmed takeoff column");
  column_landing_attempted_ = true;
  return_retreat_to_column_ = true;
  return_retreat_active_ = true;
  return_retreat_target_ = proved;
  return_retreat_proven_stop_.reset();
  return_retreat_yaw_ = leg.plan->goal_yaw_rad;
  waypoints_.assign(leg.plan->route.begin() + 1, leg.plan->route.end());
  waypoint_ = 0;
  publish_path();
  return_plan_stamp_ = 0;
  auto fields = object();
  fields["target_enu_m"] = vector_json(proved, 6);
  fields["column_center_enu_m"] = vector_json(column.center_enu, 6);
  fields["column_radius_m"] = number(column.radius_m, 3);
  fields["duration_s"] = number(leg.plan->duration_s, 3);
  event("return_column_landing_leg", fields);
  return true;
}
Path OffboardMissionNode::inspection_goals(const Vec3 &target) const {
  if (!position_)
    return {};
  Eigen::Vector2d from = position_->head<2>() - target.head<2>();
  if (from.norm() < 1e-6)
    from = {std::cos(yaw_), std::sin(yaw_)};
  else
    from.normalize();
  double base = std::atan2(from.y(), from.x()), radius = d("target_standoff_m"),
         height = d("inspection_altitude_m");
  int count = std::max(1, i("inspection_orbit_points"));
  Path goals;
  for (int j = 0; j < count; ++j) {
    double angle = base + j * 2 * pi / count;
    goals.emplace_back(target.x() + radius * std::cos(angle),
                       target.y() + radius * std::sin(angle), height);
  }
  return goals;
}
} // namespace powerplant
