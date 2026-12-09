#define POWERPLANT_MAPPER_TESTING
#include "../src/voxel_mapper_node.cpp"
#include <gtest/gtest.h>

namespace powerplant {
class MapperRosEnvironment : public ::testing::Environment {
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
auto mapper_environment =
    ::testing::AddGlobalTestEnvironment(new MapperRosEnvironment);
struct MapperTestAccess {
  static void projection_follows_aircraft_outside_local_crop() {
    VoxelMapperNode n;
    n.position_ = Vec3(50,60,2);
    n.have_pose_ = true;
    n.set_parameter(rclcpp::Parameter("use_fixed_grid_bounds",true));
    n.set_parameter(rclcpp::Parameter("grid_min_x_m",-1.0));
    n.set_parameter(rclcpp::Parameter("grid_max_x_m",1.0));
    n.set_parameter(rclcpp::Parameter("grid_min_y_m",-1.0));
    n.set_parameter(rclcpp::Parameter("grid_max_y_m",1.0));
    n.set_parameter(rclcpp::Parameter("grid_z_min_m",4.0));
    n.set_parameter(rclcpp::Parameter("grid_z_max_m",6.0));
    n.set_parameter(rclcpp::Parameter("use_flight_height_grid_band",true));
    n.grid_.insert_rays({Vec3(50.125,60.125,2.125)},
                         {Vec3(51.125,60.125,2.125)});
    auto grid = n.projection_grid();
    ASSERT_TRUE(grid);
    const int x=int((50.125-grid->x)/grid->resolution),
              y=int((60.125-grid->y)/grid->resolution);
    ASSERT_GE(x,0); ASSERT_GE(y,0);
    ASSERT_LT(x,grid->width); ASSERT_LT(y,grid->height);
    EXPECT_EQ(grid->data[y*grid->width+x],0);
    const int absent_x=int((10.125-grid->x)/grid->resolution),
              absent_y=int((10.125-grid->y)/grid->resolution);
    EXPECT_EQ(grid->data[absent_y*grid->width+absent_x],-1);
    n.set_parameter(rclcpp::Parameter("use_flight_height_grid_band",false));
    const auto wrong_height = n.projection_grid();
    ASSERT_TRUE(wrong_height);
    EXPECT_TRUE(std::all_of(wrong_height->data.begin(), wrong_height->data.end(),
                           [](int8_t value) { return value == -1; }));
  }
  static Odom pose(int64_t sample) {
    Odom msg;
    msg.header.stamp = rclcpp::Time(sample);
    msg.header.frame_id = "map";
    msg.child_frame_id = "base_link";
    msg.pose.pose.orientation.w = 1;
    msg.pose.pose.position.z = 5;
    for (int i : {0, 7, 14, 21, 28, 35})
      msg.pose.covariance[i] = .1;
    return msg;
  }
  static void health(VoxelMapperNode &n, int64_t sample, int64_t epoch = 1) {
    auto status = object();
    status["navigation_sample_ns"] = integer(sample);
    status["status_stamp_ns"] = integer(n.ns());
    status["status_sequence"] = integer(n.source_sequence_ + 1);
    status["localization_epoch"] = integer(epoch);
    status["uwb_input_healthy"] = true;
    status["has_independent_position"] = true;
    n.localization_status(serialize(status));
  }
  static void duplicate_and_old_pose() {
    VoxelMapperNode n;
    const int64_t sample = n.ns() - 50000000;
    health(n, sample);
    n.odom(pose(sample));
    ASSERT_TRUE(n.localization_reason().empty());
    const auto epoch = n.map_epoch_;
    n.grid_.insert_points({Vec3(1, 2, 3)});
    auto duplicate = pose(sample);
    duplicate.pose.pose.position.x = 100;
    n.odom(duplicate);
    n.odom(pose(sample - 500000000));
    EXPECT_EQ(n.map_epoch_, epoch);
    EXPECT_EQ(n.grid_.cells.size(), 1u);
    EXPECT_EQ(n.position_.x(), 0);
    EXPECT_EQ(n.history_.samples.size(), 1u);
    EXPECT_TRUE(n.localization_reason().empty());
  }
  static void bad_quality_and_recovery() {
    VoxelMapperNode n;
    const int64_t sample = n.ns() - 50000000;
    health(n, sample);
    n.odom(pose(sample));
    n.grid_.insert_points({Vec3(1, 2, 3)});
    auto bad = pose(sample + 1);
    bad.pose.covariance[0] = 5;
    n.odom(bad);
    EXPECT_FALSE(n.pose_quality_valid_);
    EXPECT_TRUE(n.history_.samples.empty());
    EXPECT_EQ(n.grid_.cells.size(), 1u); // Freeze evidence, do not invent free.
    health(n, sample);
    n.odom(pose(sample));
    EXPECT_FALSE(n.pose_quality_valid_); // Old good pose cannot undo new fault.
    n.odom(pose(sample + 2));
    EXPECT_TRUE(n.localization_reason().empty());
    auto bad_yaw = pose(sample + 3);
    bad_yaw.pose.covariance[35] = 1;
    n.odom(bad_yaw);
    EXPECT_FALSE(n.pose_quality_valid_);
  }
  static void paused_clock_and_stale_sensor() {
    VoxelMapperNode n;
    n.set_parameter(rclcpp::Parameter("startup_gate_enabled", false));
    const int64_t sample = n.ns() - 50000000;
    health(n, sample);
    n.odom(pose(sample));
    n.pose_received_steady_ = steady_ns() - 1000000000;
    EXPECT_FALSE(n.localization_reason().empty());
    n.pose_received_steady_ = steady_ns();
    Image::SharedPtr image = std::make_shared<Image>();
    image->header.stamp = rclcpp::Time(sample - 3000000000);
    n.queue(Image::ConstSharedPtr(image), 0);
    EXPECT_TRUE(n.pending_.empty());
    EXPECT_EQ(n.rejected_sensor_, 1);
  }
  static void explicit_reset_and_gate_epoch() {
    VoxelMapperNode n;
    const int64_t sample = n.ns() - 50000000;
    health(n, sample);
    n.odom(pose(sample));
    auto epoch = n.map_epoch_;
    ASSERT_TRUE(n.enabled()); // Startup gate clearing must not reset the frame.
    EXPECT_EQ(n.map_epoch_, epoch);
    health(n, sample);
    health(n, sample + 1, 2);
    EXPECT_NE(n.map_epoch_, epoch);
    EXPECT_FALSE(n.pose_quality_valid_);
    EXPECT_TRUE(n.history_.samples.empty());
    auto reset_epoch = n.map_epoch_;
    health(n, sample, 1);
    EXPECT_EQ(n.map_epoch_, reset_epoch); // Late reset status cannot roll back.
  }
  static void calibration_arrives_after_depth() {
    VoxelMapperNode n;
    n.set_parameter(rclcpp::Parameter("startup_gate_enabled", false));
    const int64_t sample = n.ns() - 200000000;
    health(n, sample);
    n.odom(pose(sample));
    n.odom(pose(sample + 100000000));
    auto image = std::make_shared<Image>();
    image->header.stamp = rclcpp::Time(sample + 50000000);
    image->header.frame_id = "camera_optical";
    image->width = image->height = 1;
    image->encoding = "32FC1";
    image->step = 4;
    image->data = {0, 0, 0, 64}; // One little-endian float32 depth of 2 m.
    n.queue(Image::ConstSharedPtr(image), 0);
    EXPECT_EQ(n.depth_count_, 0);
    EXPECT_TRUE(n.grid_.cells.empty());
    ASSERT_EQ(n.pending_.size(), 1u);
    auto info = std::make_shared<Info>();
    info->header = image->header;
    info->width = info->height = 1;
    info->k = {100., 0., 0., 0., 100., 0., 0., 0., 1.};
    n.infos_.push_back(info);
    n.drain();
    EXPECT_EQ(n.depth_count_, 1);
    EXPECT_TRUE(n.pending_.empty());
    EXPECT_TRUE(n.camera_intrinsics_["camera_info_valid"].asBool());
    EXPECT_DOUBLE_EQ(n.camera_intrinsics_["fx"].asDouble(), 100.);
  }
  static void ground_and_isolated_depth_returns() {
    VoxelMapperNode n;
    n.grid_.ground_filter = GroundFilter(0., .1, n.grid_.resolution);
    n.grid_.evidence.enabled = true;
    const int64_t stamp = n.ns();
    Image image;
    image.header.stamp = rclcpp::Time(stamp);
    image.header.frame_id = "camera_optical";
    image.width = image.height = 1;
    image.encoding = "32FC1";
    image.step = 4;
    image.data = {0, 0, 0, 64};  // Float32 depth of 2 m.
    auto info = std::make_shared<Info>();
    info->header = image.header;
    info->width = info->height = 1;
    info->k = {100., 0., 0., 0., 100., 0., 0., 0., 1.};
    n.infos_.push_back(info);

    const Quat downward(Eigen::AngleAxisd(pi / 2, Vec3::UnitY()));
    ASSERT_GT(n.insert_depth(image, {stamp, {0, 0, 2}, downward}), 0u);
    EXPECT_EQ(n.depth_fusion_["ground_returns"].asInt(), 1);
    const auto ground = n.grid_.snapshot(1024);
    EXPECT_GT(ground.free, 0u);
    EXPECT_EQ(ground.occupied, 0u);
    for (const auto &point : ground.points)
      EXPECT_GE(point[2], .125f);
    const auto ground_rays = n.ray_snapshot(n.ns());
    ASSERT_EQ(ground_rays.rays.size(), 1u);
    EXPECT_TRUE(ground_rays.rays[0].has_free);
    EXPECT_FALSE(ground_rays.rays[0].has_hit);
    EXPECT_LT(ground_rays.rays[0].endpoint.z(), .1);
    EXPECT_DOUBLE_EQ(ground_rays.rays[0].free_end.z(), .1);

    n.clear();
    EXPECT_EQ(n.insert_depth(image, {stamp, {0, 0, 2}, Quat::Identity()}), 0u);
    EXPECT_EQ(n.depth_fusion_["isolated_returns"].asInt(), 1);
    EXPECT_EQ(n.grid_.candidate_count(), 1u);
    EXPECT_EQ(n.grid_.snapshot(1024).occupied, 0u);
    EXPECT_TRUE(n.depth_last_observation_["valid_yaw_sectors"].empty());
    EXPECT_GT(n.grid_.snapshot(1024).uncertain, 0u);
    const auto weak_rays = n.ray_snapshot(n.ns());
    ASSERT_EQ(weak_rays.rays.size(), 1u);
    EXPECT_TRUE(weak_rays.rays[0].has_hit);
    EXPECT_FALSE(weak_rays.rays[0].has_free);
    EXPECT_EQ(weak_rays.rays[0].surface, SurfaceClass::isolated);
  }

  static void ground_filter_applies_to_lidar_and_cloud() {
    VoxelMapperNode n;
    n.grid_.ground_filter = GroundFilter(0., .1, n.grid_.resolution);
    const int64_t stamp = n.ns();
    const StampedPose pose{stamp, Vec3(0, 0, .1), Quat::Identity()};
    n.history_.add(pose);
    Scan scan;
    scan.range_min = .25;
    scan.range_max = 10.;
    scan.angle_increment = .1;
    scan.ranges = {1., 1., 1.};
    EXPECT_EQ(n.insert_scan(scan, stamp), 0u);
    EXPECT_EQ(n.lidar_fusion_["ground_returns"].asInt(), 3);
    EXPECT_EQ(n.grid_.snapshot(1024).observed, 0u);

    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(stamp);
    header.frame_id = "base_link";
    n.insert_cloud(cloud_message(header, {{1.f, 0.f, 0.f, 1.f},
                                          {2.f, 0.f, 1.f, 1.f}}, false), pose);
    EXPECT_EQ(n.cloud_fusion_["ground_returns"].asInt(), 1);
    EXPECT_EQ(n.grid_.snapshot(1024).occupied, 1u);
  }

  static void depth_evidence_keeps_hit_and_truncates_near_silhouette() {
    VoxelMapperNode n;
    n.set_parameter(rclcpp::Parameter("depth_stride_px", 1));
    const int64_t stamp = n.ns() - 1000000;
    cv::Mat depth(16, 16, CV_32FC1, cv::Scalar(4.));
    depth.colRange(0, 4).setTo(1.);
    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(stamp);
    header.frame_id = "camera_optical";
    const auto image = cv_bridge::CvImage(header, "32FC1", depth).toImageMsg();
    auto info = std::make_shared<Info>();
    info->header = header;
    info->width = info->height = 16;
    info->k = {20., 0., 8., 0., 20., 8., 0., 0., 1.};
    n.infos_.push_back(info);
    const StampedPose pose{stamp, Vec3(0, 0, 2), Quat::Identity()};
    ASSERT_GT(n.insert_depth(*image, pose), 0u);
    const auto strict_cells = n.grid_.cells;
    const auto snapshot = n.ray_snapshot(n.ns());
    ASSERT_EQ(snapshot.rays.size(), 256u);
    auto boundary = std::find_if(snapshot.rays.begin(), snapshot.rays.end(),
        [](const SensorRay &ray) {
          return ray.depth_edge && ray.endpoint.x() - ray.origin.x() > 3. &&
                 ray.depth_jump_m > 2.;
        });
    ASSERT_NE(boundary, snapshot.rays.end());
    EXPECT_TRUE(boundary->has_hit);
    EXPECT_TRUE(boundary->has_free);
    EXPECT_DOUBLE_EQ(boundary->free_support_slope, 0.);
    EXPECT_NEAR(boundary->free_begin.x() - boundary->origin.x(), .25, 1e-10);
    EXPECT_NEAR(boundary->free_end.x() - boundary->origin.x(), 1., 1e-10);
    EXPECT_NEAR(boundary->endpoint.x() - boundary->origin.x(), 4., 1e-10);
    EXPECT_TRUE(std::any_of(snapshot.rays.begin(), snapshot.rays.end(),
        [](const SensorRay &ray) { return ray.free_support_slope > 0. && !ray.depth_edge; }));

    n.clear();
    ASSERT_TRUE(n.set_parameter(rclcpp::Parameter("ray_evidence_enabled", false)).successful);
    ASSERT_GT(n.insert_depth(*image, pose), 0u);
    EXPECT_EQ(n.grid_.cells, strict_cells);
    EXPECT_TRUE(n.ray_snapshot(n.ns()).rays.empty());
  }

  static void lidar_rays_keep_their_own_pose_and_wire_metadata() {
    VoxelMapperNode n;
    const int64_t stamp = n.ns() - 100000000;
    EXPECT_FALSE(n.history_.add({stamp, Vec3(0, 0, 2),
                                 Quat(Eigen::AngleAxisd(.3, Vec3::UnitY()))}));
    EXPECT_FALSE(n.history_.add({stamp + 40000000, Vec3(.4, 0, 2.4),
                                 Quat(Eigen::AngleAxisd(.5, Vec3::UnitY()))}));
    Scan scan;
    scan.angle_min = 0.;
    scan.angle_increment = .1;
    scan.time_increment = .01;
    scan.range_min = .25;
    scan.range_max = 10.;
    scan.ranges = {2.f, std::numeric_limits<float>::infinity(), 2.f};
    ASSERT_GT(n.insert_scan(scan, stamp), 0u);
    const auto snapshot = n.ray_snapshot(n.ns());
    ASSERT_EQ(snapshot.rays.size(), 2u);
    EXPECT_EQ(snapshot.rays.front().stamp_ns, stamp);
    EXPECT_EQ(snapshot.rays.back().stamp_ns, stamp + 20000000);
    EXPECT_NEAR(snapshot.rays.front().origin.z(), 2., 1e-10);
    EXPECT_NEAR(snapshot.rays.back().origin.z(), 2.2, 1e-10);
    for (const auto &ray : snapshot.rays) {
      EXPECT_EQ(ray.source, MappingSource::lidar);
      EXPECT_TRUE(ray.has_hit);
      EXPECT_TRUE(ray.has_free);
      EXPECT_NEAR((ray.free_begin - ray.origin).norm(), .25, 1e-10);
      EXPECT_GT(std::abs(ray.endpoint.z() - ray.origin.z()), .5);
      EXPECT_NEAR(ray.plane_normal.dot(ray.endpoint - ray.origin), 0., 1e-10);
    }
    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(snapshot.stamp_ns);
    header.frame_id = "map";
    constexpr int64_t sequence = 36;
    auto wire = encode_ray_evidence(header, snapshot, sequence);
    EXPECT_TRUE(ray_wire_matches_identity(wire, snapshot.epoch, sequence));
    EXPECT_FALSE(ray_wire_matches_identity(wire, snapshot.epoch + 1, sequence));
    EXPECT_FALSE(ray_wire_matches_identity(wire, snapshot.epoch, sequence + 1));
    const auto decoded = decode_ray_evidence(wire, snapshot.epoch, snapshot.revision, sequence);
    ASSERT_EQ(decoded->rays.size(), 2u);
    EXPECT_EQ(decoded->stamp_ns, snapshot.stamp_ns);
    EXPECT_EQ(decoded->epoch, snapshot.epoch);
    EXPECT_EQ(decoded->revision, snapshot.revision);
    EXPECT_EQ(decoded->status_sequence, sequence);
    EXPECT_EQ(decoded->rays.back().stamp_ns, snapshot.rays.back().stamp_ns);
    EXPECT_TRUE(decoded->rays.back().endpoint.isApprox(snapshot.rays.back().endpoint, 1e-6));
    EXPECT_TRUE(decoded->rays.back().plane_normal.isApprox(snapshot.rays.back().plane_normal, 1e-6));
    EXPECT_THROW(decode_ray_evidence(wire, snapshot.epoch + 1, snapshot.revision, sequence),
                 std::invalid_argument);
    EXPECT_THROW(decode_ray_evidence(wire, snapshot.epoch, snapshot.revision, sequence + 1),
                 std::invalid_argument);
    ++wire.fields.front().offset;
    EXPECT_THROW(decode_ray_evidence(wire, snapshot.epoch, snapshot.revision, sequence),
                 std::invalid_argument);

    const auto expired = n.ray_snapshot(snapshot.stamp_ns + n.ray_age_limit_ns_);
    EXPECT_TRUE(expired.rays.empty());
    EXPECT_GT(expired.revision, snapshot.revision);
    ASSERT_GT(n.insert_scan(scan, stamp), 0u);
    ASSERT_FALSE(n.ray_snapshot(n.ns()).rays.empty());
    n.reset_epoch("test relocalization");
    const auto reset = n.ray_snapshot(n.ns());
    EXPECT_NE(reset.epoch, snapshot.epoch);
    EXPECT_TRUE(reset.rays.empty());
  }

  static void slow_rotation_preserves_distinct_ray_coverage() {
    VoxelMapperNode n;
    const Vec3 origin(0, 0, 2.);
    const int64_t first = n.ns() - 1000000000;
    for (int i = 0; i < 12; ++i) {
      const double yaw = std::min(i, 4) * .12;
      const Quat rotation(Eigen::AngleAxisd(yaw, Vec3::UnitZ()));
      const Vec3 endpoint = origin + rotation * Vec3(2., 0., 0.);
      auto ray = n.make_sensor_ray(origin, endpoint, first + i * 10000000,
                                   MappingSource::depth, SurfaceClass::strong, true, .1, 1.);
      n.remember_rays({ray}, MappingSource::depth, origin, rotation);
    }
    const auto snapshot = n.ray_snapshot(n.ns());
    ASSERT_EQ(snapshot.rays.size(), 3u);
    EXPECT_EQ(snapshot.rays[0].stamp_ns, first + 10000000);
    EXPECT_EQ(snapshot.rays[1].stamp_ns, first + 30000000);
    EXPECT_EQ(snapshot.rays[2].stamp_ns, first + 110000000);
  }
};
TEST(MapperHealth, DuplicateAndDelayedPoseDoNotResetOrRefreshMap) {
  MapperTestAccess::duplicate_and_old_pose();
}
TEST(MapperHealth, PositionAndYawQualityFreezeIntegrationUntilNewGoodPose) {
  MapperTestAccess::bad_quality_and_recovery();
}
TEST(MapperHealth, SteadyWatchdogAndStaleSamplesAreChecked) {
  MapperTestAccess::paused_clock_and_stale_sensor();
}
TEST(MapperHealth, ExplicitEstimatorResetChangesEpochButStartupGateDoesNot) {
  MapperTestAccess::explicit_reset_and_gate_epoch();
}
TEST(MapperHealth, DepthBeforeCameraInfoWaitsWithoutFusingNominalIntrinsics) {
  MapperTestAccess::calibration_arrives_after_depth();
}
TEST(MapperHealth, ProjectionIncludesAircraftAndLowScanBandOutsideTaskCrop) {
  MapperTestAccess::projection_follows_aircraft_outside_local_crop();
}
TEST(MapperHealth, GroundDepthRetainsFreePrefixAndIsolatedDepthDoesNotCountForCoverage) {
  MapperTestAccess::ground_and_isolated_depth_returns();
}
TEST(MapperHealth, GroundCutoffAppliesToLaserAndCloudInMapCoordinates) {
  MapperTestAccess::ground_filter_applies_to_lidar_and_cloud();
}
TEST(MapperHealth, DepthEdgeTruncatesOnlySupplementalRayFreeEvidence) {
  MapperTestAccess::depth_evidence_keeps_hit_and_truncates_near_silhouette();
}
TEST(MapperHealth, RayPayloadKeepsPerBeamLidarHeightDirectionAndTime) {
  MapperTestAccess::lidar_rays_keep_their_own_pose_and_wire_metadata();
}
TEST(MapperHealth, SlowRotationAndRepeatedViewRetainDistinctRayCoverage) {
  MapperTestAccess::slow_rotation_preserves_distinct_ray_coverage();
}
} // namespace powerplant
