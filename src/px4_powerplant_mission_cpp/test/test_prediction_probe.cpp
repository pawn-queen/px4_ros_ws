#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"
#include "px4_powerplant_mission_cpp/prediction_probe.hpp"
#include "px4_powerplant_mission_cpp/first_leg_candidate.hpp"
#include "px4_powerplant_mission_cpp/continuation_evidence.hpp"
#include "px4_powerplant_mission_cpp/ray_evidence.hpp"
#include "px4_powerplant_mission_cpp/switch_point.hpp"
#include "px4_powerplant_mission_cpp/safe_region.hpp"
#include <gtest/gtest.h>

using namespace powerplant;

namespace {
std::shared_ptr<PlanningMap> grid_map() {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-40, -40, -20}, Key{40, 40, 20}};
  return map;
}

MotionSafetyDomain probe_domain(
    const std::shared_ptr<PlanningMap> &map,
    std::optional<ConfirmedColumn> column = std::nullopt) {
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 11;
  domain.revision = 1;
  domain.certificate_kind = MotionCertificateKind::AirborneStrict;
  if (column)
    domain.column = *column;
  return domain;
}

PredictionSnapshot snapshot_around(const PlanningMap &map, const Vec3 &station,
                                   double window = 4.) {
  PredictionConfig c;
  c.window_m = window;
  c.resolution_m = map.resolution;
  c.evidence_range_m = 2.;
  c.contact_m = .35;
  return build_prediction_snapshot(map, station, c, 7);
}
} // namespace

namespace {
constexpr int64_t ray_time = 10000000000LL;

SensorRay depth_ray(const Vec3 &origin = Vec3(.125, .125, .125),
                    const Vec3 &endpoint = Vec3(2.125, .125, .125)) {
  SensorRay ray;
  ray.origin = ray.free_begin = origin;
  ray.endpoint = ray.free_end = endpoint;
  ray.stamp_ns = ray_time;
  ray.has_free = ray.has_hit = true;
  ray.free_support_slope = 1.;
  return ray;
}

std::shared_ptr<SensorRaySnapshot> ray_packet(std::vector<SensorRay> rays) {
  auto packet = std::make_shared<SensorRaySnapshot>();
  packet->epoch = 11;
  packet->revision = 3;
  packet->stamp_ns = ray_time + 100000000LL;
  packet->rays = std::move(rays);
  return packet;
}

PredictionConfig kernel_config() {
  PredictionConfig config;
  config.model = PredictionModel::RayKernel;
  config.window_m = 4.;
  config.cell_threshold = .85;
  return config;
}

PredictionSnapshot ray_prediction(
    const PlanningMap &map, std::shared_ptr<const SensorRaySnapshot> packet,
    const PredictionConfig &config = kernel_config(), int64_t evaluation_stamp_ns = 0) {
  return build_prediction_snapshot(map, Vec3(1., 0., 0.), config, 7, {},
                                   std::move(packet), evaluation_stamp_ns);
}
} // namespace

TEST(RayKernel, SeparatesEndpointAndFreePrefixAndRetainsEvidence) {
  auto map = grid_map();
  map->free.insert({0, 0, 0});
  const auto prediction = ray_prediction(*map, ray_packet({depth_ray()}));
  const Key prefix{4, 0, 0}, endpoint{8, 0, 0}, behind{10, 0, 0};
  const auto free = prediction.query_cell(prefix);
  const auto hit = prediction.query_cell(endpoint);
  ASSERT_TRUE(free);
  ASSERT_TRUE(hit);
  EXPECT_DOUBLE_EQ(free->free_evidence, 1.);
  EXPECT_DOUBLE_EQ(free->occupied_evidence, 0.);
  EXPECT_TRUE(free->connected_to_observed_free);
  EXPECT_EQ(free->independent_views, 1u);
  EXPECT_EQ(free->source_ray_index, 0u);
  EXPECT_EQ(free->source_stamp_ns, ray_time);
  EXPECT_DOUBLE_EQ(free->newest_observation_age_s, .1);
  EXPECT_EQ(free->valid_until_ns, ray_time + 30000000000LL);
  EXPECT_DOUBLE_EQ(hit->free_evidence, 0.);
  EXPECT_DOUBLE_EQ(hit->occupied_evidence, 1.);
  EXPECT_GT(hit->obstacle_probability, free->obstacle_probability);
  EXPECT_FALSE(prediction.query_cell(behind));
  EXPECT_FALSE(prediction.query_cell(Key{0, 0, 0}));

  const auto frozen = prediction.materialize(Keys{prefix});
  EXPECT_EQ(frozen.ray_revision, 3);
  ASSERT_TRUE(frozen.find_cell(prefix));
  EXPECT_DOUBLE_EQ(frozen.find_cell(prefix)->obstacle_probability, free->obstacle_probability);
  EXPECT_FALSE(frozen.query_cell(endpoint));
  const MotionSafetyBox box{Vec3(1.01, .01, .01), Vec3(1.24, .24, .24)};
  const auto authorization =
      authorize_probe_box(probe_domain(map), frozen, box, kernel_config(), 100, true);
  EXPECT_TRUE(authorization.authorized) << authorization.reason;
  EXPECT_EQ(authorization.predicted_keys, Keys{prefix});
  map->occupied.insert(prefix);
  EXPECT_EQ(authorize_probe_box(probe_domain(map), frozen, box, kernel_config()).reason,
            "OCCUPIED_PROBE_ENVELOPE");
}

TEST(RayKernel, EndpointCellRetainsItsVoteWithASmallKernel) {
  auto map = grid_map();
  auto config = kernel_config();
  config.kernel_occupied_bandwidth_m = .02;
  const auto ray = depth_ray(Vec3(.125, .125, .125), Vec3(2.01, .01, .01));
  const auto prediction = ray_prediction(*map, ray_packet({ray}), config);
  const auto hit = prediction.query_cell(key(ray.endpoint, map->resolution));
  ASSERT_TRUE(hit);
  EXPECT_DOUBLE_EQ(hit->occupied_evidence, 1.);
  EXPECT_DOUBLE_EQ(hit->free_evidence, 0.);
}

TEST(RayKernel, RepeatedViewsHaveOneVoteAndIndependentParallaxAddsEvidence) {
  auto map = grid_map();
  const Key query{4, 0, 0};
  map->free.insert({0, 0, 0});
  map->free.insert({0, -3, 0});
  std::vector<SensorRay> rays(8, depth_ray());
  for (size_t i = 0; i < rays.size(); ++i)
    rays[i].stamp_ns -= int64_t(i) * 100000000LL;
  const auto repeated = ray_prediction(*map, ray_packet(rays)).query_cell(query);
  ASSERT_TRUE(repeated);
  EXPECT_EQ(repeated->independent_views, 1u);
  EXPECT_DOUBLE_EQ(repeated->free_evidence, 1.);

  rays.push_back(depth_ray(Vec3(.125, -.625, .125), Vec3(2.125, .875, .125)));
  const auto independent = ray_prediction(*map, ray_packet(rays)).query_cell(query);
  ASSERT_TRUE(independent);
  EXPECT_EQ(independent->independent_views, 2u);
  EXPECT_DOUBLE_EQ(independent->free_evidence, 2.);
  EXPECT_LT(independent->obstacle_probability, repeated->obstacle_probability);
}

TEST(RayKernel, ProductionThresholdUsesIndependentViewsAndTheStopHorizon) {
  auto map = grid_map();
  const Key query{4, 0, 0};
  const Vec3 point = center(query, map->resolution);
  std::vector<SensorRay> rays;
  for (double y : {-.875, -.375, .125, .625, 1.125}) {
    const Vec3 origin(.125, y, .125);
    rays.push_back(depth_ray(origin, 2. * point - origin));
    map->free.insert(key(origin, map->resolution));
  }
  auto config = kernel_config();
  config.kernel_free_bandwidth_m = .5 * map->resolution;
  config.kernel_occupied_bandwidth_m = map->resolution;
  config.kernel_view_weight = 8.;
  config.cell_threshold = .10;
  const MotionSafetyBox box{Vec3(1.01, .01, .01), Vec3(1.24, .24, .24)};
  const auto domain = probe_domain(map);
  const auto model = ray_prediction(*map, ray_packet(rays), config);
  const auto proof = authorize_probe_box(domain, model, box, config, 100, true, 5.);
  ASSERT_TRUE(proof.authorized) << proof.reason;
  EXPECT_EQ(proof.predicted_keys, Keys{query});
  EXPECT_EQ(model.query_cell(query)->independent_views, 5u);
  const auto late = authorize_probe_box(domain, model, box, config, 100, true, 30.);
  EXPECT_EQ(late.reason, "RAY_PROBE_EVIDENCE_EXPIRES_BEFORE_STOP");
  const auto repeated = ray_prediction(*map, ray_packet(std::vector<SensorRay>(20, rays[2])),
                                       config);
  EXPECT_FALSE(authorize_probe_box(domain, repeated, box, config).authorized);
}

TEST(RayKernel, DepthEdgeCutsLateralAndFarSideFreeSupport) {
  auto map = grid_map();
  map->free.insert({0, 0, 0});
  auto ray = depth_ray(Vec3(.125, .24, .125), Vec3(2.125, .24, .125));
  const Key lateral{2, 1, 0}, far_side{4, 0, 0}, direct{2, 0, 0};
  const auto flat = ray_prediction(*map, ray_packet({ray}));
  ASSERT_TRUE(flat.query_cell(lateral));
  EXPECT_GT(flat.query_cell(lateral)->free_evidence, 0.);
  ray.depth_edge = true;
  ray.depth_jump_m = 1.125;
  ray.free_support_slope = 0.;
  ray.free_end.x() = 1.;
  const auto edge = ray_prediction(*map, ray_packet({ray}));
  const auto adjacent = edge.query_cell(lateral);
  const auto behind = edge.query_cell(far_side);
  const auto prefix = edge.query_cell(direct);
  ASSERT_TRUE(adjacent);
  ASSERT_TRUE(behind);
  ASSERT_TRUE(prefix);
  EXPECT_TRUE(adjacent->depth_edge);
  EXPECT_DOUBLE_EQ(adjacent->depth_jump_m, 1.125);
  EXPECT_DOUBLE_EQ(adjacent->free_evidence, 0.);
  EXPECT_DOUBLE_EQ(behind->free_evidence, 0.);
  EXPECT_GT(prefix->free_evidence, 0.);

  ray.free_end.x() = .82;
  const auto straddling = ray_prediction(*map, ray_packet({ray})).query_cell(Key{3, 0, 0});
  ASSERT_TRUE(straddling);
  EXPECT_DOUBLE_EQ(straddling->free_evidence, 0.);
}

TEST(RayKernel, LidarEvidenceIsLimitedToItsAcquisitionPlane) {
  auto map = grid_map();
  map->free.insert({0, 0, 1});
  auto ray = depth_ray(Vec3(.125, .125, .25), Vec3(2.125, .125, .25));
  ray.source = MappingSource::lidar;
  ray.plane_normal = Vec3::UnitZ();
  const auto horizontal = ray_prediction(*map, ray_packet({ray}));
  ASSERT_TRUE(horizontal.query_cell(Key{4, 0, 1}));
  EXPECT_GT(horizontal.query_cell(Key{4, 0, 1})->free_evidence, 0.);
  for (const int z : {0, 2}) {
    const auto outside = horizontal.query_cell(Key{4, 0, z});
    ASSERT_TRUE(outside);
    EXPECT_DOUBLE_EQ(outside->free_evidence, 0.);
    EXPECT_TRUE(std::isfinite(outside->lidar_height_gap_m));
  }

  ray.origin.z() = ray.free_begin.z() = .125;
  ray.endpoint.z() = ray.free_end.z() = .625;
  ray.plane_normal = Vec3(-.25, 0., 1.).normalized();
  const auto tilted = ray_prediction(*map, ray_packet({ray}));
  const auto along = tilted.query_cell(Key{4, 0, 1});
  const auto above = tilted.query_cell(Key{4, 0, 2});
  ASSERT_TRUE(along);
  ASSERT_TRUE(above);
  EXPECT_GT(along->free_evidence, 0.);
  EXPECT_DOUBLE_EQ(above->free_evidence, 0.);
}

TEST(RayKernel, MissingStaleOccludedOrWrongEpochEvidenceCannotAuthorize) {
  auto map = grid_map();
  const Key query{4, 0, 0};
  map->free.insert({0, 0, 0});
  const auto packet = ray_packet({depth_ray()});
  const MotionSafetyBox box{Vec3(1.01, .01, .01), Vec3(1.24, .24, .24)};
  EXPECT_FALSE(ray_prediction(*map, {}).query_cell(query));
  EXPECT_FALSE(ray_prediction(*map, packet, kernel_config(),
                              ray_time + 30000000000LL).query_cell(query));
  auto domain = probe_domain(map);
  const auto prediction = ray_prediction(*map, packet);
  domain.epoch++;
  EXPECT_EQ(authorize_probe_box(domain, prediction, box, kernel_config()).reason,
            "UNPREDICTED_PROBE_ENVELOPE");
  map->occupied.insert({2, 0, 0});
  EXPECT_FALSE(ray_prediction(*map, packet).query_cell(query));
}

TEST(PredictionSnapshot, NoEvidenceStaysBlockedAndImmature) {
  auto map = grid_map();
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  ASSERT_FALSE(snapshot.cells.empty());
  EXPECT_EQ(snapshot.observed_free, 0u);
  EXPECT_FALSE(snapshot.mature(1000));
  for (const auto &[key, cell] : snapshot.cells) {
    EXPECT_DOUBLE_EQ(cell.obstacle_probability, 1.);
    EXPECT_FALSE(cell.connected_to_observed_free);
  }
}

TEST(PredictionSnapshot, AdjacentFreeIsPredictedFreeAndConnected) {
  auto map = grid_map();
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert(Key{x, y, z});
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  ASSERT_GT(snapshot.observed_free, 0u);
  EXPECT_TRUE(snapshot.mature(100));
  // A cell one voxel above the observed free block: close free evidence.
  const Key above{0, 0, 11};
  const auto found = snapshot.cells.find(above);
  ASSERT_NE(found, snapshot.cells.end());
  EXPECT_LE(found->second.obstacle_probability, .1);
  EXPECT_TRUE(found->second.connected_to_observed_free);
}

TEST(PredictionSnapshot, OccupiedWallBlocksConnectivityAndRaisesProbability) {
  auto map = grid_map();
  for (int x = -4; x <= 4; ++x)
    for (int y = -4; y <= 4; ++y) {
      map->free.insert(Key{x, y, 8});
      if (x == 1)
        map->occupied.insert(Key{x, y, 9});
    }
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2), 6.);
  ASSERT_FALSE(snapshot.cells.empty());
  // Just behind the wall (positive x side): occupied within contact range.
  const Key behind{2, 0, 9};
  const auto found = snapshot.cells.find(behind);
  ASSERT_NE(found, snapshot.cells.end());
  EXPECT_GT(found->second.obstacle_probability, .1);
  EXPECT_FALSE(found->second.connected_to_observed_free);
}

TEST(PredictionProbe, ObservedFreeEnvelopeIsAuthorized) {
  auto map = grid_map();
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert(Key{x, y, z});
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  PredictionConfig c;
  const MotionSafetyBox box{Vec3(.01, .01, 2.01), Vec3(.24, .24, 2.24)};
  const auto result = authorize_probe_box(probe_domain(map), snapshot, box, c);
  ASSERT_TRUE(result.authorized) << result.reason;
  EXPECT_EQ(result.predicted_cells, 0u);
  EXPECT_GT(result.observed_free_cells, 0u);
}

TEST(PredictionProbe, ConnectedPredictedCellIsAuthorized) {
  auto map = grid_map();
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert(Key{x, y, z});
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  PredictionConfig c;
  const MotionSafetyBox box{Vec3(.01, .01, 2.76), Vec3(.24, .24, 2.99)};
  const auto result = authorize_probe_box(probe_domain(map), snapshot, box, c);
  ASSERT_TRUE(result.authorized) << result.reason;
  EXPECT_EQ(result.predicted_cells, 1u);
}

TEST(ProbePolicy, ToleratedMarginBlindCellNeedsNoPrediction) {
  auto map = grid_map();
  for (int x = -4; x <= 4; ++x)
    for (int y = -4; y <= 4; ++y)
      for (int z = 0; z <= 8; ++z)
        map->free.insert({x, y, z});
  const Key blind{10, 10, 3};
  map->free.erase(blind);
  const auto domain = probe_domain(map);
  const double r = map->resolution;
  MotionSafetyBox box;
  const Vec3 blind_center =
      Vec3(double(blind[0]), double(blind[1]), double(blind[2])) * r +
      Vec3::Constant(r / 2.);
  box.minimum = blind_center - Vec3::Constant(.01);
  box.maximum = blind_center + Vec3::Constant(.01);
  PredictionConfig config;
  config.resolution_m = r;
  const auto snapshot = snapshot_around(*map, Vec3(.5, .5, .5));
  EXPECT_FALSE(authorize_probe_box(domain, snapshot, box, config).authorized);
  Keys tolerated{blind};
  const auto tolerated_result =
      authorize_probe_box(domain, snapshot, box, config, 100, false, 0.,
                          &tolerated);
  EXPECT_TRUE(tolerated_result.authorized)
      << tolerated_result.reason << " failed_key=" << tolerated_result.failed_key[0]
      << "," << tolerated_result.failed_key[1] << "," << tolerated_result.failed_key[2];
  EXPECT_EQ(tolerated_result.tolerated_cells, 1u);
}

TEST(ProbeCoreStop, ObservedFreeMapBuildsStrictStopPlan) {
  auto map = grid_map();
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y)
      for (int z = 0; z <= 24; ++z)
        map->free.insert({x, y, z});
  const auto domain = probe_domain(map);
  MotionState state;
  state.position_enu = Vec3(0., 0., 2.);
  state.healthy = true;
  state.epoch = 11;
  state.sample_stamp_ns = 1000000000;
  state.receipt_steady_ns = 1000000000;
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  limits.max_check_voxels = 200000;
  const auto plan = build_core_stop_plan(
      domain, state, {state.position_enu, state.position_enu + Vec3(0., 0., .5)},
      0., limits);
  ASSERT_TRUE(plan.plan) << plan.reason;
  EXPECT_FALSE(plan.plan->prediction_probe);
  EXPECT_FALSE(plan.plan->safety_boxes.empty());
}

TEST(PredictionProbe, OccupiedCellVetoes) {
  auto map = grid_map();
  map->free.insert(Key{0, 0, 8});
  map->occupied.insert(Key{1, 0, 9});
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  PredictionConfig c;
  const MotionSafetyBox box{Vec3(.26, .01, 2.26), Vec3(.49, .24, 2.49)};
  const auto result = authorize_probe_box(probe_domain(map), snapshot, box, c);
  EXPECT_FALSE(result.authorized);
  EXPECT_EQ(result.reason, "OCCUPIED_PROBE_ENVELOPE");
}

TEST(PredictionProbe, WallShadowOrUnpredictedCellIsRejected) {
  auto map = grid_map();
  for (int x = -4; x <= 4; ++x)
    for (int y = -4; y <= 4; ++y) {
      map->free.insert(Key{x, y, 8});
      if (x == 1)
        map->occupied.insert(Key{x, y, 9});
    }
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2), 6.);
  PredictionConfig c;
  const MotionSafetyBox shadow{Vec3(.51, .01, 2.26), Vec3(.74, .24, 2.49)};
  const auto shadow_result = authorize_probe_box(probe_domain(map), snapshot, shadow, c);
  EXPECT_FALSE(shadow_result.authorized);
  EXPECT_TRUE(shadow_result.reason == "DISCONNECTED_PROBE_ENVELOPE" ||
              shadow_result.reason == "PREDICTED_OBSTACLE_PROBE_ENVELOPE")
      << shadow_result.reason;
  // Outside the snapshot window and not observed: never assumed free.
  const MotionSafetyBox far{Vec3(5.01, 5.01, 5.01), Vec3(5.24, 5.24, 5.24)};
  const auto far_result = authorize_probe_box(probe_domain(map), snapshot, far, c);
  EXPECT_FALSE(far_result.authorized);
  EXPECT_TRUE(far_result.reason == "UNPREDICTED_PROBE_ENVELOPE" ||
              far_result.reason == "DISCONNECTED_PROBE_ENVELOPE" ||
              far_result.reason == "PREDICTED_OBSTACLE_PROBE_ENVELOPE" ||
              far_result.reason == "PROBE_CHECK_BUDGET_EXCEEDED" ||
              far_result.reason == "OCCUPIED_PROBE_ENVELOPE")
      << far_result.reason;
}

namespace {
// Known-free baseline for the historical distance model. The authorized
// envelopes below lie in already observed air.
struct Scene {
  std::shared_ptr<PlanningMap> map;
  std::function<bool(const Key &)> solid;
};

Scene wall_scene() {
  auto map = grid_map();
  Scene scene{map, [](const Key &k) { return k[0] >= 9 && k[0] <= 10; }};
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y)
      for (int z = 0; z <= 12; ++z) {
        const Key k{x, y, z};
        if (scene.solid(k))
          map->occupied.insert(k);
        else if (x <= 8)
          map->free.insert(k);
      }
  return scene;
}

Scene pipe_scene() {
  auto map = grid_map();
  // A vertical pipe at x=1,y=0 with a 2x2 voxel cross-section.
  Scene scene{map, [](const Key &k) {
    return (k[0] == 5 || k[0] == 6) && (k[1] == 0 || k[1] == 1) &&
           k[2] >= 4 && k[2] <= 14;
  }};
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y)
      for (int z = 0; z <= 12; ++z) {
        const Key k{x, y, z};
        if (scene.solid(k))
          map->occupied.insert(k);
        else
          map->free.insert(k);
      }
  return scene;
}
} // namespace

TEST(PredictionProbe, SyntheticLayoutsHaveNoFalseFreeEnvelope) {
  const auto check = [](Scene scene, const std::vector<MotionSafetyBox> &boxes) {
    PredictionConfig c;
    c.window_m = 6.;
    c.evidence_range_m = 2.;
    c.cell_threshold = .1;
    const auto snapshot = build_prediction_snapshot(*scene.map, Vec3(0, 0, 2), c, 1);
    size_t authorized_cells = 0, false_free = 0;
    for (const auto &box : boxes) {
      const auto result = authorize_probe_box(probe_domain(scene.map), snapshot, box, c);
      if (!result.authorized)
        continue;
      const double r = scene.map->resolution;
      const Key first = key(box.minimum, r), last = key(box.maximum, r);
      for (int64_t x = first[0]; x <= last[0]; ++x)
        for (int64_t y = first[1]; y <= last[1]; ++y)
          for (int64_t z = first[2]; z <= last[2]; ++z) {
            const Key k{int(x), int(y), int(z)};
            ++authorized_cells;
            if (scene.solid(k))
              ++false_free;
          }
    }
    EXPECT_GT(authorized_cells, 0u);
    EXPECT_LE(false_free, authorized_cells / 100)
        << "false_free=" << false_free << " authorized=" << authorized_cells;
  };
  const Scene wall = wall_scene();
  check(wall, {MotionSafetyBox{Vec3(.5, -.5, .5), Vec3(1.5, .5, 1.5)}});
  const Scene pipe = pipe_scene();
  check(pipe, {MotionSafetyBox{Vec3(.25, -1., .5), Vec3(1.0, 1., 1.5)}});
}

TEST(PredictionProbe, RoundedEnvelopeIgnoresCornerCells) {
  MotionSafetyBox box;
  box.rounded = true;
  box.reference_minimum = Vec3(0., 0., 0.);
  box.reference_maximum = Vec3(1., 1., 1.);
  box.horizontal_radius_m = .1;
  box.minimum = Vec3(-.1, -.1, 0.);
  box.maximum = Vec3(1.1, 1.1, 1.);
  const double eps = 1e-9;
  EXPECT_TRUE(motion_box_intersects_cell(box, Vec3(.5, .5, .5), Vec3(.6, .6, .6), eps));
  EXPECT_FALSE(motion_box_intersects_cell(box, Vec3(-.15, -.15, .5), Vec3(-.1, -.1, .6), eps));
}

TEST(PredictionProbe, ConfirmedColumnAuthorizesProbeCells) {
  auto map = grid_map();
  ConfirmedColumn column;
  column.center_enu = Vec3(.5, .5, .5);
  column.radius_m = 1.0;
  column.z_min_m = 0.;
  column.z_max_m = 1.;
  column.confirmed = true;
  PredictionConfig c;
  MotionSafetyBox box{Vec3(.1, .1, .1), Vec3(.9, .9, .9)};
  const auto snapshot = build_prediction_snapshot(*map, Vec3(.5, .5, .5), c, 1);
  const auto authorized = authorize_probe_box(probe_domain(map, column), snapshot, box, c);
  EXPECT_TRUE(authorized.authorized) << authorized.reason;
  map->occupied.insert({2, 2, 2});
  const auto vetoed = authorize_probe_box(probe_domain(map, column), snapshot, box, c);
  EXPECT_FALSE(vetoed.authorized);
  EXPECT_EQ(vetoed.reason, "OCCUPIED_PROBE_ENVELOPE");
}

TEST(FirstLegCandidate, PrefersFrontierDirectionsWithClearance) {
  auto map = grid_map();
  for (int x = -2; x <= 0; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert({x, y, z});
  const auto candidates = first_leg_candidates(Vec3(0, 0, 2), *map, 0., 8, {.5, 1., 2.}, 1.);
  ASSERT_FALSE(candidates.empty());
  EXPECT_GT(candidates.front().frontier_cells, 0);
  EXPECT_GE(candidates.front().score, candidates.back().score);
  // The forward direction (+x) looks into the unknown; it should outrank a
  // direction that stays inside the observed free block.
  EXPECT_GT(candidates.front().goal.x(), 0.);
}

TEST(FirstLegCandidate, ObservedWallReducesTheMargin) {
  auto map = grid_map();
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert({x, y, z});
  map->occupied.insert({4, 0, 8});
  const auto candidates = first_leg_candidates(Vec3(0, 0, 2), *map, 0., 4, {1.5}, 1.5);
  ASSERT_FALSE(candidates.empty());
  double toward_wall = -1, away = -1;
  for (const auto &c : candidates) {
    if (c.goal.x() > 1.) toward_wall = c.margin_m;
    if (c.goal.x() < -1.) away = c.margin_m;
  }
  ASSERT_GE(toward_wall, 0.);
  ASSERT_GE(away, 0.);
  EXPECT_LT(toward_wall, away);
}

TEST(ContinuationEvidence, RouteThroughFreeAndPredictedCellsIsAuthorized) {
  auto map = grid_map();
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert({x, y, z});
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  PredictionConfig c;
  c.cell_threshold = .1;
  const Path route{Vec3(0, 0, 2), Vec3(.2, .2, 2.4)};
  EXPECT_TRUE(path_is_probe_authorized(route, probe_domain(map), snapshot, c));
  const Path off_route{Vec3(0, 0, 2), Vec3(0, 0, 3.5)};
  EXPECT_FALSE(path_is_probe_authorized(off_route, probe_domain(map), snapshot, c));
}

TEST(ContinuationEvidence, OccupiedCellAlwaysVetoes) {
  auto map = grid_map();
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 6; z <= 10; ++z)
        map->free.insert({x, y, z});
  map->occupied.insert({1, 1, 8});
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  PredictionConfig c;
  const Path route{Vec3(0, 0, 2), Vec3(.5, .5, 2.2)};
  EXPECT_FALSE(path_is_probe_authorized(route, probe_domain(map), snapshot, c));
}

TEST(ContinuationEvidence, ConfirmedColumnCoversUnknownPathCells) {
  auto map = grid_map();
  ConfirmedColumn column;
  column.center_enu = Vec3(0, 0, 2);
  column.radius_m = 1.5;
  column.z_min_m = 0.;
  column.z_max_m = 3.;
  column.confirmed = true;
  const auto snapshot = snapshot_around(*map, Vec3(0, 0, 2));
  PredictionConfig c;
  const Path route{Vec3(0, 0, 2), Vec3(.8, 0, 2.2)};
  EXPECT_TRUE(path_is_probe_authorized(route, probe_domain(map, column), snapshot, c));
}

TEST(SwitchPoint, LatencyBrakingAndClearanceMoveTheSwitchEarlier) {
  const auto slow = compute_switch_point(.2, 2., .2, .5, .2);
  ASSERT_TRUE(slow.valid);
  EXPECT_NEAR(slow.stop_distance_m, .2 * .2 + .04 / 1. + .2, 1e-9);
  EXPECT_NEAR(slow.progress_m, 2. - slow.stop_distance_m, 1e-9);
  const auto fast = compute_switch_point(.8, 2., .2, .5, .2);
  ASSERT_TRUE(fast.valid);
  EXPECT_LT(fast.progress_m, slow.progress_m);
  const auto late = compute_switch_point(.2, 2., .6, .5, .2);
  EXPECT_LT(late.progress_m, slow.progress_m);
  EXPECT_TRUE(std::isinf(compute_switch_point(0., 2., .2, .5, .2).time_to_switch_s));
}

TEST(SwitchPoint, InvalidInputsAreRejectedAndNoProgressRemainsWhenSlow) {
  EXPECT_FALSE(compute_switch_point(.5, -1., .2, .5, .2).valid);
  EXPECT_FALSE(compute_switch_point(.5, 1., -.2, .5, .2).valid);
  EXPECT_FALSE(compute_switch_point(.5, 1., .2, 0., .2).valid);
  const auto blocked = compute_switch_point(1.5, .5, .3, .4, .2);
  ASSERT_TRUE(blocked.valid);
  EXPECT_DOUBLE_EQ(blocked.progress_m, 0.);
}

// ADR-0005 revision 4: restricted-sensor evidence aggregation.
TEST(RayKernelRevision4, CrossSensorViewsCountLidarAndDepthSeparately) {
  auto map = grid_map();
  map->free.insert({0, 0, 0});
  auto lidar = depth_ray();
  lidar.source = MappingSource::lidar;
  lidar.plane_normal = Vec3::UnitZ();
  lidar.free_support_slope = 0.;
  const Key query{4, 0, 0};
  const auto packet = ray_packet({depth_ray(), lidar});
  const auto merged = ray_prediction(*map, packet).query_cell(query);
  ASSERT_TRUE(merged);
  EXPECT_EQ(merged->independent_views, 1u);
  EXPECT_DOUBLE_EQ(merged->free_evidence, 1.);
  auto config = kernel_config();
  config.kernel_cross_sensor_views = true;
  const auto split = ray_prediction(*map, packet, config).query_cell(query);
  ASSERT_TRUE(split);
  EXPECT_EQ(split->independent_views, 2u);
  EXPECT_DOUBLE_EQ(split->free_evidence, 2.);
  EXPECT_LT(split->obstacle_probability, merged->obstacle_probability);
}

TEST(RayKernelRevision4, SameViewFramesAddBoundedEvidence) {
  auto map = grid_map();
  map->free.insert({0, 0, 0});
  std::vector<SensorRay> rays(8, depth_ray());
  for (size_t i = 0; i < rays.size(); ++i)
    rays[i].stamp_ns -= int64_t(i) * 100000000LL; // 0.1 s apart
  auto config = kernel_config();
  config.kernel_frame_weight = .5;
  config.kernel_frame_cap = 4;
  config.kernel_frame_interval_s = .2;
  const auto cell = ray_prediction(*map, ray_packet(rays), config).query_cell(Key{4, 0, 0});
  ASSERT_TRUE(cell);
  EXPECT_EQ(cell->independent_views, 1u);
  // 0.8 s span at 0.2 s spacing -> 4 distinct frames -> 3 extra * 0.5.
  EXPECT_DOUBLE_EQ(cell->free_evidence, 2.5);
  config.kernel_frame_cap = 1;
  const auto capped = ray_prediction(*map, ray_packet(rays), config).query_cell(Key{4, 0, 0});
  ASSERT_TRUE(capped);
  EXPECT_DOUBLE_EQ(capped->free_evidence, 1.5);
  // A single frame never gains extra evidence.
  const auto single = ray_prediction(*map, ray_packet({depth_ray()}), config)
                          .query_cell(Key{4, 0, 0});
  ASSERT_TRUE(single);
  EXPECT_DOUBLE_EQ(single->free_evidence, 1.);
}

TEST(RayKernelRevision4, LidarVerticalExtrapolationIsBoundedAndTruncated) {
  auto map = grid_map();
  map->free.insert({0, 0, 1});
  auto ray = depth_ray(Vec3(.125, .125, .25), Vec3(2.125, .125, .25));
  ray.source = MappingSource::lidar;
  ray.plane_normal = Vec3::UnitZ();
  ray.free_support_slope = 0.;
  auto config = kernel_config();
  config.lidar_vertical_voxels = 1;
  config.lidar_vertical_weight = .5;
  const auto prediction = ray_prediction(*map, ray_packet({ray}), config);
  for (const int z : {0, 2}) {
    const auto cell = prediction.query_cell(Key{4, 0, z});
    ASSERT_TRUE(cell);
    EXPECT_DOUBLE_EQ(cell->free_evidence, .5);
    EXPECT_TRUE(cell->lidar_vertical_extrapolated);
  }
  const auto in_plane = prediction.query_cell(Key{4, 0, 1});
  ASSERT_TRUE(in_plane);
  EXPECT_DOUBLE_EQ(in_plane->free_evidence, 1.);
  EXPECT_FALSE(in_plane->lidar_vertical_extrapolated);
  const auto two_layers = prediction.query_cell(Key{4, 0, 3});
  ASSERT_TRUE(two_layers);
  EXPECT_DOUBLE_EQ(two_layers->free_evidence, 0.);
  // An observed occupied neighbour truncates the off-plane extension.
  map->occupied.insert({5, 0, 2});
  const auto truncated = ray_prediction(*map, ray_packet({ray}), config).query_cell(Key{4, 0, 2});
  ASSERT_TRUE(truncated);
  EXPECT_DOUBLE_EQ(truncated->free_evidence, 0.);
  // Default configuration keeps the original plane-only rule.
  const auto strict = ray_prediction(*map, ray_packet({ray})).query_cell(Key{4, 0, 0});
  ASSERT_TRUE(strict);
  EXPECT_DOUBLE_EQ(strict->free_evidence, 0.);
}

TEST(RayKernelRevision4, SafeRegionPriorAnchorsConnectivityButNotOccupied) {
  auto map = grid_map();
  const Key query{4, 0, 0};
  const auto packet = ray_packet({depth_ray()});
  auto config = kernel_config();
  const auto without = ray_prediction(*map, packet, config).materialize(Keys{query});
  ASSERT_TRUE(without.find_cell(query));
  EXPECT_FALSE(without.find_cell(query)->connected_to_observed_free);

  DeclaredSafeRegion region;
  region.minimum = Vec3(0., 0., 0.);
  region.maximum = Vec3(.5, .25, .25);
  config.safe_region = region;
  const auto prediction = ray_prediction(*map, packet, config);
  EXPECT_FALSE(prediction.query_cell(Key{1, 0, 0})); // declared free: not predicted
  const auto with = prediction.materialize(Keys{query});
  ASSERT_TRUE(with.find_cell(query));
  EXPECT_TRUE(with.find_cell(query)->connected_to_observed_free);

  // Observed occupied inside the region is never declared free.
  map->occupied.insert({1, 0, 0});
  const auto vetoed = ray_prediction(*map, packet, config);
  EXPECT_FALSE(vetoed.query_cell(query)); // the ray stops at the occupied cell
}

TEST(RayKernelRevision4, MaterializeConnectsThroughPredictedCellsOnly) {
  auto map = grid_map();
  map->free.insert({0, 0, 0});
  auto config = kernel_config();
  config.cell_threshold = .85;
  // A long ray: the far target is beyond evidence_range of the free anchor
  // and must connect through kernel-evaluated cells, never through gaps.
  const auto ray = depth_ray(Vec3(.125, .125, .125), Vec3(4.125, .125, .125));
  const Key target{14, 0, 0};
  const auto prediction = ray_prediction(*map, ray_packet({ray}), config);
  const auto direct = prediction.query_cell(target);
  ASSERT_TRUE(direct);
  EXPECT_FALSE(direct->connected_to_observed_free);
  const auto frozen = prediction.materialize(Keys{target});
  ASSERT_TRUE(frozen.find_cell(target));
  EXPECT_TRUE(frozen.find_cell(target)->connected_to_observed_free);
  for (const auto &k : frozen.connected_cells)
    EXPECT_FALSE(map->occupied.count(k));

  // An occupied cell across the corridor removes the connection.
  map->occupied.insert({10, 0, 0});
  const auto blocked = ray_prediction(*map, ray_packet({ray}), config);
  if (const auto cell = blocked.query_cell(target)) {
    const auto frozen_blocked = blocked.materialize(Keys{target});
    EXPECT_FALSE(frozen_blocked.find_cell(target)->connected_to_observed_free);
  }
}

TEST(CalibrationSampling, UnknownCellsOutsideDeclaredRegionNearestFirst) {
  PlanningMap map;
  map.resolution = .5;
  map.bounds = {key(Vec3(-5, -5, -5), .5), key(Vec3(5, 5, 5), .5)};
  const Vec3 station(.1, .1, .1);
  DeclaredSafeRegion region{Vec3(-1, -1, -1), Vec3(1, 1, 1)};
  map.free.insert(key(Vec3(1.2, .1, .1), .5));
  map.occupied.insert(key(Vec3(-1.2, .1, .1), .5));
  const auto keys = calibration_unknown_keys(map, station, 2., region, {}, 100000);
  ASSERT_FALSE(keys.empty());
  for (const auto &k : keys) {
    EXPECT_FALSE(map.free.count(k) || map.occupied.count(k));
    const Vec3 p = center(k, .5);
    EXPECT_LE((p - station).norm(), 2. + 1e-9);
    EXPECT_FALSE(region.contains(p - Vec3::Constant(.25), p + Vec3::Constant(.25)));
  }
  // A cap keeps the nearest cells and prefers ones not yet reported.
  const auto nearest = calibration_unknown_keys(map, station, 2., region, {}, 4);
  ASSERT_EQ(nearest.size(), 4u);
  const auto next = calibration_unknown_keys(map, station, 2., region, nearest, 4);
  ASSERT_EQ(next.size(), 4u);
  for (const auto &k : next)
    EXPECT_FALSE(nearest.count(k));
  EXPECT_TRUE(calibration_unknown_keys(map, station, 0., region, {}, 4).empty());
}

// stage4-r27: SITL failure cells are unknown pockets whose own ray evidence is
// free but which no free corridor connects to observed free. The relaxed gate
// authorizes them on their own evidence; the strict gate still rejects.
TEST(PredictionProbe, DisconnectedFreeEvidenceFollowsTheRelaxationFlag) {
  auto map = grid_map();
  // A free cell far from the tested box keeps the map non-empty; the box cell
  // itself stays unknown so the predicted cell is what authorizes it.
  map->free.insert(Key{0, 0, 10});
  const auto domain = probe_domain(map);
  PredictionSnapshot snapshot;
  snapshot.model = PredictionModel::RayKernel;
  snapshot.ray_epoch = domain.epoch;
  snapshot.resolution = .25;
  snapshot.evaluated_at_ns = 0;
  const Key cell{0, 0, 8};
  PredictionCell predicted;
  predicted.obstacle_probability = .05;
  predicted.connected_to_observed_free = false;
  predicted.free_evidence = 1.;
  predicted.valid_until_ns = std::numeric_limits<int64_t>::max();
  snapshot.cells.emplace(cell, predicted);
  const MotionSafetyBox box{Vec3(.01, .01, 2.01), Vec3(.24, .24, 2.24)};
  PredictionConfig relaxed;
  relaxed.allow_disconnected_free_evidence = true;
  const auto accepted = authorize_probe_box(domain, snapshot, box, relaxed);
  ASSERT_TRUE(accepted.authorized) << accepted.reason;
  EXPECT_EQ(accepted.predicted_cells, 1u);
  PredictionConfig strict;
  strict.allow_disconnected_free_evidence = false;
  const auto rejected = authorize_probe_box(domain, snapshot, box, strict);
  EXPECT_FALSE(rejected.authorized);
  EXPECT_EQ(rejected.reason, "DISCONNECTED_PROBE_ENVELOPE");
}
