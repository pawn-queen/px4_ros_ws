#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"
#include "px4_powerplant_mission_cpp/first_leg_candidate.hpp"
#include "px4_powerplant_mission_cpp/continuation_evidence.hpp"
#include "px4_powerplant_mission_cpp/switch_point.hpp"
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
// Synthetic plant-like layouts with a known ground truth. The predictor may
// only authorize envelopes whose cells are truly free; this is the offline
// false-free calibration harness required before enabling the probe.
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
