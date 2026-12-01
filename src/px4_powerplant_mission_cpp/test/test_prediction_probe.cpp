#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"
#include <gtest/gtest.h>

using namespace powerplant;

namespace {
std::shared_ptr<PlanningMap> grid_map() {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-40, -40, -20}, Key{40, 40, 20}};
  return map;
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
  const auto result = authorize_probe_box(*map, snapshot, box, c);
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
  const auto result = authorize_probe_box(*map, snapshot, box, c);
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
  const auto result = authorize_probe_box(*map, snapshot, box, c);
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
  const auto shadow_result = authorize_probe_box(*map, snapshot, shadow, c);
  EXPECT_FALSE(shadow_result.authorized);
  EXPECT_TRUE(shadow_result.reason == "DISCONNECTED_PROBE_ENVELOPE" ||
              shadow_result.reason == "PREDICTED_OBSTACLE_PROBE_ENVELOPE")
      << shadow_result.reason;
  // Outside the snapshot window and not observed: never assumed free.
  const MotionSafetyBox far{Vec3(5.01, 5.01, 5.01), Vec3(5.24, 5.24, 5.24)};
  const auto far_result = authorize_probe_box(*map, snapshot, far, c);
  EXPECT_FALSE(far_result.authorized);
  EXPECT_TRUE(far_result.reason == "UNPREDICTED_PROBE_ENVELOPE" ||
              far_result.reason == "DISCONNECTED_PROBE_ENVELOPE" ||
              far_result.reason == "PREDICTED_OBSTACLE_PROBE_ENVELOPE" ||
              far_result.reason == "PROBE_CHECK_BUDGET_EXCEEDED" ||
              far_result.reason == "OCCUPIED_PROBE_ENVELOPE")
      << far_result.reason;
}
