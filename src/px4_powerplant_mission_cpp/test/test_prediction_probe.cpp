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
