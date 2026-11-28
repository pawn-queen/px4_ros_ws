#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/depth_sampling.hpp"
#include "px4_powerplant_mission_cpp/raycast.hpp"
#include <gtest/gtest.h>
#include <random>
#include <set>

namespace powerplant {
namespace {
using OrderedKeys = std::set<Key>;
OrderedKeys traced(const Vec3 &start, const Vec3 &end, double resolution) {
  OrderedKeys result;
  walk_ray_positive(start, end, resolution,
                    [&](const Key &cell, long double enter, long double exit) {
                      EXPECT_GT(exit, enter);
                      EXPECT_GE(enter, 0);
                      EXPECT_LE(exit, 1);
                      EXPECT_TRUE(result.insert(cell).second);
                    });
  return result;
}
// Independent segment/AABB clipping oracle. Parallel face rays use the
// canonical half-open side; isolated nonparallel contacts have zero length.
OrderedKeys clipped(const Vec3 &start, const Vec3 &end, double resolution) {
  OrderedKeys result;
  if ((start - end).squaredNorm() == 0)
    return result;
  Key low = key(start.cwiseMin(end), resolution);
  Key high = key(start.cwiseMax(end), resolution);
  for (int x = low[0]; x <= high[0]; ++x)
    for (int y = low[1]; y <= high[1]; ++y)
      for (int z = low[2]; z <= high[2]; ++z) {
        const Key candidate{x, y, z};
        long double enter = 0, exit = 1;
        bool possible = true;
        for (int axis = 0; axis < 3; ++axis) {
          const long double a = start[axis];
          const long double d = static_cast<long double>(end[axis]) - a;
          const long double first =
              candidate[axis] * static_cast<long double>(resolution);
          const long double last = first + resolution;
          if (!d) {
            possible = possible && a >= first && a < last;
            continue;
          }
          long double t0 = (first - a) / d, t1 = (last - a) / d;
          if (t1 < t0)
            std::swap(t0, t1);
          enter = std::max(enter, t0);
          exit = std::min(exit, t1);
        }
        if (possible && exit > enter)
          result.insert(candidate);
      }
  return result;
}
} // namespace

TEST(ExactRay, IndependentClippingOracleForBoundariesAndRandomSegments) {
  const std::vector<std::pair<Vec3, Vec3>> boundaries = {
      {{0, 0, 0}, {-3, -3, -3}},
      {{-3, -3, -3}, {0, 0, 0}},
      {{.5, 1, 0}, {3, 1, 0}},
      {{3, 1, 0}, {.5, 1, 0}},
      {{.5, .5, .5}, {2.5, 2.5, 2.5}},
      {{.1, .1, .1}, {4.2, 3.8, .1}},
      {{.5, .5, .5}, {.5, .5, .5}},
      {{.5, .5, .5}, {.50000001, .49999999, .5}}};
  for (const auto &[start, end] : boundaries)
    EXPECT_EQ(traced(start, end, .5), clipped(start, end, .5));
  std::mt19937 generator(45123);
  std::uniform_real_distribution<double> coordinate(-3, 3);
  for (int i = 0; i < 200; ++i) {
    Vec3 start(coordinate(generator), coordinate(generator),
               coordinate(generator));
    Vec3 end(coordinate(generator), coordinate(generator),
             coordinate(generator));
    EXPECT_EQ(traced(start, end, .5), clipped(start, end, .5)) << i;
  }
}
TEST(ExactRay, IsolatedCornerTouchesDoNotBecomeFreeEvidence) {
  auto cells = traced(Vec3(.5, .5, .5), Vec3(2.5, 2.5, 2.5), 1);
  EXPECT_EQ(cells, (OrderedKeys{{0, 0, 0}, {1, 1, 1}, {2, 2, 2}}));
  EXPECT_FALSE(cells.count({1, 0, 0}));
  // This short interval is skipped by the old half-voxel sampling.
  EXPECT_TRUE(traced(Vec3(.1, .1, .1), Vec3(4.2, 3.8, .1), 1).count({1, 0, 0}));
}
TEST(ExactRay, EndpointHitsDominateFreeAndRepeatedRaysUpdateOnce) {
  VoxelGrid grid;
  grid.resolution = 1;
  grid.insert_rays(Path(3, Vec3(.5, .5, .5)),
                   {Vec3(2.5, .5, .5), Vec3(4.5, .5, .5), Vec3(4.5, .5, .5)});
  EXPECT_DOUBLE_EQ(grid.cells.at({2, 0, 0}), grid.hit);
  EXPECT_DOUBLE_EQ(grid.cells.at({3, 0, 0}), grid.miss);
  EXPECT_DOUBLE_EQ(grid.cells.at({4, 0, 0}), grid.hit);
  EXPECT_EQ(grid.revision, 1);
  VoxelGrid boundary;
  boundary.resolution = 1;
  boundary.insert_rays({Vec3(0, .5, .5)}, {Vec3(-2, .5, .5)});
  EXPECT_FALSE(boundary.cells.count({0, 0, 0}));
  EXPECT_DOUBLE_EQ(boundary.cells.at({-1, 0, 0}), boundary.miss);
  EXPECT_DOUBLE_EQ(boundary.cells.at({-2, 0, 0}), boundary.hit);
}
TEST(ExactRay, RejectsInvalidResolutionAndExcessiveTraversalAtomically) {
  VoxelGrid grid;
  grid.resolution = 0;
  EXPECT_THROW(grid.insert_rays({Vec3::Zero()}, {Vec3::Ones()}),
               std::invalid_argument);
  grid.resolution = 1;
  EXPECT_THROW(grid.insert_rays({Vec3::Zero()}, {Vec3(2000000, 0, 0)}),
               std::length_error);
  EXPECT_TRUE(grid.cells.empty());
}
TEST(VoxelConfidence, DuplicateAndCorrelatedHitsDoNotPromoteANewEndpoint) {
  VoxelGrid grid;
  grid.evidence.enabled = true;
  const Vec3 target(1.1, 1.1, 1.1);
  auto repeated = grid.fuse_frame({}, Path(99, target),
      std::vector<SurfaceClass>(99, SurfaceClass::isolated), 1000000000);
  EXPECT_EQ(repeated.tentative_hits, 1u);
  EXPECT_FALSE(repeated.usable());
  grid.fuse_frame({}, {target}, {SurfaceClass::ambiguous}, 1000000000);
  grid.fuse_frame({}, {target}, {SurfaceClass::ambiguous}, 1010000000);
  EXPECT_TRUE(grid.occupied_points(10).empty());
  ASSERT_EQ(grid.snapshot(10).uncertain, 1u);
  EXPECT_EQ(grid.snapshot(10).points[0][3], -1.f);
  auto fresh = grid.fuse_frame({}, {target}, {SurfaceClass::strong}, 1333333333);
  EXPECT_EQ(fresh.occupied_hits, 1u);
  EXPECT_DOUBLE_EQ(grid.cells.at(key(target, grid.resolution)), grid.hit);
  EXPECT_EQ(grid.snapshot(10).occupied, 1u);
}
TEST(VoxelConfidence, SingleViewIsolatedReturnsCannotPromoteACandidate) {
  VoxelGrid grid;
  grid.evidence.enabled = true;
  const Path endpoint{{2.1, .1, .1}};
  auto observe = [&](int64_t t, MappingSource source = MappingSource::depth) {
    return grid.fuse_frame({}, endpoint, {SurfaceClass::isolated}, t, source);
  };
  observe(1000000000);
  grid.expire_candidates(7100000000);
  EXPECT_EQ(grid.candidate_count(), 0u);
  EXPECT_EQ(grid.snapshot(10).uncertain, 0u);
  EXPECT_EQ(observe(1000000000).tentative_hits, 0u);
  for (int i = 0; i < 30; ++i)
    observe(8000000000 + i * int64_t(333333333));
  EXPECT_EQ(grid.snapshot(10).uncertain, 1u);
  EXPECT_TRUE(grid.occupied_points(10).empty());
  observe(18000000000, MappingSource::cloud); // Could be derived from depth.
  EXPECT_TRUE(grid.occupied_points(10).empty());
  observe(18333333333, MappingSource::lidar); // Independent physical sensor.
  EXPECT_EQ(grid.candidate_count(), 0u);
  ASSERT_EQ(grid.snapshot(10).occupied, 1u);
  grid.expire_candidates(95000000000);
  EXPECT_EQ(grid.snapshot(10).occupied, 1u); // An occluded static structure persists.
  for (int i = 0; i < 12; ++i)
    grid.fuse_frame({Vec3(.1,.1,.1)}, {Vec3(3.1,.1,.1)},
                    {SurfaceClass::strong}, 96000000000 + i * int64_t(333333333));
  EXPECT_LE(grid.cells.at(key(endpoint.front(), grid.resolution)), grid.free_threshold);
}
TEST(VoxelConfidence, IndependentViewpointCanConfirmASparseThinRod) {
  VoxelGrid grid;
  grid.evidence.enabled = true;
  const Vec3 target(2.1,.1,.1), first_view(0,0,0);
  for (int i = 0; i < 14; ++i)
    grid.fuse_frame({}, {target}, {SurfaceClass::ambiguous}, 1000000000 + i * int64_t(333333333),
                    MappingSource::lidar, first_view);
  EXPECT_EQ(grid.snapshot(10).uncertain, 1u);
  // A small pose jitter and an axial translation have insufficient parallax.
  for (const auto &[time, position] : std::vector<std::pair<int64_t,Vec3>>{
           {6000000000, Vec3(0,.03,0)}, {6333333333, Vec3(-1,0,0)}}) {
    grid.fuse_frame({}, {target}, {SurfaceClass::ambiguous}, time, MappingSource::lidar, position);
    EXPECT_EQ(grid.snapshot(10).uncertain, 1u);
  }
  auto result = grid.fuse_frame({}, {target}, {SurfaceClass::ambiguous}, 6666666666,
                                MappingSource::lidar, Vec3(0,1,0));
  EXPECT_EQ(result.reliable_hits, 1u);
  EXPECT_EQ(grid.snapshot(10).occupied, 1u);
}
TEST(VoxelConfidence, SuspectReturnRevokesPreviousFreeAndProtectsOccludedSpace) {
  VoxelGrid grid;
  grid.evidence.enabled = true;
  grid.resolution = 1;
  const Vec3 origin(.5,.5,.5), near(2.5,.5,.5), far(4.5,.5,.5);
  ASSERT_TRUE(grid.fuse_frame({origin}, {far}, {SurfaceClass::strong}, 1000000000).usable());
  const Key blocked = key(near, 1);
  ASSERT_LE(grid.cells.at(blocked), grid.free_threshold);
  const double beyond = grid.cells.at({3,0,0});
  const auto weak = grid.fuse_frame({origin}, {near}, {SurfaceClass::isolated}, 1400000000);
  EXPECT_GT(weak.free_cells, 0u);
  EXPECT_FALSE(weak.usable()); // Noise-only rays cannot advance scan coverage.
  EXPECT_GT(grid.cells.at(blocked), grid.free_threshold);
  EXPECT_LT(grid.cells.at(blocked), grid.occupied_threshold);
  EXPECT_DOUBLE_EQ(grid.cells.at({3,0,0}), beyond);
  // A delayed previous view (and a repeated timestamp) cannot clear the new stop.
  grid.fuse_frame({origin}, {far}, {SurfaceClass::strong}, 1100000000);
  grid.fuse_frame({origin}, {far}, {SurfaceClass::strong}, 1400000000);
  EXPECT_GT(grid.cells.at(blocked), grid.free_threshold);
  grid.expire_candidates(8100000000);
  EXPECT_GT(grid.cells.at(blocked), grid.free_threshold);
  grid.fuse_frame({origin}, {far}, {SurfaceClass::strong}, 8200000000);
  EXPECT_LE(grid.cells.at(blocked), grid.free_threshold);
}
TEST(VoxelConfidence, GroundRaysKeepOnlyPrefixAndNoEndpoint) {
  for (bool temporal : {false, true}) {
    VoxelGrid grid;
    grid.evidence.enabled = temporal;
    grid.ground_filter = GroundFilter(0, .08, grid.resolution);
    auto result = grid.fuse_frame({Vec3(.1,.1,1.1)}, {Vec3(.1,.1,-1)},
                                  {SurfaceClass::strong}, 1000000000);
    EXPECT_EQ(result.ground_returns, 1u);
    EXPECT_GT(result.free_cells, 0u);
    EXPECT_TRUE(result.usable());
    EXPECT_EQ(grid.candidate_count(), 0u);
    EXPECT_EQ(grid.snapshot(10).occupied, 0u);
    for (const auto &[key, odds] : grid.cells) {
      EXPECT_GE(key[2], 0);
      EXPECT_LE(odds, grid.free_threshold);
    }
    EXPECT_FALSE(grid.fuse_frame({}, {Vec3(.1,.1,.08)}, {SurfaceClass::strong},
                                 1400000000).usable());
    auto low = grid.fuse_frame({}, {Vec3(.6,.1,.18)}, {SurfaceClass::strong}, 1800000000);
    EXPECT_EQ(low.occupied_hits, 1u);
  }
}
TEST(VoxelConfidence, ExpirationUsesElapsedTimeAndStorageIsBounded) {
  VoxelGrid grid;
  grid.evidence.enabled = true;
  grid.evidence.max_candidates = 1;
  const Vec3 a(.1, .1, .1), b(1.1, .1, .1);
  grid.fuse_frame({}, {a}, {SurfaceClass::ambiguous}, 1000000000, MappingSource::lidar);
  grid.fuse_frame({}, {b}, {SurfaceClass::ambiguous}, 1300000000, MappingSource::lidar);
  EXPECT_EQ(grid.candidate_count(), 1u);
  // The independent observation is within TTL, but the first has decayed too far.
  grid.fuse_frame({}, {a}, {SurfaceClass::ambiguous}, 5000000000, MappingSource::depth);
  EXPECT_EQ(grid.snapshot(10).occupied, 0u);
  grid.expire_candidates(4000000000); // A future sample survives publication lag.
  EXPECT_EQ(grid.candidate_count(), 1u);
  grid.clear();
  EXPECT_EQ(grid.candidate_count(), 0u);
  grid.fuse_frame({}, {b}, {SurfaceClass::strong}, 100);
  grid.fuse_frame({}, {b}, {SurfaceClass::strong}, 300000100);
  EXPECT_EQ(grid.snapshot(10).occupied, 1u);
}

TEST(AdaptiveDepth, DetectsUnsampledThinObstacleAtItsActualPixel) {
  cv::Mat depth(16, 16, CV_32FC1, cv::Scalar(8));
  depth.at<float>(7, 5) = 1;
  DepthSamplingConfig config;
  config.max_stride = 16;
  config.max_rays = 1000;
  auto samples = sample_depth(depth, 100, 100, config);
  auto found = std::find_if(
      samples.pixels.begin(), samples.pixels.end(), [](const auto &pixel) {
        return pixel.x == 5 && pixel.y == 7 && pixel.depth == 1;
      });
  ASSERT_NE(found, samples.pixels.end());
  EXPECT_DOUBLE_EQ(samples.valid_fraction, 1);
  for (const auto &pixel : samples.pixels)
    EXPECT_EQ(pixel.depth, depth.at<float>(pixel.y, pixel.x));
}
TEST(AdaptiveDepth, FarFieldSpacingAddsRaysAndInvalidPixelsRemainUnknown) {
  DepthSamplingConfig config;
  config.max_stride = 16;
  config.max_rays = 10000;
  cv::Mat near(32, 32, CV_32FC1, cv::Scalar(1));
  cv::Mat far(32, 32, CV_32FC1, cv::Scalar(12));
  auto a = sample_depth(near, 100, 100, config);
  auto b = sample_depth(far, 100, 100, config);
  EXPECT_GT(b.pixels.size(), a.pixels.size());
  far.at<float>(1, 2) = NAN;
  far.at<float>(3, 4) = 0;
  b = sample_depth(far, 100, 100, config);
  EXPECT_EQ(b.valid_pixels, 32u * 32 - 2);
  for (const auto &pixel : b.pixels)
    EXPECT_TRUE(std::isfinite(pixel.depth) && pixel.depth > 0);
}
TEST(AdaptiveDepth, BudgetIsBoundedAndDistributedAcrossImage) {
  cv::Mat depth(64, 64, CV_32FC1, cv::Scalar(12));
  DepthSamplingConfig config;
  config.max_rays = 4;
  config.max_stride = 8;
  auto samples = sample_depth(depth, 100, 100, config);
  ASSERT_EQ(samples.pixels.size(), 4u);
  EXPECT_TRUE(samples.budget_limited);
  auto [low, high] = std::minmax_element(
      samples.pixels.begin(), samples.pixels.end(),
      [](const auto &a, const auto &b) { return a.y < b.y; });
  EXPECT_LT(low->y, 16);
  EXPECT_GE(high->y, 48);
}
TEST(AdaptiveDepth, DisabledModeRetainsMeasuredLegacyGridAndValidatesLimits) {
  cv::Mat depth(17, 17, CV_32FC1, cv::Scalar(2));
  DepthSamplingConfig config;
  config.adaptive = false;
  config.max_stride = 8;
  auto samples = sample_depth(depth, 100, 100, config);
  EXPECT_EQ(samples.pixels.size(), 9u);
  for (const auto &pixel : samples.pixels) {
    EXPECT_EQ(pixel.x % 8, 0);
    EXPECT_EQ(pixel.y % 8, 0);
  }
  config.max_rays = 0;
  EXPECT_THROW(sample_depth(depth, 100, 100, config), std::invalid_argument);
}
} // namespace powerplant
