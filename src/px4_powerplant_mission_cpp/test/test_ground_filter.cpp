#include "px4_powerplant_mission_cpp/ground_filter.hpp"
#include "px4_powerplant_mission_cpp/raycast.hpp"
#include <gtest/gtest.h>

namespace powerplant {
namespace {

TEST(GroundFilter, ExcludesRenderedLandingMarkerAndPreservesLowPipeSupport) {
  const GroundFilter ground(0, .08, .25);
  for (const double z : {-.1, 0., .05, .08})
    EXPECT_FALSE(ground.accepts_endpoint(z)) << z;
  EXPECT_TRUE(ground.accepts_endpoint(.18));
  EXPECT_TRUE(ground.accepts_endpoint(.25));
  EXPECT_FALSE(ground.accepts_free_cell(-1));
  EXPECT_TRUE(ground.accepts_free_cell(0));
  EXPECT_TRUE(ground.accepts_free_cell(1));
}

TEST(GroundFilter, DownwardRayPreservesOnlyFreeSpaceAboveTheClippedFloor) {
  const GroundFilter ground(0, .10, .25);
  Vec3 origin(1, 0, .75), end(2.5, 0, 0);
  EXPECT_FALSE(ground.accepts_endpoint(end.z()));
  ASSERT_TRUE(ground.clip_ray(origin, end));
  EXPECT_EQ(origin, Vec3(1, 0, .75));
  EXPECT_TRUE(end.isApprox(Vec3(2.3, 0, .10)));
  Keys visited;
  walk_ray_positive(origin, end, .25, [&](const Key &k, long double, long double) {
    EXPECT_TRUE(ground.accepts_free_cell(k[2]));
    visited.insert(k);
  });
  EXPECT_TRUE(visited.count({4, 0, 2}));
  EXPECT_TRUE(visited.count({7, 0, 1}));
  EXPECT_TRUE(visited.count({8, 0, 0}));
  EXPECT_FALSE(visited.count({10, 0, 0}));
}

TEST(GroundFilter, ClipsAscendingRayFromBelowAnOffGridNegativePlane) {
  const GroundFilter ground(-1.0, .10, .25);
  Vec3 origin(0, 0, -1), end(2, 0, -.5);
  ASSERT_TRUE(ground.clip_ray(origin, end));
  EXPECT_TRUE(origin.isApprox(Vec3(.4, 0, -.9)));
  EXPECT_EQ(end, Vec3(2, 0, -.5));
  EXPECT_TRUE(ground.accepts_endpoint(end.z()));
  EXPECT_TRUE(ground.accepts_free_cell(-4));
  EXPECT_FALSE(ground.accepts_free_cell(-5));
  EXPECT_TRUE(ground.accepts_free_cell(-3));
}

TEST(GroundFilter, GrazingAndParallelRaysRespectStrictPhysicalCutoff) {
  const GroundFilter ground(.25, 0, .25);
  EXPECT_FALSE(ground.accepts_endpoint(.25));
  EXPECT_TRUE(ground.accepts_endpoint(std::nextafter(.25, 1.)));
  Vec3 a(1, 1, .25), b(2, 2, .25);
  EXPECT_FALSE(ground.clip_ray(a, b));
  a.z() = .1;
  EXPECT_FALSE(ground.clip_ray(a, b));
  b.z() = .24;
  EXPECT_FALSE(ground.clip_ray(a, b));
  a.z() = b.z() = .3;
  EXPECT_TRUE(ground.clip_ray(a, b));
  EXPECT_FALSE(ground.clip_ray(a, a));
}

TEST(GroundFilter, DoesNotDiscardAnExtraLayerAtRoundedGridFace) {
  const GroundFilter ground(.1, .2, .1);
  EXPECT_FALSE(ground.accepts_endpoint(.1 + .2));
  EXPECT_TRUE(ground.accepts_free_cell(3));
  EXPECT_TRUE(ground.accepts_endpoint(.31));

  const GroundFilter negative(-.34, 0., .1);
  const double rounded_face = -3 * .1;
  ASSERT_EQ(key(Vec3(0, 0, rounded_face), .1)[2], -4);
  EXPECT_TRUE(negative.accepts_endpoint(rounded_face));
  EXPECT_TRUE(negative.accepts_endpoint(std::nextafter(rounded_face, 0.)));
}

TEST(GroundFilter, DisabledPolicyAndInvalidConfiguration) {
  const GroundFilter disabled;
  EXPECT_TRUE(disabled.accepts_endpoint(-25.));
  EXPECT_FALSE(disabled.accepts_endpoint(NAN));
  EXPECT_FALSE(disabled.accepts_endpoint(INFINITY));
  Vec3 a(0, 0, -8), b(1, 1, -5);
  EXPECT_TRUE(disabled.clip_ray(a, b));
  EXPECT_EQ(a.z(), -8);
  EXPECT_EQ(b.z(), -5);
  EXPECT_TRUE(disabled.accepts_free_cell(-33));
  b.x() = NAN;
  EXPECT_FALSE(disabled.clip_ray(a, b));
  EXPECT_THROW(GroundFilter(0, -.1, .25), std::invalid_argument);
  EXPECT_THROW(GroundFilter(NAN, 0, .25), std::invalid_argument);
  EXPECT_THROW(GroundFilter(0, 0, 0), std::invalid_argument);
  EXPECT_THROW(GroundFilter(1.e30, 0, .25), std::invalid_argument);
}

} // namespace
} // namespace powerplant
