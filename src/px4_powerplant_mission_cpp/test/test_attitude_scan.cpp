#include <gtest/gtest.h>

#include "px4_powerplant_mission_cpp/attitude_scan.hpp"

namespace powerplant {
namespace {

MotionSafetyBox box(double x0, double y0, double z0, double x1, double y1,
                    double z1) {
  MotionSafetyBox out;
  out.minimum = Vec3(x0, y0, z0);
  out.maximum = Vec3(x1, y1, z1);
  return out;
}

AttitudeEnvelope envelope() {
  AttitudeEnvelope out;
  out.max_roll_rad = 0.6;
  out.max_pitch_rad = 0.6;
  out.max_rate_radps = 0.5;
  out.max_acceleration_radps2 = 1.0;
  out.position_tolerance_m = 0.1;
  out.recovery_timeout_s = 2.0;
  out.ground_clearance_m = 0.2;
  out.estimator_max_tilt_rad = 1.0;
  return out;
}

}  // namespace

TEST(AttitudeScan, EnvelopeValidation) {
  std::string reason;
  EXPECT_TRUE(valid_attitude_envelope(envelope(), &reason)) << reason;
  auto invalid = envelope();
  invalid.estimator_max_tilt_rad = 0.5;
  EXPECT_FALSE(valid_attitude_envelope(invalid));
  auto zero = envelope();
  zero.max_roll_rad = 0.;
  EXPECT_FALSE(valid_attitude_envelope(zero));
  auto negative_rate = envelope();
  negative_rate.max_rate_radps = -1.;
  EXPECT_FALSE(valid_attitude_envelope(negative_rate));
}

TEST(AttitudeScan, OffsetBounds) {
  const auto e = envelope();
  EXPECT_TRUE(attitude_offset_within({0., 0.}, e));
  EXPECT_TRUE(attitude_offset_within({0.6, 0.6}, e));
  EXPECT_FALSE(attitude_offset_within({0.7, 0.}, e));
  EXPECT_FALSE(attitude_offset_within({0., -0.7}, e));
  EXPECT_FALSE(attitude_offset_within({0.8, 0.8}, e));
}

TEST(AttitudeScan, SegmentByBoxChange) {
  const std::vector<AttitudeOffset> samples{{0., 0.}, {0.1, 0.}, {0.2, 0.},
                                            {0.3, 0.}};
  const std::vector<MotionSafetyBox> boxes{
      box(0, 0, 0, 1, 1, 1), box(0, 0, 0, 1, 1, 1),
      box(0, 0, 0, 1.5, 1, 1), box(0, 0, 0, 1.5, 1, 1)};
  std::string reason;
  const auto plan = build_attitude_scan_plan(envelope(), samples, boxes, 0.25,
                                             1.0, &reason);
  ASSERT_TRUE(plan) << reason;
  EXPECT_TRUE(plan->valid);
  ASSERT_EQ(plan->segments.size(), 2u);
  EXPECT_DOUBLE_EQ(plan->segments[0].start.roll_rad, 0.);
  EXPECT_DOUBLE_EQ(plan->segments[0].end.roll_rad, 0.1);
  EXPECT_DOUBLE_EQ(plan->segments[1].start.roll_rad, 0.2);
  EXPECT_DOUBLE_EQ(plan->segments[1].end.roll_rad, 0.3);
  EXPECT_DOUBLE_EQ(plan->segments[0].duration_s, 2.);
  EXPECT_DOUBLE_EQ(plan->segments[1].duration_s, 2.);
  ASSERT_TRUE(plan->footprint);
  EXPECT_DOUBLE_EQ(plan->footprint->minimum.x(), 0.);
  EXPECT_DOUBLE_EQ(plan->footprint->maximum.x(), 1.5);
  ASSERT_TRUE(plan->first_leg_footprint);
  EXPECT_DOUBLE_EQ(plan->first_leg_footprint->maximum.x(), 1.5);
}

TEST(AttitudeScan, SmallDeltaKeepsOneSegment) {
  const std::vector<AttitudeOffset> samples{{0., 0.}, {0.1, 0.}};
  const std::vector<MotionSafetyBox> boxes{box(0, 0, 0, 1, 1, 1),
                                           box(0, 0, 0, 1.2, 1, 1)};
  const auto plan = build_attitude_scan_plan(envelope(), samples, boxes, 0.5);
  ASSERT_TRUE(plan);
  ASSERT_EQ(plan->segments.size(), 1u);
  EXPECT_DOUBLE_EQ(plan->segments.front().start.roll_rad, 0.);
  EXPECT_DOUBLE_EQ(plan->segments.front().end.roll_rad, 0.1);
}

TEST(AttitudeScan, RejectsInvalidInputs) {
  std::string reason;
  EXPECT_FALSE(build_attitude_scan_plan(envelope(), {}, {}, 0.25, 1.0, &reason));
  EXPECT_FALSE(build_attitude_scan_plan(envelope(), {{0., 0.}},
                                        {}, 0.25, 1.0, &reason));
  EXPECT_FALSE(build_attitude_scan_plan(envelope(), {{0.7, 0.}},
                                        {box(0, 0, 0, 1, 1, 1)}, 0.25, 1.0,
                                        &reason));
  EXPECT_FALSE(build_attitude_scan_plan(envelope(), {{0., 0.}},
                                        {box(2, 2, 2, 1, 1, 1)}, 0.25, 1.0,
                                        &reason));
  EXPECT_FALSE(build_attitude_scan_plan(envelope(), {{0., 0.}},
                                        {box(0, 0, 0, 1, 1, 1)}, -0.1, 1.0,
                                        &reason));
  EXPECT_FALSE(build_attitude_scan_plan(envelope(), {{0., 0.}},
                                        {box(0, 0, 0, 1, 1, 1)}, 0.25, -1.0,
                                        &reason));
  auto invalid = envelope();
  invalid.max_pitch_rad = 0.;
  EXPECT_FALSE(build_attitude_scan_plan(invalid, {{0., 0.}},
                                        {box(0, 0, 0, 1, 1, 1)}, 0.25, 1.0,
                                        &reason));
}

TEST(AttitudeScan, UnionCoversEverySample) {
  const std::vector<AttitudeOffset> samples{{0., 0.}, {0.1, 0.}};
  const std::vector<MotionSafetyBox> boxes{box(-1, -2, 3, 1, 2, 4),
                                           box(0, -1, 2, 2, 3, 5)};
  const auto plan = build_attitude_scan_plan(envelope(), samples, boxes, 0.25);
  ASSERT_TRUE(plan);
  ASSERT_TRUE(plan->footprint);
  for (const auto &b : boxes) {
    EXPECT_GE(b.minimum.x(), plan->footprint->minimum.x());
    EXPECT_GE(b.minimum.y(), plan->footprint->minimum.y());
    EXPECT_GE(b.minimum.z(), plan->footprint->minimum.z());
    EXPECT_LE(b.maximum.x(), plan->footprint->maximum.x());
    EXPECT_LE(b.maximum.y(), plan->footprint->maximum.y());
    EXPECT_LE(b.maximum.z(), plan->footprint->maximum.z());
  }
}

}  // namespace powerplant
