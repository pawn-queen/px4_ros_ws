#include <gtest/gtest.h>

#include "px4_powerplant_mission_cpp/attitude_scan.hpp"
#include "px4_powerplant_mission_cpp/swing_scan.hpp"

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

// Fore-aft swing scan (GLOSSARY): the tilt comes from tracking a bounded
// position oscillation; one certified envelope covers the whole swing.
namespace {
SwingScanSpec swing(double tilt_rad = 10. * pi / 180.) {
  const Vec3 anchor(1., 2., 3.);
  const auto spec = swing_scan_spec_for_tilt(anchor, Vec3::UnitX(), .4, tilt_rad,
                                             2.0, 3.0, .35);
  EXPECT_TRUE(spec.has_value());
  return spec.value_or(SwingScanSpec{});
}
MotionState swing_state(const Vec3 &position) {
  MotionState state;
  state.position_enu = position;
  state.healthy = true;
  state.position_sigma_m = state.velocity_sigma_mps = 0.;
  return state;
}
}  // namespace

TEST(SwingScan, ReferenceStartsAndStopsOnTheAnchor) {
  const auto spec = swing();
  ASSERT_TRUE(valid_swing_scan_spec(spec));
  for (double t : {0., spec.duration_s}) {
    const auto ref = swing_scan_reference(spec, t);
    EXPECT_LT((ref.position_enu - spec.anchor_enu).norm(), 1e-9);
    EXPECT_LT(ref.velocity_enu.norm(), 1e-9);
    EXPECT_LT(ref.acceleration_enu.norm(), 1e-9);
  }
  // Before the start and after the end the reference is the anchor.
  for (double t : {-1., spec.duration_s + 5.}) {
    const auto ref = swing_scan_reference(spec, t);
    EXPECT_LT((ref.position_enu - spec.anchor_enu).norm(), 1e-9);
  }
  // The reference never leaves anchor +/- amplitude on the swing axis, and the
  // lateral axes stay exactly on the anchor.
  for (int i = 0; i <= 300; ++i) {
    const double t = spec.duration_s * i / 300.;
    const auto ref = swing_scan_reference(spec, t);
    const Vec3 offset = ref.position_enu - spec.anchor_enu;
    EXPECT_LE(offset.x(), spec.amplitude_m + 1e-9);
    EXPECT_GE(offset.x(), -spec.amplitude_m - 1e-9);
    EXPECT_LT(std::abs(offset.y()), 1e-12);
    EXPECT_LT(std::abs(offset.z()), 1e-12);
  }
}

TEST(SwingScan, DesignTiltIsReachedByTheAcceleration) {
  const auto spec = swing();
  ASSERT_TRUE(valid_swing_scan_spec(spec));
  double peak = 0.;
  for (int i = 0; i <= 400; ++i)
    peak = std::max(peak, std::abs(swing_scan_reference(
                              spec, spec.duration_s * i / 400.).acceleration_enu.x()));
  const double expected = 9.80665 * std::tan(swing_scan_design_tilt_rad(spec));
  EXPECT_NEAR(peak, expected, .05 * expected);
}

TEST(SwingScan, SweptBoxCoversOnlyTheActualSwing) {
  const auto spec = swing();
  const auto state = swing_state(spec.anchor_enu);
  MotionLimits limits;
  limits.tracking_position_tolerance_m = 0.3;
  // The swept box is the reference volume plus the swing's position tracking
  // deviation plus the body footprint; it must NOT include reaction-time or
  // braking displacement (stage4-r14).
  const auto box = swing_scan_swept_box(spec, limits, state);
  ASSERT_TRUE(box);
  ASSERT_TRUE(box->reference_minimum.allFinite());
  for (int i = 0; i <= 300; ++i) {
    const auto ref = swing_scan_reference(spec, spec.duration_s * i / 300.);
    for (int axis = 0; axis < 3; ++axis) {
      EXPECT_GE(ref.position_enu[axis], box->reference_minimum[axis] - 1e-9);
      EXPECT_LE(ref.position_enu[axis], box->reference_maximum[axis] + 1e-9);
    }
  }
  const double margin = limits.body_radius_m + limits.map_margin_m;
  EXPECT_LE(box->minimum.x(), box->reference_minimum.x() - margin + 1e-9);
  EXPECT_GE(box->maximum.x(), box->reference_maximum.x() + margin - 1e-9);
  // The box is the body footprint over the reference sweep plus the position
  // tracking deviation, with no braking tail.
  const double extent = spec.amplitude_m + limits.tracking_position_tolerance_m + margin;
  EXPECT_NEAR(box->maximum.x() - spec.anchor_enu.x(), extent, 1e-6);
  EXPECT_NEAR(box->minimum.x() - spec.anchor_enu.x(), -extent, 1e-6);
}

TEST(SwingScan, SpecForTiltRespectsTheAmplitudeBound) {
  // 20 deg single-sided fits under the 0.35 m bound (~23 deg cap, stage4-r16);
  // 30 deg does not (A(20) ~= 0.296 m, A(30) ~= 0.47 m at period 2 s, 3 s).
  EXPECT_TRUE(swing_scan_spec_for_tilt(Vec3::Zero(), Vec3::UnitX(), 0., 10. * pi / 180.,
                                       2.0, 3.0, .35));
  EXPECT_TRUE(swing_scan_spec_for_tilt(Vec3::Zero(), Vec3::UnitX(), 0., 20. * pi / 180.,
                                       2.0, 3.0, .35));
  EXPECT_FALSE(swing_scan_spec_for_tilt(Vec3::Zero(), Vec3::UnitX(), 0., 30. * pi / 180.,
                                        2.0, 3.0, .35));
  EXPECT_FALSE(swing_scan_spec_for_tilt(Vec3::Zero(), Vec3::UnitX(), 0., 0.,
                                        2.0, 3.0, .35));
}

TEST(SwingScan, RejectsMalformedSpecs) {
  std::string reason;
  auto spec = swing();
  spec.amplitude_m = 0.;
  EXPECT_FALSE(valid_swing_scan_spec(spec, &reason));
  spec = swing();
  spec.axis_enu = Vec3(1., 0., 1.);
  EXPECT_FALSE(valid_swing_scan_spec(spec, &reason));
  spec = swing();
  spec.duration_s = 2.5; // 1.25 periods: not a whole number of half periods.
  EXPECT_FALSE(valid_swing_scan_spec(spec, &reason));
  spec = swing();
  spec.duration_s = 1.0; // Shorter than one period.
  EXPECT_FALSE(valid_swing_scan_spec(spec, &reason));
}

}  // namespace powerplant
