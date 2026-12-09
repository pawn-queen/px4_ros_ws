#include <gtest/gtest.h>

#include "px4_powerplant_mission_cpp/attitude_controller.hpp"

namespace powerplant {
namespace {

AttitudeControllerConfig config() { return AttitudeControllerConfig{}; }

}  // namespace

TEST(AttitudeController, HoverIsLevelAndHoverThrust) {
  const auto out = attitude_control({0, 0, 5}, {0, 0, 0}, {0, 0, 5}, {0, 0, 0},
                                    0., {}, config());
  EXPECT_NEAR(out.thrust, config().hover_thrust, 1e-9);
  EXPECT_NEAR(out.tilt_rad, 0., 1e-9);
  EXPECT_TRUE(out.attitude_enu_flu.isApprox(Quat::Identity(), 1e-9));
}

TEST(AttitudeController, PositionErrorTiltsTowardError) {
  const auto out = attitude_control({0, 0, 5}, {0, 0, 0}, {1, 0, 5}, {0, 0, 0},
                                    0., {}, config());
  const Vec3 z = out.attitude_enu_flu * Vec3::UnitZ();
  EXPECT_GT(z.x(), 0.);
  EXPECT_NEAR(z.y(), 0., 1e-9);
}

TEST(AttitudeController, ScanOffsetIsBodyFrame) {
  const AttitudeOffset offset{0.1, -0.05};
  const auto out = attitude_control({0, 0, 5}, {0, 0, 0}, {0, 0, 5}, {0, 0, 0},
                                    0., offset, config());
  const Quat expected(
      Eigen::AngleAxisd(offset.roll_rad, Vec3::UnitX()) *
      Eigen::AngleAxisd(offset.pitch_rad, Vec3::UnitY()));
  EXPECT_TRUE(out.attitude_enu_flu.isApprox(expected.normalized(), 1e-9));
}

TEST(AttitudeController, TiltLimitSaturates) {
  auto c = config();
  c.kp_xy = 100.;
  c.max_tilt_rad = 0.2;
  const auto out = attitude_control({0, 0, 5}, {0, 0, 0}, {10, 0, 5}, {0, 0, 0},
                                    0., {}, c);
  EXPECT_TRUE(out.saturated);
  EXPECT_NEAR(out.tilt_rad, 0.2, 1e-9);
}

TEST(AttitudeController, ThrustClamps) {
  const auto out = attitude_control({0, 0, 0}, {0, 0, 0}, {0, 0, 20}, {0, 0, 0},
                                    0., {}, config());
  EXPECT_LE(out.thrust, config().max_thrust);
  EXPECT_GE(out.thrust, config().min_thrust);
}

TEST(AttitudeScanAbort, WithinLimitsContinues) {
  EXPECT_STREQ(attitude_scan_abort_reason({0.04, 0, 5}, {0.1, 0, 0}, {0, 0, 5},
                                          {0, 0, 0}, 0.05, 0.05, 0.125, 0.3),
               "");
}

TEST(AttitudeScanAbort, PositionErrorAborts) {
  EXPECT_STREQ(attitude_scan_abort_reason({0.06, 0, 5}, {0, 0, 0}, {0, 0, 5},
                                          {0, 0, 0}, 0.05, 0.05, 0.125, 0.3),
               "ATTITUDE_SCAN_POSITION_ERROR");
}

TEST(AttitudeScanAbort, VelocityErrorAborts) {
  EXPECT_STREQ(attitude_scan_abort_reason({0, 0, 5}, {0.1, 0.1, 0}, {0, 0, 5},
                                          {0, 0, 0}, 0.05, 0.05, 0.125, 0.3),
               "ATTITUDE_SCAN_VELOCITY_ERROR");
}

TEST(AttitudeScanAbort, StaleOrInvalidNavigationAborts) {
  EXPECT_STREQ(attitude_scan_abort_reason({0, 0, 5}, {0, 0, 0}, {0, 0, 5},
                                          {0, 0, 0}, 0.31, 0.05, 0.125, 0.3),
               "ATTITUDE_SCAN_NAVIGATION_STALE");
  EXPECT_STREQ(attitude_scan_abort_reason(Vec3::Constant(NAN), {0, 0, 0},
                                          {0, 0, 5}, {0, 0, 0}, 0.05, 0.05,
                                          0.125, 0.3),
               "ATTITUDE_SCAN_NAVIGATION_STALE");
  EXPECT_STREQ(attitude_scan_abort_reason({0, 0, 5}, {0, 0, 0}, {0, 0, 5},
                                          {0, 0, 0}, -0.01, 0.05, 0.125, 0.3),
               "ATTITUDE_SCAN_NAVIGATION_STALE");
}

// Attitude scan start margin (stage4 step C): r5 started with a 0.067-0.072 m
// HOLD error against a 0.05 m abort limit and aborted before any tilt.
TEST(AttitudeScanStart, R5HoldErrorIsBlocked) {
  EXPECT_STREQ(attitude_scan_start_block_reason({0.069, 0, 5}, {0, 0, 0},
                                                {0, 0, 5}, {0, 0, 0}, 0.05, 0.17),
               "ATTITUDE_SCAN_START_POSITION_MARGIN");
}

TEST(AttitudeScanStart, ErrorInsideAbortLimitButNotMarginIsBlocked) {
  // 0.03 m < 0.05 m abort limit but >= 0.5 * 0.05 m start margin.
  EXPECT_STREQ(attitude_scan_start_block_reason({0.03, 0, 5}, {0, 0, 0},
                                                {0, 0, 5}, {0, 0, 0}, 0.05, 0.17),
               "ATTITUDE_SCAN_START_POSITION_MARGIN");
  EXPECT_STREQ(attitude_scan_start_block_reason({0, 0, 5}, {0.09, 0, 0},
                                                {0, 0, 5}, {0, 0, 0}, 0.05, 0.17),
               "ATTITUDE_SCAN_START_VELOCITY_MARGIN");
}

TEST(AttitudeScanStart, SettledHoverStarts) {
  EXPECT_STREQ(attitude_scan_start_block_reason({0.02, 0, 5}, {0.05, 0, 0},
                                                {0, 0, 5}, {0, 0, 0}, 0.05, 0.17),
               "");
  // The reference sample may itself move; errors are relative to it.
  EXPECT_STREQ(attitude_scan_start_block_reason({1.01, 0, 5}, {0.3, 0, 0},
                                                {1, 0, 5}, {0.3, 0, 0}, 0.05, 0.17),
               "");
}

TEST(AttitudeScanStart, InvalidInputsBlock) {
  EXPECT_STREQ(attitude_scan_start_block_reason(Vec3::Constant(NAN), {0, 0, 0},
                                                {0, 0, 5}, {0, 0, 0}, 0.05, 0.17),
               "ATTITUDE_SCAN_START_NAVIGATION_INVALID");
  EXPECT_STREQ(attitude_scan_start_block_reason({0, 0, 5}, {0, 0, 0},
                                                Vec3::Constant(NAN), {0, 0, 0}, 0.05, 0.17),
               "ATTITUDE_SCAN_START_NAVIGATION_INVALID");
  EXPECT_STREQ(attitude_scan_start_block_reason({0, 0, 5}, {0, 0, 0}, {0, 0, 5},
                                                {0, 0, 0}, 0., 0.17),
               "ATTITUDE_SCAN_START_LIMIT_INVALID");
  EXPECT_STREQ(attitude_scan_start_block_reason({0, 0, 5}, {0, 0, 0}, {0, 0, 5},
                                                {0, 0, 0}, 0.05, 0.17, 1.5),
               "ATTITUDE_SCAN_START_LIMIT_INVALID");
}

}  // namespace powerplant
