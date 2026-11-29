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

}  // namespace powerplant
