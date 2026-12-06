#pragma once

// Position -> attitude controller used by the Issue #46 attitude scan.
//
// PX4's internal position controller does not expose its attitude output, so a
// bounded roll/pitch scan needs a ROS-side position loop whose attitude output
// can be offset. This header is the pure control law; the PX4 attitude
// publisher and the runtime gate live in a later integration step.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

#include "px4_powerplant_mission_cpp/attitude_scan.hpp"
#include "px4_powerplant_mission_cpp/core.hpp"

namespace powerplant {

struct AttitudeControllerConfig {
  double kp_xy = 1.6;
  double kd_xy = 1.2;
  double kp_z = 2.0;
  double kd_z = 1.4;
  double hover_thrust = 0.5;
  double min_thrust = 0.1;
  double max_thrust = 0.9;
  double max_tilt_rad = 1.0471975511965976;  // 60 deg
};

struct AttitudeControlOutput {
  Quat attitude_enu_flu = Quat::Identity();
  double thrust = 0.;
  double tilt_rad = 0.;
  bool saturated = false;
};

inline AttitudeControlOutput attitude_control(
    const Vec3 &position_enu, const Vec3 &velocity_enu,
    const Vec3 &target_position_enu, const Vec3 &target_velocity_enu,
    double yaw_rad, const AttitudeOffset &offset,
    const AttitudeControllerConfig &config) {
  constexpr double gravity = 9.80665;
  const Vec3 position_error = target_position_enu - position_enu;
  const Vec3 velocity_error = target_velocity_enu - velocity_enu;
  const Vec3 accel_xy = config.kp_xy * position_error +
                        config.kd_xy * velocity_error;
  const double accel_z = config.kp_z * position_error.z() +
                         config.kd_z * velocity_error.z();
  const Vec3 thrust_vector(accel_xy.x(), accel_xy.y(), gravity + accel_z);
  const double magnitude = thrust_vector.norm();
  Vec3 body_z = Vec3::UnitZ();
  if (magnitude > 1e-9)
    body_z = thrust_vector / magnitude;
  const double raw_tilt = std::acos(std::clamp(body_z.z(), -1., 1.));
  bool saturated = raw_tilt > config.max_tilt_rad;
  double tilt = raw_tilt;
  if (saturated) {
    const Vec3 axis = body_z.cross(Vec3::UnitZ());
    if (axis.norm() > 1e-9) {
      const Eigen::AngleAxisd limit(config.max_tilt_rad, axis.normalized());
      body_z = (limit * Vec3::UnitZ()).normalized();
    } else {
      body_z = Vec3::UnitZ();
    }
    tilt = config.max_tilt_rad;
  }
  const Vec3 heading(std::cos(yaw_rad), std::sin(yaw_rad), 0.);
  Vec3 body_y = body_z.cross(heading);
  if (body_y.norm() < 1e-9)
    body_y = body_z.cross(Vec3::UnitY());
  body_y.normalize();
  const Vec3 body_x = body_y.cross(body_z).normalized();
  Eigen::Matrix3d rotation;
  rotation.col(0) = body_x;
  rotation.col(1) = body_y;
  rotation.col(2) = body_z;
  const Quat level(rotation);
  const Quat offset_rotation(
      Eigen::AngleAxisd(offset.roll_rad, Vec3::UnitX()) *
      Eigen::AngleAxisd(offset.pitch_rad, Vec3::UnitY()));
  const Quat attitude = (level * offset_rotation).normalized();
  const double thrust = std::clamp(magnitude / gravity * config.hover_thrust,
                                   config.min_thrust, config.max_thrust);
  return {attitude, thrust, tilt, saturated};
}

// A held multirotor cannot keep a static roll/pitch offset without
// accelerating sideways (about g*tan(offset)), so the scan must hand control
// back to the position loop before the motion certificate's tracking bound is
// reached. Returns an empty string while the attitude scan may continue.
inline const char *attitude_scan_abort_reason(
    const Vec3 &position_enu, const Vec3 &velocity_enu,
    const Vec3 &reference_position_enu, const Vec3 &reference_velocity_enu,
    double navigation_age_s, double position_limit_m, double velocity_limit_mps,
    double max_navigation_age_s) {
  if (!position_enu.allFinite() || !velocity_enu.allFinite() ||
      !std::isfinite(navigation_age_s) || navigation_age_s < 0. ||
      navigation_age_s > max_navigation_age_s)
    return "ATTITUDE_SCAN_NAVIGATION_STALE";
  if ((position_enu - reference_position_enu).norm() > position_limit_m)
    return "ATTITUDE_SCAN_POSITION_ERROR";
  if ((velocity_enu - reference_velocity_enu).norm() > velocity_limit_mps)
    return "ATTITUDE_SCAN_VELOCITY_ERROR";
  return "";
}

// Start precondition (stage4 step C): the scan may only start when the
// measured error to the HOLD reference is already inside the abort limits with
// margin. r5 started at 0.067-0.072 m against a 0.05 m abort limit and aborted
// in the first control cycle, before any tilt. A margin fraction of 0.5 leaves
// half of each abort limit for the tilt transient. Returns an empty string
// when the scan may start.
inline constexpr double kAttitudeScanStartMarginFraction = .5;
inline const char *attitude_scan_start_block_reason(
    const Vec3 &position_enu, const Vec3 &velocity_enu,
    const Vec3 &reference_position_enu, const Vec3 &reference_velocity_enu,
    double position_limit_m, double velocity_limit_mps,
    double margin_fraction = kAttitudeScanStartMarginFraction) {
  if (!position_enu.allFinite() || !velocity_enu.allFinite() ||
      !reference_position_enu.allFinite() || !reference_velocity_enu.allFinite())
    return "ATTITUDE_SCAN_START_NAVIGATION_INVALID";
  if (!std::isfinite(position_limit_m) || !std::isfinite(velocity_limit_mps) ||
      !std::isfinite(margin_fraction) || position_limit_m <= 0. ||
      velocity_limit_mps <= 0. || margin_fraction <= 0. || margin_fraction > 1.)
    return "ATTITUDE_SCAN_START_LIMIT_INVALID";
  if ((position_enu - reference_position_enu).norm() >= margin_fraction * position_limit_m)
    return "ATTITUDE_SCAN_START_POSITION_MARGIN";
  if ((velocity_enu - reference_velocity_enu).norm() >= margin_fraction * velocity_limit_mps)
    return "ATTITUDE_SCAN_START_VELOCITY_MARGIN";
  return "";
}

}  // namespace powerplant
