#pragma once

// Fore-aft swing scan (Issue #46 stage 4, GLOSSARY).
//
// A static roll/pitch offset makes a multirotor accelerate sideways at about
// g*tan(theta); a strictly tracked hover cannot hold it (stage4-r4: a 10 deg
// offset aborted within 0.4 s and the velocity left the certificate). The
// swing instead moves the position reference through a bounded, smooth
// horizontal oscillation: the tilt is the acceleration the position loop needs
// to track that reference, and one certified envelope covers the whole swing
// plus a stop from any point of it. The runtime's HOLD reference follows the
// same function, so the ordinary tracking certificate applies to the swing.

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/motion.hpp"

namespace powerplant {

struct SwingScanReference {
  Vec3 position_enu = Vec3::Zero();
  Vec3 velocity_enu = Vec3::Zero();
  Vec3 acceleration_enu = Vec3::Zero();
};

// The smooth sine-squared envelope reaches its full amplitude mid-window, so a
// whole number of half periods is required for the reference, its velocity and
// its acceleration to be zero at both ends (start and stop on the HOLD).
inline bool valid_swing_scan_spec(const SwingScanSpec &spec, std::string *reason = nullptr) {
  const auto fail = [&](const char *why) {
    if (reason)
      *reason = why;
    return false;
  };
  if (!spec.anchor_enu.allFinite() || !spec.axis_enu.allFinite() ||
      !std::isfinite(spec.amplitude_m) || !std::isfinite(spec.period_s) ||
      !std::isfinite(spec.duration_s) || !std::isfinite(spec.yaw_rad))
    return fail("swing scan parameters must be finite");
  if (spec.amplitude_m <= 0. || spec.period_s <= 0. || spec.duration_s <= 0.)
    return fail("swing scan amplitude, period and duration must be positive");
  const double axis_norm = spec.axis_enu.norm();
  if (!(axis_norm > 0.) || std::abs(axis_norm - 1.) > 1e-3 ||
      std::abs(spec.axis_enu.z()) > 1e-6)
    return fail("swing scan axis must be a horizontal unit vector");
  if (spec.duration_s < spec.period_s - 1e-9)
    return fail("swing scan duration must cover at least one period");
  const double half_periods = 2. * spec.duration_s / spec.period_s;
  if (std::abs(half_periods - std::round(half_periods)) > 1e-6)
    return fail("swing scan duration must be a whole number of half periods");
  return true;
}

// Reference at `elapsed_s` from the swing start. Clamped to [0, duration]:
// before the start and after the end it is the anchor with zero velocity and
// acceleration.
inline SwingScanReference swing_scan_reference(const SwingScanSpec &spec,
                                               double elapsed_s) {
  SwingScanReference out;
  if (!valid_swing_scan_spec(spec)) {
    out.position_enu = spec.anchor_enu;
    return out;
  }
  if (!std::isfinite(elapsed_s) || elapsed_s <= 0.) {
    out.position_enu = spec.anchor_enu;
    return out;
  }
  const double t = std::min(elapsed_s, spec.duration_s);
  const double d = spec.duration_s;
  const double omega = 2. * pi / spec.period_s;
  // env = sin^2(pi t/d): zero position/velocity/acceleration at both ends.
  const double env = std::sin(pi * t / d) * std::sin(pi * t / d);
  const double env_d = pi / d * std::sin(2. * pi * t / d);
  const double env_dd = 2. * pi * pi / (d * d) * std::cos(2. * pi * t / d);
  const double s = std::sin(omega * t), c = std::cos(omega * t);
  const double offset = spec.amplitude_m * env * s;
  const double speed = spec.amplitude_m * (env_d * s + env * omega * c);
  const double accel =
      spec.amplitude_m * (env_dd * s + 2. * env_d * omega * c - env * omega * omega * s);
  out.position_enu = spec.anchor_enu + spec.axis_enu * offset;
  out.velocity_enu = spec.axis_enu * speed;
  out.acceleration_enu = spec.axis_enu * accel;
  return out;
}

// Tilt reached at the mid-window extreme, where the envelope is one. The
// acceleration there is A*(omega^2 + 2*pi^2/d^2): the sinusoid term plus the
// second derivative of the sine-squared envelope.
inline double swing_scan_design_tilt_rad(const SwingScanSpec &spec) {
  if (!valid_swing_scan_spec(spec))
    return 0.;
  const double omega = 2. * pi / spec.period_s;
  const double envelope_curvature = 2. * pi * pi / (spec.duration_s * spec.duration_s);
  return std::atan(spec.amplitude_m * (omega * omega + envelope_curvature) / 9.80665);
}

// Conservative speed bound over the whole swing: |env' sin + env w cos| <=
// pi/d + w.
inline double swing_scan_peak_speed_mps(const SwingScanSpec &spec) {
  if (!valid_swing_scan_spec(spec))
    return 0.;
  return spec.amplitude_m * (pi / spec.duration_s + 2. * pi / spec.period_s);
}

// Build the swing for a requested mid-window tilt: g*tan(tilt) =
// A*(omega^2 + 2*pi^2/d^2). Returns nullopt outside the certified amplitude.
inline std::optional<SwingScanSpec> swing_scan_spec_for_tilt(
    const Vec3 &anchor_enu, const Vec3 &axis_enu, double yaw_rad,
    double tilt_rad, double period_s, double duration_s,
    double max_amplitude_m) {
  if (!std::isfinite(tilt_rad) || std::abs(tilt_rad) <= 0. ||
      !std::isfinite(period_s) || period_s <= 0. ||
      !std::isfinite(duration_s) || duration_s <= 0. ||
      !std::isfinite(max_amplitude_m) || max_amplitude_m <= 0.)
    return std::nullopt;
  const double omega = 2. * pi / period_s;
  const double envelope_curvature = 2. * pi * pi / (duration_s * duration_s);
  const double amplitude =
      9.80665 * std::tan(std::abs(tilt_rad)) / (omega * omega + envelope_curvature);
  if (!std::isfinite(amplitude) || amplitude <= 0. ||
      amplitude > max_amplitude_m + 1e-9)
    return std::nullopt;
  SwingScanSpec spec;
  spec.anchor_enu = anchor_enu;
  spec.axis_enu = axis_enu;
  spec.amplitude_m = amplitude;
  spec.period_s = period_s;
  spec.duration_s = duration_s;
  spec.yaw_rad = yaw_rad;
  std::string reason;
  if (!valid_swing_scan_spec(spec, &reason))
    return std::nullopt;
  return spec;
}

// One certified envelope for the whole swing (GLOSSARY: swing envelope): the
// reference interval (anchor +/- amplitude), its conservative speed bound plus
// the swing's own velocity tracking bound, and the ordinary stop margins
// (tracking/sigma admission, reaction time, per-axis braking, body radius, map
// margin). The same geometry every planned leg's stop boxes use, so the
// executor's per-cycle stop box stays inside it. `limits` must carry the
// swing's tracking bounds, not the strict hover certificate (stage4-r11).
inline std::optional<MotionSafetyBox> swing_scan_envelope(
    const SwingScanSpec &spec, const MotionLimits &limits,
    const MotionState &state) {
  if (!valid_swing_scan_spec(spec))
    return std::nullopt;
  if (!std::isfinite(limits.tracking_velocity_tolerance_mps) ||
      limits.tracking_velocity_tolerance_mps < 0.)
    return std::nullopt;
  const Vec3 half = spec.axis_enu.cwiseAbs() * spec.amplitude_m;
  const double speed = swing_scan_peak_speed_mps(spec) +
                       limits.tracking_velocity_tolerance_mps;
  const Vec3 velocity = spec.axis_enu.cwiseAbs() * speed;
  return motion_reserve_box(spec.anchor_enu - half, spec.anchor_enu + half,
                            -velocity, velocity, state, limits);
}

}  // namespace powerplant
