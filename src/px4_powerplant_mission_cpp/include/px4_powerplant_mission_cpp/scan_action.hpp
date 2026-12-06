#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"

namespace powerplant {

// A bounded attitude action that points the camera at a failed (missing) cell
// without translating the vehicle. Used by the scan to see cells above/below
// or beside the current heading before deciding the first leg.
struct ScanAction {
  bool valid = false;
  double yaw_rad = 0;
  double pitch_rad = 0;
  double roll_rad = 0;
  Vec3 cell = Vec3::Zero();
};

// Chooses the failed cell that is cheapest to observe: small yaw error first,
// then large vertical offset. Cells whose yaw error exceeds max_yaw_error_rad
// are ignored. A cell beyond the attitude envelope is still eligible when the
// clamped tilt brings it inside the camera's vertical half field of view
// (view_half_fov_rad); the commanded pitch never exceeds max_tilt_rad.
inline ScanAction choose_scan_action(const Vec3 &position, double yaw,
                                     const std::vector<Vec3> &cells,
                                     double max_tilt_rad,
                                     double max_yaw_error_rad,
                                     const std::function<double(const Vec3 &)> &gain = {},
                                     double view_half_fov_rad = 0.) {
  ScanAction best;
  double best_score = -std::numeric_limits<double>::infinity();
  const double tilt_limit = std::max(0., max_tilt_rad);
  const double reach = tilt_limit + std::max(0., view_half_fov_rad);
  for (const auto &cell : cells) {
    const Vec3 delta = cell - position;
    const double horizontal = delta.head<2>().norm();
    if (!std::isfinite(horizontal) || !std::isfinite(delta.z()))
      continue;
    if (horizontal < 1e-3 && std::abs(delta.z()) < 1e-3)
      continue;
    // A cell straight below/above has no meaningful bearing: keep the heading.
    const double target_yaw = horizontal < 1e-3 ? yaw : std::atan2(delta.y(), delta.x());
    const double yaw_error = std::abs(wrap_pi(target_yaw - yaw));
    if (yaw_error > std::max(0., max_yaw_error_rad))
      continue;
    const double pitch = std::atan2(delta.z(), std::max(horizontal, 1e-3));
    if (!std::isfinite(pitch) || std::abs(pitch) > reach)
      continue;
    // Prefer cells close to the current heading and clearly above/below.
    const double score = (std::max(0., max_yaw_error_rad) - yaw_error) +
                         0.5 * std::min(std::abs(delta.z()), 1.5) +
                         0.1 * std::min(horizontal, 2.0) +
                         (gain ? gain(cell) : 0.);
    if (score > best_score) {
      best_score = score;
      best.valid = true;
      best.yaw_rad = wrap_pi(target_yaw);
      best.pitch_rad = std::clamp(pitch, -tilt_limit, tilt_limit);
      best.roll_rad = 0.;
      best.cell = cell;
    }
  }
  return best;
}

} // namespace powerplant
