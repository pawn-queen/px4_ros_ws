#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"

namespace powerplant {

// Latest point along the committed short leg at which the vehicle can still
// stop inside the approved envelope. Includes the observation/fusion/control
// latency, the braking distance and the required clearance.
struct SwitchPoint {
  bool valid = false;
  double stop_distance_m = 0;
  double progress_m = 0;      // path length still allowed before switching
  double time_to_switch_s = 0; // at the current speed; inf when stationary
};

inline SwitchPoint compute_switch_point(double speed_mps,
                                        double remaining_path_m,
                                        double latency_s, double brake_mps2,
                                        double clearance_m) {
  SwitchPoint out;
  if (!std::isfinite(speed_mps) || !std::isfinite(remaining_path_m) ||
      !std::isfinite(latency_s) || !std::isfinite(brake_mps2) ||
      !std::isfinite(clearance_m) || remaining_path_m < 0 ||
      latency_s < 0 || brake_mps2 <= 0)
    return out;
  const double speed = std::max(0., speed_mps);
  const double stop = speed * latency_s + speed * speed / (2. * brake_mps2) +
                      std::max(0., clearance_m);
  out.valid = true;
  out.stop_distance_m = stop;
  out.progress_m = std::max(0., remaining_path_m - stop);
  out.time_to_switch_s =
      speed > 1e-9 ? out.progress_m / speed : std::numeric_limits<double>::infinity();
  return out;
}

} // namespace powerplant
