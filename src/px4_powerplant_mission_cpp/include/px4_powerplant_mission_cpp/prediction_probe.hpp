#pragma once

#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"

namespace powerplant {

// Builds a single-leg probe plan for a short local step. The cells covered by
// the certified envelopes are admitted by observed-free evidence or by a
// connected predicted-free cell below the configured threshold; observed
// occupied always vetoes. The strict build_motion_plan is not modified.
MotionPlanResult build_probe_plan(
    const MotionSafetyDomain &domain, const MotionState &state, const Path &path,
    double goal_yaw, const MotionLimits &limits,
    const PredictionSnapshot &snapshot, const PredictionConfig &config,
    const Cancel &cancel = {}, double input_age_s = -1.);

// A contradiction is an occupied cell inside a probe plan's envelope that was
// admitted as predicted-free when the plan was built. The runtime checks this
// every cycle; any hit must brake immediately and hand the station back to the
// strict certificate.
struct ProbeContradiction {
  bool found = false;
  Key key{};
  size_t checked_cells = 0;
};

inline ProbeContradiction probe_plan_contradiction(
    const MotionPlan &plan, const PlanningMap &map,
    const PredictionSnapshot &snapshot, const PredictionConfig &config,
    size_t max_cells = 20000) {
  ProbeContradiction out;
  if (!plan.prediction_probe || !map.resolution)
    return out;
  const double r = map.resolution;
  for (const auto &box : plan.safety_boxes) {
    const Key first = key(box.minimum, r), last = key(box.maximum, r);
    uint64_t count = 1;
    for (int axis = 0; axis < 3; ++axis) {
      const uint64_t length = uint64_t(int64_t(last[axis]) - first[axis]) + 1;
      if (length > max_cells || count > max_cells / length)
        return out;
      count *= length;
    }
    for (int64_t x = first[0]; x <= last[0]; ++x)
      for (int64_t y = first[1]; y <= last[1]; ++y)
        for (int64_t z = first[2]; z <= last[2]; ++z) {
          const Key k{int(x), int(y), int(z)};
          // Any occupied cell inside the active probe plan's safety boxes
          // contradicts the evidence that authorized it, whether the cell was
          // predicted-free or observed-free at authorization time. The boxes
          // were clear then; an occupied observation now is the contradiction
          // the ADR asks the runtime to count and stop on.
          ++out.checked_cells;
          if (map.occupied.count(k)) {
            out.found = true;
            out.key = k;
            return out;
          }
        }
  }
  return out;
}

} // namespace powerplant
