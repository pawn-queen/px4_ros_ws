#pragma once

#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"

namespace powerplant {

// Planner/runtime probe closed-loop evidence. The core (nominal body sweep +
// reaction/braking) is always strictly authorized; prediction and tolerated
// blindness are confined to the admission-margin shell.
struct ProbeBlindness {
  Keys body, stop, retreat, margin, occupied_veto;
};

enum class ProbeStepOutcome { Strict, Probe, Observe, Reject };

struct ProbeStepPlan {
  MotionPlanResult probe;
  MotionPlanResult backup;
  Path backup_route;
  Vec3 backup_stop = Vec3::Zero();
  std::shared_ptr<const PredictionSnapshot> prediction;
  PredictionConfig config;
  Keys predicted_keys;
  Keys tolerated_keys;
  int64_t evidence_expires_ns = 0;
  double evidence_horizon_s = 0.;
  int64_t map_epoch = 0, map_revision = 0;
};

struct ProbeStepAssessment {
  ProbeStepOutcome outcome = ProbeStepOutcome::Reject;
  MotionPlanResult strict;
  ProbeStepPlan probe;
  ProbeBlindness outbound, retreat;
  Keys observation_missing;
  std::string reason;
};

// Strict core-stop plan: body + nominal sweep margin + reaction/braking, no
// tracking/sigma admission margin and no prediction.
MotionPlanResult build_core_stop_plan(
    const MotionSafetyDomain &domain, const MotionState &state, const Path &path,
    double goal_yaw, const MotionLimits &limits, const Cancel &cancel = {},
    double input_age_s = -1.);

// Planner-side closed-loop assessment for one retained unknown-only step.
ProbeStepAssessment assess_probe_step(
    const MotionSafetyDomain &domain, const MotionState &state,
    const ProbeStepCandidate &candidate, const MotionLimits &probe_limits,
    const Path &retreat_route, const PredictionSnapshot &snapshot,
    const PredictionConfig &config, const KeyMap<unsigned> &scan_attempts,
    const KeyMap<int> &failed_cell_counts, const Cancel &cancel = {},
    double input_age_s = -1.);

bool probe_plan_evidence_valid(
    const MotionPlan &plan, const PredictionSnapshot &snapshot,
    const PredictionConfig &config, int64_t now_ns,
    double required_horizon_s, std::string *reason = nullptr);

// Probe-aware plan validation for the async runtime pass.
bool motion_plan_is_authorized_probe(
    const MotionSafetyDomain &domain, const MotionPlan &plan, double elapsed_s,
    int64_t now_ns, const PredictionSnapshot &snapshot,
    const PredictionConfig &config, const MotionLimits &limits,
    std::string *reason = nullptr, const Cancel &cancel = {});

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
