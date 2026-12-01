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

} // namespace powerplant
