#pragma once

// Attitude-scan skeleton for the Issue #46 evidence-only roll/pitch sweep.
//
// The runtime wiring (PX4 attitude setpoint, hybrid position loop, recovery and
// admission integration) is intentionally not part of this header yet. This
// file fixes the data model, the envelope checks and the segmented-certificate
// construction that the runtime and validation layers will share.

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "px4_powerplant_mission_cpp/motion.hpp"

namespace powerplant {

// Certified scan envelope. Values come from the body/rotor/ground/estimator
// audit; this header only enforces that they are finite, positive and
// mutually consistent.
struct AttitudeEnvelope {
  double max_roll_rad = 0.;
  double max_pitch_rad = 0.;
  double max_rate_radps = 0.;
  double max_acceleration_radps2 = 0.;
  double position_tolerance_m = 0.;
  double recovery_timeout_s = 0.;
  double ground_clearance_m = 0.;
  double estimator_max_tilt_rad = 0.;
};

struct AttitudeOffset {
  double roll_rad = 0.;
  double pitch_rad = 0.;
};

inline double attitude_offset_norm(const AttitudeOffset &offset) {
  return std::hypot(offset.roll_rad, offset.pitch_rad);
}

inline bool attitude_offset_within(const AttitudeOffset &offset,
                                   const AttitudeEnvelope &envelope) {
  return std::isfinite(offset.roll_rad) && std::isfinite(offset.pitch_rad) &&
      std::abs(offset.roll_rad) <= envelope.max_roll_rad + 1e-12 &&
      std::abs(offset.pitch_rad) <= envelope.max_pitch_rad + 1e-12 &&
      attitude_offset_norm(offset) <= envelope.estimator_max_tilt_rad + 1e-12;
}

inline bool finite_box(const MotionSafetyBox &box) {
  return box.minimum.allFinite() && box.maximum.allFinite() &&
      (box.minimum.array() <= box.maximum.array()).all();
}

inline MotionSafetyBox union_boxes(const MotionSafetyBox &a,
                                   const MotionSafetyBox &b) {
  MotionSafetyBox out = a;
  out.minimum = a.minimum.cwiseMin(b.minimum);
  out.maximum = a.maximum.cwiseMax(b.maximum);
  out.rounded = a.rounded && b.rounded;
  if (out.rounded) {
    out.reference_minimum = a.reference_minimum.cwiseMin(b.reference_minimum);
    out.reference_maximum = a.reference_maximum.cwiseMax(b.reference_maximum);
    out.horizontal_radius_m = std::max(a.horizontal_radius_m, b.horizontal_radius_m);
  }
  return out;
}

inline MotionSafetyBox union_boxes(const std::vector<MotionSafetyBox> &boxes) {
  MotionSafetyBox out;
  if (boxes.empty()) {
    out.minimum = Vec3::Constant(std::numeric_limits<double>::quiet_NaN());
    out.maximum = Vec3::Constant(std::numeric_limits<double>::quiet_NaN());
    return out;
  }
  out = boxes.front();
  for (size_t i = 1; i < boxes.size(); ++i)
    out = union_boxes(out, boxes[i]);
  return out;
}

// Maximum per-axis change between two candidate stop boxes. Used as the
// segment boundary test: a new segment is started only when the box moves
// materially, which keeps the per-segment certificates meaningful.
inline double attitude_box_change_m(const MotionSafetyBox &a,
                                    const MotionSafetyBox &b) {
  if (!finite_box(a) || !finite_box(b))
    return std::numeric_limits<double>::infinity();
  return std::max((a.minimum - b.minimum).cwiseAbs().maxCoeff(),
                  (a.maximum - b.maximum).cwiseAbs().maxCoeff());
}

struct AttitudeScanSegment {
  AttitudeOffset start;
  AttitudeOffset end;
  MotionSafetyBox box;
  double duration_s = 0.;
};

struct AttitudeScanPlan {
  AttitudeEnvelope envelope;
  std::vector<AttitudeScanSegment> segments;
  // Conservative union used for the first exploration-leg admission; the scan
  // action itself is certified per segment.
  std::optional<MotionSafetyBox> footprint;
  std::optional<MotionSafetyBox> first_leg_footprint;
  bool valid = false;
  std::string reason;
};

inline bool valid_attitude_envelope(const AttitudeEnvelope &envelope,
                                    std::string *reason = nullptr) {
  auto fail = [&](const char *why) {
    if (reason)
      *reason = why;
    return false;
  };
  if (!std::isfinite(envelope.max_roll_rad) ||
      !std::isfinite(envelope.max_pitch_rad) ||
      envelope.max_roll_rad <= 0. || envelope.max_pitch_rad <= 0.)
    return fail("attitude envelope must have a positive finite roll/pitch bound");
  if (envelope.max_roll_rad >= M_PI_2 || envelope.max_pitch_rad >= M_PI_2)
    return fail("attitude envelope must stay below 90 degrees per axis");
  if (!std::isfinite(envelope.max_rate_radps) || envelope.max_rate_radps <= 0. ||
      !std::isfinite(envelope.max_acceleration_radps2) ||
      envelope.max_acceleration_radps2 <= 0.)
    return fail("attitude rate/acceleration bounds must be positive and finite");
  if (!std::isfinite(envelope.position_tolerance_m) ||
      envelope.position_tolerance_m < 0. ||
      !std::isfinite(envelope.recovery_timeout_s) ||
      envelope.recovery_timeout_s <= 0. ||
      !std::isfinite(envelope.ground_clearance_m) ||
      envelope.ground_clearance_m < 0.)
    return fail("attitude position/recovery/ground bounds are invalid");
  if (!std::isfinite(envelope.estimator_max_tilt_rad) ||
      envelope.estimator_max_tilt_rad <= 0. ||
      envelope.estimator_max_tilt_rad >= M_PI_2)
    return fail("estimator tilt bound must be positive and below 90 degrees");
  if (std::hypot(envelope.max_roll_rad, envelope.max_pitch_rad) >
      envelope.estimator_max_tilt_rad + 1e-12)
    return fail("roll/pitch envelope exceeds the estimator tilt domain");
  return true;
}

// Build the segmented scan certificate from ordered attitude samples and the
// stop box proved for each sample. The plan is conservative: `footprint` and
// `first_leg_footprint` are the union of every segment's box; the per-segment
// boxes remain available for the scan-action proof.
inline std::optional<AttitudeScanPlan> build_attitude_scan_plan(
    const AttitudeEnvelope &envelope,
    const std::vector<AttitudeOffset> &samples,
    const std::vector<MotionSafetyBox> &boxes,
    double segment_box_delta_m,
    double segment_duration_s = 0.,
    std::string *reason = nullptr) {
  auto fail = [&](const char *why) {
    if (reason)
      *reason = why;
    return std::nullopt;
  };
  std::string envelope_reason;
  if (!valid_attitude_envelope(envelope, &envelope_reason))
    return fail(envelope_reason.c_str());
  if (samples.empty() || samples.size() != boxes.size())
    return fail("attitude scan needs one stop box per sample");
  if (!std::isfinite(segment_box_delta_m) || segment_box_delta_m < 0. ||
      !std::isfinite(segment_duration_s) || segment_duration_s < 0.)
    return fail("attitude segment thresholds are invalid");
  for (size_t i = 0; i < samples.size(); ++i) {
    if (!attitude_offset_within(samples[i], envelope))
      return fail("attitude sample leaves the certified envelope");
    if (!finite_box(boxes[i]))
      return fail("attitude sample has an invalid stop box");
  }

  AttitudeScanPlan plan;
  plan.envelope = envelope;
  std::vector<MotionSafetyBox> all_boxes;
  all_boxes.reserve(boxes.size());
  size_t segment_start = 0;
  MotionSafetyBox segment_box = boxes.front();
  for (size_t i = 1; i <= samples.size(); ++i) {
    const bool end = i == samples.size();
    if (!end && attitude_box_change_m(segment_box, boxes[i]) <= segment_box_delta_m) {
      segment_box = union_boxes(segment_box, boxes[i]);
      continue;
    }
    AttitudeScanSegment segment;
    segment.start = samples[segment_start];
    segment.end = samples[i - 1];
    segment.box = segment_box;
    segment.duration_s = segment_duration_s * double(i - segment_start);
    plan.segments.push_back(segment);
    for (size_t j = segment_start; j < i; ++j)
      all_boxes.push_back(boxes[j]);
    if (!end) {
      segment_start = i;
      segment_box = boxes[i];
    }
  }
  plan.footprint = union_boxes(all_boxes);
  plan.first_leg_footprint = *plan.footprint;
  // The union must contain every per-sample box; otherwise the certificate
  // does not cover the sweep.
  for (const auto &box : boxes) {
    const MotionSafetyBox &u = *plan.footprint;
    if (!finite_box(box) || (box.minimum.array() < u.minimum.array()).any() ||
        (box.maximum.array() > u.maximum.array()).any()) {
      plan.valid = false;
      plan.reason = "scan union does not cover a sample stop box";
      if (reason)
        *reason = plan.reason;
      return plan;
    }
  }
  plan.valid = true;
  return plan;
}

}  // namespace powerplant
