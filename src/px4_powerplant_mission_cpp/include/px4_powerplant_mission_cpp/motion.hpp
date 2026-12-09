#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#include <mutex>

namespace powerplant {

struct PredictionSnapshot;
struct PredictionConfig;
struct ReturnCorridor;

enum class MotionMode { Hold, Tracking, Braking, Fault };
const char *motion_mode_name(MotionMode);
enum class MotionCertificateKind { None, GroundContact, LiftoffTransition, AirborneStrict };
const char *motion_certificate_kind_name(MotionCertificateKind);

struct MotionState {
  Vec3 position_enu = Vec3::Zero(), velocity_enu = Vec3::Zero();
  // Full measured covariances in fixed ENU. Position is already in the fixed
  // frame; linear velocity is rotated from child FLU. NaN denotes absent or
  // invalid evidence, in which case geometry falls back to the scalar bound.
  Eigen::Matrix3d position_covariance_enu_m2 =
      Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
  Eigen::Matrix3d linear_velocity_covariance_enu_m2ps2 =
      Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
  // Optional certificate bounds, never replacement measurements. The core
  // cannot use these to shrink the matrix projection or scalar fallback.
  Vec3 position_axis_sigma_bound_m =
      Vec3::Constant(std::numeric_limits<double>::quiet_NaN());
  Vec3 velocity_axis_sigma_bound_mps =
      Vec3::Constant(std::numeric_limits<double>::quiet_NaN());
  double yaw_rad = 0, yaw_rate_radps = 0;
  // Standard-deviation upper bounds after rotating the complete covariances
  // into ENU. A caller with unknown velocity quality must set healthy=false.
  double position_sigma_m = 0, velocity_sigma_mps = 0;
  int64_t sample_stamp_ns = 0, receipt_steady_ns = 0, epoch = 0;
  bool healthy = false;
  Eigen::Quaterniond orientation_enu = Eigen::Quaterniond::Identity();
  double tilt_sigma_rad = 0;
  bool landed = false, armed = false;
  int64_t land_sample_stamp_ns = 0, land_receipt_steady_ns = 0;
};

struct MotionTrackingGuardPolicy {
  // Off by default so hardware behavior changes only after explicit setup.
  bool enabled = false;
  double trigger_ratio = .60, recover_ratio = .35;
  // Settled position offset from the hold point accepted during recovery.
  double hold_tolerance_m = .15;
  // Measured speed accepted as settled while the hold point is within band.
  double settle_speed_mps = .15;
  double recovery_wait_s = 3, recovery_dwell_s = .3;
  uint32_t recovery_min_samples = 3;
};

struct MotionLimits {
  double max_horizontal_velocity_mps = .6;
  double max_vertical_velocity_mps = .3;
  double max_horizontal_acceleration_mps2 = .5;
  double max_vertical_acceleration_mps2 = .3;
  double brake_horizontal_mps2 = .4, brake_vertical_mps2 = .25;
  double max_yaw_rate_radps = .6, max_yaw_acceleration_radps2 = .6;
  // A task may require a bounded, slow motion to span a verified controller
  // startup interval. The same time law still defines every P/V/A sample.
  double minimum_leg_duration_s = 0;
  double reaction_time_s = .3;
  double tracking_position_tolerance_m = .2;
  double tracking_velocity_tolerance_mps = .25;
  // Certificate-only tracking relaxation (stage4-r79 decoupling): this margin
  // widens the tracking risk bound and the per-cycle tracking gate, but never
  // the envelope admission margin in reserve_box / add_tracking_bounds. Keeping
  // the envelope strict avoids enlarging the outbound first-leg proof (r78/r79
  // broke the initial-scan first leg by reusing tracking_position_tolerance_m
  // as both the certificate bound and the envelope margin).
  double tracking_certificate_margin_m = 0.;
  double sigma_multiplier = 2, map_margin_m = .05;
  // This world-aligned body envelope must contain the real aircraft throughout
  // its authorized attitude range; it is not inferred from a collision mesh.
  double body_radius_m = .35, body_z_min_m = -.1, body_z_max_m = .4;
  double stop_speed_mps = .1, stop_yaw_rate_radps = .12;
  double max_state_age_s = .5, max_control_gap_s = .3;
  // Navigation-age window for the airborne admission (stage4-r79 decoupling).
  // Zero means "use reaction_time_s" (the historical behaviour). A positive
  // value widens only the admission age, not the reaction/braking envelope.
  double admission_navigation_age_s = 0.;
  double max_clock_stall_s = .2;
  // stage4-r59: a transient navigation gap while already holding must not
  // fault immediately. The executor keeps the certified HOLD for at most this
  // long; Tracking and expired waits still fault.
  double navigation_stale_wait_s = 2.0;
  size_t max_check_voxels = 20000;
  MotionTrackingGuardPolicy tracking_guard;
  bool rounded_envelope = false;
  bool reference_governor = false;
  // Flight legs prove the full admitted navigation age and tracking error.
  bool robust_airborne_admission = false;
  // Nominal swept envelope (GLOSSARY, stage4-r27): certify the body sweep plus
  // the measured tracking error only, with no tracking/sigma admission margin
  // and no reaction/braking stop. EXPLORE tracking legs only; holds and every
  // other phase keep the full stop certificate.
  bool nominal_swept_envelope = false;
  double nominal_sweep_margin_m = .05;
  // Short EXPLORE legs (stage4-r43/r45): PX4 deceleration overshoot on a
  // 0.5-1.5 m step can exceed the tracking certificate even when the reference
  // is valid. Cap the reference speed/acceleration for short legs only; the
  // motion certificate, stopping envelope and map clearance are unchanged.
  bool short_leg_limit_enabled = false;
  double short_leg_length_m = 1.5;
  double short_leg_max_horizontal_velocity_mps = .30;
  double short_leg_max_horizontal_acceleration_mps2 = .25;
  // Candidate ranking may skip the explanation of an already rejected plan.
  bool collect_admission_blockage = true;
  // Fixed at plan adoption, never a runtime trajectory-clock multiplier.
  double reference_duration_scale = 1.;
  std::string policy_id = "strict";
  uint64_t policy_revision = 0;
};

// Apply the short-leg reference cap to a single candidate length. The cap is
// opt-in (EXPLORE legs) and only lowers the reference speed/acceleration; it
// never relaxes the tracking certificate or the stopping envelope.
inline MotionLimits cap_short_leg_limits(const MotionLimits &limits,
                                         double length) {
  MotionLimits out = limits;
  if (!out.short_leg_limit_enabled || !std::isfinite(length) || length <= 0. ||
      length >= out.short_leg_length_m)
    return out;
  if (out.short_leg_max_horizontal_velocity_mps > 0.)
    out.max_horizontal_velocity_mps =
        std::min(out.max_horizontal_velocity_mps,
                 out.short_leg_max_horizontal_velocity_mps);
  if (out.short_leg_max_horizontal_acceleration_mps2 > 0.)
    out.max_horizontal_acceleration_mps2 =
        std::min(out.max_horizontal_acceleration_mps2,
                 out.short_leg_max_horizontal_acceleration_mps2);
  // validate_limits requires brake <= max acceleration. Lowering the max
  // acceleration without lowering the brake made every short EXPLORE leg
  // throw "invalid motion body, brake or checking limits" (stage4-r62:
  // max=0.25, brake=0.4, 3194+534 rejected candidates).
  out.brake_horizontal_mps2 =
      std::min(out.brake_horizontal_mps2, out.max_horizontal_acceleration_mps2);
  out.brake_vertical_mps2 =
      std::min(out.brake_vertical_mps2, out.max_vertical_acceleration_mps2);
  return out;
}

MotionLimits takeoff_transition_limits(const MotionLimits &, const std::string &);

struct ConfirmedColumn {
  Vec3 center_enu = Vec3::Zero();
  // Absolute ENU heights; include the aircraft envelope at the starting pose.
  double radius_m = 0, z_min_m = 0, z_max_m = 0;
  bool confirmed = false;
};

// Independently surveyed physical support, never an observed-free map cell.
// Dynamic landing/navigation observations remain in MotionState and retain
// their original sample/receipt times. Zero armed times denote pre-arm only.
struct GroundSupportAuthorization {
  bool surveyed = false;
  uint64_t survey_revision = 0, session = 0;
  int64_t localization_epoch = 0;
  double plane_z_m = 0, plane_error_m = .01;
  std::vector<Vec3> contact_points_flu;
  Vec3 ground_reference_enu = Vec3::Zero();
  double max_land_age_s = 2, max_transition_s = 12, max_rise_m = .75;
  double tilt_bound_rad = .35;
  int64_t armed_ros_ns = 0, armed_steady_ns = 0;
};

// Operator-declared, surveyed-clear airspace (AABB, ENU). Cells inside are
// treated as strictly admissible like the confirmed column; an observed
// occupied cell always vetoes and revocation is automatic through the map.
struct DeclaredSafeRegion {
  Vec3 minimum = Vec3::Zero(), maximum = Vec3::Zero();
  // Additional disjoint AABBs in the same ENU frame. The ROI corridor uses
  // this slot so the authorizer still sees one declared-evidence object.
  std::vector<std::pair<Vec3, Vec3>> additional;
  bool valid() const {
    const auto valid_box = [](const Vec3 &lo, const Vec3 &hi) {
      return lo.allFinite() && hi.allFinite() &&
             (lo.array() <= hi.array()).all();
    };
    if (!valid_box(minimum, maximum))
      return false;
    return std::all_of(additional.begin(), additional.end(),
                       [&](const auto &box) {
                         return valid_box(box.first, box.second);
                       });
  }
  bool contains(const Vec3 &lo, const Vec3 &hi) const {
    if (!valid())
      return false;
    const auto in = [&](const Vec3 &minimum, const Vec3 &maximum) {
      return (lo.array() >= minimum.array()).all() &&
             (hi.array() <= maximum.array()).all();
    };
    if (in(minimum, maximum))
      return true;
    return std::any_of(additional.begin(), additional.end(),
                       [&](const auto &box) { return in(box.first, box.second); });
  }
};

struct MotionSafetyDomain {
  std::shared_ptr<const PlanningMap> map;
  std::optional<ConfirmedColumn> column;
  std::optional<DeclaredSafeRegion> safe_region;
  bool map_fresh = false;
  int64_t epoch = 0, revision = 0;
  MotionCertificateKind certificate_kind = MotionCertificateKind::AirborneStrict;
  uint64_t authorization_revision = 0;
  std::optional<GroundSupportAuthorization> ground_support;
  // stage4-r58: planning-only relaxation for the initial-scan first-leg RETURN
  // evidence. Unknown cells inside the return box are treated as admissible;
  // observed occupied cells still veto. The executor and RETURN phase never
  // receive this flag; they keep the strict envelope.
  bool allow_unknown_motion_envelope = false;
  // stage4-r64: outbound corridor recorded from executed EXPLORE legs. In a
  // RETURN phase, unknown cells fully inside one of these nominal swept boxes
  // are admissible; known occupied cells still veto. The final home/column
  // landing phase does not carry the corridor.
  std::shared_ptr<const ReturnCorridor> corridor;
};

struct MotionSample {
  Vec3 position_enu = Vec3::Zero(), velocity_enu = Vec3::Zero();
  Vec3 acceleration_enu = Vec3::Zero();
  double yaw_rad = 0, yaw_rate_radps = 0;
};

struct MotionSafetyBox {
  Vec3 minimum = Vec3::Zero(), maximum = Vec3::Zero();
  // Broad-phase AABB above encloses a reference-position box Minkowski-summed
  // with a horizontal disc. Z already includes the complete body height.
  bool rounded = false;
  Vec3 reference_minimum = Vec3::Zero(), reference_maximum = Vec3::Zero();
  double horizontal_radius_m = 0;
};

// Outbound EXPLORE corridor: the executed route home -> current plus the
// nominal swept box of every executed leg. RETURN may treat unknown cells
// inside a recorded box as admissible; occupied cells are always vetoed by
// authorize_box. This is evidence reuse, not a blanket unknown permission.
struct ReturnCorridor {
  Path route;
  std::vector<MotionSafetyBox> boxes;
  uint64_t map_epoch = 0;
  int64_t map_revision = -1;

  bool contains(const Vec3 &cell_min, const Vec3 &cell_max) const {
    for (const auto &box : boxes)
      if ((cell_min.array() >= box.minimum.array()).all() &&
          (cell_max.array() <= box.maximum.array()).all())
        return true;
    return false;
  }
};

// Horizontal-only footprint test for the first-leg column-top alignment. That
// alignment may only discard the envelope above the surveyed column top when
// the whole envelope also remains above the surveyed column footprint; outside
// that footprint the discarded band could contain unknown cells.
// Shared geometry used by both the strict and the probe authorizers.
inline bool motion_box_intersects_cell(const MotionSafetyBox &box,
                                       const Vec3 &lo, const Vec3 &hi,
                                       double epsilon) {
  if (!box.rounded)
    return true;
  double squared = 0.;
  for (int axis = 0; axis < 2; ++axis) {
    const double gap = std::max({0., lo[axis] - box.reference_maximum[axis],
                                 box.reference_minimum[axis] - hi[axis]});
    squared += gap * gap;
  }
  return squared <= std::pow(box.horizontal_radius_m + epsilon, 2);
}

inline bool column_contains_cell(const ConfirmedColumn &column,
                                 const Vec3 &minimum, const Vec3 &maximum) {
  if (!column.confirmed || !column.center_enu.allFinite() ||
      !std::isfinite(column.radius_m) || column.radius_m <= 0 ||
      !std::isfinite(column.z_min_m) || !std::isfinite(column.z_max_m) ||
      column.z_min_m >= column.z_max_m || minimum.z() < column.z_min_m ||
      maximum.z() > column.z_max_m)
    return false;
  const double x = std::max(std::abs(minimum.x() - column.center_enu.x()),
                            std::abs(maximum.x() - column.center_enu.x()));
  const double y = std::max(std::abs(minimum.y() - column.center_enu.y()),
                            std::abs(maximum.y() - column.center_enu.y()));
  return x * x + y * y <= column.radius_m * column.radius_m + 1e-12;
}

inline bool column_horizontally_contains(const ConfirmedColumn &column,
                                         const MotionSafetyBox &box) {
  if (!column.confirmed || !column.center_enu.allFinite() ||
      !std::isfinite(column.radius_m) || column.radius_m <= 0)
    return false;
  double x = 0, y = 0;
  if (box.rounded) {
    x = std::max(std::abs(box.reference_minimum.x() - column.center_enu.x()),
                 std::abs(box.reference_maximum.x() - column.center_enu.x()));
    y = std::max(std::abs(box.reference_minimum.y() - column.center_enu.y()),
                 std::abs(box.reference_maximum.y() - column.center_enu.y()));
    return std::hypot(x, y) + box.horizontal_radius_m <= column.radius_m + 1e-12;
  }
  x = std::max(std::abs(box.minimum.x() - column.center_enu.x()),
               std::abs(box.maximum.x() - column.center_enu.x()));
  y = std::max(std::abs(box.minimum.y() - column.center_enu.y()),
               std::abs(box.maximum.y() - column.center_enu.y()));
  return x * x + y * y <= column.radius_m * column.radius_m + 1e-12;
}

// Immutable proof at the atomic authorization/policy handoff. A later task
// status may already contain a different measured velocity or reference.
struct MotionStrictAcknowledgement {
  int64_t ros_stamp_ns = 0, steady_stamp_ns = 0;
  uint64_t authorization_revision = 0, session = 0, survey_revision = 0;
  int64_t map_epoch = 0, map_revision = 0;
  MotionState state;
  MotionSample reference;
  MotionSafetyBox stopping_envelope;
  MotionLimits limits;
  double tracking_risk_ratio = 0;
  double tracking_position_error_m = 0;
};

struct QuinticMotionLeg {
  Vec3 start = Vec3::Zero(), goal = Vec3::Zero();
  double initial_yaw_rad = 0, yaw_delta_rad = 0;
  double duration_s = 0;
  struct MovingStartCurve {
    // Bézier control points relative to the start pose, using normalized time.
    std::array<Vec3, 6> position;
    std::array<double, 6> yaw;
  };
  std::optional<MovingStartCurve> moving_start;
};

struct MotionPlan {
  std::vector<QuinticMotionLeg> legs;
  std::vector<MotionSafetyBox> safety_boxes;
  Path route;
  double goal_yaw_rad = 0, duration_s = 0;
  double reference_duration_scale = 1.;
  std::string policy_id = "strict";
  uint64_t policy_revision = 0;
  int64_t epoch = 0, revision = 0, state_epoch = 0;
  MotionCertificateKind certificate_kind = MotionCertificateKind::AirborneStrict;
  uint64_t authorization_revision = 0, authorization_session = 0, survey_revision = 0;
  bool robust_airborne_admission = false;
  // The plan admitted unknown cells through predicted-free evidence from a
  // PredictionSnapshot. The executor must revalidate those cells with the
  // probe authorizer against the current map.
  bool prediction_probe = false;
  // Absolute ROS expiry and the horizon used when the ray evidence was frozen.
  int64_t prediction_evidence_expires_ns = 0;
  double prediction_evidence_horizon_s = 0.;
  Keys prediction_keys;
  Keys tolerated_blind_keys;
  // Strict core-stop envelopes, one per safety box. The executor can always
  // brake without relying on prediction or tolerated margin blindness.
  std::vector<MotionSafetyBox> core_stop_boxes;
};

struct MotionPlanBlockage {
  // The interval index and missing keys refer to one concrete attempted route.
  size_t interval = 0;
  bool complete = false, unknown_only = false;
  std::vector<Key> unknown_keys;
  // The exact failing envelope (after any surveyed-column truncation) and the
  // unknown cells attributed to its sources: nominal body sweep, reaction and
  // braking sweep, admission (age/tracking) outer margin. The attribution
  // lets planning prefer a short-horizon refinement over a prediction probe.
  MotionSafetyBox envelope;
  std::vector<Key> nominal_unknown_keys;
  std::vector<Key> stop_unknown_keys;
  std::vector<Key> margin_unknown_keys;
};

struct MotionPlanResult {
  std::optional<MotionPlan> plan;
  std::string reason;
  std::optional<MotionPlanBlockage> blockage;
  std::shared_ptr<const PredictionSnapshot> prediction_evidence;
  int64_t prediction_evidence_expires_ns = 0;
  double prediction_evidence_horizon_s = 0.;
  Keys observation_keys;
  bool needs_observation = false;
};

struct MotionValidationRequest {
  std::shared_ptr<const MotionPlan> plan;
  uint64_t serial = 0;
  int64_t start_ros_ns = 0;
};

struct MotionRollingAnchor {
  uint64_t serial = 0;
  int64_t splice_ros_ns = 0;
  MotionSample sample;
  // Bound delayed navigation references on the parent trajectory at the join.
  Vec3 prior_position_min = Vec3::Zero(), prior_position_max = Vec3::Zero();
  Vec3 prior_velocity_min = Vec3::Zero(), prior_velocity_max = Vec3::Zero();
};

struct MotionUpdate {
  MotionLimits effective_limits;
  MotionSample sample;
  MotionMode mode = MotionMode::Hold;
  std::string reason;
  bool valid = false, stopped = false;
  double stop_time_s = 0;
  std::optional<MotionSafetyBox> stopping_envelope;
  // Additional L-infinity clearance beyond that envelope, conservatively
  // capped at one voxel. Absence means unavailable, not zero or authorized.
  std::optional<double> stop_margin_lower_bound_m;
  MotionCertificateKind certificate_kind = MotionCertificateKind::None;
  uint64_t authorization_revision = 0;
  bool strict_promotion_ready = false;
  std::string strict_promotion_reason;
  int64_t strict_promotion_stamp_ns = 0;
  std::shared_ptr<const MotionStrictAcknowledgement> strict_ack;
  double tracking_risk_ratio = 0;
  double tracking_position_error_m = 0;
  // A monotonic execution event, never a mission generation. Runtime uses it
  // to invalidate in-flight planner work once and latch a recovery HOLD.
  uint64_t tracking_soft_stop_serial = 0;
  bool tracking_recovery_active = false, tracking_recovery_failed = false;
  uint32_t tracking_recovery_attempts = 0;
  std::string tracking_recovery_reason;
  std::string policy_id;
  uint64_t policy_revision = 0;
  double reference_duration_scale = 1.;
  std::optional<MotionPlanBlockage> admission_blockage;
  std::optional<uint64_t> admission_prepared_generation;
  std::optional<uint64_t> admission_generation;
  Vec3 admission_start_enu = Vec3::Zero();
  Vec3 admission_goal_enu = Vec3::Zero();
  int64_t admission_sample_stamp_ns = 0;
  // Diagnostic for the prepared-plan handover: was the rejected/adopted work
  // the caller-proved plan, and which covariance did the checks compare?
  bool prepared_handed_over = false;
  double prepared_certified_sigma_m = 0, prepared_checked_sigma_m = 0;
  // Input generation this failure belongs to. A stale failure from an earlier
  // target must not reject the freshly adopted route.
  uint64_t admission_input_generation = 0;
};

// Pure sample-time risk, with the same scalar AND directional uncertainty
// bounds as the hard certificate. Reference must correspond to state.sample.
double motion_tracking_risk_ratio(const MotionState &, const MotionSample &,
                                  const MotionLimits &);
// Advisory constant-velocity preview only; never supplies motion authority.
double motion_reference_preview_risk(const MotionPlan &, const MotionState &,
                                     const MotionLimits &, double sample_age_s);

// A session-scoped latch owned by the 50 Hz runtime. Changing mission goals,
// map/authorization revisions, or cancelling a worker cannot clear it. Only
// a new execution session/reset creates a new recovery budget.
class MotionTrackingRecovery {
public:
  void reset();
  void rebind_execution_serial() { observed_serial_ = 0; }
  void update(MotionUpdate &, const MotionState &,
              const MotionTrackingGuardPolicy &, int64_t steady_now_ns,
              uint32_t maximum_attempts = 0);
  bool blocked() const { return active_ || failed_; }
private:
  uint64_t observed_serial_ = 0;
  uint32_t attempts_ = 0, stable_samples_ = 0;
  int64_t wait_started_ns_ = 0, stable_since_ns_ = 0, stable_since_sample_ns_ = 0, last_sample_ns_ = 0;
  bool active_ = false, failed_ = false;
  std::string reason_;
};

// Pure functions shared by candidate timing, worker planning and tests.
// Axis projections of the same k-sigma error ellipsoid are k*sqrt(Sigma_ii).
// Certificate bounds round upwards to .001m / .001m/s without changing the
// measurement matrix. Invalid/inconsistent matrices retain the scalar bound.
Vec3 motion_position_axis_sigma_m(const MotionState &);
Vec3 motion_velocity_axis_sigma_mps(const MotionState &);
bool same_ground_support(const std::optional<GroundSupportAuthorization> &,
                         const std::optional<GroundSupportAuthorization> &);
bool same_motion_authorization(const MotionSafetyDomain &, const MotionSafetyDomain &);
std::string motion_ground_support_reason(const MotionSafetyDomain &, const MotionState &,
                                         const MotionLimits &, int64_t ros_now_ns,
                                         int64_t steady_now_ns);
double motion_path_time_s(const Path &, double initial_yaw_rad,
                          double goal_yaw_rad, const MotionLimits &);
MotionSample sample_motion_plan(const MotionPlan &, double elapsed_s);
bool motion_box_is_authorized(const MotionSafetyDomain &,
                              const MotionSafetyBox &, size_t maximum_voxels,
                              std::string *reason = nullptr);
// Certified stop envelope for an interval of reference positions/velocities:
// admission (tracking/sigma) margin, reaction time, per-axis braking, body
// radius and map margin. This is the same geometry every planned leg uses;
// the swing scan exports it to certify its single dedicated envelope.
MotionSafetyBox motion_reserve_box(const Vec3 &position_min, const Vec3 &position_max,
                                   const Vec3 &velocity_min, const Vec3 &velocity_max,
                                   const MotionState &state, const MotionLimits &limits,
                                   double additional_latency_s = 0.);
// Nominal body footprint (body radius + map margin + body z) over a position
// interval: no tracking/sigma admission, reaction time or braking. Used by the
// fore-aft swing scan to verify only the actual swept volume.
MotionSafetyBox motion_nominal_body_box(const Vec3 &position_min,
                                        const Vec3 &position_max,
                                        const MotionState &state,
                                        const MotionLimits &limits);
// Plan profile (GLOSSARY): per-thread motion-envelope proof counters. They are
// diagnostic only; reading them never changes which motion is authorized.
struct MotionProofCounters {
  uint64_t authorize_box_calls = 0;
  uint64_t authorize_box_voxels = 0; // Voxels charged to the proof budget.
};
MotionProofCounters &motion_proof_counters();
// Diagnostic for an independently authorized stopping box. Whole cells that
// lack fresh observed-free or complete surveyed coverage are potential unsafe
// space. This result never authorizes motion or changes collision margins.
std::optional<double> motion_stop_margin_lower_bound(
    const MotionSafetyDomain &, const MotionSafetyBox &, size_t maximum_voxels);
bool motion_plan_is_authorized(const MotionSafetyDomain &, const MotionPlan &,
                               double elapsed_s, const MotionLimits &,
                               std::string *reason = nullptr,
                               const Cancel &cancel = {});
// input_age_s is the measured navigation age used by the robust planning
// proof. A negative value keeps the nominal bound; the initial-scan precheck
// passes the actual sample age so the proof matches the departure sample.
MotionPlanResult build_motion_plan(const MotionSafetyDomain &,
                                  const MotionState &, const Path &,
                                  double goal_yaw_rad, const MotionLimits &,
                                  const Cancel &cancel = {},
                                  double input_age_s = -1.);
MotionPlanResult build_rolling_motion_plan(const MotionSafetyDomain &,
    const MotionState &, const MotionRollingAnchor &, const Vec3 &goal,
    double goal_yaw, const MotionLimits &, const Cancel &cancel = {},
    const PredictionSnapshot *prediction = nullptr,
    const PredictionConfig *prediction_config = nullptr);
// Nominal-age callable for std::function/prepare seams that predate the
// actual-age precheck.
inline MotionPlanResult build_motion_plan_nominal(
    const MotionSafetyDomain &domain, const MotionState &state, const Path &path,
    double goal_yaw_rad, const MotionLimits &limits, const Cancel &cancel) {
  return build_motion_plan(domain, state, path, goal_yaw_rad, limits, cancel);
}

// Fore-aft swing scan (GLOSSARY): a bounded horizontal position oscillation
// around a strict HOLD. The tilt is the acceleration the position loop needs
// to track that reference, not a held attitude offset; one certified envelope
// covers the whole swing plus a stop from any point. The pure reference and
// envelope live in swing_scan.hpp; the runtime only needs this plain
// description so its HOLD reference and tracking certificate follow the swing.
struct SwingScanSpec {
  Vec3 anchor_enu = Vec3::Zero();
  Vec3 axis_enu = Vec3::UnitX();
  double amplitude_m = 0.;
  double period_s = 0.;
  double duration_s = 0.;
  double yaw_rad = 0.;
};
// One running swing: the pure spec plus the steady-clock start and the
// tracking bounds certified with the swing envelope. Zero keeps the executor's
// hover certificate.
struct SwingScanRun {
  SwingScanSpec spec;
  int64_t started_steady_ns = 0;
  double position_tolerance_m = 0.;
  double velocity_tolerance_mps = 0.;
};

// One synchronized execution state. It owns the stopping tail independently
// of planner jobs, so cancelling a worker cannot discard the current fallback.
// All coordinates and derivatives are ENU; the ROS adapter performs NED/FRD
// conversion. No solver, filesystem or ROS dependency is used here.
class MotionExecutor {
public:
  ~MotionExecutor();
  void reset(const MotionState &, const MotionLimits & = {});
  bool accept(const MotionPlan &, const MotionState &,
              const MotionSafetyDomain &, const MotionLimits &,
              int64_t ros_now_ns, int64_t steady_now_ns,
              std::string *reason = nullptr);
  void request_stop(const std::string &reason);
  void invalidate(const std::string &reason);
  MotionUpdate update(const MotionState &, const MotionSafetyDomain &,
                      int64_t ros_now_ns, int64_t steady_now_ns,
                      const SwingScanRun *swing = nullptr);
  MotionMode mode() const;
  std::optional<MotionRollingAnchor> rolling_anchor(int64_t ros_now_ns,
                                                    double lead_s) const;
  bool accept_rolling_plan(const MotionRollingAnchor &,
      std::shared_ptr<const MotionPlan>, const MotionState &proof_state,
      const MotionState &, const MotionSafetyDomain &proof_domain,
      const MotionSafetyDomain &, int64_t ros_now_ns, int64_t steady_now_ns,
      std::string *reason = nullptr,
      const PredictionSnapshot *prediction = nullptr,
      const PredictionConfig *prediction_config = nullptr,
      bool *probe_active = nullptr,
      std::shared_ptr<const MotionPlan> *accepted_plan = nullptr);
  // The runtime validates future geometry off-thread. Until that result is
  // ready, the current stopping envelope is still checked on every update;
  // the first pending deadline is never refreshed by newer map revisions.
  void use_async_validation(bool enabled);
  std::optional<MotionValidationRequest> pending_validation(
      const MotionSafetyDomain &) const;
  void complete_validation(uint64_t serial, const MotionSafetyDomain &,
                           bool authorized, const std::string &reason);
  // Validates and promotes an already stopped HOLD without resetting its
  // reference history. Runtime adds the continuous settle dwell and ACK latch.
  bool promote_to_strict(const MotionState &, const MotionSafetyDomain &,
                         int64_t ros_now_ns, int64_t steady_now_ns,
                         std::string *reason = nullptr);
  bool promote_to_strict(const MotionState &, const MotionSafetyDomain &,
                         const MotionLimits &target_limits,
                         int64_t ros_now_ns, int64_t steady_now_ns,
                         std::string *reason = nullptr);
  bool can_promote_to_strict(const MotionState &, const MotionSafetyDomain &,
                            const MotionLimits &, int64_t, int64_t,
                            std::string *reason = nullptr) const;

private:
  friend class MotionRuntime;
  void request_tracking_hold();
  std::string strict_target_reason(const MotionState &, const MotionSafetyDomain &,
      const MotionLimits &, int64_t, int64_t, MotionSafetyBox *) const;
  bool accept_prepared(const MotionPlan &, const MotionState &certified_state,
                       const MotionState &, const MotionSafetyDomain &,
                       const MotionLimits &, int64_t ros_now_ns,
                       int64_t steady_now_ns, std::string *reason,
                       bool revalidate_geometry = false,
                       const PredictionSnapshot *prediction = nullptr,
                       const PredictionConfig *prediction_config = nullptr,
                       const MotionPlan *strict_backup = nullptr);
  mutable std::mutex mutex_;
  MotionMode mode_ = MotionMode::Hold;
  MotionLimits limits_;
  std::shared_ptr<const MotionPlan> plan_;
  MotionSample sample_, brake_start_;
  bool initialized_ = false, authorized_ = false, stop_requested_ = false;
  std::string reason_;
  int64_t start_ros_ns_ = 0, brake_ros_ns_ = 0, last_ros_ns_ = 0;
  int64_t last_steady_ns_ = 0, clock_progress_steady_ns_ = 0;
  int64_t strict_promotion_stamp_ns_ = 0;
  std::shared_ptr<const MotionStrictAcknowledgement> strict_ack_;
  int64_t epoch_ = 0, domain_epoch_ = 0, checked_revision_ = -1;
  bool async_validation_ = false, checked_map_fresh_ = false;
  MotionCertificateKind certificate_kind_ = MotionCertificateKind::AirborneStrict;
  uint64_t authorization_revision_ = 0, authorization_session_ = 0;
  std::optional<GroundSupportAuthorization> authorization_ground_;
  uint64_t plan_serial_ = 0;
  int64_t validation_pending_since_ = 0;
  double brake_duration_s_ = 0;
  double tracking_risk_ratio_ = 0;
  double tracking_position_error_m_ = 0;
  // Seam re-anchoring for a rolling splice: the reference begins at the
  // measured state and decays onto the successor plan over tau. The offset is
  // re-certified into the successor's safety boxes before the splice.
  struct SeamOffset {
    Vec3 position = Vec3::Zero(), velocity = Vec3::Zero();
    double tau_s = 0;
    int64_t start_ros_ns = 0, until_ros_ns = 0;
    double risk_trigger = 0;
  };
  SeamOffset seam_;
  MotionSample apply_seam_offset(MotionSample, int64_t sample_ns) const;
  uint64_t tracking_soft_stop_serial_ = 0;
  int64_t navigation_stale_since_steady_ns_ = 0;
  std::optional<MotionSafetyBox> stopping_envelope_;
  std::optional<double> stop_margin_lower_bound_m_;
  // Exact reference episodes, without maps. Delayed navigation must be
  // compared with its sampling-time reference across tracking/brake/hold
  // transitions, not with a newer command. Reset discards the old epoch.
  struct ReferencePhase {
    MotionMode mode = MotionMode::Hold;
    int64_t begin_ros_ns = 0;
    MotionSample initial;
    MotionLimits limits;
    std::shared_ptr<const MotionPlan> plan;
  };
  std::deque<ReferencePhase> reference_history_;
  int64_t hold_started_ros_ns_ = 0;
  // Probe evidence for the active plan; the stopping envelope is authorized
  // with predicted-free evidence while it is set.
  std::unique_ptr<PredictionSnapshot> prediction_;
  std::unique_ptr<PredictionConfig> prediction_config_;
  bool probe_active_ = false;
  std::shared_ptr<const MotionPlan> strict_backup_plan_;
  int64_t probe_evidence_expires_ns_ = 0;
  void begin_reference_phase(MotionMode, int64_t ros_ns,
                             const MotionSample &,
                             std::shared_ptr<const MotionPlan> = {});
  void prune_reference_history(int64_t ros_ns);
  std::optional<MotionSample> reference_at_sample(int64_t sample_ns) const;

  MotionUpdate result(const MotionState &) const;
  void fail(const std::string &);
};

} // namespace powerplant
