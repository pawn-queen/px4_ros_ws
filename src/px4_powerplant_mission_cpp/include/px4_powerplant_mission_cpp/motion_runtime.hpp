#pragma once
#include "px4_powerplant_mission_cpp/motion.hpp"
#include "px4_powerplant_mission_cpp/prediction_probe.hpp"
#include "px4_powerplant_mission_cpp/px4_takeoff.hpp"
#include <atomic>
#include <condition_variable>
#include <functional>
#include <thread>

namespace powerplant {
struct Px4TakeoffRuntimeInput {
  Px4TakeoffConfig config;
  Px4TakeoffObservation observation;
  int64_t started_ros_ns = 0, started_steady_ns = 0;
  int64_t vehicle_ros_ns = 0, vehicle_steady_ns = 0;
  int64_t land_ros_ns = 0, land_steady_ns = 0;
  double max_vehicle_age_s = 1., max_land_age_s = 1.;
  bool control_requested = false;
};
struct MotionRollingRequest {
  uint64_t id = 0, parent_execution_serial = 0;
  Vec3 goal = Vec3::Zero();
  double goal_yaw = 0;
  Path return_path;
  double remaining_s = 0;
  double return_budget_s = 0;
  int64_t submitted_ros_ns = 0;
  // Prediction evidence for predicted-free successor/seam cells. The strict
  // moving-start proof is still attempted first; this evidence is used only
  // when unknown space vetoes it (observed occupied always vetoes).
  std::shared_ptr<const PredictionSnapshot> prediction;
  PredictionConfig prediction_config;
};
struct MotionRollingStatus {
  uint64_t execution_serial = 0, result_id = 0;
  int64_t splice_ros_ns = 0;
  bool accepted = false;
  std::string reason;
  Vec3 goal = Vec3::Zero();
  Vec3 splice_position = Vec3::Zero();
  Vec3 measured_velocity = Vec3::Zero();
};
struct MotionRuntimeInput {
  MotionState state;
  MotionSafetyDomain domain;
  MotionLimits limits;
  std::optional<MotionLimits> strict_limits;
  Vec3 target = Vec3::Zero();
  double target_yaw = 0;
  bool enabled = false, permit = false;
  bool request_strict_promotion = false;
  uint64_t generation = 0;
  // Stable id of the current strict HOLD reference; a plan proved under the
  // same reference must not be taken over twice.
  uint64_t reference_serial = 0;
  uint64_t session = 0;
  double settle_dwell_s = .3;
  double minimum_short_leg_m = 0.;
  // A preselected strict-airborne leg must keep this timing, target and yaw.
  std::optional<double> admission_duration_scale;
  // Prepare the exact leg while continuing to publish the certified HOLD.
  bool admission_preflight = false;
  // A leg already proved from a strict HOLD reference. The runtime validates
  // this plan against the input snapshot that proved it instead of deriving a
  // second certificate from a later measured state.
  std::optional<MotionPlanResult> prepared;
  std::optional<MotionState> prepared_state;
  // Evidence that admitted a probe plan's predicted-free cells. Required when
  // prepared->plan has prediction_probe set; the runtime revalidates the leg
  // against the current map on every cycle.
  std::shared_ptr<const PredictionSnapshot> prediction;
  PredictionConfig prediction_config;
  // Strict core-stop backup for a ray-kernel probe leg. Must be present and
  // strictly authorized before such a probe can be adopted.
  std::optional<MotionPlanResult> probe_backup;
  // The existing target and generation stay committed while this request is
  // being proved. Only the execution loop may consume it.
  std::shared_ptr<const MotionRollingRequest> rolling;
  // Zero means no count limit; each individual recovery still has a deadline.
  uint32_t max_tracking_recovery_attempts = 0;
  std::string reason;
  std::optional<Px4TakeoffRuntimeInput> px4_takeoff;
  // Fore-aft swing scan (GLOSSARY): while set, the HOLD reference follows this
  // certified swing so the tracking certificate and the per-cycle stop box
  // apply to the swing instead of the static hover. Absent keeps the static
  // hold reference.
  std::optional<SwingScanRun> swing;
};
struct MotionProbeAcceptance {
  uint64_t serial = 0;
  std::shared_ptr<const MotionRuntimeInput> input;
};
// The mission owns decisions; this module alone owns the 50Hz execution loop.
// Immutable inputs avoid sharing the mission's mutable map/camera state.
class MotionRuntime {
public:
  using Clock = std::function<int64_t()>;
  using Publish = std::function<void(const MotionSample &, int64_t)>;
  using Land = std::function<void(int64_t)>;
  using Prepare = std::function<MotionPlanResult(
      const MotionSafetyDomain &, const MotionState &, const Path &, double,
      const MotionLimits &, const Cancel &)>;
  MotionRuntime(Clock, Publish, Prepare prepare = {}, Land land = {});
  ~MotionRuntime();
  void input(MotionRuntimeInput);
  // Commits a caller-proved leg at the executor in this same call, then stores
  // the input. Returns true when the plan was adopted; the 50Hz loop picks up
  // the accepted generation on its next iteration. False still stores the
  // input so the ordinary asynchronous path can take over.
  bool input_prepared(MotionRuntimeInput);
  void disable();
  MotionUpdate report() const;
  std::optional<MotionProbeAcceptance> take_probe_acceptance();
  MotionRollingStatus rolling_report() const;
  std::optional<Px4TakeoffUpdate> takeoff_report() const;
  // Read-only uncertainty budget for a NEW complete geometry proof. Original
  // pose, velocity and covariance matrices are preserved; this never grants
  // motion permission or changes the live stop/publication checks.
  MotionState planning_state(const MotionState &current, uint64_t session) const;
  uint64_t publications() const { return publications_; }
private:
  void run();
  Clock clock_; Publish publish_; Prepare prepare_; Land land_;
  mutable std::mutex mutex_;
  std::shared_ptr<const MotionRuntimeInput> input_;
  // A leg committed synchronously by input_prepared(); the 50Hz loop adopts
  // this generation on its next iteration so it does not re-prepare it.
  std::atomic_bool handed_over_pending_{false};
  std::optional<uint64_t> externally_accepted_generation_;
  std::shared_ptr<const PredictionSnapshot> accepted_prediction_;
  PredictionConfig accepted_prediction_config_;
  std::shared_ptr<const MotionPlan> accepted_probe_plan_;
  std::optional<MotionProbeAcceptance> probe_acceptance_;
  uint64_t externally_accepted_session_ = 0;
  Vec3 externally_accepted_start_ = Vec3::Zero();
  Vec3 externally_accepted_goal_ = Vec3::Zero();
  Vec3 externally_accepted_axes_ = Vec3::Zero();
  Vec3 externally_accepted_velocity_axes_ = Vec3::Zero();
  double externally_accepted_sigma_ = 0;
  double externally_accepted_velocity_sigma_ = 0;
  uint64_t reset_serial_ = 0;
  MotionUpdate report_;
  MotionRollingStatus rolling_report_;
  std::optional<Px4TakeoffUpdate> takeoff_report_;
  struct PlanningBudget {
    uint64_t session = 0;
    int64_t state_epoch = 0, map_epoch = 0;
    MotionLimits limits;
    std::optional<MotionLimits> strict_limits;
    std::optional<ConfirmedColumn> column;
    std::optional<DeclaredSafeRegion> safe_region;
    MotionCertificateKind certificate_kind = MotionCertificateKind::AirborneStrict;
    uint64_t authorization_revision = 0;
    std::optional<GroundSupportAuthorization> ground_support;
    double position_sigma = 0, velocity_sigma = 0;
    Vec3 position_axes = Vec3::Zero(), velocity_axes = Vec3::Zero();
  };
  std::optional<PlanningBudget> planning_budget_;
  struct StrictPromotion {
    uint64_t session = 0, source_revision = 0, target_revision = 0;
    int64_t state_epoch = 0;
    std::optional<ConfirmedColumn> column;
    std::optional<ConfirmedColumn> source_column;
    std::optional<GroundSupportAuthorization> source_ground;
    std::optional<MotionLimits> source_limits, target_limits;
  };
  std::optional<StrictPromotion> strict_promotion_;
  static bool same_planning_context(const PlanningBudget &, const MotionRuntimeInput &);
  MotionExecutor executor_;
  std::atomic_bool running_{true};
  std::atomic<uint64_t> publications_{0};
  enum class WorkKind { Prepare, Validate, Rolling };
  struct Work {
    uint64_t serial = 0;
    WorkKind kind = WorkKind::Prepare;
    std::shared_ptr<const MotionRuntimeInput> input;
    MotionState anchor;
    MotionState preview_state;
    MotionValidationRequest validation;
    std::optional<MotionRollingAnchor> rolling_anchor;
    MotionLimits rolling_limits;
    int64_t rolling_started_ros_ns = 0;
    // The plan was handed over already proved; its future geometry may need a
    // current-map revalidation if the map advanced while it was queued.
    bool handed_over = false;
  };
  struct WorkResult {
    Work work;
    MotionPlanResult prepared;
    std::shared_ptr<const MotionPlan> rolling_plan;
    Keys rolling_return_cells, rolling_return_free;
    double rolling_return_duration_s = 0;
    bool authorized = false;
    std::string reason;
  };
  std::mutex work_mutex_;
  std::condition_variable work_ready_;
  std::atomic<uint64_t> work_serial_{0};
  std::optional<Work> pending_work_;
  std::optional<WorkResult> work_result_;
  std::vector<std::shared_ptr<const MotionRuntimeInput>> retired_inputs_;
  std::thread thread_;
  std::thread work_thread_;
  void work_loop();
  void cancel_work();
  void retire_input(std::shared_ptr<const MotionRuntimeInput> &);
  void retire_work(std::optional<Work> &);
  uint64_t submit_work(Work);
  std::optional<WorkResult> take_work_result();
};
} // namespace powerplant
