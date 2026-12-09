#include "px4_powerplant_mission_cpp/motion_runtime.hpp"
#include "px4_powerplant_mission_cpp/airborne_admission.hpp"
#include "px4_powerplant_mission_cpp/input_validation.hpp"
#include <utility>

namespace powerplant {
namespace {
// This is a conservative certificate bound, never a replacement measurement.
// Millimetre / millimetre-per-second bins avoid rebuilding for tiny estimator
// fluctuations while ensuring every admitted input is below a checked bound.
double certificate_sigma(double measured) {
  if (!std::isfinite(measured) || measured < 0)
    return measured;
  return std::max(measured, std::ceil(measured * 1000.) / 1000.);
}

MotionState certificate_state(MotionState measured) {
  const Vec3 position_axes = motion_position_axis_sigma_m(measured);
  const Vec3 velocity_axes = motion_velocity_axis_sigma_mps(measured);
  measured.position_sigma_m = certificate_sigma(measured.position_sigma_m);
  measured.velocity_sigma_mps = certificate_sigma(measured.velocity_sigma_mps);
  measured.position_axis_sigma_bound_m = position_axes;
  measured.velocity_axis_sigma_bound_mps = velocity_axes;
  return measured;
}

bool same_limits(const MotionLimits &a, const MotionLimits &b) {
#define SAME_LIMIT(field) if (a.field != b.field) return false
  SAME_LIMIT(max_horizontal_velocity_mps);
  SAME_LIMIT(max_vertical_velocity_mps);
  SAME_LIMIT(max_horizontal_acceleration_mps2);
  SAME_LIMIT(max_vertical_acceleration_mps2);
  SAME_LIMIT(brake_horizontal_mps2);
  SAME_LIMIT(brake_vertical_mps2);
  SAME_LIMIT(max_yaw_rate_radps);
  SAME_LIMIT(max_yaw_acceleration_radps2);
  SAME_LIMIT(minimum_leg_duration_s);
  SAME_LIMIT(reaction_time_s);
  SAME_LIMIT(tracking_position_tolerance_m);
  SAME_LIMIT(tracking_velocity_tolerance_mps);
  SAME_LIMIT(sigma_multiplier);
  SAME_LIMIT(map_margin_m);
  SAME_LIMIT(body_radius_m);
  SAME_LIMIT(body_z_min_m);
  SAME_LIMIT(body_z_max_m);
  SAME_LIMIT(stop_speed_mps);
  SAME_LIMIT(stop_yaw_rate_radps);
  SAME_LIMIT(max_state_age_s);
  SAME_LIMIT(max_control_gap_s);
  SAME_LIMIT(max_clock_stall_s);
  SAME_LIMIT(navigation_stale_wait_s);
  SAME_LIMIT(tracking_certificate_margin_m);
  SAME_LIMIT(admission_navigation_age_s);
  SAME_LIMIT(max_check_voxels);
  SAME_LIMIT(tracking_guard.enabled);
  SAME_LIMIT(tracking_guard.trigger_ratio);
  SAME_LIMIT(tracking_guard.recover_ratio);
  SAME_LIMIT(tracking_guard.recovery_wait_s);
  SAME_LIMIT(tracking_guard.recovery_dwell_s);
  SAME_LIMIT(tracking_guard.recovery_min_samples);
  SAME_LIMIT(rounded_envelope);
  SAME_LIMIT(reference_governor);
  SAME_LIMIT(robust_airborne_admission);
  SAME_LIMIT(nominal_swept_envelope);
  SAME_LIMIT(nominal_sweep_margin_m);
  SAME_LIMIT(short_leg_limit_enabled);
  SAME_LIMIT(short_leg_length_m);
  SAME_LIMIT(short_leg_max_horizontal_velocity_mps);
  SAME_LIMIT(short_leg_max_horizontal_acceleration_mps2);
  SAME_LIMIT(reference_duration_scale);
  SAME_LIMIT(policy_id);
  SAME_LIMIT(policy_revision);
#undef SAME_LIMIT
  return true;
}

bool same_strict_limits(const std::optional<MotionLimits> &a,
                         const std::optional<MotionLimits> &b) {
  return bool(a) == bool(b) && (!a || same_limits(*a, *b));
}

bool same_column(const std::optional<ConfirmedColumn> &a,
                  const std::optional<ConfirmedColumn> &b) {
  if (bool(a) != bool(b))
    return false;
  return !a || ((a->center_enu - b->center_enu).squaredNorm() == 0 &&
                a->radius_m == b->radius_m && a->z_min_m == b->z_min_m &&
                a->z_max_m == b->z_max_m && a->confirmed == b->confirmed);
}

bool same_safe_region(const std::optional<DeclaredSafeRegion> &a,
                      const std::optional<DeclaredSafeRegion> &b) {
  if (bool(a) != bool(b))
    return false;
  if (!a)
    return true;
  return a->minimum == b->minimum && a->maximum == b->maximum &&
         a->additional == b->additional;
}

bool same_domain(const MotionSafetyDomain &a, const MotionSafetyDomain &b) {
  return a.map == b.map && a.epoch == b.epoch && a.revision == b.revision &&
         a.map_fresh == b.map_fresh && same_column(a.column, b.column) &&
         same_safe_region(a.safe_region, b.safe_region) &&
         a.allow_unknown_motion_envelope == b.allow_unknown_motion_envelope &&
         a.corridor == b.corridor &&
         same_motion_authorization(a,b);
}

bool same_admission_intent(const MotionRuntimeInput &a,
                           const MotionRuntimeInput &b) {
  return a.admission_preflight == b.admission_preflight &&
      a.admission_duration_scale == b.admission_duration_scale &&
      (!a.admission_duration_scale ||
       ((a.target.array() == b.target.array()).all() && a.target_yaw == b.target_yaw));
}

bool plan_matches_admission_intent(const MotionPlan &plan,
                                   const MotionRuntimeInput &input) {
  if (plan.route.size() != 2 || plan.legs.size() != 1)
    return false;
  const auto &leg = plan.legs.front();
  return plan.reference_duration_scale == *input.admission_duration_scale &&
      (plan.route.back() - input.target).norm() <= 1e-9 &&
      (leg.goal - input.target).norm() <= 1e-9 &&
      std::abs(wrap_pi(plan.goal_yaw_rad - input.target_yaw)) <= 1e-9 &&
      std::abs(wrap_pi(leg.initial_yaw_rad + leg.yaw_delta_rad - input.target_yaw)) <= 1e-9;
}

bool publication_context_matches(const MotionRuntimeInput &source,
                                  const MotionRuntimeInput &latest) {
  if (&source == &latest)
    return latest.enabled;
  if (source.px4_takeoff || latest.px4_takeoff)
    return source.px4_takeoff && latest.px4_takeoff && latest.enabled &&
        source.session == latest.session &&
        source.generation == latest.generation &&
        source.state.epoch == latest.state.epoch &&
        source.px4_takeoff->started_steady_ns == latest.px4_takeoff->started_steady_ns &&
        source.state.sample_stamp_ns == latest.state.sample_stamp_ns;
  const bool same_context = latest.enabled && latest.session == source.session &&
      latest.generation == source.generation && latest.permit == source.permit &&
      latest.minimum_short_leg_m == source.minimum_short_leg_m &&
      same_admission_intent(source, latest) &&
      latest.request_strict_promotion == source.request_strict_promotion &&
      latest.max_tracking_recovery_attempts == source.max_tracking_recovery_attempts &&
      latest.state.epoch == source.state.epoch &&
      same_domain(latest.domain, source.domain) &&
      same_strict_limits(latest.strict_limits, source.strict_limits) &&
      same_limits(latest.limits, source.limits);
  // A current invalid input must report its own FAULT, including unknown/NaN
  // covariance. Only publication, below, requires healthy navigation.
  return same_context &&
      latest.state.healthy == source.state.healthy &&
       latest.state.sample_stamp_ns >= source.state.sample_stamp_ns &&
       latest.state.position_sigma_m <= certificate_sigma(source.state.position_sigma_m) &&
       latest.state.velocity_sigma_mps <= certificate_sigma(source.state.velocity_sigma_mps) &&
       (motion_position_axis_sigma_m(latest.state).array() <=
        motion_position_axis_sigma_m(source.state).array()).all() &&
       (motion_velocity_axis_sigma_mps(latest.state).array() <=
        motion_velocity_axis_sigma_mps(source.state).array()).all();
}

bool rolling_context_matches(const MotionRuntimeInput &source,
                             const MotionRuntimeInput &latest) {
  return source.rolling && source.rolling == latest.rolling &&
      latest.enabled && latest.permit && !latest.px4_takeoff &&
      latest.state.healthy && !latest.admission_preflight &&
      latest.domain.map_fresh && latest.domain.map && source.domain.map &&
      source.session == latest.session && source.generation == latest.generation &&
      source.target == latest.target && source.target_yaw == latest.target_yaw &&
      source.state.epoch == latest.state.epoch &&
      source.domain.epoch == latest.domain.epoch &&
      source.domain.map->resolution == latest.domain.map->resolution &&
      same_column(source.domain.column, latest.domain.column) &&
      same_safe_region(source.domain.safe_region, latest.domain.safe_region) &&
      same_motion_authorization(source.domain, latest.domain) &&
      same_admission_intent(source, latest) &&
      same_limits(source.limits, latest.limits);
}

// The worker proves the real return trajectory first. Collect its intersected
// cells so a later map update can be checked without replanning on the 50 Hz
// loop. Free evidence seen in the proof map stays a dependency; cells inside
// a surveyed region with no free reading depend on its unchanged geometry.
bool collect_return_dependencies(const MotionPlan &plan, const PlanningMap &map,
                                 size_t budget, Keys &footprint, Keys &free,
                                 const Cancel &cancel) {
  const double resolution = map.resolution;
  const double epsilon = 1e-9 * std::max(1., resolution);
  for (const auto &box : plan.safety_boxes) {
    check_cancel(cancel);
    const Key first = key(box.minimum - Vec3::Constant(epsilon), resolution);
    const Key last = key(box.maximum + Vec3::Constant(epsilon), resolution);
    for (int64_t x = first[0]; x <= last[0]; ++x)
      for (int64_t y = first[1]; y <= last[1]; ++y)
        for (int64_t z = first[2]; z <= last[2]; ++z) {
          const Key cell{int(x), int(y), int(z)};
          const Vec3 lower = Vec3(double(x), double(y), double(z)) * resolution;
          if (!motion_box_intersects_cell(box, lower,
                                        lower + Vec3::Constant(resolution),
                                        epsilon))
            continue;
          if (!footprint.insert(cell).second)
            continue;
          if (footprint.size() > budget)
            return false;
          if (inside(cell, map.bounds) && map.free.count(cell))
            free.insert(cell);
        }
  }
  return !footprint.empty();
}
}

MotionRuntime::MotionRuntime(Clock clock, Publish publish, Prepare prepare, Land land)
    : clock_(std::move(clock)), publish_(std::move(publish)),
      prepare_(prepare ? std::move(prepare) : Prepare(build_motion_plan_nominal)),
      land_(std::move(land)),
      thread_([this] { run(); }), work_thread_([this] { work_loop(); }) {}

MotionRuntime::~MotionRuntime() {
  running_ = false;
  cancel_work();
  work_ready_.notify_all();
  if (thread_.joinable())
    thread_.join();
  if (work_thread_.joinable())
    work_thread_.join();
}

void MotionRuntime::input(MotionRuntimeInput value) {
  std::shared_ptr<const MotionRuntimeInput> previous;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (strict_promotion_ && (strict_promotion_->session!=value.session ||
                             strict_promotion_->state_epoch!=value.state.epoch))
      strict_promotion_.reset();
    if (strict_promotion_) {
      const auto &promotion=*strict_promotion_;
      if (value.domain.certificate_kind!=MotionCertificateKind::AirborneStrict) {
        const bool old_ack_input=value.domain.authorization_revision==promotion.source_revision &&
            (!promotion.source_limits || same_limits(value.limits, *promotion.source_limits)) &&
            (!promotion.target_limits || same_strict_limits(value.strict_limits, promotion.target_limits)) &&
            same_ground_support(value.domain.ground_support,promotion.source_ground) &&
            same_column(value.domain.column,promotion.source_column);
        value.domain.certificate_kind=old_ack_input ? MotionCertificateKind::AirborneStrict
                                                  : MotionCertificateKind::None;
        value.domain.authorization_revision=promotion.target_revision;
        value.domain.ground_support.reset();
        value.domain.column=promotion.column;
        if (old_ack_input && promotion.target_limits) {
          value.limits = *promotion.target_limits;
          value.strict_limits = promotion.target_limits;
          value.max_tracking_recovery_attempts = 0;
        }
        value.request_strict_promotion=false;
      } else if (value.domain.authorization_revision<promotion.target_revision) {
        value.domain.certificate_kind=MotionCertificateKind::None;
      }
      auto incoming_limits = value.limits;
      if (promotion.target_limits)
        incoming_limits.robust_airborne_admission = promotion.target_limits->robust_airborne_admission;
      if (promotion.target_limits && !same_limits(incoming_limits, *promotion.target_limits))
        value.domain.certificate_kind=MotionCertificateKind::None;
    }
    auto input = std::make_shared<const MotionRuntimeInput>(std::move(value));
    previous = std::move(input_);
    input_ = std::move(input);
    if (report_.admission_prepared_generation &&
        (!previous || !publication_context_matches(*previous, *input_)))
      report_.admission_prepared_generation.reset();
    // A handed-over plan has its own identity. Reusing the previous planning
    // budget would keep a work item that was prepared without it, so the
    // executor would validate a different certificate.
    const bool handed = input_->prepared && input_->prepared->plan;
    const bool handed_changed = handed &&
        (!previous || !previous->prepared || !previous->prepared->plan ||
         previous->prepared->plan->revision != input_->prepared->plan->revision);
    if (planning_budget_ &&
        (!input_->state.healthy || handed_changed ||
         !same_planning_context(*planning_budget_, *input_)))
      planning_budget_.reset();
  }
  retire_input(previous);
}

bool MotionRuntime::input_prepared(MotionRuntimeInput value) {
  // The actual commit is done by the 50Hz loop on its first iteration with
  // this input. Doing it here (mission thread) inverted the executor/runtime
  // lock order and stalled the loop after the handoff.
  const bool prepared = value.prepared && value.prepared->plan;
  input(std::move(value));
  return prepared;
}

void MotionRuntime::disable() {
  std::shared_ptr<const MotionRuntimeInput> previous;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    previous = std::move(input_);
    report_ = {};
    rolling_report_ = {};
    takeoff_report_.reset();
    planning_budget_.reset();
    strict_promotion_.reset();
    ++reset_serial_;
  }
  retire_input(previous);
  cancel_work();
}

MotionUpdate MotionRuntime::report() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return report_;
}

std::optional<MotionProbeAcceptance> MotionRuntime::take_probe_acceptance() {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(probe_acceptance_, std::nullopt);
}

MotionRollingStatus MotionRuntime::rolling_report() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return rolling_report_;
}

std::optional<Px4TakeoffUpdate> MotionRuntime::takeoff_report() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return takeoff_report_;
}

bool MotionRuntime::same_planning_context(
    const PlanningBudget &budget, const MotionRuntimeInput &input) {
  auto physical_limits = budget.limits;
  physical_limits.minimum_leg_duration_s = input.limits.minimum_leg_duration_s;
  return input.enabled && budget.session == input.session &&
         budget.state_epoch == input.state.epoch &&
         budget.map_epoch == input.domain.epoch &&
         same_limits(physical_limits, input.limits) &&
         same_strict_limits(budget.strict_limits, input.strict_limits) &&
         same_column(budget.column, input.domain.column) &&
         same_safe_region(budget.safe_region, input.domain.safe_region) &&
         budget.certificate_kind==input.domain.certificate_kind &&
         budget.authorization_revision==input.domain.authorization_revision &&
         same_ground_support(budget.ground_support,input.domain.ground_support);
}

MotionState MotionRuntime::planning_state(const MotionState &current,
                                          uint64_t session) const {
  // Compute invalid-matrix fallback BEFORE increasing the scalar budget, so
  // an inconsistent measurement cannot be rehabilitated by that increase.
  auto out = certificate_state(current);
  if (!current.healthy || !current.position_enu.allFinite() ||
      !current.velocity_enu.allFinite() || !std::isfinite(current.yaw_rad) ||
      !std::isfinite(current.yaw_rate_radps) ||
      !std::isfinite(current.position_sigma_m) || current.position_sigma_m < 0 ||
      !std::isfinite(current.velocity_sigma_mps) || current.velocity_sigma_mps < 0)
    return out;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!planning_budget_ || !input_ || !report_.valid ||
      !input_->state.healthy || planning_budget_->session != session ||
      planning_budget_->state_epoch != current.epoch ||
      !same_planning_context(*planning_budget_, *input_))
    return out;
  out.position_sigma_m = std::max(out.position_sigma_m, planning_budget_->position_sigma);
  out.velocity_sigma_mps = std::max(out.velocity_sigma_mps, planning_budget_->velocity_sigma);
  out.position_axis_sigma_bound_m =
      out.position_axis_sigma_bound_m.cwiseMax(planning_budget_->position_axes);
  out.velocity_axis_sigma_bound_mps =
      out.velocity_axis_sigma_bound_mps.cwiseMax(planning_budget_->velocity_axes);
  return out;
}

void MotionRuntime::cancel_work() {
  std::lock_guard<std::mutex> lock(work_mutex_);
  ++work_serial_;
  if (pending_work_ && pending_work_->input)
    retired_inputs_.push_back(std::move(pending_work_->input));
  if (work_result_ && work_result_->work.input)
    retired_inputs_.push_back(std::move(work_result_->work.input));
  pending_work_.reset();
  work_result_.reset();
  work_ready_.notify_one();
}

void MotionRuntime::retire_input(
    std::shared_ptr<const MotionRuntimeInput> &input) {
  if (!input)
    return;
  std::lock_guard<std::mutex> lock(work_mutex_);
  retired_inputs_.push_back(std::move(input));
  work_ready_.notify_one();
}

void MotionRuntime::retire_work(std::optional<Work> &work) {
  if (work)
    retire_input(work->input);
  work.reset();
}

uint64_t MotionRuntime::submit_work(Work work) {
  std::lock_guard<std::mutex> lock(work_mutex_);
  work.serial = ++work_serial_;
  const auto serial = work.serial;
  if (pending_work_ && pending_work_->input)
    retired_inputs_.push_back(std::move(pending_work_->input));
  if (work_result_ && work_result_->work.input)
    retired_inputs_.push_back(std::move(work_result_->work.input));
  pending_work_ = std::move(work);
  work_result_.reset();
  work_ready_.notify_one();
  return serial;
}

std::optional<MotionRuntime::WorkResult> MotionRuntime::take_work_result() {
  std::lock_guard<std::mutex> lock(work_mutex_);
  auto result = std::move(work_result_);
  work_result_.reset();
  return result;
}

void MotionRuntime::work_loop() {
  while (running_) {
    std::optional<Work> next_work;
    std::vector<std::shared_ptr<const MotionRuntimeInput>> retired;
    {
      std::unique_lock<std::mutex> lock(work_mutex_);
      work_ready_.wait(lock, [this] {
        return !running_ || pending_work_ || !retired_inputs_.empty();
      });
      if (!running_)
        return;
      retired.swap(retired_inputs_);
      if (pending_work_) {
        next_work = std::move(pending_work_);
        pending_work_.reset();
      }
    }
    // Releasing the final old map reference can traverse every voxel. Keep
    // that retirement on this worker, outside both publication mutexes.
    retired.clear();
    if (!next_work)
      continue;
    Work work = std::move(*next_work);
    WorkResult result;
    result.work = work;
    const Cancel cancelled = [this, serial = work.serial] {
      return !running_ || work_serial_ != serial;
    };
    try {
      if (work.kind == WorkKind::Prepare) {
        if (work.input->prepared && work.input->prepared->plan) {
          result.prepared = *work.input->prepared;
          work.handed_over = result.work.handed_over = true;
          if (work.input->prepared_state) {
            work.anchor = *work.input->prepared_state;
            result.work.anchor = work.anchor;
          }
          if (!work.input->admission_preflight &&
              !plan_matches_admission_intent(*result.prepared.plan, *work.input)) {
            result.prepared = {};
            result.prepared.reason = "MOTION_ADMISSION_INTENT_MISMATCH";
          }
        } else {
        const bool governor = work.input->limits.reference_governor &&
            work.input->domain.certificate_kind == MotionCertificateKind::LiftoffTransition;
        bool preview_rejected = false;
        if (work.input->admission_preflight && !work.input->admission_duration_scale) {
          result.prepared.reason = "MOTION_ADMISSION_PREFLIGHT_REQUIRES_EXACT_INTENT";
        } else if (work.input->admission_duration_scale) {
          auto limits = work.input->limits;
          limits.reference_duration_scale = *work.input->admission_duration_scale;
          if (!limits.robust_airborne_admission ||
              work.input->domain.certificate_kind != MotionCertificateKind::AirborneStrict) {
            result.prepared.reason = "MOTION_ADMISSION_REQUIRES_AIRBORNE_STRICT";
          } else {
            result.prepared = prepare_(work.input->domain, work.anchor,
                {work.anchor.position_enu, work.input->target}, work.input->target_yaw,
                limits, cancelled);
            if (result.prepared.plan &&
                !plan_matches_admission_intent(*result.prepared.plan, *work.input)) {
              result.prepared = {};
              result.prepared.reason = "MOTION_ADMISSION_INTENT_MISMATCH";
            }
          }
        } else if (work.input->limits.robust_airborne_admission) {
          result.prepared = prepare_airborne_leg(
              work.input->domain, work.anchor, work.input->target,
              work.input->target_yaw, work.input->limits,
              work.input->minimum_short_leg_m, cancelled, prepare_);
        } else for (double scale : {1., 1.25}) {
          if (!governor && scale != 1.) break;
          auto limits = work.input->limits;
          if (governor)
            limits.reference_duration_scale = scale;
          result.prepared = prepare_(work.input->domain, work.anchor,
              {work.anchor.position_enu, work.input->target},
              work.input->target_yaw, limits, cancelled);
          if (!result.prepared.plan) continue;
          const double age = std::max(0., (clock_()-work.preview_state.sample_stamp_ns)*1e-9);
          if (!governor || motion_reference_preview_risk(*result.prepared.plan,
                work.preview_state, limits, age) < limits.tracking_guard.trigger_ratio)
            break;
          preview_rejected = true;
          result.prepared.plan.reset();
        }
        if (!result.prepared.plan && preview_rejected)
          result.prepared.reason = "REFERENCE_GOVERNOR_NO_CANDIDATE";
        }
      } else if (work.kind == WorkKind::Validate) {
        const double elapsed = std::max(
            0., (clock_() - work.validation.start_ros_ns) * 1e-9);
        if (work.validation.plan->prediction_probe &&
            work.input->prediction) {
          result.authorized = motion_plan_is_authorized_probe(
              work.input->domain, *work.validation.plan, elapsed,
              clock_(), *work.input->prediction, work.input->prediction_config,
              work.input->limits, &result.reason, cancelled);
        } else {
          result.authorized = motion_plan_is_authorized(
              work.input->domain, *work.validation.plan, elapsed,
              work.input->limits, &result.reason, cancelled);
        }
      } else {
        const auto &request = *work.input->rolling;
        const auto &domain = work.input->domain;
        if (!std::isfinite(request.remaining_s) || request.remaining_s <= 0. ||
            !std::isfinite(request.return_budget_s) || request.return_budget_s < 0. ||
            request.return_path.size() < 2 ||
            (request.return_path.front() - request.goal).norm() > 1e-9) {
          result.reason = "MOTION_ROLLING_RETURN_INTENT_INVALID";
        } else {
          // Cap the successor by the actual splice-to-goal distance, not the
          // route step that produced it. A 2 m local step can join the
          // moving parent at under 1.5 m, and that short remaining flight is
          // the one whose PX4 deceleration must stay in the certificate.
          const double splice_goal_m =
              (request.goal - work.rolling_anchor->sample.position_enu).norm();
          const auto rolling_limits =
              cap_short_leg_limits(work.rolling_limits, splice_goal_m);
          auto next = build_rolling_motion_plan(
              domain, work.anchor, *work.rolling_anchor, request.goal,
              request.goal_yaw, rolling_limits, cancelled,
              request.prediction.get(), &request.prediction_config);
          if (next.plan) {
            MotionState terminal = work.anchor;
            terminal.position_enu = request.goal;
            terminal.velocity_enu.setZero();
            terminal.yaw_rad = request.goal_yaw;
            terminal.yaw_rate_radps = 0.;
            const auto retreat = build_motion_plan(
                domain, terminal, request.return_path, request.goal_yaw,
                work.rolling_limits, cancelled);
            if (!retreat.plan ||
                (retreat.plan->route.back() - request.return_path.back()).norm() > 1e-9)
              result.reason = "MOTION_ROLLING_RETURN_UNAUTHORIZED: " + retreat.reason;
            else if (!collect_return_dependencies(
                         *retreat.plan, *domain.map, work.rolling_limits.max_check_voxels,
                         result.rolling_return_cells, result.rolling_return_free,
                         cancelled))
              result.reason = "MOTION_ROLLING_RETURN_CHECK_BUDGET";
            else {
              result.rolling_return_duration_s = retreat.plan->duration_s;
              result.rolling_plan = std::make_shared<const MotionPlan>(std::move(*next.plan));
            }
          } else {
            result.reason = std::move(next.reason);
          }
        }
      }
    } catch (const std::exception &exception) {
      result.prepared.reason = result.reason = exception.what();
    }
    {
      std::lock_guard<std::mutex> lock(work_mutex_);
      if (!cancelled())
        work_result_ = std::move(result);
    }
  }
}

void MotionRuntime::run() {
  bool initialized = false;
  uint64_t accepted = std::numeric_limits<uint64_t>::max();
  uint64_t session = 0, reset_serial = 0, outstanding = 0;
  bool just_picked = false;
  int64_t runtime_diag_next_steady = 0;
  std::optional<Work> active_work;
  std::optional<WorkResult> ready_rolling;
  uint64_t execution_serial = 0;
  std::optional<uint64_t> rolled_generation;
  MotionRollingStatus rolling_status;
  const auto retire_rolling = [&] {
    if (ready_rolling)
      retire_input(ready_rolling->work.input);
    ready_rolling.reset();
  };
  const auto answer_rolling = [&](const MotionRollingRequest &request, bool adopted,
                                  std::string reason) {
    rolling_status.result_id = request.id;
    rolling_status.splice_ros_ns = 0;
    rolling_status.accepted = adopted;
    rolling_status.reason = std::move(reason);
    rolling_status.goal = request.goal;
  };
  std::shared_ptr<const MotionRuntimeInput> accepted_context;
  double accepted_position_sigma = inf, accepted_velocity_sigma = inf;
  Vec3 accepted_position_axes = Vec3::Constant(inf),
       accepted_velocity_axes = Vec3::Constant(inf);
  double observed_position_sigma = 0, observed_velocity_sigma = 0;
  Vec3 observed_position_axes = Vec3::Zero(),
       observed_velocity_axes = Vec3::Zero();
  std::optional<PlanningBudget> observed_context;
  // After an uncertainty latch the same plan must not be re-adopted; a plan
  // proved with a larger anchor sigma (a real rebuild) clears the block.
  bool latch_block_ = false;
  int64_t probe_check_next_steady_ = 0;
  // Duplicate-takeover guard: the same plan proved under the same hold
  // reference must not be adopted again after a latch/route reset.
  bool have_last_prepared_ = false;
  uint64_t last_prepared_serial_ = 0;
  Vec3 last_prepared_goal_ = Vec3::Zero();
  double last_prepared_duration_ = -1;
  bool last_prepared_probe_ = false;
  double latch_sigma_ = 0;
  uint64_t latch_generation_ = 0;
  const auto latch_blocks = [&](double anchor_sigma, uint64_t generation) {
    return latch_block_ && generation == latch_generation_ &&
           anchor_sigma <= latch_sigma_ + 1e-9;
  };
  std::shared_ptr<const MotionRuntimeInput> completed_preparation_context;
  bool prepared_for_admission = false;
  std::optional<MotionPlanBlockage> failed_blockage;
  Vec3 accepted_start = Vec3::Zero(), accepted_goal = Vec3::Zero();
  std::string prepare_failure;
  int64_t stopped_since = 0;
  MotionTrackingRecovery tracking_recovery;
  uint64_t handled_soft_stop = 0;
  Px4PositionTakeoff takeoff_monitor;
  uint64_t takeoff_session = 0;
  int64_t takeoff_started = 0;
  bool takeoff_land_sent = false;
  bool was_position_takeoff = false;
  auto next = std::chrono::steady_clock::now();
  while (running_) {
    next += std::chrono::milliseconds(20);
    std::shared_ptr<const MotionRuntimeInput> in;
    uint64_t observed_reset = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      in = input_;
      observed_reset = reset_serial_;
      if (externally_accepted_generation_ && in &&
          *externally_accepted_generation_ == in->generation &&
          externally_accepted_session_ == in->session) {
        accepted = in->generation;
        retire_input(accepted_context);
        accepted_context = in;
        accepted_start = externally_accepted_start_;
        accepted_goal = externally_accepted_goal_;
        accepted_position_sigma = externally_accepted_sigma_;
        accepted_velocity_sigma = externally_accepted_velocity_sigma_;
        accepted_position_axes = externally_accepted_axes_;
        accepted_velocity_axes = externally_accepted_velocity_axes_;
        externally_accepted_generation_.reset();
        ++execution_serial;
        just_picked = true;
        std::fprintf(stderr, "sync_pickup: gen=%llu\n",
                     (unsigned long long)accepted);
        stopped_since = 0;
      }
    }
    if (!in || !in->enabled) {
      if (initialized || outstanding)
        cancel_work();
      initialized = false;
      outstanding = 0;
      retire_work(active_work);
      retire_rolling();
      retire_input(accepted_context);
      retire_input(completed_preparation_context);
      stopped_since = 0;
      retire_input(in);
      std::this_thread::sleep_until(next);
      continue;
    }
    try {
      const auto now = clock_(), steady = steady_ns();
      if (in->px4_takeoff) {
        // One publication owner for both modes. No strict executor, worker or
        // geometric certificate is run during the explicitly selected ascent.
        if (!was_position_takeoff || takeoff_session != in->session ||
            takeoff_started != in->px4_takeoff->started_steady_ns) {
          cancel_work();
          outstanding = 0;
          retire_work(active_work);
          retire_rolling();
          retire_input(accepted_context);
          retire_input(completed_preparation_context);
          initialized = false;
          const auto &t = *in->px4_takeoff;
          takeoff_monitor.reset(t.config, t.started_ros_ns, t.started_steady_ns);
          takeoff_session = in->session;
          takeoff_started = t.started_steady_ns;
          takeoff_land_sent = false;
        }
        was_position_takeoff = true;
        auto observation = in->px4_takeoff->observation;
        const auto fresh = [&](int64_t ros, int64_t wall, double max_age) {
          return ros > 0 && wall > 0 && now >= ros && steady >= wall &&
              (now - ros) * 1e-9 <= max_age && (steady - wall) * 1e-9 <= max_age;
        };
        observation.navigation_fresh = observation.navigation_fresh &&
            fresh(in->state.sample_stamp_ns, in->state.receipt_steady_ns,
                  in->limits.max_state_age_s) &&
            fresh(in->px4_takeoff->vehicle_ros_ns, in->px4_takeoff->vehicle_steady_ns,
                  in->px4_takeoff->max_vehicle_age_s);
        observation.land_state_fresh = observation.land_state_fresh &&
            fresh(in->px4_takeoff->land_ros_ns, in->px4_takeoff->land_steady_ns,
                  in->px4_takeoff->max_land_age_s);
        const auto update = takeoff_monitor.update(observation, now, steady,
                                                   in->px4_takeoff->control_requested);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (input_ && publication_context_matches(*in, *input_) &&
              reset_serial_ == observed_reset) {
            takeoff_report_ = update;
            report_ = {}; // A fixed position target is never a strict certificate.
            rolling_report_ = {};
            if (update.request_land) {
              if (!takeoff_land_sent && land_) land_(now);
              takeoff_land_sent = true;
            } else {
              publish_(position_takeoff_reference(in->px4_takeoff->config), now);
              ++publications_;
            }
          }
        }
        retire_input(in);
        std::this_thread::sleep_until(next);
        continue;
      }
      if (was_position_takeoff) {
        initialized = false; // Explicit one-time anchor at the measured hover.
        was_position_takeoff = false;
      }
      const MotionState checked_state = certificate_state(in->state);
      if (in->domain.ground_support &&
          in->domain.ground_support->session!=in->session)
        throw std::invalid_argument("MOTION_AUTHORIZATION_SESSION_MISMATCH");
      if (!initialized || session != in->session ||
          reset_serial != observed_reset) {
        const bool new_session = session != in->session;
        cancel_work();
        outstanding = 0;
        retire_work(active_work);
        retire_rolling();
        rolling_status = {};
        rolled_generation.reset();
        retire_input(accepted_context);
        retire_input(completed_preparation_context);
        executor_.reset(checked_state, in->limits);
        executor_.use_async_validation(true);
        initialized = true;
        session = in->session;
        reset_serial = observed_reset;
        accepted = std::numeric_limits<uint64_t>::max();
        latch_block_ = false;
        have_last_prepared_ = false;
        accepted_position_sigma = accepted_velocity_sigma = inf;
        accepted_position_axes.setConstant(inf);
        accepted_velocity_axes.setConstant(inf);
        observed_position_sigma = observed_velocity_sigma = 0;
        observed_position_axes.setZero();
        observed_velocity_axes.setZero();
        observed_context.reset();
        stopped_since = 0;
        if (new_session) tracking_recovery.reset();
        else tracking_recovery.rebind_execution_serial();
        handled_soft_stop = 0;
      }
      if (observed_context && !same_planning_context(*observed_context, *in)) {
        observed_position_sigma = observed_velocity_sigma = 0;
        observed_position_axes.setZero();
        observed_velocity_axes.setZero();
        observed_context.reset();
      }
      if (!std::isfinite(in->settle_dwell_s) || in->settle_dwell_s < 0)
        throw std::invalid_argument("INVALID_MOTION_SETTLE_DWELL");
      if (completed_preparation_context && !publication_context_matches(*completed_preparation_context, *in))
        retire_input(completed_preparation_context);
      const auto work_matches = [&](const Work &work) {
        return work.kind == WorkKind::Rolling
            ? rolling_context_matches(*work.input, *in)
            : publication_context_matches(*work.input, *in);
      };
      if (active_work && !work_matches(*active_work)) {
        cancel_work();
        outstanding = 0;
        retire_work(active_work);
      }
      auto result = take_work_result();
      if (result && (result->work.serial != outstanding ||
                     !work_matches(result->work))) {
        retire_input(result->work.input);
        result.reset();
      }
      if (result) {
        outstanding = 0;
        retire_work(active_work);
        if (result->work.kind == WorkKind::Validate) {
          executor_.complete_validation(result->work.validation.serial,
                                        in->domain, result->authorized,
                                        result->reason);
        } else if (result->work.kind == WorkKind::Rolling) {
          retire_rolling();
          ready_rolling = std::move(result);
          result.reset();
        }
      }
      // Same-cycle adoption of a caller-proved leg. It runs here, in the 50Hz
      // thread that owns the executor, so the accepted generation is set before
      // any route-transition or uncertainty stop sees the input.
      if (in->prepared && in->prepared->plan && in->permit &&
          !in->admission_preflight && accepted != in->generation &&
          rolled_generation != in->generation) {
        MotionUpdate hold;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          hold = report_;
        }
        if (hold.valid && hold.stopped && hold.mode == MotionMode::Hold &&
            hold.certificate_kind == MotionCertificateKind::AirborneStrict &&
            !latch_blocks(in->prepared_state ? in->prepared_state->position_sigma_m
                                             : in->state.position_sigma_m,
                          in->generation) &&
            !(have_last_prepared_ &&
              in->reference_serial == last_prepared_serial_ &&
              in->prepared->plan->prediction_probe == last_prepared_probe_ &&
              std::abs(in->prepared->plan->duration_s -
                       last_prepared_duration_) <= 1e-9 &&
              (in->prepared->plan->route.back() - last_prepared_goal_).norm() <=
                  1e-9)) {
          const MotionState &certified =
              in->prepared_state ? *in->prepared_state : in->state;
          std::string adopt_reason;
          if (executor_.accept_prepared(*in->prepared->plan, certified, in->state,
                                        in->domain, in->limits, now, steady,
                                        &adopt_reason, true,
                                        in->prediction.get(),
                                        &in->prediction_config,
                                        in->probe_backup && in->probe_backup->plan
                                            ? &*in->probe_backup->plan
                                            : nullptr)) {
            accepted = in->generation;
            ++execution_serial;
            latch_block_ = false;
            have_last_prepared_ = true;
            last_prepared_serial_ = in->reference_serial;
            last_prepared_goal_ = in->prepared->plan->route.back();
            last_prepared_duration_ = in->prepared->plan->duration_s;
            last_prepared_probe_ = in->prepared->plan->prediction_probe;
            retire_input(accepted_context);
            accepted_context = in;
            accepted_start = certified.position_enu;
            accepted_goal = in->prepared->plan->route.back();
            if (in->prepared->plan->prediction_probe) {
              accepted_prediction_ = in->prediction;
              accepted_prediction_config_ = in->prediction_config;
              accepted_probe_plan_ =
                  std::make_shared<const MotionPlan>(*in->prepared->plan);
              {
                std::lock_guard<std::mutex> lock(mutex_);
                probe_acceptance_ = MotionProbeAcceptance{execution_serial, in};
              }
            } else {
              accepted_prediction_.reset();
              accepted_probe_plan_.reset();
            }
            constexpr double pos_margin = .01;
            constexpr double vel_margin = .02;
            const MotionState baseline = certificate_state(in->state);
            accepted_position_sigma = baseline.position_sigma_m + pos_margin;
            accepted_velocity_sigma = baseline.velocity_sigma_mps + vel_margin;
            accepted_position_axes = motion_position_axis_sigma_m(baseline);
            accepted_position_axes.array() += pos_margin;
            accepted_velocity_axes = motion_velocity_axis_sigma_mps(baseline);
            accepted_velocity_axes.array() += vel_margin;
            std::fprintf(stderr,
                         "loop_adopt_prepared: gen=%llu ok probe=%d target=[%.3f,%.3f,%.3f] duration=%.3f legs=%zu\n",
                         (unsigned long long)accepted,
                         in->prepared->plan->prediction_probe ? 1 : 0,
                         in->target.x(), in->target.y(), in->target.z(),
                         in->prepared->plan->duration_s,
                         in->prepared->plan->legs.size());
          } else {
            std::fprintf(stderr,
                         "loop_adopt_prepared: gen=%llu reason=%s\n",
                         (unsigned long long)in->generation, adopt_reason.c_str());
          }
        }
      }
      if (!in->permit || in->admission_preflight ||
          (!handed_over_pending_.load() && accepted != in->generation)) {
        std::fprintf(stderr, "loop_stop: permit=%d accepted=%llu gen=%llu reason=%s\n",
                     in->permit ? 1 : 0, (unsigned long long)accepted,
                     (unsigned long long)in->generation, in->reason.c_str());
        executor_.request_stop(in->reason.empty() ? "route transition" : in->reason);
      }
      // A rolling successor changes the mission's command target and the
      // observation-derived duration-scale hint without changing the limits,
      // domain, authorization or epochs that certified it. The successor was
      // proved by the rolling worker under this same execution generation, so
      // only suppress the admission-intent clause until the generation moves
      // on to a newly prepared leg.
      const bool rolling_successor =
          rolled_generation && *rolled_generation == in->generation;
      if (accepted_context &&
          ((!rolling_successor && !same_admission_intent(*accepted_context, *in)) ||
           !same_limits(accepted_context->limits, in->limits) ||
           !same_column(accepted_context->domain.column, in->domain.column) ||
           !same_safe_region(accepted_context->domain.safe_region, in->domain.safe_region) ||
           !same_motion_authorization(accepted_context->domain,in->domain) ||
           accepted_context->state.epoch != in->state.epoch ||
           accepted_context->domain.epoch != in->domain.epoch)) {
        auto timing_adjusted = accepted_context->limits;
        timing_adjusted.minimum_leg_duration_s = in->limits.minimum_leg_duration_s;
        const bool timing_only = same_limits(timing_adjusted, in->limits) &&
            same_column(accepted_context->domain.column, in->domain.column) &&
            same_safe_region(accepted_context->domain.safe_region, in->domain.safe_region) &&
            same_motion_authorization(accepted_context->domain,in->domain) &&
            accepted_context->state.epoch == in->state.epoch &&
            accepted_context->domain.epoch == in->domain.epoch;
        std::fprintf(stderr,
                     "config_change: intent=%d limits=%d column=%d auth=%d state_epoch=%d domain_epoch=%d gen=%llu a_scale=%s b_scale=%s a_target=[%.3f,%.3f,%.3f] b_target=[%.3f,%.3f,%.3f] a_pre=%d b_pre=%d\n",
                     same_admission_intent(*accepted_context, *in) ? 1 : 0,
                     same_limits(accepted_context->limits, in->limits) ? 1 : 0,
                     same_column(accepted_context->domain.column, in->domain.column) ? 1 : 0,
                     same_motion_authorization(accepted_context->domain, in->domain) ? 1 : 0,
                     accepted_context->state.epoch == in->state.epoch ? 1 : 0,
                     accepted_context->domain.epoch == in->domain.epoch ? 1 : 0,
                     (unsigned long long)in->generation,
                     accepted_context->admission_duration_scale
                         ? std::to_string(*accepted_context->admission_duration_scale).c_str()
                         : "none",
                     in->admission_duration_scale
                         ? std::to_string(*in->admission_duration_scale).c_str()
                         : "none",
                     accepted_context->target.x(), accepted_context->target.y(),
                     accepted_context->target.z(), in->target.x(), in->target.y(),
                     in->target.z(), accepted_context->admission_preflight ? 1 : 0,
                     in->admission_preflight ? 1 : 0);
        executor_.request_stop("motion configuration changed");
        accepted = std::numeric_limits<uint64_t>::max();
        cancel_work();
        outstanding = 0;
        retire_work(active_work);
        retire_input(accepted_context);
        retire_input(completed_preparation_context);
        accepted_position_sigma = accepted_velocity_sigma = inf;
        accepted_position_axes.setConstant(inf);
        accepted_velocity_axes.setConstant(inf);
        if (!timing_only) {
          observed_position_sigma = observed_velocity_sigma = 0;
          observed_position_axes.setZero();
          observed_velocity_axes.setZero();
        }
        if (result)
          retire_input(result->work.input);
        result.reset();
      }
      const bool uncertainty_exceeded = accepted_context &&
          (checked_state.position_sigma_m > accepted_position_sigma ||
           checked_state.velocity_sigma_mps > accepted_velocity_sigma ||
           (motion_position_axis_sigma_m(checked_state).array() >
            accepted_position_axes.array()).any() ||
           (motion_velocity_axis_sigma_mps(checked_state).array() >
            accepted_velocity_axes.array()).any());
      if (uncertainty_exceeded) {
        std::fprintf(stderr,
                     "uncertainty_stop: current_scalar=[%.6f,%.6f] accepted_scalar=[%.6f,%.6f] current_axis=[%.6f,%.6f,%.6f] accepted_axis=[%.6f,%.6f,%.6f] accepted_gen=%llu current_gen=%llu\n",
                     checked_state.position_sigma_m, checked_state.velocity_sigma_mps,
                     accepted_position_sigma, accepted_velocity_sigma,
                     motion_position_axis_sigma_m(checked_state).x(),
                     motion_position_axis_sigma_m(checked_state).y(),
                     motion_position_axis_sigma_m(checked_state).z(),
                     accepted_position_axes.x(), accepted_position_axes.y(),
                     accepted_position_axes.z(),
                     (unsigned long long)accepted,
                     (unsigned long long)(in ? in->generation : 0));
        const auto axes_text = [](const Vec3 &v) {
          return "[" + std::to_string(v.x()) + "," + std::to_string(v.y()) +
                 "," + std::to_string(v.z()) + "]";
        };
        executor_.request_stop(
            "MOTION_UNCERTAINTY_EXCEEDS_PREPARED_CERTIFICATE current_scalar=[" +
            std::to_string(checked_state.position_sigma_m) + "," +
            std::to_string(checked_state.velocity_sigma_mps) +
            "] prepared_scalar=[" + std::to_string(accepted_position_sigma) +
            "," + std::to_string(accepted_velocity_sigma) +
            "] current_position_axes=" + axes_text(motion_position_axis_sigma_m(checked_state)) +
            " prepared_position_axes=" + axes_text(accepted_position_axes) +
            " current_velocity_axes=" + axes_text(motion_velocity_axis_sigma_mps(checked_state)) +
            " prepared_velocity_axes=" + axes_text(accepted_velocity_axes));
        accepted = std::numeric_limits<uint64_t>::max();
        latch_block_ = true;
        latch_sigma_ = checked_state.position_sigma_m;
        latch_generation_ = in->generation;
      }
      if (accepted_probe_plan_ && accepted_prediction_ && in->domain.map) {
        const auto contradiction = probe_plan_contradiction(
            *accepted_probe_plan_, *in->domain.map, *accepted_prediction_,
            accepted_prediction_config_);
        if (probe_check_next_steady_ == 0 ||
            steady - probe_check_next_steady_ >= 1000000000LL) {
          probe_check_next_steady_ = steady;
          std::fprintf(stderr,
                       "probe_box_check: boxes=%zu checked=%llu found=%d\n",
                       accepted_probe_plan_->safety_boxes.size(),
                       (unsigned long long)contradiction.checked_cells,
                       contradiction.found ? 1 : 0);
        }
        if (contradiction.found) {
          std::fprintf(stderr,
                       "prediction_contradiction: key=[%d,%d,%d]\n",
                       contradiction.key[0], contradiction.key[1],
                       contradiction.key[2]);
          executor_.request_stop("PREDICTION_CONTRADICTION");
          accepted = std::numeric_limits<uint64_t>::max();
          accepted_prediction_.reset();
          accepted_probe_plan_.reset();
        }
      }
      if (ready_rolling) {
        const auto &proof = ready_rolling->work;
        const auto &request = *proof.input->rolling;
        const bool current = work_matches(proof) &&
            request.parent_execution_serial == execution_serial &&
            accepted == in->generation && !tracking_recovery.blocked() &&
            !accepted_probe_plan_;
        if (!current) {
          answer_rolling(request, false, "MOTION_ROLLING_PARENT_CHANGED");
          retire_rolling();
        } else if (!ready_rolling->rolling_plan) {
          answer_rolling(request, false, ready_rolling->reason);
          retire_rolling();
        } else if (now >= proof.rolling_anchor->splice_ros_ns) {
          std::string reason;
          const auto &next_plan = ready_rolling->rolling_plan;
          const double spent_s = (now - proof.rolling_started_ros_ns) * 1e-9;
          const auto &map = in->domain.map;
          const bool return_current = map == proof.input->domain.map ||
              (std::none_of(ready_rolling->rolling_return_cells.begin(),
                            ready_rolling->rolling_return_cells.end(),
                            [&](const Key &key) { return map->occupied.count(key); }) &&
               std::all_of(ready_rolling->rolling_return_free.begin(),
                           ready_rolling->rolling_return_free.end(),
                           [&](const Key &key) {
                             return inside(key, map->bounds) && map->free.count(key);
                           }));
          bool adopted = false;
          if (!return_current) {
            reason = "MOTION_ROLLING_RETURN_CHANGED";
          } else if (spent_s < 0. ||
                     spent_s + in->limits.max_control_gap_s +
                         next_plan->duration_s +
                         std::max(request.return_budget_s,
                                  ready_rolling->rolling_return_duration_s) >
                         request.remaining_s) {
            reason = "MOTION_ROLLING_RETURN_RESERVE";
          } else {
            bool adopted_probe = false;
            std::shared_ptr<const MotionPlan> adopted_plan;
            std::lock_guard<std::mutex> lock(mutex_);
            if (input_ && reset_serial_ == observed_reset &&
                publication_context_matches(*in, *input_) && work_matches(proof) &&
                input_->rolling == proof.input->rolling) {
              adopted = executor_.accept_rolling_plan(
                  *proof.rolling_anchor, next_plan, proof.anchor, checked_state,
                  proof.input->domain, in->domain, now, steady, &reason,
                  request.prediction.get(), &request.prediction_config,
                  &adopted_probe, &adopted_plan);
            } else {
              reason = "MOTION_ROLLING_INPUT_CHANGED";
            }
            if (adopted) {
              // A probe rolling successor is tracked like any probe leg: it
              // keeps the prediction evidence for per-cycle contradiction and
              // stopping-envelope checks, and it ends the rolling chain (the
              // executor refuses to splice from a probe parent).
              if (adopted_probe && request.prediction) {
                accepted_probe_plan_ = std::move(adopted_plan);
                accepted_prediction_ = request.prediction;
                accepted_prediction_config_ = request.prediction_config;
              } else {
                accepted_probe_plan_.reset();
                accepted_prediction_.reset();
              }
            }
          }
          if (adopted) {
            ++execution_serial;
            rolled_generation = in->generation;
            accepted_start = proof.rolling_anchor->sample.position_enu;
            accepted_goal = next_plan->route.back();
            // The executor now tracks the successor endpoint, while this input
            // still names the parent's command target. Store the accepted
            // context against the successor so the mission's next input (which
            // moves command_goal to the splice endpoint) is not mistaken for a
            // changed admission intent and stopped (stage4-r65/r66 "motion
            // configuration changed" immediately after every splice).
            auto rolling_context = std::make_shared<MotionRuntimeInput>(*in);
            rolling_context->target = next_plan->route.back();
            rolling_context->target_yaw = next_plan->goal_yaw_rad;
            rolling_context->admission_duration_scale.reset();
            rolling_context->admission_preflight = false;
            retire_input(accepted_context);
            accepted_context = std::move(rolling_context);
            accepted_position_sigma = proof.anchor.position_sigma_m;
            accepted_velocity_sigma = proof.anchor.velocity_sigma_mps;
            accepted_position_axes = motion_position_axis_sigma_m(proof.anchor);
            accepted_velocity_axes = motion_velocity_axis_sigma_mps(proof.anchor);
            // A validation result for the replaced reference must never
            // authorize or brake the newly committed reference.
            if (outstanding) {
              cancel_work();
              outstanding = 0;
              retire_work(active_work);
            }
          }
          answer_rolling(request, adopted, std::move(reason));
          if (adopted) {
            rolling_status.splice_ros_ns = proof.rolling_anchor->splice_ros_ns;
            rolling_status.splice_position = proof.rolling_anchor->sample.position_enu;
            rolling_status.measured_velocity = checked_state.velocity_enu;
          }
          retire_rolling();
        }
      }
      auto update = executor_.update(checked_state, in->domain, now, steady,
                                      in->swing ? &*in->swing : nullptr);
      if (steady - runtime_diag_next_steady >= 1000000000LL) {
        runtime_diag_next_steady = steady;
        std::fprintf(stderr,
                     "runtime_diag: accepted=%llu gen=%llu mode=%d reason=%s sample=[%.3f,%.3f,%.3f] target=[%.3f,%.3f,%.3f] permit=%d risk=%.3f pos_err=%.3f stopped=%d\n",
                     (unsigned long long)accepted,
                     (unsigned long long)(in ? in->generation : 0), int(update.mode),
                     update.reason.c_str(), update.sample.position_enu.x(),
                     update.sample.position_enu.y(), update.sample.position_enu.z(),
                     in ? in->target.x() : 0., in ? in->target.y() : 0.,
                     in ? in->target.z() : 0., in && in->permit ? 1 : 0,
                     update.tracking_risk_ratio,
                     (update.sample.position_enu - checked_state.position_enu).norm(),
                     update.stopped ? 1 : 0);
      }
      if (just_picked) {
        just_picked = false;
        std::fprintf(stderr, "post_pickup: mode=%d reason=%s valid=%d stopped=%d\n",
                     int(update.mode), update.reason.c_str(),
                     update.valid ? 1 : 0, update.stopped ? 1 : 0);
      }
      tracking_recovery.update(update, checked_state, in->limits.tracking_guard,
                               steady, in->max_tracking_recovery_attempts);
      if (update.tracking_soft_stop_serial > handled_soft_stop) {
        handled_soft_stop = update.tracking_soft_stop_serial;
        // Neither a late worker result nor a changed mission generation can
        // bridge the recovery latch. Retain executor-owned stop and history.
        cancel_work();
        outstanding = 0;
        retire_work(active_work);
        retire_rolling();
        retire_input(completed_preparation_context);
        if (result) { retire_input(result->work.input); result.reset(); }
        accepted = std::numeric_limits<uint64_t>::max();
      }
      if (update.valid && checked_state.healthy) {
        // A transient observed peak can disappear before the vehicle stops.
        // Remember valid inputs as a floor for the NEXT complete proof, not
        // as an accepted certificate. Otherwise every oscillation rebuilds
        // from the lower sample and immediately invalidates that new proof.
        observed_position_sigma = std::max(observed_position_sigma,
                                            checked_state.position_sigma_m);
        observed_velocity_sigma = std::max(observed_velocity_sigma,
                                            checked_state.velocity_sigma_mps);
        observed_position_axes = observed_position_axes.cwiseMax(
            motion_position_axis_sigma_m(checked_state));
        observed_velocity_axes = observed_velocity_axes.cwiseMax(
            motion_velocity_axis_sigma_mps(checked_state));
        PlanningBudget budget;
        budget.session = in->session;
        budget.state_epoch = in->state.epoch;
        budget.map_epoch = in->domain.epoch;
        budget.limits = in->limits;
        budget.strict_limits = in->strict_limits;
        budget.column = in->domain.column;
        budget.safe_region = in->domain.safe_region;
        budget.certificate_kind=in->domain.certificate_kind;
        budget.authorization_revision=in->domain.authorization_revision;
        budget.ground_support=in->domain.ground_support;
        budget.position_sigma = observed_position_sigma;
        budget.velocity_sigma = observed_velocity_sigma;
        budget.position_axes = observed_position_axes;
        budget.velocity_axes = observed_velocity_axes;
        if (accepted_context) {
          budget.position_sigma = std::max(budget.position_sigma, accepted_position_sigma);
          budget.velocity_sigma = std::max(budget.velocity_sigma, accepted_velocity_sigma);
          budget.position_axes = budget.position_axes.cwiseMax(accepted_position_axes);
          budget.velocity_axes = budget.velocity_axes.cwiseMax(accepted_velocity_axes);
        }
        observed_context = std::move(budget);
      }
      if (update.mode == MotionMode::Braking ||
          (update.mode == MotionMode::Hold &&
           update.reason.rfind("MOTION_BRAKE_COMPLETE", 0) == 0))
        accepted = std::numeric_limits<uint64_t>::max();
      if (update.valid && update.stopped && update.mode == MotionMode::Hold) {
        if (!stopped_since)
          stopped_since = steady;
      } else
        stopped_since = 0;
      const bool settled = stopped_since &&
          (steady - stopped_since) * 1e-9 >= in->settle_dwell_s;
      if (in->strict_limits && in->domain.ground_support && update.valid && update.mode == MotionMode::Hold) {
        update.strict_promotion_ready = executor_.can_promote_to_strict(checked_state,
            in->domain, *in->strict_limits, now, steady, &update.strict_promotion_reason);
      }
      if (!tracking_recovery.blocked() && in->request_strict_promotion &&
          update.valid && update.stopped && settled &&
          update.strict_promotion_ready && in->domain.ground_support) {
        std::shared_ptr<const MotionRuntimeInput> replaced;
        bool promoted=false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (input_ && publication_context_matches(*in,*input_) &&
              reset_serial_==observed_reset) {
            std::string rejection;
            const auto target = in->strict_limits.value_or(in->limits);
            if (executor_.promote_to_strict(checked_state,in->domain,target,now,steady,&rejection)) {
              StrictPromotion latch;
              latch.session=in->session;
              latch.state_epoch=in->state.epoch;
              latch.source_revision=in->domain.authorization_revision;
              latch.target_revision=latch.source_revision+1;
              latch.column=in->domain.column;
              latch.source_column=in->domain.column;
              latch.source_ground=in->domain.ground_support;
              latch.source_limits=in->limits;
              if (in->strict_limits) latch.target_limits=target;
              if (latch.column)
                latch.column->z_min_m=std::max(latch.column->z_min_m,
                    latch.source_ground->plane_z_m+latch.source_ground->plane_error_m);
              strict_promotion_=latch;
              auto make_strict=[&](const MotionRuntimeInput &source) {
                auto copy=std::make_shared<MotionRuntimeInput>(source);
                copy->domain.certificate_kind=MotionCertificateKind::AirborneStrict;
                copy->domain.authorization_revision=latch.target_revision;
                if (copy->domain.column)
                  copy->domain.column->z_min_m=std::max(copy->domain.column->z_min_m,
                      latch.source_ground->plane_z_m+latch.source_ground->plane_error_m);
                copy->domain.ground_support.reset();
                if (latch.target_limits) copy->limits=*latch.target_limits;
                copy->max_tracking_recovery_attempts=0;
                copy->request_strict_promotion=false;
                return copy;
              };
              replaced=std::move(input_);
              input_=make_strict(*replaced);
              auto strict_input=make_strict(*in);
              in=std::move(strict_input);
              planning_budget_.reset();
              promoted=true;
            } else update.strict_promotion_reason=rejection;
          }
        }
        retire_input(replaced);
        if (promoted) {
          cancel_work();outstanding=0;retire_work(active_work);
          retire_rolling();
          retire_input(accepted_context);retire_input(completed_preparation_context);
          if (result) { retire_input(result->work.input);result.reset(); }
          accepted=std::numeric_limits<uint64_t>::max();
          accepted_position_sigma=accepted_velocity_sigma=inf;
          accepted_position_axes.setConstant(inf);accepted_velocity_axes.setConstant(inf);
          observed_position_sigma=observed_velocity_sigma=0;
          observed_position_axes.setZero();observed_velocity_axes.setZero();observed_context.reset();
          update=executor_.update(checked_state,in->domain,now,steady,
                                  in->swing ? &*in->swing : nullptr);
          update.strict_promotion_reason="STRICT_PROMOTION_ACK";
        }
      }
      if (!tracking_recovery.blocked() && result &&
          result->work.kind == WorkKind::Prepare && in->permit &&
          update.valid && update.stopped && settled &&
          accepted != in->generation && rolled_generation != in->generation) {
        std::string reason;
        bool current = false, adopted = false, preflight_ready = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          current = input_ && reset_serial_ == observed_reset &&
                    publication_context_matches(*in, *input_);
          if (current && result->prepared.plan) {
            if (in->admission_preflight) {
              const auto &anchor = result->work.anchor;
              preflight_ready = update.mode == MotionMode::Hold &&
                  update.certificate_kind == MotionCertificateKind::AirborneStrict &&
                  (update.sample.position_enu - anchor.position_enu).norm() <= 1e-9 &&
                  std::abs(wrap_pi(update.sample.yaw_rad - anchor.yaw_rad)) <= 1e-9;
              if (!preflight_ready)
                reason = "MOTION_PREPARED_ANCHOR_CHANGED";
            } else if (result->work.handed_over && result->work.input) {
              // Validate and commit against the input snapshot that proved the
              // leg, not the later measured state; the 50 Hz update then
              // revalidates the committed plan against the new map.
              const MotionState &certified =
                  result->work.input->prepared_state
                      ? *result->work.input->prepared_state
                      : result->work.anchor;
              const auto &source = *result->work.input;
              adopted = executor_.accept_prepared(
                  *result->prepared.plan, certified, source.state,
                  source.domain, in->limits, now, steady, &reason, true,
                  source.prediction.get(), &source.prediction_config,
                  source.probe_backup && source.probe_backup->plan
                      ? &*source.probe_backup->plan
                      : nullptr);
            } else {
              adopted = executor_.accept_prepared(
                  *result->prepared.plan, result->work.anchor, checked_state,
                  in->domain, in->limits, now, steady, &reason, true,
                  in->prediction.get(), &in->prediction_config,
                  in->probe_backup && in->probe_backup->plan
                      ? &*in->probe_backup->plan
                      : nullptr);
            }
          }
        }
        if (!current) {
          retire_input(result->work.input);
          result.reset();
        } else if (preflight_ready) {
          retire_input(completed_preparation_context);
          completed_preparation_context = result->work.input;
          prepared_for_admission = true;
          prepare_failure.clear();
          failed_blockage.reset();
        } else if (adopted) {
          accepted = in->generation;
          ++execution_serial;
          accepted_probe_plan_.reset();
          accepted_prediction_.reset();
          accepted_start = result->work.anchor.position_enu;
          accepted_goal = result->prepared.plan->route.back();
          retire_input(accepted_context);
          accepted_context = in;
          accepted_position_sigma = result->work.anchor.position_sigma_m;
          accepted_velocity_sigma = result->work.anchor.velocity_sigma_mps;
          accepted_position_axes = motion_position_axis_sigma_m(result->work.anchor);
          accepted_velocity_axes = motion_velocity_axis_sigma_mps(result->work.anchor);
          update = executor_.update(checked_state, in->domain, now, steady,
                                    in->swing ? &*in->swing : nullptr);
          stopped_since = 0;
        } else {
          if (!result->prepared.plan && result->prepared.reason == "REFERENCE_GOVERNOR_NO_CANDIDATE") {
            executor_.request_tracking_hold();
            update = executor_.update(checked_state, in->domain, now, steady,
                                    in->swing ? &*in->swing : nullptr);
          }
          update.reason = "MOTION_PLAN_UNAVAILABLE: " +
              (result->prepared.plan ? reason : result->prepared.reason);
          update.prepared_handed_over = result->work.handed_over;
          update.admission_input_generation = in->generation;
          update.prepared_certified_sigma_m =
              (result->work.handed_over && result->work.input &&
               result->work.input->prepared_state)
                  ? result->work.input->prepared_state->position_sigma_m
                  : result->work.anchor.position_sigma_m;
          update.prepared_checked_sigma_m =
              (result->work.handed_over && result->work.input)
                  ? result->work.input->state.position_sigma_m
                  : checked_state.position_sigma_m;
          prepare_failure = update.reason;
          prepared_for_admission = false;
          failed_blockage = result->prepared.blockage;
          retire_input(completed_preparation_context);
          completed_preparation_context = in;
        }
      }
      if (active_work && active_work->kind != WorkKind::Prepare &&
          update.mode != MotionMode::Tracking) {
        if (active_work->kind == WorkKind::Rolling)
          answer_rolling(*active_work->input->rolling, false,
                         "MOTION_ROLLING_PARENT_STOPPED");
        cancel_work();
        outstanding = 0;
        retire_work(active_work);
      }
      const bool strict_tracking = accepted == in->generation && accepted_context &&
          update.valid && update.mode == MotionMode::Tracking &&
          in->domain.certificate_kind == MotionCertificateKind::AirborneStrict &&
          in->limits.robust_airborne_admission && !accepted_probe_plan_ &&
          in->permit && !tracking_recovery.blocked();
      if (!strict_tracking && ready_rolling) {
        answer_rolling(*ready_rolling->work.input->rolling, false,
                       "MOTION_ROLLING_PARENT_STOPPED");
        retire_rolling();
      }
      if (!outstanding) {
        if (auto validation = executor_.pending_validation(in->domain)) {
          Work work;
          work.kind = WorkKind::Validate;
          work.input = in;
          work.validation = std::move(*validation);
          outstanding = submit_work(work);
          active_work = std::move(work);
        } else if (strict_tracking && !ready_rolling && in->rolling &&
                   in->rolling->id != 0 && in->rolling->id != rolling_status.result_id &&
                   in->domain.map_fresh && in->domain.map) {
          const auto &request = *in->rolling;
          if (request.parent_execution_serial != execution_serial) {
            answer_rolling(request, false, "MOTION_ROLLING_PARENT_CHANGED");
          } else if (auto anchor = executor_.rolling_anchor(now, .25)) {
            Work work;
            work.kind = WorkKind::Rolling;
            work.input = in;
            work.rolling_anchor = *anchor;
            work.rolling_limits = update.effective_limits;
            work.rolling_started_ros_ns =
                request.submitted_ros_ns > 0 ? request.submitted_ros_ns : now;
            work.anchor = checked_state;
            work.anchor.position_sigma_m = std::max(
                {work.anchor.position_sigma_m, observed_position_sigma,
                 accepted_position_sigma});
            work.anchor.velocity_sigma_mps = std::max(
                {work.anchor.velocity_sigma_mps, observed_velocity_sigma,
                 accepted_velocity_sigma});
            work.anchor.position_axis_sigma_bound_m =
                motion_position_axis_sigma_m(checked_state)
                    .cwiseMax(observed_position_axes).cwiseMax(accepted_position_axes);
            work.anchor.velocity_axis_sigma_bound_mps =
                motion_velocity_axis_sigma_mps(checked_state)
                    .cwiseMax(observed_velocity_axes).cwiseMax(accepted_velocity_axes);
            outstanding = submit_work(work);
            active_work = std::move(work);
          } else {
            answer_rolling(request, false, "MOTION_ROLLING_NO_SPLICE");
          }
        } else if (!tracking_recovery.blocked() && in->permit &&
                   update.valid && update.stopped && settled &&
                   accepted != in->generation && rolled_generation != in->generation) {
          if (completed_preparation_context) {
            if (!prepared_for_admission)
              update.reason = prepare_failure;
          } else {
            Work work;
            work.anchor = checked_state;
            work.preview_state = checked_state;
            work.anchor.position_sigma_m = std::max(
                work.anchor.position_sigma_m, observed_position_sigma);
            work.anchor.velocity_sigma_mps = std::max(
                work.anchor.velocity_sigma_mps, observed_velocity_sigma);
            work.anchor.position_axis_sigma_bound_m =
                motion_position_axis_sigma_m(checked_state).cwiseMax(observed_position_axes);
            work.anchor.velocity_axis_sigma_bound_mps =
                motion_velocity_axis_sigma_mps(checked_state).cwiseMax(observed_velocity_axes);
            // A successful certificate is an uncertainty budget already
            // checked geometrically, not a replacement measurement. Keep its
            // bounds for subsequent full preparations in this session so an
            // estimator improvement does not cause repeated rebraking when it
            // returns to a previously checked value. The live stop check and
            // final publication above/below still use this update's actual
            // checked_state; only the worker receives the enlarged budget.
            if (accepted_context) {
              work.anchor.position_sigma_m = std::max(
                  work.anchor.position_sigma_m, accepted_position_sigma);
              work.anchor.velocity_sigma_mps = std::max(
                  work.anchor.velocity_sigma_mps, accepted_velocity_sigma);
              work.anchor.position_axis_sigma_bound_m =
                  work.anchor.position_axis_sigma_bound_m.cwiseMax(accepted_position_axes);
              work.anchor.velocity_axis_sigma_bound_mps =
                  work.anchor.velocity_axis_sigma_bound_mps.cwiseMax(accepted_velocity_axes);
            }
            if (in->domain.certificate_kind == MotionCertificateKind::GroundContact ||
                in->domain.certificate_kind == MotionCertificateKind::LiftoffTransition) {
              // Prove a conservative uncertainty reserve for the entire slow
              // spool-up segment. Millimetre axis-bin crossings must not keep
              // restarting its minimum duration. This enlarges only the worker
              // proof; live covariance, tracking and stop checks stay intact.
              const auto reserve = [](double sigma) { return std::ceil(sigma * 100.) / 100.; };
              work.anchor.position_sigma_m = reserve(work.anchor.position_sigma_m);
              work.anchor.velocity_sigma_mps = reserve(work.anchor.velocity_sigma_mps);
              work.anchor.position_axis_sigma_bound_m =
                  work.anchor.position_axis_sigma_bound_m.cwiseMax(
                      Vec3::Constant(work.anchor.position_sigma_m));
              work.anchor.velocity_axis_sigma_bound_mps =
                  work.anchor.velocity_axis_sigma_bound_mps.cwiseMax(
                      Vec3::Constant(work.anchor.velocity_sigma_mps));
            }
            auto proof_input = std::make_shared<MotionRuntimeInput>(*in);
            proof_input->state = work.anchor;
            work.input = std::move(proof_input);
            work.anchor.position_enu = update.sample.position_enu;
            work.anchor.yaw_rad = update.sample.yaw_rad;
            work.anchor.velocity_enu.setZero();
            work.anchor.yaw_rate_radps = 0;
            outstanding = submit_work(work);
            active_work = std::move(work);
            update.reason = "MOTION_PREPARING";
          }
        }
      }
      // An accept/promotion update above replaces the report; preserve the
      // session diagnostics without advancing recovery dwell a second time.
      tracking_recovery.update(update, checked_state, in->limits.tracking_guard,
                               steady, in->max_tracking_recovery_attempts);
      if (in->limits.robust_airborne_admission) {
        if (completed_preparation_context && update.mode == MotionMode::Hold) {
          if (prepared_for_admission && in->admission_preflight && update.valid &&
              update.stopped && !tracking_recovery.blocked())
            update.admission_prepared_generation = in->generation;
          else if (!prepared_for_admission)
            update.admission_blockage = failed_blockage;
        }
        if (accepted == in->generation && update.valid) {
          update.admission_generation = accepted;
          update.admission_start_enu = accepted_start;
          update.admission_goal_enu = accepted_goal;
          update.admission_sample_stamp_ns = checked_state.sample_stamp_ns;
        }
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (input_ && publication_context_matches(*in, *input_) &&
            reset_serial_ == observed_reset) {
          report_ = update;
          rolling_status.execution_serial = strict_tracking ? execution_serial : 0;
          rolling_report_ = rolling_status;
          if (update.valid && input_->state.healthy && observed_context &&
              same_planning_context(*observed_context, *input_))
            planning_budget_ = observed_context;
          else
            planning_budget_.reset();
          if (input_->state.healthy && update.valid &&
              update.mode != MotionMode::Fault) {
            publish_(update.sample, now);
            ++publications_;
          }
        }
      }
      if (result)
        retire_input(result->work.input);
    } catch (const std::exception &exception) {
      cancel_work();
      outstanding = 0;
      retire_work(active_work);
      retire_rolling();
      executor_.invalidate(exception.what());
      std::lock_guard<std::mutex> lock(mutex_);
      if (input_ && publication_context_matches(*in, *input_) &&
          reset_serial_ == observed_reset) {
        planning_budget_.reset();
        rolling_report_ = {};
        report_.valid = false;
        report_.mode = MotionMode::Fault;
        report_.reason = exception.what();
      }
    }
    retire_input(in);
    if (std::chrono::steady_clock::now() > next + std::chrono::milliseconds(100))
      next = std::chrono::steady_clock::now();
    std::this_thread::sleep_until(next);
  }
}
} // namespace powerplant
