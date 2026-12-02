#include "px4_powerplant_mission_cpp/input_validation.hpp"
#include "px4_powerplant_mission_cpp/airborne_admission.hpp"
#include "px4_powerplant_mission_cpp/mission_motion_proof.hpp"
#include "px4_powerplant_mission_cpp/offboard.hpp"
#include "px4_powerplant_mission_cpp/surface_frontier.hpp"
#include "px4_powerplant_mission_cpp/scan_action.hpp"
#include "px4_powerplant_mission_cpp/first_leg_candidate.hpp"
#include "px4_powerplant_mission_cpp/continuation_evidence.hpp"
#include "px4_powerplant_mission_cpp/switch_point.hpp"
#include <utility>
namespace powerplant {
TaskRoi OffboardMissionNode::task_roi() const {
  TaskRoi roi;
  const std::array<std::string, 3> axes = {"x", "y", "z"};
  for (int axis = 0; axis < 3; ++axis) {
    roi.minimum[axis] = d("explore_min_" + axes[axis] + "_m");
    roi.maximum[axis] = d("explore_max_" + axes[axis] + "_m");
  }
  if (!roi.valid())
    throw std::invalid_argument("task ROI must have finite, increasing bounds");
  const std::array<double, 3> policy = {d("roi_access_max_duration_s"),
      d("roi_access_margin_m"), d("roi_access_revisit_penalty_s")};
  if (!std::isfinite(policy[0]) || !std::isfinite(policy[1]) ||
      !std::isfinite(policy[2]) || policy[0] <= 0 || policy[1] < 0 || policy[2] < 0)
    throw std::invalid_argument("invalid task ROI access policy");
  if (!configured_task_roi_ || *configured_task_roi_ != roi ||
      configured_roi_access_policy_ != policy) {
    configured_task_roi_ = roi;
    configured_roi_access_policy_ = policy;
    ++task_roi_revision_;
  }
  return roi;
}
TaskRoi OffboardMissionNode::roi_access_region() const {
  auto region = task_roi();
  const auto origin = home_ ? home_ : position_;
  if (origin) {
    region.minimum = region.minimum.cwiseMin(*origin);
    region.maximum = region.maximum.cwiseMax(*origin);
  }
  return region.expanded(d("roi_access_margin_m"));
}
void OffboardMissionNode::update_roi_access_budget() {
  const auto now = steady_ns();
  if (roi_access_last_steady_ > 0 && now >= roi_access_last_steady_)
    roi_access_elapsed_s_ += (now - roi_access_last_steady_) * 1e-9;
  roi_access_last_steady_ = active_ && phase_ == Phase::Explore &&
                                   roi_mode_ == TaskRoiMode::Access ? now : 0;
}
void OffboardMissionNode::set_roi_mode(TaskRoiMode mode) {
  update_roi_access_budget();
  roi_mode_ = mode;
  roi_access_last_steady_ = active_ && phase_ == Phase::Explore &&
                                   mode == TaskRoiMode::Access ? steady_ns() : 0;
}
void OffboardMissionNode::reset_roi_task() {
  roi_mode_ = TaskRoiMode::Work;
  roi_access_elapsed_s_ = 0;
  roi_access_last_steady_ = 0;
  roi_unknown_remaining_ = 0;
  roi_count_revision_ = 0;
  roi_recent_observations_.clear();
}
ExplorationConfig OffboardMissionNode::config() const {
  ExplorationConfig c;
  c.clearance_radius_m = d("explore_clearance_radius_m");
  c.max_search_radius_m = d("explore_max_search_radius_m");
  c.sensor_range_m = d("explore_sensor_range_m");
  c.max_local_path_m = d("explore_local_path_length_m");
  c.cruise_speed_mps = d("explore_cruise_speed_mps");
  c.return_speed_mps = d("explore_return_speed_mps");
  c.reserve_s = d("explore_return_reserve_s");
  c.max_position_variance_m2 = d("explore_max_position_variance_m2");
  c.current_yaw_rad = yaw_;
  c.yaw_rate_radps =
      std::min(d("explore_view_yaw_rate_radps"), d("max_yaw_rate_radps"));
  c.viewpoint_dwell_s = d("explore_viewpoint_dwell_s");
  c.max_candidates = i("explore_max_candidates");
  c.max_frontier_targets = i("explore_max_frontier_targets");
  c.yaw_bins = i("explore_yaw_bins");
  c.candidate_spacing_m = d("explore_candidate_spacing_m");
  c.min_goal_distance_m = d("explore_min_goal_distance_m");
  c.information_weight = d("explore_information_weight");
  c.surface_weight = d("explore_surface_weight");
  c.travel_time_weight = d("explore_travel_time_weight");
  c.clearance_weight = d("explore_clearance_weight");
  c.localization_weight = d("explore_localization_weight");
  c.reserve_weight = d("explore_reserve_weight");
  c.task_roi = task_roi();
  // Each decision first seeks useful ROI work; Access is an explicit fallback
  // in the same immutable worker snapshot, not a permanent global search mode.
  c.roi_mode = TaskRoiMode::Work;
  c.access_region = roi_access_region();
  c.roi_access_margin_m = d("roi_access_margin_m");
  c.roi_revisit_penalty_s = d("roi_access_revisit_penalty_s");
  c.roi_recent_observations = roi_recent_observations_;
  c.camera_translation_flu = v("camera_translation_flu");
  c.camera_rotation_rpy_rad = v("camera_rotation_rpy_rad");
  c.cruise_speed_mps =
      std::min(c.cruise_speed_mps, d("motion_max_horizontal_velocity_mps"));
  c.return_speed_mps =
      std::min(c.return_speed_mps, d("motion_max_horizontal_velocity_mps"));
  const double ev = d("motion_tracking_velocity_tolerance_mps") +
                    d("motion_sigma_multiplier") *
                        std::sqrt(d("motion_max_velocity_variance_m2ps2"));
  c.reserve_s +=
      d("motion_landing_reserve_s") + d("motion_reaction_time_s") +
      std::max(
          {std::sqrt(2.) * (d("motion_max_horizontal_velocity_mps") + ev) /
               d("motion_brake_horizontal_mps2"),
           (d("motion_max_vertical_velocity_mps") + ev) /
               d("motion_brake_vertical_mps2"),
           d("motion_yaw_rate_radps") / d("motion_yaw_acceleration_radps2")});
  const auto limits = motion_limits();
  const double horizon = d("explore_local_path_length_m"),
               settle = d("motion_settle_dwell_s");
  c.path_time_s = [limits, horizon,
                   settle](const Path &path, double initial, double goal,
                           bool face_path) -> std::optional<double> {
    if (path.empty() || path.size() > 8192 || !std::isfinite(horizon) ||
        horizon <= 0 || !std::isfinite(settle) || settle < 0 ||
        !std::isfinite(initial) || !std::isfinite(goal))
      return {};
    try {
      Path compact;
      for (const auto &p : path) {
        if (!p.allFinite())
          return {};
        if (!compact.empty() && (p - compact.back()).norm() < 1e-9)
          continue;
        if (compact.size() > 1) {
          const Vec3 a = compact.back() - compact[compact.size() - 2],
                     b = p - compact.back();
          if (a.dot(b) > 0 && a.cross(b).norm() < 1e-9 * a.norm() * b.norm())
            compact.pop_back();
        }
        compact.push_back(p);
      }
      if (compact.size() == 1) {
        const double duration = motion_path_time_s(
            compact, initial, face_path ? initial : goal, limits);
        return duration > 0 ? duration + settle : 0;
      }
      double total = 0, heading = initial, available = horizon;
      size_t pieces = 0;
      for (size_t j = 1; j < compact.size(); ++j) {
        Vec3 begin = compact[j - 1];
        while ((compact[j] - begin).norm() > 1e-9) {
          if (++pieces > 8192)
            return {};
          // Match local_segment's greedy arc-length horizon. A turn consumes
          // the remainder of the SAME local horizon; it does not start a new
          // equal subdivision of the following straight run. Every retained
          // corner and clipped local endpoint incurs the measured-settle gate.
          if (available <= 1e-6)
            available = horizon;
          const Vec3 delta = compact[j] - begin;
          const double length = delta.norm();
          if (!delta.allFinite() || !std::isfinite(length) || length <= 0)
            return {};
          const bool finishes_run = length <= available + 1e-9;
          Vec3 end = compact[j];
          if (!finishes_run)
            end = begin + delta * (available / length);
          const Vec3 travel = end - begin;
          // Return yaw follows each horizontal leg. A vertical leg preserves
          // the preceding yaw, as select_target() does, rather than moving a
          // later turn into an earlier long vertical leg for free.
          const double next = face_path
                                  ? (travel.head<2>().norm() > 1e-9
                                         ? std::atan2(travel.y(), travel.x())
                                         : heading)
                                  : goal;
          total += motion_path_time_s({begin, end}, heading, next, limits) + settle;
          if (!std::isfinite(total))
            return {};
          heading = next;
          available = finishes_run ? std::max(0., available - length) : horizon;
          begin = end;
        }
      }
      return total;
    } catch (...) {
      return {};
    }
  };

  c.visited_yaw_masks = visited_views_;
  if (fused_camera_ && fused_camera_->valid()) {
    c.camera_calibrated = fused_camera_->from_camera_info;
    c.camera_yaw_min_rad = fused_camera_->yaw_min();
    c.camera_yaw_max_rad = fused_camera_->yaw_max();
    c.camera_pitch_min_rad = fused_camera_->pitch_min();
    c.camera_pitch_max_rad = fused_camera_->pitch_max();
    c.camera_horizontal_fov_rad = c.camera_yaw_max_rad - c.camera_yaw_min_rad;
    c.camera_vertical_fov_rad = c.camera_pitch_max_rad - c.camera_pitch_min_rad;
  }
  return c;
}
const PlanningMap &OffboardMissionNode::planning_map() const {
  std::optional<Bounds> column;
  std::vector<double> signature;
  const double resolution = maps_.map.resolution;
  if (home_ && b("takeoff_region_confirmed")) {
    const double radius = d("takeoff_region_radius_m"),
                 height = d("takeoff_region_height_m"),
                 contact = d("explore_clearance_radius_m");
    if (!std::isfinite(radius) || !std::isfinite(height) || radius <= 0 || height <= 0)
      throw std::invalid_argument("invalid confirmed column dimensions");
    column = Bounds{key(*home_ - Vec3(radius, radius, contact), resolution),
                    key(*home_ + Vec3(radius, radius, height), resolution)};
    signature = {home_->x(), home_->y(), home_->z(), radius, height, contact};
  }
  if (navigation_map_ && navigation_map_observation_ == maps_.observation_revision &&
      navigation_map_epoch_ == maps_.map_epoch &&
      navigation_map_free_count_ == maps_.map.free.size() &&
      navigation_map_occupied_count_ == maps_.map.occupied.size() &&
      navigation_map_->resolution == resolution &&
      navigation_observed_bounds_ == maps_.observed_bounds &&
      navigation_column_signature_ == signature)
    return *navigation_map_;
  auto view = std::make_shared<PlanningMap>(maps_.map);
  auto evidence_extent = maps_.observed_bounds;
  if (column) {
    if (!evidence_extent)
      evidence_extent = column;
    else
      for (int axis = 0; axis < 3; ++axis) {
        (*evidence_extent)[0][axis] = std::min((*evidence_extent)[0][axis], (*column)[0][axis]);
        (*evidence_extent)[1][axis] = std::max((*evidence_extent)[1][axis], (*column)[1][axis]);
      }
  }
  const auto bounds = observed_navigation_bounds(*view, evidence_extent, 1);
  if (bounds)
    view->bounds = *bounds;
  else {
    const auto origin = position_.value_or(Vec3::Zero());
    view->bounds = {key(origin - Vec3::Ones() * resolution, resolution),
                    key(origin + Vec3::Ones() * resolution, resolution)};
  }
  // This revision describes domain configuration, not every sensor update.
  if (!navigation_map_ || navigation_map_epoch_ != maps_.map_epoch ||
      navigation_map_->resolution != resolution ||
      navigation_column_signature_ != signature)
    ++navigation_domain_revision_;
  navigation_map_ = std::move(view);
  navigation_map_observation_ = maps_.observation_revision;
  navigation_map_epoch_ = maps_.map_epoch;
  navigation_map_free_count_ = maps_.map.free.size();
  navigation_map_occupied_count_ = maps_.map.occupied.size();
  navigation_column_bounds_ = column;
  navigation_observed_bounds_ = maps_.observed_bounds;
  navigation_column_signature_ = std::move(signature);
  return *navigation_map_;
}
bool OffboardMissionNode::map_fresh() const {
  return maps_.fresh(ns(), d("explore_max_map_age_s"));
}
double OffboardMissionNode::remaining_flight() const {
  // Flight-time budget: wall time must not shorten it on a slower-than-real-time
  // simulation. A frozen clock is caught by the localization freshness checks
  // long before this budget would matter.
  double remaining =
      std::max(0.0, d("explore_max_duration_s") - age(mission_started_));
  if (battery_connected_ && age(battery_stamp_) >= 0 &&
      age(battery_stamp_) <= d("explore_battery_max_age_s") &&
      std::isfinite(battery_time_) && battery_time_ > 0)
    remaining = std::min(remaining, battery_time_);
  return remaining;
}
bool OffboardMissionNode::battery_low() const {
  return battery_connected_ && age(battery_stamp_) >= 0 &&
         age(battery_stamp_) <= d("explore_battery_max_age_s") &&
         std::isfinite(battery_fraction_) && battery_fraction_ >= 0 &&
         battery_fraction_ <= d("explore_min_battery_fraction");
}
bool OffboardMissionNode::remaining_path_safe() const {
  if (!map_fresh() || !position_)
    return false;
  const bool probe_leg = committed_leg_ && committed_leg_->probe &&
      committed_leg_->prediction && !waypoints_.empty() &&
      (waypoints_.front() - committed_leg_->route.back()).norm() <= 1e-6;
  Path path{*position_};
  for (size_t j = waypoint_; j < waypoints_.size(); ++j)
    path.push_back(waypoints_[j]);
  if (probe_leg) {
    // Same short prefix + retreat evidence as the executor: observed free,
    // confirmed column or approved predicted-free cells; occupied always
    // vetoes. This replaces the strict remote-goal check only for the
    // committed probe leg.
    path.push_back(committed_leg_->origin);
    const auto domain = motion_domain();
    return path_is_probe_authorized(path, domain, *committed_leg_->prediction,
                                    committed_leg_->config);
  }
  return path_is_known_free(planning_domain_map(), path, config());
}
bool OffboardMissionNode::set_local_route(const Path &path, double limit) {
  waypoints_.clear();
  waypoint_ = 0;
  goal_ids_.clear();
  if (!position_ || path.empty() || !std::isfinite(limit) || limit <= 0) {
    explore_wait_ = "MOTION_PLAN_UNAVAILABLE: INVALID_LOCAL_ROUTE";
    return false;
  }
  Path actual{*position_};
  for (size_t j = 1; j < path.size(); ++j)
    if ((path[j] - actual.back()).norm() >= 1e-6)
      actual.push_back(path[j]);
  const bool robust = airborne_admission_enabled();
  if (robust)
    actual = compact_airborne_route(actual);
  const double lateral =
      std::min(.25, std::max(0., d("explore_clearance_radius_m")) / 2.);
  auto local = robust ? straight_local_step(actual, limit, lateral)
                      : local_segment(actual, limit);
  if (!robust) {
    auto checked = build_motion_plan(
        motion_domain(), motion_state(), local,
        phase_ == Phase::Explore ? explore_yaw_ : yaw_, motion_limits());
    if (!checked.plan) {
      explore_wait_ = "MOTION_PLAN_UNAVAILABLE: " + checked.reason;
      return false;
    }
    local = checked.plan->route;
  }
  if (local.size() < 2) {
    explore_wait_ = "MOTION_PLAN_UNAVAILABLE: EMPTY_LOCAL_ROUTE";
    return false;
  }
  route_origin_ = *position_;

  if (local.size() > 1)
    waypoints_.assign(local.begin() + 1, local.end());
  reset_setpoint();
  waypoint_ = 0;
  viewpoint_entered_ = 0;
  viewpoint_aligned_since_ = 0;
  goal_ids_.clear();
  publish_path();
  return true;
}
void OffboardMissionNode::submit_plan(Phase phase, const Path &goals,
                                      const std::vector<int> &ids) {
  if (!position_)
    return;
  refresh_motion_geometry();
  auto map = planning_domain_map();
  auto c = config();
  const bool initial_scan = phase == Phase::Explore && targeted_initial_scan_enabled();
  const auto initial_anchor = initial_scan ? scan_original_anchor_ : std::nullopt;
  const auto attempted_scan_poses = initial_scan ? initial_scan_attempted_ :
      std::vector<TargetedObservationPose>{};
  const double scan_yaw_rate = d("initial_scan_yaw_rate_radps");
  if (phase == Phase::Explore && explore_global_search_)
    c.max_search_radius_m = std::max(
        c.max_search_radius_m, (double(map.free.size()) + 1) * map.resolution);
  Vec3 start = *position_, home = home_air().value_or(start);
  if (b("explore_progress_enabled")) {
    if (phase == Phase::Explore) {
      const auto roi = task_roi();
      if (roi.valid())
        c.progress_target = nearest_surface_frontier(map, roi, start);
    } else if (phase == Phase::Target) {
      double best = std::numeric_limits<double>::infinity();
      for (const auto &patch : inspection_.patches()) {
        if (!patch.required || patch.covered || !patch.stable)
          continue;
        const double d = (patch.position - start).norm();
        if (d < best) {
          best = d;
          c.progress_target = patch.position;
        }
      }
    }
    c.progress_weight = d("explore_progress_weight");
    c.progress_max_step_m = c.max_local_path_m;
  }
  int64_t revision = maps_.observation_revision;
  double remaining = remaining_flight(), variance = xy_variance_;
  double growth =
      std::max(0.0, d("explore_localization_variance_growth_m2_per_m"));
  const int64_t epoch = maps_.map_epoch, camera_revision = camera_revision_;
  const int64_t domain_revision = navigation_domain_revision_,
                roi_revision = task_roi_revision_;
  const bool access_available = roi_access_elapsed_s_ < d("roi_access_max_duration_s");
  KeyMap<double> surfaces;
  if (target_ && i("inspection_required_photos") > int(captured_.size()))
    surfaces[key(target_->position, map.resolution)] =
        i("inspection_required_photos") - captured_.size();
  auto previous_topology = topology_;
  const bool rebuild_topology =
      b("explore_topology_enabled") &&
      (!topology_ || topology_->map_epoch != epoch ||
       age(topology_built_) >= d("topology_rebuild_interval_s"));
  auto guide = std::make_shared<TopologyGuide>();
  guide->snapshot = topology_;
  guide->retained_region_id = selected_region_id_;
  guide->configuration.core_extra_clearance_m =
      d("topology_core_extra_clearance_m");
  guide->configuration.switch_margin = d("topology_switch_hysteresis");
  while (!recent_regions_.empty() && age(recent_regions_.front().first) > 30)
    recent_regions_.pop_front();
  for (const auto &entry : recent_regions_)
    ++guide->recent_observations[entry.second];
  auto inspection_session = inspection_;
  InspectionCamera rgb_camera;
  if (!rgb_infos_.empty())
    rgb_camera = inspection_camera(*rgb_infos_.back(), true);
  const auto domain = motion_domain();
  const auto current_state = motion_state();
  auto state = motion_
      ? motion_->planning_state(current_state, uint64_t(mission_started_))
      : current_state;
  // Certify from the strict HOLD reference the dispatch will use, not from an
  // extrapolated measured sample: a certificate proved from a different start
  // pose rejects the same leg when the executor re-prepares it.
  const auto planning_hold = motion_ ? motion_->report() : MotionUpdate{};
  const bool hold_start = motion_ && planning_hold.valid && planning_hold.stopped &&
      planning_hold.mode == MotionMode::Hold;
  if (initial_scan || hold_start) {
    start = planning_hold.sample.position_enu;
    state.position_enu = start;
    state.yaw_rad = planning_hold.sample.yaw_rad;
    c.current_yaw_rad = state.yaw_rad;
  }
  auto limits = motion_limits();
  limits.robust_airborne_admission = airborne_admission_enabled() || initial_scan;
  const double minimum_leg = d("target_acceptance_m") + map.resolution;
  const double settle = d("motion_settle_dwell_s");
  const double observation_wait = c.viewpoint_dwell_s + d("initial_scan_heading_timeout_s");
  auto retry = std::exchange(admission_retry_, std::nullopt);
  const double capture_cost =
      d("inspection_capture_timeout_s") * i("inspection_max_view_attempts");
  const bool prediction_probe = b("prediction_probe_enabled");
  const double prediction_threshold = d("prediction_probe_cell_threshold");
  plan_submitted_ns_ = ns();
  planning_ = true;
  planning_phase_ = phase;
  const int64_t submit_ros_ns = ns(), submit_steady_ns = steady_ns();
  planner_.submit([map = std::move(map), c, start, home, phase, revision,
                   remaining, variance, growth, epoch, camera_revision,
                   submit_ros_ns, submit_steady_ns,
                   surfaces = std::move(surfaces), goals, ids, guide,
                   rebuild_topology, previous_topology, inspection_session,
                   rgb_camera, domain, state, limits,
                   capture_cost, domain_revision, roi_revision, minimum_leg, settle, observation_wait,
                   retry = std::move(retry), initial_scan, initial_anchor, attempted_scan_poses,
                   scan_yaw_rate,
                   access_available, prediction_probe,
                   prediction_threshold](const auto &token) mutable {
    PlanResult out;
    out.phase = phase;
    out.revision = revision;
    out.map_epoch = epoch;
    out.camera_revision = camera_revision;
    out.navigation_domain_revision = domain_revision;
    out.task_roi_revision = roi_revision;
    out.variance = variance;
    out.variance_growth = growth;
    out.configuration = c;
    out.bounds = map.bounds;
    out.source_start = start;
    out.home = home;
    Cancel cancelled = [token] { return token->load(); };
    const double input_age_s = std::max(
        state.sample_stamp_ns > 0 && submit_ros_ns >= state.sample_stamp_ns
            ? double(submit_ros_ns - state.sample_stamp_ns) * 1e-9 : 0.,
        state.receipt_steady_ns > 0 && submit_steady_ns >= state.receipt_steady_ns
            ? double(submit_steady_ns - state.receipt_steady_ns) * 1e-9 : 0.);
    try {
      // Candidate timing also rejects nominal sweep geometry. The executor
      // separately maintains the reaction/stopping certificate at 50Hz.
      const auto time_only = c.path_time_s;
      std::vector<AirborneRouteTime::FirstLeg> approaches;
      Keys tried_prefixes;
      Keys explained_prefixes;
      auto certified_time = [&](const Path &route, double initial, double goal, bool face) {
        auto ranking_limits = limits;
        ranking_limits.collect_admission_blockage = false;
        return airborne_route_time(domain, state, route, initial, goal, face, ranking_limits,
                                   c.max_local_path_m, minimum_leg, settle, cancelled,
                                   input_age_s);
      };
      const auto retain_blockage = [&](const Path &route, double initial, double yaw, bool face) {
        if (out.observation || route.size() < 2 || explained_prefixes.size() >= 6 ||
            !explained_prefixes.insert(key(route[1], map.resolution / 2.)).second)
          return;
        auto proof = airborne_route_time(domain, state, route, initial, yaw, face, limits,
                                         c.max_local_path_m, minimum_leg, settle, cancelled,
                                         input_age_s);
        if (!proof.first_leg_blockage || !proof.first_leg_blockage->unknown_only)
          return;
        const auto &keys = proof.first_leg_blockage->unknown_keys;
        out.observation = PlanResult::Observation{route, yaw, Keys(keys.begin(), keys.end()), {}};
      };
      if (retry && retry->blocked_route.size() > 1) {
        retry->blocked_route.front() = start;
        const auto &goal = retry->blocked_route[1];
        const auto proof = certified_time({start, goal}, state.yaw_rad, retry->yaw_rad, phase == Phase::Return);
        if (retry->missing.empty() && proof.duration_s && proof.first_leg &&
            (proof.first_leg->goal - start).norm() > 1e-6 && phase != Phase::Return) {
          const auto &first = *proof.first_leg;
          const auto retreat = plan_known_free_path(map, first.goal, home, c, cancelled);
          const auto back = certified_time(retreat, first.yaw_rad, first.yaw_rad, true);
          if (back.duration_s && first.duration_s + *back.duration_s + c.reserve_s <= remaining) {
            out.approach = PlanResult::Approach{first.goal, first.yaw_rad,
                first.duration_s + *back.duration_s + c.reserve_s, back.footprint,
                first.duration_scale, proof.footprint};
            if (initial_scan)
              out.initial_departure = out.approach;
            return out;
          }
        }
        if (proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE")
          retain_blockage({start, goal}, state.yaw_rad, retry->yaw_rad, phase == Phase::Return);
      }
      c.path_time_s = [&](
                          const Path &route, double initial, double goal,
                          bool face) -> std::optional<double> {
        if (limits.robust_airborne_admission) {
          auto proof = certified_time(route, initial, goal, face);
          // A single-leg request must be certified all the way to its goal.
          // airborne_route_time shortens a leg that fails admission, and its
          // duration then describes a shorter route than the caller records.
          if (proof.duration_s && route.size() == 2 && proof.first_leg &&
              (proof.first_leg->goal - route.back()).norm() > 1e-6)
            proof.duration_s.reset();
          if (!proof.duration_s) {
            const std::string category = proof.first_leg ? "later-leg " : "first-leg ";
            const std::string direction = face ? "return " : "outbound ";
            ++out.admission_rejections[direction + category + proof.failure_reason];
          }
          const bool outbound = !route.empty() && (route.front() - start).norm() <= 1e-6 && !face;
          if (!proof.duration_s && outbound && approaches.size() < 6) {
            auto first = proof.first_leg;
            if (!first || (first->goal - start).norm() < minimum_leg) {
              // A voxel route often begins with a short snap to its first
              // cell centre. Prove a useful straight prefix before giving
              // up on this candidate because the far portion is blocked.
              const auto short_route = local_segment(route,
                  std::min(c.max_local_path_m, minimum_leg + map.resolution));
              if (short_route.size() > 1 && tried_prefixes.size() < 12 &&
                  (short_route.back() - start).norm() >= minimum_leg &&
                  tried_prefixes.insert(key(short_route.back(), map.resolution / 2.)).second) {
                const auto short_proof = certified_time({start, short_route.back()}, initial, goal, false);
                first = short_proof.first_leg;
                if (short_proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE")
                  retain_blockage({start, short_route.back()}, initial, goal, false);
              }
            }
            if (first && (first->goal - start).norm() >= minimum_leg &&
                std::none_of(approaches.begin(), approaches.end(), [&](const auto &entry) {
                  return (entry.goal - first->goal).norm() < map.resolution / 2.;
                }))
              approaches.push_back(*first);
          }
          if (!proof.first_leg && proof.failure_reason == "UNKNOWN_MOTION_ENVELOPE" &&
              (!face || phase == Phase::Return) && !route.empty() &&
              (route.front() - start).norm() <= 1e-6)
            retain_blockage(route, initial, goal, face);
          return proof.duration_s;
        }
        // Facing a return leg can only lengthen its time law. Proving the
        // fastest no-yaw translation conservatively includes its slower sweep.
        if (!complete_and_local_motion_are_authorized(
                domain, state, route, initial, face ? initial : goal,
                limits, c.max_local_path_m, cancelled))
          return {};
        return time_only(route, initial, goal, face);
      };
      if (phase == Phase::Explore) {
        if (rebuild_topology)
          guide->snapshot = build_topology(map, c.clearance_radius_m, epoch,
                                           revision, guide->configuration,
                                           previous_topology, cancelled);
        if (guide->snapshot) {
          c.topology_guide = guide;
          out.topology = guide->snapshot;
        }

        auto variance_at = [&](const Key &k) {
          return variance + growth * (center(k, map.resolution) - start).norm();
        };
        if (prediction_probe) {
          PredictionConfig pc;
          pc.cell_threshold = prediction_threshold;
          auto snapshot = std::make_shared<const PredictionSnapshot>(
              build_prediction_snapshot(map, start, pc, revision, cancelled));
          c.probe_admits = [snapshot, domain, pc](const Path &path) {
            return path_is_probe_authorized(path, domain, *snapshot, pc);
          };
        }
        auto decision =
            plan_frontier_detailed(map, start, home, remaining, variance, c,
                                   surfaces, variance_at, {}, cancelled);
        // A local task can be beyond the first scan. Seek a real observed
        // frontier toward it, without replacing a failed safety/budget check
        // by a global-unknown reward or by a pre-known goal inside the ROI.
        if (!decision.plan && decision.roi_unknown_remaining > 0 &&
            (decision.failure == PlanningFailure::RoiUnknownRemaining ||
             decision.failure == PlanningFailure::NoLocalCandidate)) {
          if (access_available) {
            c.roi_mode = TaskRoiMode::Access;
            decision = plan_frontier_detailed(map, start, home, remaining,
                          variance, c, surfaces, variance_at, {}, cancelled);
          } else {
            decision.failure = PlanningFailure::RoiNotReachable;
            decision.detail = "ROI_ACCESS_BUDGET_EXHAUSTED";
          }
        }
        out.roi_mode = decision.roi_mode;
        out.roi_unknown_remaining = decision.roi_unknown_remaining;
        out.frontier = std::move(decision.plan);
        out.failure = decision.failure;
        out.detail = decision.detail;
        out.frontier_count = decision.frontier_count;
        out.candidate_count = decision.candidate_count;
        if (limits.robust_airborne_admission && out.frontier) {
          const auto &view = *out.frontier;
          const auto go = certified_time(view.full_path_xyz, state.yaw_rad, view.goal_yaw_rad, false);
          const auto back = certified_time(view.return_path_xyz, view.goal_yaw_rad, view.goal_yaw_rad, true);
          if (go.duration_s && back.duration_s) {
            out.explore_route_evidence = PlanResult::RouteEvidence{*go.duration_s, *back.duration_s,
                                                                 go.footprint, back.footprint};
            if (initial_scan && go.first_leg && (go.first_leg->goal - start).norm() >= map.resolution)
              approaches.insert(approaches.begin(), *go.first_leg);
          } else
            out.frontier.reset();
        }
      } else if (phase == Phase::Return) {
        out.path = plan_known_free_path(map, start, home, c, cancelled);
        if (!out.path.empty() && !c.path_time_s(out.path, c.current_yaw_rad,
                                                c.current_yaw_rad, true))
          out.path.clear();
      } else {
        out.inspection_model_revision = inspection_session.model_revision();
        auto views = inspection_session.candidate_views(map, start, home, c,
                                                        rgb_camera, cancelled);
        if (c.progress_target && c.progress_weight > 0 && c.progress_max_step_m > 0) {
          const double d_now =
              (c.progress_target->head<2>() - start.head<2>()).norm();
          for (auto &view : views) {
            const double d_view =
                (c.progress_target->head<2>() - view.position.head<2>()).norm();
            view.score += c.progress_weight *
                          std::clamp(d_now - d_view, 0., c.progress_max_step_m);
          }
          std::sort(views.begin(), views.end(),
                    [](const auto &a, const auto &b) { return a.score > b.score; });
        }
        for (const auto &view : views) {
          auto go =
              c.path_time_s(view.path, c.current_yaw_rad, view.yaw_rad, false);
          auto back =
              c.path_time_s(view.return_path, view.yaw_rad, view.yaw_rad, true);
          if (!go || !back)
            continue;
          // Budget decides what can be executed this flight, not which
          // reachable modeled patches count toward its coverage obligation.
          out.inspection_classification_views.push_back(view);
          if (*go + *back + c.reserve_s + capture_cost <= remaining) {
            if (limits.robust_airborne_admission) {
              const auto outbound = certified_time(view.path, state.yaw_rad, view.yaw_rad, false);
              const auto returning = certified_time(view.return_path, view.yaw_rad, view.yaw_rad, true);
              out.inspection_route_evidence.emplace(view.view_id,
                  PlanResult::RouteEvidence{*go, *back, outbound.footprint, returning.footprint});
            }
            out.inspection_views.push_back(view);
          }
        }
      }
      if (initial_scan && out.frontier && approaches.empty()) {
        const auto &view = *out.frontier;
        const auto prefix = local_segment(view.full_path_xyz,
                                          std::min(c.max_local_path_m, minimum_leg + map.resolution));
        if (prefix.size() > 1) {
          const auto local = certified_time({start, prefix.back()}, state.yaw_rad,
                                            view.goal_yaw_rad, false);
          if (local.first_leg && (local.first_leg->goal - start).norm() >= map.resolution)
            approaches.insert(approaches.begin(), *local.first_leg);
          else if (local.failure_reason == "UNKNOWN_MOTION_ENVELOPE")
            retain_blockage({start, prefix.back()}, state.yaw_rad, view.goal_yaw_rad, false);
        }
      }
      const bool no_route = (initial_scan || !out.frontier) &&
          out.path.empty() && out.inspection_views.empty();
      if (no_route && phase != Phase::Return) {
        // A first-leg candidate ends on the known-free boundary. Keep the
        // departure goal one admitted tracking error plus one map margin and
        // voxel inside that boundary, so the dispatch re-proof from the
        // measured hold still certifies instead of touching unknown air.
        const double backoff = std::max(0., limits.tracking_position_tolerance_m) +
            std::max(0., limits.map_margin_m) + map.resolution;
        // The return first qualifies while its envelope stays over the
        // surveyed column: that is where the first-leg column-top alignment is
        // valid. A return that leaves the column is only admissible when its
        // own certificate covers observed-free cells, so it is retained as a
        // fallback and a column-contained return always wins.
        std::optional<PlanResult::Approach> fallback;
        for (const auto &approach : approaches) {
          const auto departure = first_leg_departure_goal(
              start, approach.goal, backoff, map.resolution);
          if (!departure) {
            ++out.admission_rejections["first leg too short to back off"];
            continue;
          }
          const auto home_path = plan_known_free_path(map, *departure, home, c, cancelled);
          auto back = certified_time(home_path, approach.yaw_rad, approach.yaw_rad, true);
          if (!back.duration_s || !back.footprint) {
            ++out.admission_rejections["return certificate unavailable"];
            continue;
          }
          auto outbound = certified_time({start, *departure}, state.yaw_rad, approach.yaw_rad, false);
          if (!outbound.duration_s || !outbound.first_leg ||
              (outbound.first_leg->goal - *departure).norm() > 1e-6) {
            ++out.admission_rejections["outbound certificate unavailable"];
            continue;
          }
          if (*outbound.duration_s + *back.duration_s + c.reserve_s > remaining) {
            ++out.admission_rejections["outbound and return over remaining budget"];
            continue;
          }
          auto candidate = PlanResult::Approach{*departure, approach.yaw_rad,
              *outbound.duration_s + *back.duration_s + c.reserve_s, back.footprint,
              outbound.first_leg->duration_scale, outbound.footprint,
              outbound.first_leg_footprint};
          if (first_leg_return_preferred(domain, back)) {
            out.approach = candidate;
            break;
          }
          if (!fallback)
            fallback = candidate;
        }
        if (!out.approach && fallback) {
          ++out.admission_rejections["return leaves surveyed column"];
          out.approach = fallback;
        }
      }
      if (initial_scan && out.approach)
        out.initial_departure = out.approach;
      if (out.observation && no_route && !out.approach) {
        auto &observation = *out.observation;
        auto hold = state;
        hold.position_enu = start;
        hold.velocity_enu.setZero();
        hold.yaw_rate_radps = 0.;
        const auto poses = targeted_observation_poses(map, c, start, hold.yaw_rad,
                                                      observation.missing, cancelled, initial_anchor);
        out.predicted_scan_poses = poses.size();
        auto scan_limits = limits;
        scan_limits.collect_admission_blockage = false;
        if (initial_scan)
          scan_limits.max_yaw_rate_radps = std::min(scan_limits.max_yaw_rate_radps, scan_yaw_rate);
        std::array<unsigned, 3> trials{};
        for (const auto &pose : poses) {
          if (std::any_of(attempted_scan_poses.begin(), attempted_scan_poses.end(), [&](const auto &attempt) {
                return (pose.position - attempt.position).norm() <= map.resolution / 2. &&
                    std::abs(wrap_pi(pose.yaw_rad - attempt.yaw_rad)) < .02;
              }))
            continue;
          const Vec3 offset = pose.position - start;
          auto &trial = trials[offset.head<2>().norm() > map.resolution / 2. ? 2 :
                              std::abs(offset.z()) > map.resolution / 2. ? 1 : 0];
          if (trial >= 4)
            continue;
          ++trial;
          auto scan = prepare_airborne_leg(domain, hold, pose.position, pose.yaw_rad,
                                           scan_limits, 0., cancelled, build_motion_plan_nominal);
          if (!scan.plan)
            continue;
          ++out.scan_motion_proofs;
          // The retreat can differ from the blocked route that motivated this scan.
          const auto from_scan = plan_known_free_path(map, pose.position, home, c, cancelled);
          auto back = certified_time(from_scan, pose.yaw_rad, pose.yaw_rad, true);
          const double cost = scan.plan->duration_s + settle + observation_wait;
          if (back.duration_s) {
            ++out.scan_retreat_proofs;
            if (cost + *back.duration_s + c.reserve_s <= remaining)
              observation.candidates.push_back({pose, cost, *back.duration_s, back.footprint,
                                                scan.plan->reference_duration_scale});
          }
        }
      } else {
        out.observation.reset();
      }
    } catch (const PlanningCancelled &) {
      throw;
    } catch (const std::exception &e) {
      out.error = e.what();
      out.failure = PlanningFailure::InvalidInput;
      out.detail = e.what();
    }
    return out;
  });
}
bool OffboardMissionNode::plan_changes_relevant(
    const PlanResult &result, std::string *why) const {
  (void)planning_map();
  (void)task_roi();
  const auto reject = [why](const char *reason) {
    if (why)
      *why = reason;
    return true;
  };
  if (result.map_epoch != maps_.map_epoch)
    return reject("map_epoch");
  if (result.camera_revision != camera_revision_)
    return reject("camera_revision");
  if (result.navigation_domain_revision != navigation_domain_revision_)
    return reject("navigation_domain_revision");
  if (result.task_roi_revision != task_roi_revision_)
    return reject("task_roi_revision");
  if (!home_air() || (result.home - *home_air()).norm() > 1e-6)
    return reject("home_moved");
  // The snapshot variance bounds the risk estimate; it is not an equality
  // constraint. Requiring no growth at all rejected every plan while the EKF
  // covariance jittered, which a multi-second plan on a slower host makes
  // certain. Allow a meaningful margin before treating the plan as stale.
  if (xy_variance_ > result.variance + std::max(1e-4, .1 * result.variance))
    return reject("variance_grew");
  if (result.variance_growth !=
      std::max(0.0, d("explore_localization_variance_growth_m2_per_m")))
    return reject("variance_growth_changed");
  auto c = config();
  const auto &old = result.configuration;
  if (old.clearance_radius_m != c.clearance_radius_m ||
      old.cruise_speed_mps != c.cruise_speed_mps ||
      old.return_speed_mps != c.return_speed_mps ||
      old.yaw_rate_radps != c.yaw_rate_radps ||
      old.viewpoint_dwell_s != c.viewpoint_dwell_s ||
      old.reserve_s != c.reserve_s || old.sensor_range_m != c.sensor_range_m ||
      (old.camera_translation_flu - c.camera_translation_flu).norm() > 1e-9 ||
      (old.camera_rotation_rpy_rad - c.camera_rotation_rpy_rad).norm() > 1e-9 ||
      old.max_local_path_m != c.max_local_path_m ||
      old.yaw_bins != c.yaw_bins ||

      old.max_position_variance_m2 != c.max_position_variance_m2 ||
      old.information_weight != c.information_weight ||
      old.surface_weight != c.surface_weight ||
      old.travel_time_weight != c.travel_time_weight ||
      old.clearance_weight != c.clearance_weight ||
      old.localization_weight != c.localization_weight ||
      old.reserve_weight != c.reserve_weight)
    return reject("configuration_changed");
  if (result.frontier) {
    const Key goal = key(result.frontier->goal_xyz, maps_.map.resolution);
    const int bin =
        int(std::llround((wrap_pi(result.frontier->goal_yaw_rad) + pi) /
                         (2 * pi) * c.yaw_bins)) %
        c.yaw_bins;
    auto seen = c.visited_yaw_masks.find(goal);
    if (seen != c.visited_yaw_masks.end() &&
        (seen->second & (uint64_t(1) << bin)))
      return reject("already_visited_view");
  }
  if (result.revision == maps_.observation_revision)
    return false;
  if (result.explore_route_evidence &&
      (!admission_evidence_still_valid(result.revision, result.explore_route_evidence->outbound_footprint) ||
       !admission_evidence_still_valid(result.revision, result.explore_route_evidence->return_footprint)))
    return reject("stopping_envelope_evidence_changed");
  if (!result.frontier && (result.approach || result.observation))
    return false; // Adoption checks each candidate's certified retreat.
  if (!result.frontier)
    return reject("global_failure_without_region");
  Keys changed;
  if (!maps_.changes_since(result.revision, changed))
    return reject("map_delta_unavailable");
  const auto &plan = *result.frontier;
  const double pad =
      c.clearance_radius_m + std::sqrt(3.0) * maps_.map.resolution;
  auto near_path = [&](const Vec3 &point, const Path &path) {
    for (size_t i = 1; i < path.size(); ++i) {
      const Vec3 delta = path[i] - path[i - 1];
      const double t = delta.squaredNorm() > 1e-12
                           ? std::clamp((point - path[i - 1]).dot(delta) /
                                            delta.squaredNorm(),
                                        0.0, 1.0)
                           : 0;
      if ((point - path[i - 1] - t * delta).norm() <= pad)
        return true;
    }
    return false;
  };
  for (const auto &k : changed) {
    const Vec3 point = center(k, maps_.map.resolution);
    // Only the goal's own clearance region matters: a surface update metres
    // away from the viewpoint does not make it a worse observation target, but
    // a change where the vehicle would hold position does.
    if ((point - plan.goal_xyz).norm() <= pad)
      return reject("change_near_goal");
    if (near_path(point, plan.full_path_xyz))
      return reject("change_near_path");
    if (near_path(point, plan.return_path_xyz))
      return reject("change_near_return_path");
  }
  return false;
}
void OffboardMissionNode::refresh_view_memory() {
  if (visited_views_revision_ == maps_.observation_revision)
    return;
  Keys changed;
  if (!maps_.changes_since(visited_views_revision_, changed))
    visited_views_.clear();
  else {
    const double range = d("explore_sensor_range_m") +
                         v("camera_translation_flu").norm() +
                         std::sqrt(3.0) * maps_.map.resolution;
    for (auto it = visited_views_.begin(); it != visited_views_.end();) {
      bool invalid = false;
      const Vec3 view = center(it->first, maps_.map.resolution);
      for (const auto &k : changed)
        if ((center(k, maps_.map.resolution) - view).norm() <= range) {
          invalid = true;
          break;
        }
      if (invalid)
        it = visited_views_.erase(it);
      else
        ++it;
    }
  }
  visited_views_revision_ = maps_.observation_revision;
}
void OffboardMissionNode::prepare_explore() {
  if (!position_)
    return;
  update_roi_access_budget();
  if (roi_mode_ == TaskRoiMode::Access &&
      roi_access_elapsed_s_ >= d("roi_access_max_duration_s")) {
    explore_failure_ = PlanningFailure::RoiNotReachable;
    enter_return("ROI_ACCESS_BUDGET_EXHAUSTED: local task ROI remains unconfirmed");
    return;
  }
  if (target_recent()) {
    enter_target();
    return;
  }
  if (!map_fresh()) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::WaitingForMap;
    explore_wait_ = "waiting for complete, fresh 3D voxel snapshot";
    return;
  }
  if (!localization_ready() ||
      xy_variance_ > d("explore_max_position_variance_m2")) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::LocalizationPoor;
    explore_wait_ = "waiting for reliable exploration localization";
    return;
  }
  if (!camera_ready()) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::CalibrationUnavailable;
    explore_wait_ =
        "waiting for matched CameraInfo from a successfully fused depth image";
    return;
  }
  if (!home_air()) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::Blocked;
    explore_wait_ = "home position unavailable";
    return;
  }
  refresh_view_memory();
  auto c = config();
  const double remaining = remaining_flight();
  if (battery_low() || remaining <= c.reserve_s) {
    explore_failure_ = PlanningFailure::ReturnReserveLow;
    enter_return("return reserve reached");
    return;
  }
  // Probe switch point: once the remaining outbound path is within the
  // distance needed to stop (latency + braking + clearance), any cell that is
  // still only predicted means the required observation did not arrive in
  // time; execute the prepared stop branch instead of continuing.
  if (!waypoints_.empty() && committed_leg_ && committed_leg_->probe &&
      committed_leg_->prediction) {
    double remaining_path = 0.;
    Vec3 from = *position_;
    for (size_t j = waypoint_; j < waypoints_.size(); ++j) {
      remaining_path += (waypoints_[j] - from).norm();
      from = waypoints_[j];
    }
    const double state_age =
        odom_sample_ > 0 && ns() >= odom_sample_
            ? double(ns() - odom_sample_) * 1e-9 : 0.;
    const auto switch_point = compute_switch_point(
        speed_, remaining_path, std::max(0., d("motion_reaction_time_s")) +
                                     std::max(0., state_age),
        d("motion_brake_horizontal_mps2"),
        d("motion_tracking_position_tolerance_m"));
    if (switch_point.valid && switch_point.progress_m <= 0.) {
      const auto domain = motion_domain();
      bool unconfirmed = false;
      const double resolution =
          domain.map && domain.map->resolution > 0 ? domain.map->resolution : .25;
      const double step = resolution * .5;
      Vec3 previous = *position_;
      for (size_t j = waypoint_; j < waypoints_.size() && !unconfirmed; ++j) {
        const Vec3 target = waypoints_[j];
        const double length = (target - previous).norm();
        const int samples = std::max(1, int(std::ceil(length / step)));
        for (int k = 0; k <= samples && !unconfirmed; ++k) {
          const Vec3 p =
              previous + (target - previous) * (double(k) / double(samples));
          const Key key = powerplant::key(p, resolution);
          const Vec3 lo =
              Vec3(double(key[0]), double(key[1]), double(key[2])) * resolution;
          const Vec3 hi = lo + Vec3::Constant(resolution);
          const bool occupied = domain.map && domain.map->occupied.count(key);
          const bool column = domain.column &&
                              column_contains_cell(*domain.column, lo, hi);
          const bool declared = domain.safe_region &&
                                domain.safe_region->contains(lo, hi);
          const bool free = domain.map && domain.map->free.count(key);
          if (occupied || (!column && !declared && !free))
            unconfirmed = true;
        }
        previous = target;
      }
      if (unconfirmed) {
        auto fields = object();
        fields["remaining_path_m"] = number(remaining_path, 6);
        fields["progress_m"] = number(switch_point.progress_m, 6);
        fields["stop_distance_m"] = number(switch_point.stop_distance_m, 6);
        fields["speed_mps"] = number(speed_, 6);
        fields["state_age_s"] = number(state_age, 6);
        event("probe_switch_point_stop", fields);
        explore_wait_ = "probe switch point reached without observation";
        waypoints_.clear();
        committed_leg_.reset();
        stop_motion(explore_wait_);
        return;
      }
    }
  }
  bool blocked = !waypoints_.empty() && !remaining_path_safe();
  if (blocked) {
    waypoints_.clear();
    explore_failure_ = PlanningFailure::Blocked;
    explore_wait_ = "local route blocked; replanning";
    event("explore_path_blocked");
  }
  if (!waypoints_.empty() && viewpoint_entered_ && !blocked)
    return;
  if (!motion_stopped()) {
    // One request is enough; repeating it with the jittering measurement keeps
    // restarting the stop and drives a needless reference oscillation.
    if (waypoints_.empty() && !motion_brake_requested_)
      stop_motion("replan from verified stop");
    return;
  }
  if (planning_) {
    auto result = planner_.take();
    if (!result) {
      if (waypoints_.empty())
        explore_wait_ = "planning next safe frontier viewpoint";
      return;
    }
    planning_ = false;
    if (result->phase != phase_)
      return;
    std::string reject_reason;
    if (!result->frontier && !result->approach)
      note_airborne_blockage();
    if (plan_changes_relevant(*result, &reject_reason)) {
      ++rejected_plan_results_;
      explore_plan_stamp_ = 0;
      explore_wait_ = "planning dependencies changed; recomputing viewpoint";
      auto fields = object();
      fields["reason"] = reject_reason;
      fields["planner_result"] = planning_failure_name(result->failure);
      fields["detail"] = result->detail;
      if (!result->admission_rejections.empty()) {
        auto reasons = object();
        for (const auto &[reason, count] : result->admission_rejections)
          reasons[reason] = integer(count);
        fields["admission_rejections"] = reasons;
      }
      fields["plan_latency_s"] = std::max(0.0, (ns() - plan_submitted_ns_) * 1e-9);
      fields["frontier_count"] = integer(int64_t(result->frontier_count));
      fields["candidate_count"] = integer(int64_t(result->candidate_count));
      fields["map_revision_delta"] =
          integer(maps_.observation_revision - result->revision);
      fields["rejected_total"] = integer(int64_t(rejected_plan_results_));
      event("explore_plan_rejected", fields);
      return;
    }
    if (result->topology) {
      topology_ = result->topology;
      topology_built_ = ns();
    }
    explore_revision_ = maps_.observation_revision;
    roi_unknown_remaining_ = result->roi_unknown_remaining;
    roi_count_revision_ = result->task_roi_revision;
    if (!result->frontier) {
      if (begin_airborne_approach(*result) || begin_airborne_observation(*result))
        return;
      waypoints_.clear();
      explore_failure_ = result->failure;
      explore_wait_ = result->detail;
      auto fields = object();
      fields["reason"] = planning_failure_name(result->failure);
      fields["detail"] = result->detail;
      fields["frontier_count"] = integer(result->frontier_count);
      fields["candidate_count"] = integer(result->candidate_count);
      if (result->observation) {
        fields["unknown_stop_cells"] = integer(result->observation->missing.size());
        fields["certified_scan_candidates"] = integer(result->observation->candidates.size());
      }
      if (!result->admission_rejections.empty()) {
        auto reasons = object();
        for (const auto &[reason, count] : result->admission_rejections)
          reasons[reason] = integer(count);
        fields["admission_rejections"] = reasons;
      }
      event("explore_plan_unavailable", fields);
      if (result->failure == PlanningFailure::NoLocalCandidate &&
          !explore_global_search_) {
        explore_global_search_ = true;
        explore_plan_stamp_ = 0;
        explore_wait_ =
            "no local view; retrying the full permitted known-free component";
        return;
      }
      if (result->failure == PlanningFailure::FrontierExhausted)
        enter_return("local task ROI has no remaining unknown voxels");
      else if (result->failure == PlanningFailure::RoiNotReachable ||
               result->failure == PlanningFailure::RoiUnknownRemaining)
        enter_return(std::string(planning_failure_name(result->failure)) +
                     ": local task ROI remains incomplete; " + result->detail);
      else if (result->failure == PlanningFailure::ReturnReserveLow)
        enter_return("no feasible observation with return reserve");
      else if (result->failure == PlanningFailure::NoLocalCandidate &&
               explore_global_search_)
        enter_return("NO_LOCAL_CANDIDATE: bounded view policy found no "
                     "executable observation; map is not declared complete");
      return;
    }
    const auto &plan = *result->frontier;
    auto from_current = [&](const Path &route) {
      Path path{*position_};
      if (route.size() > 1)
        path.insert(path.end(), route.begin() + 1, route.end());
      return path;
    };
    auto full = from_current(plan.full_path_xyz);
    const auto outbound = c.path_time_s(full, yaw_, plan.goal_yaw_rad, false);
    const auto returning = c.path_time_s(
        plan.return_path_xyz, plan.goal_yaw_rad, plan.goal_yaw_rad, true);
    const bool robust = airborne_admission_enabled();
    const double out = outbound ? std::max(*outbound + c.viewpoint_dwell_s,
                                         robust ? plan.outbound_time_s : 0.) : inf;
    const double back = returning ? std::max(*returning, robust ? plan.return_time_s : 0.) : inf;
    const double needed = out + back + c.reserve_s;
    if (plan.roi_mode == TaskRoiMode::Access) {
      const auto local = local_segment(full, c.max_local_path_m);
      const auto local_time = c.path_time_s(local, yaw_, plan.goal_yaw_rad, false);
      if (!local_time || *local_time + c.viewpoint_dwell_s >
              d("roi_access_max_duration_s") - roi_access_elapsed_s_) {
        ++rejected_plan_results_;
        explore_failure_ = PlanningFailure::RoiNotReachable;
        enter_return("ROI_ACCESS_BUDGET_EXHAUSTED: next safe local leg cannot fit");
        return;
      }
    }
    double predicted_variance = xy_variance_;
    const double growth =
        std::max(0.0, d("explore_localization_variance_growth_m2_per_m"));
    for (const auto &point : full)
      predicted_variance =
          std::max(predicted_variance,
                   xy_variance_ + growth * (point - *position_).norm());
    for (const auto &point : plan.return_path_xyz)
      predicted_variance =
          std::max(predicted_variance,
                   xy_variance_ + growth * (point - *position_).norm());
    if (predicted_variance > c.max_position_variance_m2) {
      ++rejected_plan_results_;
      explore_failure_ = PlanningFailure::LocalizationPoor;
      explore_plan_stamp_ = 0;
      waypoints_.clear();
      explore_wait_ = "latest go/return localization quality exceeds limit";
      return;
    }
    if (plan.full_path_xyz.size() < 2 || plan.return_path_xyz.empty() ||
        remaining < needed ||
        !path_is_known_free(planning_domain_map(), full, c) ||
        !path_is_known_free(planning_domain_map(), plan.return_path_xyz, c)) {
      ++rejected_plan_results_;
      waypoints_.clear();
      explore_plan_stamp_ = 0;
      explore_failure_ = remaining < needed ? PlanningFailure::ReturnReserveLow
                                            : PlanningFailure::Blocked;
      explore_wait_ =
          "latest go/return corridor or observation time budget changed";
      return;
    }
    if (result->revision != maps_.observation_revision)
      ++reused_plan_results_;
    explore_yaw_ = plan.goal_yaw_rad;
    if (!set_local_route(full, c.max_local_path_m)) {
      ++rejected_plan_results_;
      explore_failure_ = PlanningFailure::Blocked;
      explore_plan_stamp_ = 0;
      stop_motion(explore_wait_);
      auto fields = object();
      fields["reason"] = explore_wait_;
      event("explore_motion_unavailable", fields);
      return;
    }
    // A route was just adopted; a leftover settle brake would silently keep
    // the executor in HOLD and the mission would wait forever for the leg.
    motion_brake_requested_ = false;
    selected_region_id_ = plan.selected_region_id;
    set_roi_mode(plan.roi_mode);
    roi_unknown_remaining_ = plan.roi_unknown_remaining;
    roi_count_revision_ = result->task_roi_revision;
    explore_goal_ = plan.goal_xyz;
    explore_score_ = plan.score;
    explore_failure_ = PlanningFailure::None;
    explore_global_search_ = false;
    explore_wait_.clear();
    auto fields = object();
    fields["goal_enu"] = vector_json(plan.goal_xyz);
    fields["step_enu"] = vector_json(plan.step_xyz);
    fields["frontier_key"] = key_json(plan.frontier_key);
    fields["visible_unknown_voxels"] = plan.visible_unknown_count;
    fields["roi_mode"] = task_roi_mode_name(plan.roi_mode);
    fields["visible_roi_unknown_voxels"] = plan.visible_roi_unknown_count;
    fields["access_visible_unknown_voxels"] = plan.access_visible_unknown_count;
    fields["roi_unknown_remaining"] = integer(plan.roi_unknown_remaining);
    fields["roi_access_cost_s"] = plan.roi_access_cost_s;
    fields["surface_gain"] = plan.surface_gain;
    fields["outbound_time_s"] = out;
    fields["return_time_s"] = back;
    fields["rotation_time_s"] = plan.rotation_time_s;
    fields["observation_time_s"] = plan.observation_time_s;
    fields["return_margin_s"] = remaining - needed;
    fields["clearance_m"] = plan.clearance_m;
    fields["score"] = plan.score;
    fields["localization_variance_m2"] = plan.localization_variance_m2;
    fields["reused_after_distant_change"] =
        result->revision != maps_.observation_revision;
    event("explore_viewpoint_selected", fields);
    return;
  }
  const bool changed = maps_.observation_revision != explore_revision_,
             elapsed =
                 age(explore_plan_stamp_) >= d("explore_min_replan_interval_s");
  if (!waypoints_.empty() && (!changed || !elapsed))
    return;
  if (!elapsed && explore_plan_stamp_ && !blocked)
    return;
  explore_plan_stamp_ = ns();
  explore_wait_ = "planning next safe frontier viewpoint";
  submit_plan(Phase::Explore);
}
bool OffboardMissionNode::try_return_retreat() {
  if (!position_ || return_retreat_active_ || return_retreat_attempts_ >= 2)
    return false;
  for (auto it = proven_stops_.rbegin(); it != proven_stops_.rend(); ++it) {
    if ((it->first - *position_).norm() <= maps_.map.resolution)
      continue;
    auto retreat = build_motion_plan(motion_domain(), motion_state(),
                                     {*position_, it->first}, it->second,
                                     motion_limits());
    if (!retreat.plan || retreat.plan->route.size() < 2)
      continue;
    ++return_retreat_attempts_;
    return_retreat_active_ = true;
    return_retreat_target_ = it->first;
    return_retreat_yaw_ = it->second;
    waypoints_.assign(retreat.plan->route.begin() + 1, retreat.plan->route.end());
    waypoint_ = 0;
    publish_path();
    return_plan_stamp_ = 0;
    auto p = object();
    p["target_enu_m"] = vector_json(it->first, 6);
    p["attempt"] = integer(return_retreat_attempts_);
    event("return_retreat_started", p);
    return true;
  }
  return false;
}

void OffboardMissionNode::prepare_return() {
  if (!position_ || !return_goal_)
    return;
  if (return_retreat_active_) {
    if (motion_stopped() && return_retreat_target_ &&
        (*return_retreat_target_ - *position_).norm() <=
            std::max(.15, d("target_acceptance_m"))) {
      return_retreat_active_ = false;
      return_retreat_target_.reset();
      waypoints_.clear();
      waypoint_ = 0;
      return_plan_stamp_ = 0;
      event("return_retreat_complete");
    } else {
      return;
    }
  }
  if (reached(*return_goal_) && motion_stopped()) {
    // Require a short verified stop at the return target before landing: the
    // stop is part of the return evidence and must not collapse into the same
    // tick as the landing command.
    if (!return_stopped_since_)
      return_stopped_since_ = steady_ns();
    if ((steady_ns() - return_stopped_since_) * 1e-9 >=
        d("return_stop_dwell_s")) {
      enter_landing(return_reason_.empty() ? "return home complete"
                                           : return_reason_);
    }
    return;
  }
  return_stopped_since_ = 0;
  if (!map_fresh()) {
    waypoints_.clear();
    explore_wait_ = "waiting for fresh 3D map to return";
    note_airborne_blockage();
    return;
  }
  if (!waypoints_.empty() && !remaining_path_safe()) {
    waypoints_.clear();
    auto p = object();
    p["map_revision"] = integer(maps_.revision);
    event("return_path_blocked", p);
  }
  if (!motion_stopped()) {
    if (waypoints_.empty())
      stop_motion("return replanning");
    return;
  }
  if (planning_) {
    auto result = planner_.take();
    if (!result) {
      if (waypoints_.empty())
        explore_wait_ = "planning known-free 3D return path";
      return;
    }
    planning_ = false;
    if (result->phase != phase_)
      return;
    (void)planning_map();
    (void)task_roi();
    if (result->map_epoch != maps_.map_epoch ||
        result->navigation_domain_revision != navigation_domain_revision_ ||
        result->task_roi_revision != task_roi_revision_) {
      ++rejected_plan_results_;
      return_plan_stamp_ = 0;
      return;
    }
    return_revision_ = maps_.observation_revision;
    Path check{*position_};
    if (!result->path.empty())
      check.insert(check.end(), result->path.begin() + 1, result->path.end());
    if (result->path.empty() ||
        !path_is_known_free(planning_domain_map(), check, config())) {
      if (begin_airborne_observation(*result))
        return;
      note_airborne_blockage();
      // Bounded strict retreat: no fully certified return route from here.
      if (try_return_retreat())
        return;
      waypoints_.clear();
      explore_wait_ = "no known-free 3D return path; holding";
      if (result->revision != maps_.observation_revision)
        return_plan_stamp_ = 0;
      auto p = object();
      p["map_revision"] = integer(maps_.revision);
      event("return_path_unavailable", p);
      return;
    }
    if (!set_local_route(result->path, config().max_local_path_m)) {
      ++rejected_plan_results_;
      return_plan_stamp_ = 0;
      stop_motion(explore_wait_);
      auto fields = object();
      fields["reason"] = explore_wait_;
      event("return_motion_unavailable", fields);
      return;
    }
    explore_wait_.clear();
    return;
  }
  if (!waypoints_.empty() && maps_.observation_revision == return_revision_)
    return;
  if (age(return_plan_stamp_) < d("explore_min_replan_interval_s"))
    return;
  return_plan_stamp_ = ns();
  submit_plan(Phase::Return);
  if (waypoints_.empty())
    explore_wait_ = "planning known-free 3D return path";
}
void OffboardMissionNode::prepare_target() {
  if (phase_ != Phase::Target)
    return;
  const auto coverage = inspection_.coverage_report();
  if (coverage.complete &&
      inspection_classified_revision_ == inspection_.model_revision() &&
      coverage.required_area_m2 >= d("inspection_min_modeled_area_m2")) {
    finish_inspection("qualified coverage threshold reached");
    return;
  }
  if (!map_fresh()) {
    waypoints_.clear();
    stop_motion("inspection map stale");
    return;
  }
  if (photo_pending_)
    return;
  if (!waypoints_.empty() && !remaining_path_safe()) {
    waypoints_.clear();
    inspection_view_.reset();
    stop_motion("inspection path changed");
  }
  if (!motion_stopped())
    return;
  if (planning_) {
    auto result = planner_.take();
    if (!result)
      return;
    planning_ = false;
    if (result->phase != phase_)
      return;
    (void)planning_map();
    (void)task_roi();
    if (result->map_epoch != maps_.map_epoch ||
        result->camera_revision != camera_revision_ ||
        result->navigation_domain_revision != navigation_domain_revision_ ||
        result->task_roi_revision != task_roi_revision_)
      return;
    if (result->inspection_model_revision != inspection_.model_revision()) {
      target_plan_stamp_ = 0;
      return;
    }
    if (result->inspection_views.empty() &&
        (begin_airborne_approach(*result) || begin_airborne_observation(*result)))
      return;
    inspection_.classify_views(result->inspection_classification_views);
    inspection_classified_revision_ = inspection_.model_revision();
    if (result->inspection_views.empty()) {
      if (result->revision != maps_.observation_revision) {
        target_plan_stamp_ = 0;
        return;
      }
      finish_inspection(
          "no remaining reachable surface view with return reserve");
      return;
    }
    for (const auto &view : result->inspection_views) {
      if (inspection_.uncovered_area(view.visible_patch_ids) <= 0 ||
          (!attempted_inspection_views_.count(view.view_id) &&
           attempted_inspection_views_.size() >=
               size_t(i("inspection_max_viewpoints"))))
        continue;
      auto current = config();
      auto go = current.path_time_s(view.path, yaw_, view.yaw_rad, false);
      auto back = current.path_time_s(view.return_path, view.yaw_rad,
                                      view.yaw_rad, true);
      double outbound_s = go.value_or(inf), return_s = back.value_or(inf);
      if (airborne_admission_enabled()) {
        const auto evidence = result->inspection_route_evidence.find(view.view_id);
        if (evidence == result->inspection_route_evidence.end() ||
            !admission_evidence_still_valid(result->revision, evidence->second.outbound_footprint) ||
            !admission_evidence_still_valid(result->revision, evidence->second.return_footprint))
          continue;
        outbound_s = std::max(outbound_s, evidence->second.outbound_s);
        return_s = std::max(return_s, evidence->second.return_s);
      }
      if (outbound_s + return_s + current.reserve_s +
                  d("inspection_capture_timeout_s") *
                      i("inspection_max_view_attempts") >
              remaining_flight())
        continue;
      if (!inspection_.view_available(view.view_id) ||
          !path_is_known_free(planning_domain_map(), view.path, config()) ||
          !path_is_known_free(planning_domain_map(), view.return_path,
                              config()))
        continue;
      if (airborne_admission_enabled()) {
        if (!set_local_route(view.path, current.max_local_path_m)) {
          if (!reached(view.position))
            continue;
          waypoints_ = {view.position};
        }
        admission_approach_ = (waypoints_.back() - view.position).norm() > 1e-6;
      } else {
        auto checked = build_motion_plan(motion_domain(), motion_state(), view.path,
                                         view.yaw_rad, motion_limits());
        if (!checked.plan)
          continue;
        route_origin_ = *position_;
        waypoints_.assign(checked.plan->route.begin() + 1, checked.plan->route.end());
        if (waypoints_.empty())
          waypoints_.push_back(view.position);
      }
      if (!admission_approach_)
        attempted_inspection_views_.insert(view.view_id);
      inspection_view_ = view;
      goal_ids_.clear();
      goal_ids_[waypoints_.size() - 1] = view.view_id;
      waypoint_ = 0;
      inspection_aligned_since_ = 0;
      target_revision_ = maps_.observation_revision;
      publish_path();
      return;
    }
    finish_inspection("remaining inspection candidates blocked, exhausted or "
                      "below return budget");
    return;
  }
  if (!waypoints_.empty())
    return;
  if (age(target_plan_stamp_) < d("replan_interval_s"))
    return;
  target_plan_stamp_ = ns();
  submit_plan(Phase::Target);
}
std::pair<Path, std::vector<int>> OffboardMissionNode::remaining_goals() const {
  Path goals;
  std::vector<int> ids;
  if (waypoints_.empty()) {
    for (size_t j = 0; j < navigation_goals_.size(); ++j)
      if (!captured_.count(navigation_ids_[j])) {
        goals.push_back(navigation_goals_[j]);
        ids.push_back(navigation_ids_[j]);
      }
  } else {
    for (const auto &[index, id] : goal_ids_)
      if (index >= waypoint_ && index < waypoints_.size() &&
          !captured_.count(id)) {
        goals.push_back(waypoints_[index]);
        ids.push_back(id);
      }
  }
  return {goals, ids};
}

bool OffboardMissionNode::airborne_admission_enabled() const {
  return b("motion_envelope_admission_enabled") &&
      (phase_ == Phase::Explore || phase_ == Phase::Target || phase_ == Phase::Return);
}

bool OffboardMissionNode::targeted_initial_scan_enabled() const {
  return phase_ == Phase::Scan && b("motion_envelope_admission_enabled") &&
      b("motion_targeted_initial_scan_enabled");
}

static void add_first_leg_geometry(JsonValue &fields, const PlanResult::Approach &depart) {
  if (!depart.first_leg_footprint)
    return;
  fields["first_leg_box_min"] = vector_json(depart.first_leg_footprint->minimum, 6);
  fields["first_leg_box_max"] = vector_json(depart.first_leg_footprint->maximum, 6);
}

static double admission_input_age_s(const MotionState &state, int64_t ros_now,
                                    int64_t steady_now) {
  return std::max(
      state.sample_stamp_ns > 0 && ros_now >= state.sample_stamp_ns
          ? double(ros_now - state.sample_stamp_ns) * 1e-9 : 0.,
      state.receipt_steady_ns > 0 && steady_now >= state.receipt_steady_ns
          ? double(steady_now - state.receipt_steady_ns) * 1e-9 : 0.);
}

static JsonValue initial_intent_fields(const PlanResult::Approach &depart, uint64_t generation) {
  auto fields = object();
  fields["intent"] = "first_leg";
  fields["goal_enu_m"] = vector_json(depart.goal, 6);
  fields["yaw_rad"] = number(depart.yaw_rad, 6);
  fields["reference_duration_scale"] = number(depart.duration_scale, 6);
  fields["generation"] = integer(generation);
  add_first_leg_geometry(fields, depart);
  return fields;
}

static std::optional<MotionSafetyBox> union_safety_boxes(
    const std::vector<MotionSafetyBox> &boxes) {
  if (boxes.empty())
    return std::nullopt;
  Vec3 lo = boxes.front().minimum, hi = boxes.front().maximum;
  for (const auto &box : boxes) {
    lo = lo.cwiseMin(box.minimum);
    hi = hi.cwiseMax(box.maximum);
  }
  MotionSafetyBox out;
  out.minimum = lo;
  out.maximum = hi;
  out.reference_minimum = lo;
  out.reference_maximum = hi;
  out.rounded = false;
  out.horizontal_radius_m = 0.;
  return out;
}

bool OffboardMissionNode::update_targeted_initial_scan(bool coverage_ok) {
  // A/B switch: the old behavior waits for full coverage before accepting a
  // first leg; the fast path accepts a strictly proved short leg early.
  const bool fast_path = b("first_leg_fast_path_enabled");
  // The certified descent changes the hold but not the map/coverage state.
  // Re-enter the scan at the new hold so the targeted poses and their
  // certificates see a coverage state equivalent to the C baseline.
  if (update_attitude_scan_sweep())
    return true;
  // A pending first-leg handoff owns the transition to EXPLORE. Without this
  // guard the scan continued rotating/waiting while the handoff waited for the
  // strict stop, and the scan deadline could fire first ("holding stable
  // hover for lidar contour").
  if (initial_scan_handoff_)
    return true;
  if (scan_action_active_) {
    if (age(scan_action_started_) < d("motion_attitude_scan_dwell_s"))
      return true;
    scan_action_active_ = false;
    attitude_offset_ = {};
    attitude_scan_active_ = false;
    explore_plan_stamp_ = 0;
    auto fields = object();
    fields["cell_enu_m"] = vector_json(scan_action_cell_, 6);
    event("scan_action_finished", fields);
    return true;
  }
  // Short strict first leg: a 0.5-2 m step inside the confirmed column /
  // observed free with a certified return. This is the Q19 fast path's
  // concrete leg; the handoff still re-proves it from the exact strict HOLD.
  // Prepare the short leg as soon as the executor holds a strict reference;
  // the handoff still waits for the stopped state before dispatch, so this
  // only removes the wait for the scan to settle first.
  if (fast_path && !initial_scan_handoff_ && !scan_action_active_ && position_ &&
      age(short_leg_stamp_) >= 1000000000LL) {
    short_leg_stamp_ = steady_ns();
    const auto hold = motion_->report();
    if (hold.valid && hold.mode == MotionMode::Hold &&
        hold.certificate_kind == MotionCertificateKind::AirborneStrict) {
      const auto domain = motion_domain();
      const auto limits = motion_limits();
      MotionState hold_state = motion_state();
      hold_state.position_enu = hold.sample.position_enu;
      hold_state.velocity_enu = hold.sample.velocity_enu;
      hold_state.yaw_rad = hold.sample.yaw_rad;
      hold_state.yaw_rate_radps = hold.sample.yaw_rate_radps;
      const Vec3 hold_position = hold.sample.position_enu;
      auto candidates = first_leg_candidates(
          hold_position, planning_domain_map(), hold.sample.yaw_rad, 8,
          {.5, 1., 2.}, 1.);
      // Evaluate a bounded set and keep the leg with the shortest total
      // duration. Using the current yaw avoids a long in-place rotation that
      // otherwise dominates a 0.5 m hop (the 37 s budget seen in SITL).
      double best_cost = std::numeric_limits<double>::infinity();
      PlanResult::Approach best_approach;
      bool have_best = false;
      int evaluated = 0;
      for (const auto &candidate : candidates) {
        if (evaluated++ >= 8)
          break;
        const Vec3 delta = candidate.goal - hold_position;
        if (delta.head<2>().norm() < .2)
          continue;
        const double direction_yaw = std::atan2(delta.y(), delta.x());
        if (std::abs(wrap_pi(direction_yaw - hold.sample.yaw_rad)) > .6)
          continue;
        const Path out_path{hold_position, candidate.goal};
        auto outbound = build_motion_plan(domain, hold_state, out_path,
                                          hold.sample.yaw_rad, limits);
        if (!outbound.plan || outbound.plan->legs.empty())
          continue;
        MotionState return_state = hold_state;
        return_state.position_enu = candidate.goal;
        return_state.velocity_enu.setZero();
        const Path return_path{candidate.goal, hold_position};
        auto retreat = build_motion_plan(domain, return_state, return_path,
                                         hold.sample.yaw_rad, limits);
        if (!retreat.plan)
          continue;
        const auto outbox = union_safety_boxes(outbound.plan->safety_boxes);
        const auto retbox = union_safety_boxes(retreat.plan->safety_boxes);
        if (!outbox || !retbox)
          continue;
        const double cost =
            outbound.plan->duration_s + retreat.plan->duration_s;
        if (cost >= best_cost)
          continue;
        best_cost = cost;
        have_best = true;
        best_approach.goal = candidate.goal;
        best_approach.yaw_rad = hold.sample.yaw_rad;
        best_approach.duration_scale = 1.;
        best_approach.outbound_footprint = outbox;
        best_approach.return_footprint = retbox;
        best_approach.first_leg_footprint = outbox;
        best_approach.required_s =
            cost + 2. * d("motion_reaction_time_s") + 5.;
      }
      if (have_best) {
        initial_scan_handoff_ = InitialScanHandoff{
            best_approach, hold_position, hold.sample.yaw_rad, maps_.map_epoch,
            maps_.observation_revision, localization_epoch_, camera_revision_,
            hold.authorization_revision, std::nullopt};
        rotating_ = false;
        hover_since_ = 0;
        stop_motion("short strict first leg ready: settling");
        auto fields = object();
        fields["goal_enu_m"] = vector_json(best_approach.goal, 6);
        fields["required_s"] = number(best_approach.required_s, 6);
        fields["total_s"] = number(best_cost, 6);
        fields["yaw_error_rad"] = number(std::abs(wrap_pi(
            std::atan2(best_approach.goal.y() - hold_position.y(),
                       best_approach.goal.x() - hold_position.x()) -
            hold.sample.yaw_rad)), 6);
        event("initial_short_leg_selected", fields);
        return true;
      }
    }
  }
  // In-motion prediction: update the local prediction snapshot while the scan
  // rotates and while it is stopped, without waiting for a strict HOLD. The
  // first version only reports the local evidence; the failed-cell action
  // selection consumes it in the next step.
  if (position_ && age(scan_prediction_stamp_ns_) >= 1000000000LL) {
    scan_prediction_stamp_ns_ = steady_ns();
    const auto domain = motion_domain();
    if (domain.map) {
      PredictionConfig pc;
      pc.window_m = 6.;
      const auto snapshot = build_prediction_snapshot(
          *domain.map, *position_, pc, maps_.observation_revision);
      auto fields = object();
      fields["map_revision"] = integer(maps_.observation_revision);
      fields["observed_free"] = integer(int64_t(snapshot.observed_free));
      fields["observed_occupied"] = integer(int64_t(snapshot.observed_occupied));
      fields["predicted_cells"] = integer(int64_t(snapshot.cells.size()));
      fields["coverage_fraction"] = number(scan_coverage_.fraction(), 6);
      fields["rotating"] = rotating_;
      event("scan_prediction", fields);
    }
  }
  if (coverage_ok && rotating_) {
    rotating_ = false;
    hover_since_ = 0;
    stop_motion("settle before checking actual exploration departure");
  }
  if (planning_) {
    // Request the certified stop once. Re-issuing it every tick with a fresh
    // measured position bumps the motion generation, so the runtime can never
    // settle and the result always arrives with a stale stopped context.
    if (!motion_brake_requested_)
      stop_motion("holding while the first exploration leg is checked");
    auto result = planner_.take();
    if (!result)
      return true;
    planning_ = false;
    scan_wait_ = result->detail;
    const auto hold = motion_->report();
    // The planner samples the measured pose while the executor holds a
    // reference, so the two differ by the admitted tracking error. Compare
    // within that bound instead of demanding one identical sample; the leg is
    // re-planned and prepared from the exact strict HOLD before dispatch.
    const double anchor_tolerance_m =
        std::max(0., d("motion_tracking_position_tolerance_m"));
    const double anchor_yaw_tolerance_rad = .1;
    const double anchor_offset_m =
        (hold.sample.position_enu - result->source_start).norm();
    const double anchor_yaw_offset = std::abs(
        wrap_pi(hold.sample.yaw_rad - result->configuration.current_yaw_rad));
    // The dispatched leg is gated later by handle_initial_scan_handoff, which
    // waits for motion_stopped() and prepares from the exact strict HOLD. The
    // planner result only has to describe this same hold; requiring its settle
    // flag here rejects results that arrive while the scan is still damping.
    const bool context_stopped = hold.valid &&
        hold.mode == MotionMode::Hold &&
        hold.certificate_kind == MotionCertificateKind::AirborneStrict;
    const bool context_revisions = result->map_epoch == maps_.map_epoch &&
        result->camera_revision == camera_revision_ &&
        result->navigation_domain_revision == navigation_domain_revision_ &&
        result->task_roi_revision == task_roi_revision_;
    const bool context_anchor = anchor_offset_m <= anchor_tolerance_m &&
        anchor_yaw_offset <= anchor_yaw_tolerance_rad;
    const bool context = context_stopped && context_revisions && context_anchor;
    const bool outbound_evidence = result->initial_departure &&
        admission_evidence_still_valid(result->revision,
                                       result->initial_departure->outbound_footprint);
    const bool return_evidence = result->initial_departure &&
        admission_evidence_still_valid(result->revision,
                                       result->initial_departure->return_footprint);
    const bool budget_ok = !result->initial_departure ||
        remaining_flight() >= result->initial_departure->required_s;
    // Coverage is a mapping-progress metric, not a departure gate: a strictly
    // certified short first leg (outbound + stop + retreat) is enough to leave
    // the scan early. This is a deliberate relaxation of the old full-coverage
    // gate; the strict three-proof admission is unchanged.
    if (!initial_scan_handoff_ && context && result->initial_departure &&
        budget_ok && outbound_evidence && return_evidence) {
      initial_scan_handoff_ = InitialScanHandoff{*result->initial_departure, result->source_start,
          hold.sample.yaw_rad, maps_.map_epoch, maps_.observation_revision, localization_epoch_,
          camera_revision_, hold.authorization_revision, std::move(result->frontier)};
      if (rotating_) {
        rotating_ = false;
        hover_since_ = 0;
        stop_motion("first exploration leg ready: settling");
      }
      scan_wait_ = "waiting for exact first exploration leg preflight";
      return true;
    }
    auto fields = object();
    fields["intent"] = "first_leg";
    fields["authorized"] = false;
    fields["coverage_ok"] = coverage_ok;
    fields["context_valid"] = context;
    fields["context_stopped"] = context_stopped;
    fields["context_revisions"] = context_revisions;
    fields["context_anchor"] = context_anchor;
    fields["anchor_offset_m"] = number(anchor_offset_m, 6);
    fields["anchor_yaw_rad"] = number(anchor_yaw_offset, 6);
    fields["plan_latency_s"] = std::max(0.0, (ns() - plan_submitted_ns_) * 1e-9);
    fields["outbound_evidence_valid"] = outbound_evidence;
    fields["return_evidence_valid"] = return_evidence;
    fields["first_leg_budget_ok"] = budget_ok;
    if (result->initial_departure) {
      fields["required_s"] = number(result->initial_departure->required_s, 6);
      fields["remaining_s"] = number(remaining_flight(), 6);
    }
    fields["reason"] = !context ? "admission context changed" :
        !coverage_ok ? "coverage not complete" :
        !result->initial_departure ? (result->detail.empty()
            ? "first leg or certified retreat unavailable" : result->detail) :
        !budget_ok ? "first leg over remaining budget" :
        !outbound_evidence ? "outbound certificate invalidated by map changes" :
        !return_evidence ? "return certificate invalidated by map changes" :
        (result->detail.empty() ? "last-minute admission rejection" : result->detail);
    fields["initial_missing"] = integer(result->observation ? result->observation->missing.size() : 0);
    if (result->observation) {
      auto cells = array();
      for (const auto &key : result->observation->missing) {
        if (cells.size() >= 4096)
          break;
        cells.append(vector_json(center(key, maps_.map.resolution), 3));
      }
      fields["missing_cells"] = cells;
      fields["missing_resolution_m"] = number(maps_.map.resolution, 6);
    }
    fields["predicted_scan_poses"] = integer(result->predicted_scan_poses);
    fields["scan_motion_proofs"] = integer(result->scan_motion_proofs);
    fields["scan_retreat_proofs"] = integer(result->scan_retreat_proofs);
    auto rejections = object();
    for (const auto &[reason, count] : result->admission_rejections)
      rejections[reason] = integer(count);
    fields["admission_rejections"] = rejections;
    if (result->initial_departure)
      add_first_leg_geometry(fields, *result->initial_departure);
    fields["navigation_age_s"] = number(
        admission_input_age_s(motion_state(), ns(), steady_ns()), 6);
    event("initial_scan_intent_checked", fields);
    if (coverage_ok && begin_initial_scan_descent())
      return true;
    if (context && begin_scan_action(*result))
      return true;
    if (context && begin_airborne_observation(*result))
      return true;
    if (coverage_ok && begin_attitude_scan_sweep())
      return true;
    if (!coverage_ok)
      return false;
  }
  // The first leg is checked at every stopped scan heading; full coverage is
  // no longer a prerequisite when the fast path is enabled.
  if ((!fast_path && !coverage_ok) || initial_scan_probe_used_ || rotating_ ||
      !hover_since_ || age(hover_since_) < d("initial_scan_hover_s"))
    return false;
  const auto hold = motion_->report();
  if (!motion_stopped() || !hold.valid || !hold.stopped ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict) {
    scan_wait_ = "waiting for strict HOLD before checking the actual first leg";
    return coverage_ok;
  }
  if (age(explore_plan_stamp_) >= d("explore_min_replan_interval_s")) {
    initial_scan_probe_used_ = true;
    explore_plan_stamp_ = ns();
    stop_motion("holding while the first exploration leg is checked");
    submit_plan(Phase::Explore);
    scan_wait_ = "checking the actual first exploration leg";
  }
  return coverage_ok || planning_;
}

void OffboardMissionNode::reject_initial_scan_handoff(const std::string &reason) {
  auto fields = initial_intent_fields(initial_scan_handoff_->departure, motion_generation_);
  fields["authorized"] = false;
  fields["reason"] = reason;
  fields["navigation_age_s"] = number(
      admission_input_age_s(motion_state(), ns(), steady_ns()), 6);
  const auto rejection_report = motion_->report();
  fields["prepared_handed_over"] = rejection_report.prepared_handed_over;
  fields["prepared_certified_sigma_m"] =
      number(rejection_report.prepared_certified_sigma_m, 6);
  fields["prepared_checked_sigma_m"] =
      number(rejection_report.prepared_checked_sigma_m, 6);
  const auto &preflight_report = motion_->report();
  fields["preflight_anchor_enu_m"] = vector_json(
      initial_scan_handoff_ ? initial_scan_handoff_->anchor : Vec3::Zero(), 6);
  fields["preflight_target_enu_m"] = vector_json(motion_target_, 6);
  fields["preflight_map_revision"] = integer(maps_.observation_revision);
  fields["preflight_admission_start_enu_m"] =
      vector_json(preflight_report.admission_start_enu, 6);
  fields["preflight_admission_goal_enu_m"] =
      vector_json(preflight_report.admission_goal_enu, 6);
  if (preflight_report.admission_blockage) {
    fields["preflight_unknown_cell_count"] =
        integer(int64_t(preflight_report.admission_blockage->unknown_keys.size()));
    auto preflight_cells = array();
    for (const auto &key : preflight_report.admission_blockage->unknown_keys) {
      if (preflight_cells.size() >= 32)
        break;
      preflight_cells.append(vector_json(center(key, maps_.map.resolution), 3));
    }
    fields["preflight_unknown_cells_enu_m"] = preflight_cells;
  }
  fields["preflight_input_generation"] =
      integer(int64_t(preflight_report.admission_input_generation));
  fields["preflight_motion_generation"] = integer(int64_t(motion_generation_));
  event("initial_scan_intent_checked", fields);
  initial_scan_handoff_.reset();
  phase_ = Phase::Scan;
  waypoints_.clear();
  admission_approach_ = false;
  explore_goal_.reset();
  scan_wait_ = reason;
  explore_plan_stamp_ = ns();
  stop_motion(reason);
}

bool OffboardMissionNode::handle_initial_scan_handoff() {
  if (!initial_scan_handoff_)
    return false;
  const auto report = motion_->report();
  const auto &intent = *initial_scan_handoff_;
  // Same admitted tracking bound the planner anchor uses: the executor holds a
  // reference while the planner saw a measurement. Dispatch still re-plans and
  // prepares from the exact strict HOLD.
  const double anchor_tolerance_m =
      std::max(0., d("motion_tracking_position_tolerance_m"));
  constexpr double anchor_yaw_tolerance_rad = .1;
  if (phase_ == Phase::Explore && report.admission_generation &&
      *report.admission_generation == motion_generation_)
    initial_scan_handoff_->dispatched = true;
  if (intent.dispatched)
    return false;
  if (!(age(scan_entered_) < d("initial_scan_timeout_s")) ||
      intent.map_epoch != maps_.map_epoch || intent.localization_epoch != localization_epoch_ ||
      intent.camera_revision != camera_revision_ || intent.authorization_revision != report.authorization_revision ||
      remaining_flight() < intent.departure.required_s ||
      !admission_evidence_still_valid(intent.map_revision, intent.departure.outbound_footprint) ||
      !admission_evidence_still_valid(intent.map_revision, intent.departure.return_footprint) ||
      (report.mode == MotionMode::Hold &&
       ((report.sample.position_enu - intent.anchor).norm() > anchor_tolerance_m ||
        std::abs(wrap_pi(report.sample.yaw_rad - intent.anchor_yaw)) > anchor_yaw_tolerance_rad))) {
    reject_initial_scan_handoff("first exploration leg certificate context changed");
    return true;
  }
  // Only a failure produced for the current input generation may reject the
  // verified departure. A stale UNKNOWN from the previous (longer) target was
  // blocking every retry even though the short leg itself never failed.
  if (motion_permit_ && (motion_target_ - intent.departure.goal).norm() <= 1e-6 &&
      report.admission_input_generation == motion_generation_ &&
      report.mode == MotionMode::Hold &&
      report.reason.rfind("MOTION_PLAN_UNAVAILABLE:", 0) == 0) {
    reject_initial_scan_handoff(report.reason);
    return true;
  }
  if (phase_ != Phase::Scan)
    return false;
  const auto [data_ready, data_reason] = scan_data_ready();
  if (!data_ready || !camera_ready()) {
    reject_initial_scan_handoff(data_ready ? "camera evidence changed" : data_reason);
    return true;
  }
  const auto [stop, reason] = safety_required(intent.departure.goal);
  if (stop) {
    reject_initial_scan_handoff(reason);
    return true;
  }
  if (!motion_stopped())
    return true;
  motion_brake_requested_ = false;
  update_motion_input(intent.departure.goal, intent.departure.yaw_rad, true, "first exploration leg preflight");
  if (!report.valid || !report.stopped || report.mode != MotionMode::Hold ||
      report.certificate_kind != MotionCertificateKind::AirborneStrict ||
      !report.admission_prepared_generation || *report.admission_prepared_generation != motion_generation_)
    return true;

  auto fields = initial_intent_fields(intent.departure, motion_generation_);
  fields["authorized"] = true;
  fields["reason"] = "exact first leg prepared from strict HOLD";
  fields["navigation_age_s"] = number(
      admission_input_age_s(motion_state(), ns(), steady_ns()), 6);
  event("initial_scan_intent_checked", fields);
  fields["coverage_fraction"] = scan_coverage_.fraction();
  fields["accepted_observations"] = integer(scan_accepted_observations_);
  fields["known_grid_cells"] = integer(grid_known_);
  if (takeoff_hover_steady_ns_)
    fields["first_leg_ready_s"] =
        number((steady_ns() - takeoff_hover_steady_ns_) * 1e-9, 6);
  event("initial_scan_complete", fields);
  auto accepted = std::move(*initial_scan_handoff_);
  enter_explore();
  initial_scan_handoff_ = std::move(accepted);
  const auto &departure = initial_scan_handoff_->departure;
  waypoints_ = {departure.goal};
  route_origin_ = initial_scan_handoff_->anchor;
  explore_yaw_ = departure.yaw_rad;
  if (const auto &view = initial_scan_handoff_->viewpoint) {
    explore_goal_ = view->goal_xyz;
    selected_region_id_ = view->selected_region_id;
    set_roi_mode(view->roi_mode);
  }
  admission_approach_ = !explore_goal_ || (*explore_goal_ - departure.goal).norm() > 1e-6;
  publish_path();
  // The scan's settle brake must not suppress the leg we just verified.
  motion_brake_requested_ = false;
  update_motion_input(departure.goal, departure.yaw_rad, true, "verified first exploration leg");
  return true;
}

void OffboardMissionNode::note_airborne_blockage() {
  if (airborne_admission_enabled() && !admission_stay_.started_ns)
    admission_stay_.started_ns = ns();
}

bool OffboardMissionNode::admission_evidence_still_valid(
    int64_t revision, const std::optional<MotionSafetyBox> &footprint) const {
  if (!map_fresh())
    return false;
  if (!footprint || revision == maps_.observation_revision)
    return true;
  Keys changed;
  if (!maps_.changes_since(revision, changed))
    return false;
  const double resolution = maps_.map.resolution;
  for (const auto &cell : changed) {
    if (maps_.map.free.count(cell) && !maps_.map.occupied.count(cell))
      continue;
    const Vec3 p = center(cell, resolution);
    if ((p.array() + resolution / 2. + 1e-9 >= footprint->minimum.array()).all() &&
        (p.array() - resolution / 2. - 1e-9 <= footprint->maximum.array()).all())
      return false;
  }
  return true;
}

bool OffboardMissionNode::begin_initial_scan_descent() {
  if (initial_scan_descent_attempted_)
    return false;
  initial_scan_descent_attempted_ = true;
  const double drop = d("initial_scan_descent_m");
  auto fields = object();
  fields["drop_m"] = number(drop, 6);
  const auto hold = motion_->report();
  if (!(drop > 0.) || !hold.valid || !hold.stopped ||
      hold.mode != MotionMode::Hold ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict) {
    fields["accepted"] = false;
    fields["reason"] = drop > 0. ? "no strict HOLD" : "descent disabled";
    event("initial_scan_certified_descent", fields);
    return false;
  }
  const Vec3 start = hold.sample.position_enu;
  const Vec3 lower = start - Vec3(0., 0., drop);
  const double age = admission_input_age_s(motion_state(), ns(), steady_ns());
  fields["age_s"] = number(age, 6);
  auto plan = build_motion_plan(motion_domain(), motion_state(), {start, lower},
                                hold.sample.yaw_rad, motion_limits(), {}, age);
  if (!plan.plan) {
    fields["accepted"] = false;
    fields["reason"] = plan.reason;
    event("initial_scan_certified_descent", fields);
    return false;
  }
  if (plan.plan->duration_s + d("motion_landing_reserve_s") > remaining_flight()) {
    fields["accepted"] = false;
    fields["reason"] = "insufficient return reserve for descent";
    event("initial_scan_certified_descent", fields);
    return false;
  }
  fields["accepted"] = true;
  fields["duration_s"] = number(plan.plan->duration_s, 6);
  if (!plan.plan->safety_boxes.empty()) {
    MotionSafetyBox box = plan.plan->safety_boxes.front();
    for (const auto &other : plan.plan->safety_boxes) {
      box.minimum = box.minimum.cwiseMin(other.minimum);
      box.maximum = box.maximum.cwiseMax(other.maximum);
    }
    fields["box_min"] = vector_json(box.minimum, 6);
    fields["box_max"] = vector_json(box.maximum, 6);
  }
  event("initial_scan_certified_descent", fields);
  // Execute the descent through an explicit local route/plan, not only by
  // changing the runtime target: the strict executor only follows an accepted
  // plan/generation.
  const Path descent_route{start, lower};
  if (!set_local_route(descent_route, std::max(.05, (lower - start).norm()))) {
    fields["accepted"] = false;
    fields["accepted"] = false;
    fields["reason"] = "descent local route rejected: " + explore_wait_;
    fields["descent_route_rejected"] = true;
    event("initial_scan_certified_descent", fields);
    return false;
  }
  scan_anchor_ = lower;
  // The targeted scan poses are anchored at the original scan anchor. After
  // the certified descent the new hold is the anchor, so update it too;
  // otherwise the lower scan band (and its certified candidates) is lost.
  scan_original_anchor_ = lower;
  ++scan_moves_;
  scan_move_started_ = ns();
  rotating_ = false;
  hover_since_ = 0;
  update_motion_input(lower, hold.sample.yaw_rad, true, "certified initial-scan descent");
  initial_scan_descent_target_ = lower;
  scan_wait_ = "certified initial-scan descent";
  return true;
}

bool OffboardMissionNode::begin_scan_action(PlanResult &result) {
  if (scan_action_active_ || !position_ || !motion_ || !result.observation)
    return false;
  const auto hold = motion_->report();
  if (!hold.valid || !hold.stopped || hold.mode != MotionMode::Hold ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict ||
      !map_fresh())
    return false;
  std::vector<Vec3> cells;
  cells.reserve(std::min<size_t>(result.observation->missing.size(), 64));
  for (const auto &key : result.observation->missing) {
    if (cells.size() >= 64)
      break;
    cells.push_back(center(key, maps_.map.resolution));
  }
  const double max_tilt = d("motion_attitude_scan_max_deg") * pi / 180.;
  const auto action = choose_scan_action(*position_, yaw_, cells, max_tilt, .6);
  if (!action.valid)
    return false;
  attitude_offset_ = {};
  attitude_offset_.roll_rad = action.roll_rad;
  attitude_offset_.pitch_rad = action.pitch_rad;
  attitude_scan_active_ = true;
  scan_action_active_ = true;
  scan_action_started_ = ns();
  scan_action_cell_ = action.cell;
  auto fields = object();
  fields["cell_enu_m"] = vector_json(action.cell, 6);
  fields["pitch_rad"] = number(action.pitch_rad, 6);
  fields["roll_rad"] = number(action.roll_rad, 6);
  fields["yaw_error_rad"] = number(std::abs(wrap_pi(action.yaw_rad - yaw_)), 6);
  fields["missing_cells"] = integer(int64_t(cells.size()));
  event("scan_action_started", fields);
  return true;
}

bool OffboardMissionNode::begin_attitude_scan_sweep() {
  if (attitude_scan_sweep_ || attitude_scan_done_ ||
      !b("motion_attitude_scan_enabled"))
    return false;
  const double step = d("motion_attitude_scan_step_deg") * pi / 180.;
  const double maximum = d("motion_attitude_scan_max_deg") * pi / 180.;
  attitude_scan_offsets_.clear();
  auto append = [&](double amplitude) {
    attitude_scan_offsets_.push_back({amplitude, 0.});
    attitude_scan_offsets_.push_back({-amplitude, 0.});
    attitude_scan_offsets_.push_back({0., amplitude});
    attitude_scan_offsets_.push_back({0., -amplitude});
  };
  double amplitude = step;
  for (; amplitude <= maximum + 1e-9; amplitude += step)
    append(amplitude);
  // Include the requested upper limit even when it is not an exact multiple
  // of the step (e.g. 45 deg with a 10 deg step).
  if (attitude_scan_offsets_.size() < 4) {
    append(maximum);
  } else {
    const double last = attitude_scan_offsets_[attitude_scan_offsets_.size() - 4].roll_rad;
    if (last < maximum - 1e-9)
      append(maximum);
  }
  attitude_scan_index_ = 0;
  attitude_scan_segment_started_ = 0;
  attitude_scan_sweep_ = true;
  // The actual PX4 publisher selects attitude mode from this flag; the old
  // heartbeat() that set it had no caller.
  attitude_scan_active_ = true;
  event("attitude_scan_sweep_started");
  return true;
}

bool OffboardMissionNode::update_attitude_scan_sweep() {
  if (!attitude_scan_sweep_)
    return false;
  auto fields = object();
  fields["index"] = integer(attitude_scan_index_);
  if (!attitude_scan_segment_started_) {
    attitude_offset_ = attitude_scan_offsets_[attitude_scan_index_];
    attitude_scan_segment_started_ = ns();
    fields["roll_rad"] = number(attitude_offset_.roll_rad, 6);
    fields["pitch_rad"] = number(attitude_offset_.pitch_rad, 6);
    event("attitude_scan_segment_started", fields);
    return true;
  }
  if (age(attitude_scan_segment_started_) < d("motion_attitude_scan_dwell_s"))
    return true;
  ++attitude_scan_index_;
  if (attitude_scan_index_ < attitude_scan_offsets_.size()) {
    attitude_offset_ = attitude_scan_offsets_[attitude_scan_index_];
    attitude_scan_segment_started_ = ns();
    fields["roll_rad"] = number(attitude_offset_.roll_rad, 6);
    fields["pitch_rad"] = number(attitude_offset_.pitch_rad, 6);
    event("attitude_scan_segment_started", fields);
    return true;
  }
  attitude_offset_ = {};
  attitude_scan_sweep_ = false;
  attitude_scan_done_ = true;
  attitude_scan_active_ = false;
  event("attitude_scan_sweep_finished");
  explore_plan_stamp_ = 0;
  return true;
}

bool OffboardMissionNode::begin_airborne_observation(PlanResult &result) {
  const bool initial = targeted_initial_scan_enabled();
  if ((!airborne_admission_enabled() && !initial) || !result.observation || !motion_)
    return false;
  note_airborne_blockage();
  const auto hold = motion_->report();
  if (!hold.valid || !hold.stopped || hold.mode != MotionMode::Hold ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict ||
      !motion_stopped() || !map_fresh() ||
      (*position_ - result.source_start).norm() > maps_.map.resolution / 2.)
    return false;
  auto &observation = *result.observation;
  const auto usable = [&](const auto &item) {
    const auto same_pose = [&](const TargetedObservationPose &previous) {
      return (item.pose.position - previous.position).norm() <= maps_.map.resolution / 2. &&
          std::abs(wrap_pi(item.pose.yaw_rad - previous.yaw_rad)) <= .02;
    };
    const bool repeated = initial ?
        std::any_of(initial_scan_attempted_.begin(), initial_scan_attempted_.end(), same_pose) :
        last_admission_scan_pose_ && same_pose(*last_admission_scan_pose_);
    const bool unchanged = (item.pose.position - hold.sample.position_enu).norm() <= 1e-6 &&
        std::abs(wrap_pi(item.pose.yaw_rad - hold.sample.yaw_rad)) <= .02;
    if (repeated || unchanged ||
        !admission_evidence_still_valid(result.revision, item.return_footprint))
      return false;
    if (initial)
      return scan_moves_ < std::min(4, i("initial_scan_max_moves")) &&
          item.required_s <= d("initial_scan_timeout_s") - age(scan_entered_) &&
          item.required_s <= remaining_flight() - config().reserve_s - item.return_s;
    return admission_stay_.can_try(ns(), remaining_flight(), item.return_s,
                                   config().reserve_s, item.required_s);
  };
  auto candidate = observation.candidates.end();
  double best_gain = 0.;
  for (auto item = observation.candidates.begin(); item != observation.candidates.end(); ++item) {
    const double gain = (item->pose.visible_count + .25 * item->pose.potential_count) / item->required_s;
    if (gain > best_gain && usable(*item)) {
      candidate = item;
      best_gain = gain;
    }
  }
  if (candidate == observation.candidates.end())
    return false;

  const size_t selected = size_t(candidate - observation.candidates.begin());
  const Vec3 offset = candidate->pose.position - hold.sample.position_enu;
  const double half_cell = maps_.map.resolution / 2.;
  const std::string action = offset.head<2>().norm() > half_cell ? "lateral" :
      std::abs(offset.z()) > half_cell ? "height" : "yaw";
  airborne_observation_.emplace(ActiveAirborneObservation{
      std::move(observation), selected, 0, latest_depth_observation_id_, maps_.map_epoch,
      localization_epoch_, int64_t(hold.authorization_revision), camera_revision_,
      maps_.observation_revision, maps_.observation_revision, 0, 0, 0, action});
  waypoints_.clear();
  admission_approach_ = false;
  const auto &scan = airborne_observation_->plan.candidates[selected];
  if (initial) {
    ++scan_moves_;
    initial_scan_attempted_.push_back(scan.pose);
    scan_wait_ = "targeted " + airborne_observation_->action + " observation";
    return true;
  }
  last_admission_scan_pose_ = scan.pose;
  auto fields = object();
  fields["initial_missing"] = integer(airborne_observation_->plan.missing.size());
  fields["attempt"] = integer(admission_stay_.attempts + 1);
  fields["goal_enu_m"] = vector_json(scan.pose.position);
  fields["yaw_rad"] = number(scan.pose.yaw_rad, 6);
  fields["return_margin_s"] = number(remaining_flight() - config().reserve_s - scan.return_s, 6);
  event("motion_admission_scan_started", fields);
  return true;
}

bool OffboardMissionNode::begin_airborne_approach(const PlanResult &result) {
  if (!airborne_admission_enabled() || !result.approach || !motion_ || !motion_stopped() ||
      !admission_evidence_still_valid(result.revision, result.approach->return_footprint))
    return false;
  const auto &approach = *result.approach;
  const auto hold = motion_->report();
  if (remaining_flight() < approach.required_s || !hold.valid || !hold.stopped ||
      hold.certificate_kind != MotionCertificateKind::AirborneStrict ||
      (*position_ - result.source_start).norm() > maps_.map.resolution / 2.)
    return false;
  admission_approach_ = set_local_route({*position_, approach.goal}, config().max_local_path_m);
  if (admission_approach_) {
    explore_yaw_ = approach.yaw_rad;
    if (phase_ == Phase::Target)
      inspection_view_.reset();
  }
  return admission_approach_;
}

bool OffboardMissionNode::update_airborne_observation(const MotionUpdate &report) {
  auto &observation = *airborne_observation_;
  const auto &scan = observation.plan.candidates[observation.candidate];
  const bool initial = targeted_initial_scan_enabled();
  const bool expired = initial ? !(age(scan_entered_) < d("initial_scan_timeout_s")) :
      admission_stay_.remaining_s(ns()) <= 0.;
  const auto [stop, reason] = safety_required(scan.pose.position);
  const bool context_valid = !expired && observation.map_epoch == maps_.map_epoch &&
      observation.localization_epoch == localization_epoch_ &&
      observation.camera_revision == camera_revision_ &&
      observation.authorization_revision == int64_t(report.authorization_revision) &&
      admission_evidence_still_valid(observation.return_proof_revision, scan.return_footprint) &&
      remaining_flight() > config().reserve_s + scan.return_s;
  if (context_valid)
    observation.return_proof_revision = maps_.observation_revision;
  const bool rejected = observation.generation && report.mode == MotionMode::Hold &&
      report.reason.rfind("MOTION_PLAN_UNAVAILABLE:", 0) == 0 &&
      (motion_target_ - scan.pose.position).norm() <= 1e-6 &&
      std::abs(wrap_pi(motion_target_yaw_ - scan.pose.yaw_rad)) < .02;
  const bool strict_hold = report.valid && report.stopped && report.mode == MotionMode::Hold &&
      report.certificate_kind == MotionCertificateKind::AirborneStrict;
  if (context_valid && !rejected && !stop && !observation.aborting) {
    if (motion_stopped())
      motion_brake_requested_ = false;
    safety(false, "");
    if (!observation.generation && (!strict_hold || !motion_stopped()))
      return true;
    update_motion_input(scan.pose.position, scan.pose.yaw_rad, true, "targeted observation");
    if (!observation.generation) {
      observation.generation = motion_generation_;
      if (initial) {
        auto fields = object();
        fields["generation"] = integer(observation.generation);
        fields["action"] = observation.action;
        fields["goal_enu_m"] = vector_json(scan.pose.position, 6);
        fields["yaw_rad"] = number(scan.pose.yaw_rad, 6);
        fields["reference_duration_scale"] = number(scan.duration_scale, 6);
        fields["attempt"] = integer(scan_moves_);
        event("initial_scan_targeted_action_started", fields);
      }
    }
    const bool admitted = report.admission_generation &&
        *report.admission_generation == observation.generation;
    if (admitted && report.mode == MotionMode::Tracking && !observation.tracking_sample_ns)
      observation.tracking_sample_ns = report.admission_sample_stamp_ns;
    const bool settled = admitted && strict_hold &&
        motion_stopped() && reached(scan.pose.position, maps_.map.resolution / 2.) &&
        std::abs(wrap_pi(yaw_ - scan.pose.yaw_rad)) <= d("yaw_acceptance_rad");
    if (!settled)
      return true;
    if (!observation.aligned_ns) {
      observation.aligned_ns = ns();
      observation.stop_sample_ns = report.admission_sample_stamp_ns;
    }
  } else {
    observation.aborting = true;
    const std::string abort_reason = expired ? "targeted observation deadline" :
        rejected ? report.reason : reason.empty() ? "targeted observation invalidated" : reason;
    safety(true, abort_reason);
    stop_motion(abort_reason);
    if (!strict_hold || !motion_stopped())
      return true;
  }

  const int64_t now = ns();
  const int64_t dwell = int64_t(d("explore_viewpoint_dwell_s") * 1e9);
  const Vec3 travel = report.admission_goal_enu - report.admission_start_enu;
  const auto match = std::find_if(admission_depth_evidence_.rbegin(), admission_depth_evidence_.rend(),
      [&](const FusedDepthEvidence &frame) {
        if (frame.id <= observation.observation_id || frame.sequence > maps_.committed_status_sequence())
          return false;
        const bool endpoint = frame.sample_ns >= observation.aligned_ns + dwell &&
            (frame.position - scan.pose.position).norm() <= maps_.map.resolution / 2. &&
            std::abs(wrap_pi(frame.yaw_rad - scan.pose.yaw_rad)) <= d("yaw_acceptance_rad");
        const bool in_motion = observation.tracking_sample_ns > 0 &&
            frame.sample_ns >= observation.tracking_sample_ns &&
            frame.sample_ns <= observation.stop_sample_ns;
        if (!in_motion)
          return endpoint && stamp_reason(frame.sample_ns, now, d("initial_scan_max_sensor_age_s"),
                                          d("max_future_stamp_skew_s")).empty();
        const double fraction = travel.squaredNorm() > 1e-12 ?
            std::clamp((frame.position - report.admission_start_enu).dot(travel) / travel.squaredNorm(), 0., 1.) : 0.;
        const Vec3 nearest = report.admission_start_enu + fraction * travel;
        return (frame.position - nearest).norm() <= d("initial_scan_max_position_error_m");
      });
  const bool fresh_observation = !observation.aborting && match != admission_depth_evidence_.rend();
  size_t freed = 0, occupied = 0;
  if (fresh_observation && maps_.observation_revision > observation.start_map_revision) {
    Keys changed;
    if (maps_.changes_since(observation.start_map_revision, changed)) {
      for (const auto &cell : observation.plan.missing) {
        if (!changed.count(cell))
          continue;
        occupied += maps_.map.occupied.count(cell);
        freed += maps_.map.free.count(cell) && !maps_.map.occupied.count(cell);
      }
    }
  }
  if (!observation.aborting && !freed && !occupied &&
      age(observation.aligned_ns) < d("initial_scan_heading_timeout_s") + d("explore_viewpoint_dwell_s"))
    return true;
  if (!initial)
    admission_stay_.record_result(freed > 0 && occupied == 0);
  auto fields = object();
  fields["generation"] = integer(observation.generation);
  fields["action"] = observation.action;
  fields["new_free"] = integer(freed);
  fields["new_occupied"] = integer(occupied);
  fields["attempt"] = integer(initial ? scan_moves_ : admission_stay_.attempts);
  fields["stop_sample_ns"] = integer(observation.stop_sample_ns);
  fields["observation_sample_ns"] = fresh_observation ? integer(match->sample_ns) : JsonValue();
  if (fresh_observation) {
    fields["observation_position_enu_m"] = vector_json(match->position, 6);
    fields["observation_yaw_rad"] = number(match->yaw_rad, 6);
    fields["tilt_rad"] = number(match->tilt_rad, 6);
    if (match->pitch_rad)
      fields["pitch_rad"] = number(*match->pitch_rad, 6);
  }
  fields["reason"] = observation.aborting ? "scan stopped" :
      occupied ? "occupied" : freed ? "new free evidence" : "no usable evidence";
  if (!initial || observation.generation)
    event(initial ? "initial_scan_targeted_action_finished" : "motion_admission_scan_finished", fields);

  if (freed && !occupied) {
    admission_retry_.emplace();
    admission_retry_->blocked_route = std::move(observation.plan.blocked_route);
    admission_retry_->yaw_rad = observation.plan.yaw_rad;
  }
  if (initial) {
    scan_anchor_ = report.sample.position_enu;
    rotating_ = false;
    hover_since_ = 0;
  }
  airborne_observation_.reset();
  explore_plan_stamp_ = target_plan_stamp_ = return_plan_stamp_ = 0;
  return false;
}

bool OffboardMissionNode::finish_airborne_leg(const MotionUpdate &report, const Vec3 &requested) {
  if (waypoints_.empty())
    return false;
  if (!report.valid || !report.stopped || report.mode != MotionMode::Hold ||
      !report.admission_generation || *report.admission_generation != motion_generation_ ||
      (report.sample.position_enu - report.admission_goal_enu).norm() > 1e-6 ||
      !reached(report.admission_goal_enu))
    return false;

  const bool moved = (report.admission_goal_enu - report.admission_start_enu).norm() > 1e-6;
  if (moved && *report.admission_generation != stopped_admission_generation_) {
    stopped_admission_generation_ = *report.admission_generation;
    auto fields = object();
    fields["generation"] = integer(stopped_admission_generation_);
    fields["start_enu_m"] = vector_json(report.admission_start_enu, 6);
    fields["goal_enu_m"] = vector_json(report.admission_goal_enu, 6);
    fields["yaw_rad"] = number(report.sample.yaw_rad, 6);
    fields["stop_sample_ns"] = integer(report.admission_sample_stamp_ns);
    fields["reference_duration_scale"] = number(report.reference_duration_scale, 6);
    if (takeoff_hover_steady_ns_)
      fields["since_takeoff_hover_s"] =
          number((steady_ns() - takeoff_hover_steady_ns_) * 1e-9, 6);
    event("motion_admission_leg_stopped", fields);
    admission_stay_ = {};
    last_admission_scan_pose_.reset();
  }
  if ((report.admission_goal_enu - requested).norm() > 1e-6) {
    ++motion_generation_;
    return false;
  }
  if (initial_scan_handoff_ && initial_scan_handoff_->dispatched)
    initial_scan_handoff_.reset();
  if (admission_approach_ && waypoint_ + 1 == waypoints_.size()) {
    waypoints_.clear();
    admission_approach_ = false;
    inspection_view_.reset();
    return false;
  }
  return true;
}

bool OffboardMissionNode::update_admission_deadline() {
  if (!airborne_admission_enabled() || !admission_stay_.started_ns ||
      admission_stay_.remaining_s(ns()) > 0.)
    return false;
  // One deadline handling per station: after enter_return() the normal return
  // path owns the mission. Without this guard every tick re-emitted the
  // fallback event and re-entered the same branch.
  if (admission_deadline_stay_ns_ != admission_stay_.started_ns) {
    admission_deadline_stay_ns_ = admission_stay_.started_ns;
    admission_deadline_handled_ = false;
  }
  if (admission_deadline_handled_)
    return false;
  admission_deadline_handled_ = true;
  const auto report = motion_->report();
  if (!airborne_observation_ && report.mode == MotionMode::Tracking &&
      report.admission_generation && *report.admission_generation == motion_generation_)
    return false;
  if (!airborne_observation_ && report.valid && report.stopped && report.mode == MotionMode::Hold &&
      report.admission_generation && *report.admission_generation == motion_generation_ &&
      (report.admission_start_enu - report.admission_goal_enu).norm() > 1e-6 &&
      (report.sample.position_enu - report.admission_goal_enu).norm() < 1e-6 &&
      reached(report.admission_goal_enu))
    return false; // Record the completed leg before evaluating any new station.
  if (report.valid && (report.mode == MotionMode::Tracking || report.mode == MotionMode::Braking)) {
    stop_motion("motion admission station deadline; finish the certified stop");
    return true;
  }
  const std::string reason = "motion admission station deadline exhausted";
  auto fields = object();
  fields["reason"] = reason;
  fields["attempts"] = integer(admission_stay_.attempts);
  event("motion_admission_fallback", fields);
  if (phase_ == Phase::Target)
    finish_inspection(reason);
  else if (phase_ == Phase::Explore)
    enter_return(reason);
  else if (return_goal_ && reached(*return_goal_) && motion_stopped() && report.valid &&
           report.mode == MotionMode::Hold &&
           report.certificate_kind == MotionCertificateKind::AirborneStrict) {
    // The normal return dwell and authorization own descent at home.
    airborne_observation_.reset();
    admission_stay_ = {};
    prepare_return();
  } else {
    // A retreat leg in flight owns the return; do not fault while it is being
    // flown or its completion/retry would be pre-empted by the deadline tick.
    if (return_retreat_active_)
      return true;
    if (try_return_retreat())
      return true;
    fault(reason + "; no certified return, configured PX4 takeover required");
  }
  return true;
}
Path OffboardMissionNode::inspection_goals(const Vec3 &target) const {
  if (!position_)
    return {};
  Eigen::Vector2d from = position_->head<2>() - target.head<2>();
  if (from.norm() < 1e-6)
    from = {std::cos(yaw_), std::sin(yaw_)};
  else
    from.normalize();
  double base = std::atan2(from.y(), from.x()), radius = d("target_standoff_m"),
         height = d("inspection_altitude_m");
  int count = std::max(1, i("inspection_orbit_points"));
  Path goals;
  for (int j = 0; j < count; ++j) {
    double angle = base + j * 2 * pi / count;
    goals.emplace_back(target.x() + radius * std::cos(angle),
                       target.y() + radius * std::sin(angle), height);
  }
  return goals;
}
} // namespace powerplant
