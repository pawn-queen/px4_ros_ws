#pragma once

#include "px4_powerplant_mission_cpp/motion.hpp"

namespace powerplant {

// The request is a single executable leg from the issued HOLD reference.
// A shortened leg keeps the original bearing and leaves the remaining route
// to the mission after this leg's measured stop.
template <class Prepare>
MotionPlanResult prepare_airborne_leg(const MotionSafetyDomain &domain,
                                     const MotionState &hold, const Vec3 &goal,
                                     double yaw, const MotionLimits &limits,
                                     double minimum_short_leg_m,
                                     const Cancel &cancel, Prepare &&prepare) {
  const Vec3 displacement = goal - hold.position_enu;
  const double length = displacement.norm();
  const double shortest = minimum_short_leg_m > 0 ?
      std::min(length, minimum_short_leg_m) : length;
  const std::array<double, 3> lengths{length, std::max(shortest, length / 2.), shortest};
  MotionPlanResult rejected;
  for (size_t j = 0; j < lengths.size(); ++j) {
    if (j && lengths[j - 1] - lengths[j] <= 1e-6)
      continue;
    const Vec3 endpoint = j ? Vec3(hold.position_enu + displacement * (lengths[j] / length)) : goal;
    for (const double scale : {1., 1.25}) {
      // A shortened admission candidate is still a short leg: cap its
      // reference speed/acceleration before the proof so PX4 deceleration
      // overshoot stays inside the unchanged tracking certificate.
      auto timing = cap_short_leg_limits(limits, (endpoint - hold.position_enu).norm());
      timing.reference_duration_scale = scale;
      auto candidate = prepare(domain, hold, Path{hold.position_enu, endpoint}, yaw, timing, cancel);
      if (candidate.plan)
        return candidate;
      const bool unknown_only = candidate.blockage && candidate.blockage->unknown_only;
      if (rejected.reason.empty() || unknown_only)
        rejected = std::move(candidate);
    }
  }
  return rejected;
}

struct AirborneRouteTime {
  struct FirstLeg {
    Vec3 goal;
    double yaw_rad, duration_s, duration_scale;
  };
  std::optional<double> duration_s;
  std::optional<MotionPlanBlockage> first_leg_blockage;
  std::optional<FirstLeg> first_leg;
  std::optional<MotionSafetyBox> footprint;
  std::string failure_reason;
  // Union of the first leg's boxes only, for the precheck evidence.
  std::optional<MotionSafetyBox> first_leg_footprint;
};

// First-leg adoption order. A return whose first leg stays over the surveyed
// column is preferred because only there may the certificate align with the
// surveyed column top. A return that leaves the surveyed footprint is still
// admissible when its own certificate covers observed-free map cells, so the
// caller keeps it as a fallback instead of rejecting it outright.
inline bool first_leg_return_preferred(const MotionSafetyDomain &domain,
                                       const AirborneRouteTime &back) {
  return !domain.column || !back.first_leg_footprint ||
      column_horizontally_contains(*domain.column, *back.first_leg_footprint);
}

// A first-leg candidate usually ends on a frontier cell, i.e. directly on the
// known-free boundary. The planner certifies it from the strict HOLD
// reference, while the dispatch preflight starts from the measured pose, which
// differs by the admitted tracking error. Pulling the departure goal back
// along the incoming bearing keeps the re-proved envelope inside the surveyed
// column or observed-free cells instead of spending its margin on unknown air.
inline std::optional<Vec3> first_leg_departure_goal(const Vec3 &start,
                                                    const Vec3 &goal,
                                                    double backoff_m,
                                                    double minimum_leg_m) {
  const Vec3 inbound = goal - start;
  const double length = inbound.norm();
  if (!start.allFinite() || !goal.allFinite() || !std::isfinite(backoff_m) ||
      backoff_m < 0. || !std::isfinite(length) ||
      length <= backoff_m + std::max(0., minimum_leg_m))
    return std::nullopt;
  return Vec3(goal - inbound * (backoff_m / length));
}

// First-leg reverse backup (GLOSSARY): when the first leg starts inside the
// confirmed takeoff column, its return evidence retraces the outbound leg back
// to the start and then joins home inside the same column. The reverse leg
// sweeps the outbound cells again; only its braking tail beyond the start
// (the end cap) is new, and it is proved by the same strict certificate.
// An empty route means the shape does not apply and the caller keeps its
// known-free return search.
inline Path first_leg_reverse_backup(const std::optional<ConfirmedColumn> &column,
                                     const Vec3 &start, const Vec3 &departure,
                                     const Vec3 &home) {
  if (!column || !column->confirmed || !start.allFinite() || !departure.allFinite() ||
      !home.allFinite() || (departure - start).norm() <= 1e-6)
    return {};
  const auto inside = [&](const Vec3 &p) {
    return (p.head<2>() - column->center_enu.head<2>()).norm() <= column->radius_m &&
           p.z() >= column->z_min_m && p.z() <= column->z_max_m;
  };
  if (!inside(start) || !inside(home))
    return {};
  Path route{departure, start};
  if ((home - start).norm() > 1e-6)
    route.push_back(home);
  return route;
}

inline Path compact_airborne_route(const Path &route, const Cancel &cancel = {}) {
  Path compact;
  for (const auto &point : route) {
    check_cancel(cancel);
    if (!point.allFinite())
      return {};
    if (!compact.empty() && (point - compact.back()).norm() <= 1e-6)
      continue;
    if (compact.size() >= 2) {
      const Vec3 a = compact.back() - compact[compact.size() - 2];
      const Vec3 b = point - compact.back();
      if (a.dot(b) > 0. && a.cross(b).norm() <= 1e-9 * a.norm() * b.norm())
        compact.pop_back();
    }
    compact.push_back(point);
  }
  return compact;
}

inline AirborneRouteTime airborne_route_time(
    const MotionSafetyDomain &domain, MotionState hold, const Path &path,
    double initial_yaw, double goal_yaw, bool face_path,
    const MotionLimits &limits, double horizon, double minimum_short_leg_m,
    double settle_s, const Cancel &cancel = {}, double input_age_s = -1.) {
  if (path.empty() || !std::isfinite(horizon) || horizon <= 0.)
    return {};
  const auto compact = compact_airborne_route(path, cancel);
  if (compact.empty())
    return {};
  hold.position_enu = compact.front();
  hold.velocity_enu.setZero();
  hold.yaw_rad = initial_yaw;
  hold.yaw_rate_radps = 0.;
  size_t legs = 0;
  double duration = 0.;
  std::optional<AirborneRouteTime::FirstLeg> first_leg;
  std::optional<MotionSafetyBox> footprint, first_leg_footprint;
  const auto prepare = [input_age_s](const MotionSafetyDomain &d, const MotionState &h,
                                     const Path &p, double yaw, const MotionLimits &l,
                                     const Cancel &c) {
    return build_motion_plan(d, h, p, yaw, l, c, input_age_s);
  };
  const auto include = [&](const MotionPlan &plan) {
    for (const auto &box : plan.safety_boxes) {
      if (!footprint)
        footprint = box;
      else {
        footprint->minimum = footprint->minimum.cwiseMin(box.minimum);
        footprint->maximum = footprint->maximum.cwiseMax(box.maximum);
      }
    }
  };
  for (size_t j = 1; j < compact.size(); ++j) {
    while ((compact[j] - hold.position_enu).norm() > 1e-6) {
      check_cancel(cancel);
      if (++legs > 8192)
        return {};
      const Vec3 delta = compact[j] - hold.position_enu;
      const Vec3 endpoint = hold.position_enu + delta * std::min(1., horizon / delta.norm());
      const double heading = face_path ?
          (delta.head<2>().norm() > 1e-9 ? std::atan2(delta.y(), delta.x()) : hold.yaw_rad) : goal_yaw;
      auto leg = prepare_airborne_leg(domain, hold, endpoint, heading, limits,
                                      minimum_short_leg_m, cancel, prepare);
      if (!leg.plan)
        return {{}, legs == 1 ? std::move(leg.blockage) : std::nullopt,
                first_leg, footprint, std::move(leg.reason), {}};
      include(*leg.plan);
      if (legs == 1) {
        for (const auto &box : leg.plan->safety_boxes) {
          if (!first_leg_footprint)
            first_leg_footprint = box;
          else {
            first_leg_footprint->minimum =
                first_leg_footprint->minimum.cwiseMin(box.minimum);
            first_leg_footprint->maximum =
                first_leg_footprint->maximum.cwiseMax(box.maximum);
          }
        }
      }
      duration += leg.plan->duration_s + settle_s;
      hold.position_enu = leg.plan->route.back();
      hold.yaw_rad = leg.plan->goal_yaw_rad;
      if (legs == 1)
        first_leg = AirborneRouteTime::FirstLeg{hold.position_enu, hold.yaw_rad, duration,
                                                leg.plan->reference_duration_scale};
    }
  }
  if (!legs && !face_path && std::abs(wrap_pi(goal_yaw - initial_yaw)) > 1e-6) {
    auto turn = prepare_airborne_leg(domain, hold, hold.position_enu, goal_yaw,
                                     limits, 0., cancel, prepare);
    if (!turn.plan)
      return {{}, std::move(turn.blockage), {}, {}, std::move(turn.reason), {}};
    include(*turn.plan);
    duration = turn.plan->duration_s + settle_s;
  }
  return {duration, {}, first_leg, footprint, {}, first_leg_footprint};
}

// Certified-time memo (GLOSSARY): within one planning job every other input of
// airborne_route_time is fixed, so an exactly equal route, yaw pair and face
// flag give an equal proof. A key with a non-finite value has no strict
// ordering and bypasses the memo; a proof that throws (cancel) is not stored.
class CertifiedTimeMemo {
public:
  template <class Prove>
  AirborneRouteTime get(const Path &route, double initial_yaw, double goal_yaw,
                        bool face_path, Prove &&prove) {
    std::vector<double> memo_key;
    memo_key.reserve(3 * route.size() + 3);
    for (const auto &point : route)
      memo_key.insert(memo_key.end(), {point.x(), point.y(), point.z()});
    memo_key.insert(memo_key.end(), {initial_yaw, goal_yaw, face_path ? 1. : 0.});
    const bool memoizable = std::all_of(memo_key.begin(), memo_key.end(),
                                        [](double v) { return std::isfinite(v); });
    if (memoizable)
      if (const auto hit = entries_.find(memo_key); hit != entries_.end()) {
        ++hits_;
        return hit->second;
      }
    auto proof = prove();
    if (memoizable)
      entries_.emplace(std::move(memo_key), proof);
    return proof;
  }
  uint64_t hits() const { return hits_; }
  size_t size() const { return entries_.size(); }

private:
  std::map<std::vector<double>, AirborneRouteTime> entries_;
  uint64_t hits_ = 0;
};

}  // namespace powerplant
