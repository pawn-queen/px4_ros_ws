#include "px4_powerplant_mission_cpp/motion.hpp"
#include "px4_powerplant_mission_cpp/airborne_admission.hpp"
#include "px4_powerplant_mission_cpp/motion_runtime.hpp"
#include "px4_powerplant_mission_cpp/targeted_observation.hpp"
#include "px4_powerplant_mission_cpp/prediction_probe.hpp"
#include "px4_powerplant_mission_cpp/scan_action.hpp"
#include "px4_powerplant_mission_cpp/swing_scan.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

using namespace powerplant;

namespace {
constexpr int64_t start_ros = 10000000000LL, start_steady = 20000000000LL;

MotionState state_at(const Vec3 &position = Vec3(0, 0, 2)) {
  MotionState state;
  state.position_enu = position;
  state.sample_stamp_ns = start_ros;
  state.receipt_steady_ns = start_steady;
  state.epoch = 7;
  state.healthy = true;
  return state;
}

std::shared_ptr<PlanningMap> free_map() {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-20, -20, -8}, Key{20, 20, 28}};
  for (int x = -20; x <= 20; ++x)
    for (int y = -20; y <= 20; ++y)
      for (int z = -8; z <= 28; ++z)
        map->free.insert({x, y, z});
  return map;
}

MotionSafetyDomain free_domain() {
  MotionSafetyDomain domain;
  domain.map = free_map();
  domain.map_fresh = true;
  domain.epoch = 11; // Map identity is distinct from localization identity 7.
  domain.revision = 1;
  return domain;
}

void set_time(MotionState &state, double time) {
  state.sample_stamp_ns = start_ros + int64_t(std::llround(time * 1e9));
  state.receipt_steady_ns = start_steady + int64_t(std::llround(time * 1e9));
}

void track_sample(MotionState &state, const MotionSample &sample, double time) {
  state.position_enu = sample.position_enu;
  state.velocity_enu = sample.velocity_enu;
  state.yaw_rad = sample.yaw_rad;
  state.yaw_rate_radps = sample.yaw_rate_radps;
  set_time(state, time);
}

MotionUpdate update_at(MotionExecutor &executor, MotionState &state,
                        const MotionSafetyDomain &domain, double time) {
  set_time(state, time);
  return executor.update(state, domain, state.sample_stamp_ns,
                         state.receipt_steady_ns);
}

MotionPlan make_plan(const MotionSafetyDomain &domain, const MotionState &state,
                     const Vec3 &goal, const MotionLimits &limits = {},
                     double heading = 0) {
  auto result = build_motion_plan(domain, state, {state.position_enu, goal},
                                  heading, limits);
  EXPECT_TRUE(result.plan) << result.reason;
  return result.plan.value_or(MotionPlan{});
}

int64_t monotonic_now() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch()).count();
}

template <class Predicate>
bool eventually(Predicate predicate,
                std::chrono::milliseconds timeout = std::chrono::seconds(1)) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate())
      return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return predicate();
}
} // namespace

TEST(P2MotionCovariance, CorrelatedEllipsoidProjectsToEachAxisAndRoundsUp) {
  auto state = state_at();
  const Vec3 sigma(.0202, .0302, .0102);
  Eigen::Matrix3d correlation;
  correlation << 1, .3, -.2, .3, 1, .1, -.2, .1, 1;
  state.position_covariance_enu_m2 = sigma.asDiagonal() * correlation * sigma.asDiagonal();
  state.linear_velocity_covariance_enu_m2ps2 = state.position_covariance_enu_m2;
  state.position_sigma_m = state.velocity_sigma_mps = .04;
  const Vec3 expected(.021, .031, .011);
  EXPECT_TRUE(motion_position_axis_sigma_m(state).isApprox(expected, 1e-12));
  EXPECT_TRUE(motion_velocity_axis_sigma_mps(state).isApprox(expected, 1e-12));
  // Explicit prepared bounds can enlarge a projection, never shrink it.
  state.position_axis_sigma_bound_m = Vec3(.001, .04, .001);
  EXPECT_TRUE(motion_position_axis_sigma_m(state).isApprox(Vec3(.021, .04, .011), 1e-12));
  state.velocity_axis_sigma_bound_mps = Vec3::Constant(.001);
  EXPECT_TRUE(motion_velocity_axis_sigma_mps(state).isApprox(expected, 1e-12));
  EXPECT_TRUE(state.position_covariance_enu_m2.isApprox(
      sigma.asDiagonal() * correlation * sigma.asDiagonal(), 1e-12));
}

TEST(P2MotionCovariance, MissingInvalidOrInconsistentMatrixKeepsScalarFallback) {
  auto state = state_at();
  state.position_sigma_m = state.velocity_sigma_mps = .0502;
  std::vector<Eigen::Matrix3d> invalid;
  invalid.push_back(Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN()));
  invalid.push_back(Eigen::Matrix3d::Zero());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity() * .0001;
  covariance(2, 2) = -1e-6;
  invalid.push_back(covariance);
  covariance = Eigen::Matrix3d::Identity() * .0001;
  covariance(0, 1) = 1e-5; // Asymmetric.
  invalid.push_back(covariance);
  covariance(1, 0) = covariance(0, 1) = .0002; // Symmetric, not PSD.
  invalid.push_back(covariance);
  covariance.setIdentity();
  covariance *= .003; // PSD, but larger than the trusted scalar upper bound.
  invalid.push_back(covariance);
  for (const auto &matrix : invalid) {
    state.position_covariance_enu_m2 = matrix;
    state.linear_velocity_covariance_enu_m2ps2 = matrix;
    // Even an explicit smaller certificate bound cannot bypass fallback.
    state.position_axis_sigma_bound_m = Vec3::Constant(.001);
    state.velocity_axis_sigma_bound_mps = Vec3::Constant(.001);
    EXPECT_TRUE(motion_position_axis_sigma_m(state).isApprox(Vec3::Constant(.051), 1e-12));
    EXPECT_TRUE(motion_velocity_axis_sigma_mps(state).isApprox(Vec3::Constant(.051), 1e-12));
  }
  // Scalar binning must not silently rehabilitate an inconsistent matrix and
  // shrink the fallback used by an already prepared certificate.
  state.position_covariance_enu_m2 = Vec3(.00255, .0001, .0001).asDiagonal();
  state.position_axis_sigma_bound_m = motion_position_axis_sigma_m(state);
  state.position_sigma_m = .051;
  EXPECT_TRUE(motion_position_axis_sigma_m(state).isApprox(Vec3::Constant(.051), 1e-12));
}

TEST(P2MotionCovariance, FullDirectionalEvidenceCanCertifyGroundHoldWithoutExpandingColumn) {
  auto state = state_at(Vec3::Zero());
  state.position_sigma_m = .05;
  state.velocity_sigma_mps = .06;
  state.position_covariance_enu_m2 = Vec3(.0025, .0025, .0001).asDiagonal();
  state.linear_velocity_covariance_enu_m2ps2 = Vec3(.0036, .0036, .0001).asDiagonal();
  MotionLimits limits;
  limits.tracking_position_tolerance_m = .03;
  limits.body_radius_m = .5;
  limits.body_z_min_m = -.06;
  limits.body_z_max_m = .5;
  MotionSafetyDomain domain;
  domain.column = ConfirmedColumn{Vec3::Zero(), 1.5, -.35, 4.2, true};
  MotionExecutor executor;
  executor.reset(state, limits);
  const auto directional = update_at(executor, state, domain, .02);
  ASSERT_TRUE(directional.valid) << directional.reason;
  ASSERT_TRUE(directional.stopping_envelope);
  EXPECT_GT(directional.stopping_envelope->minimum.z(), -.35);
  // Same scalar bounds without directional evidence must stay conservative.
  state.position_covariance_enu_m2.setConstant(std::numeric_limits<double>::quiet_NaN());
  state.linear_velocity_covariance_enu_m2ps2.setConstant(std::numeric_limits<double>::quiet_NaN());
  executor.reset(state, limits);
  const auto fallback = update_at(executor, state, domain, .04);
  EXPECT_FALSE(fallback.valid);
  EXPECT_EQ(fallback.mode, MotionMode::Hold);
  EXPECT_NE(fallback.reason.find("MOTION_WAITING_FOR_SAFE_HOLD"), std::string::npos);
  EXPECT_DOUBLE_EQ(domain.column->z_min_m, -.35);
}

TEST(P2MotionCovariance, PositionAndVelocityErrorsRespectNarrowAxisEvenIfNormGateAllowsThem) {
  const auto domain = free_domain();
  MotionLimits limits;
  limits.tracking_position_tolerance_m = .03;
  limits.tracking_velocity_tolerance_mps = .04;
  for (bool position_error : {true, false}) {
    auto state = state_at();
    state.position_sigma_m = state.velocity_sigma_mps = .2;
    state.position_covariance_enu_m2 = Vec3(.04, .0001, .0001).asDiagonal();
    state.linear_velocity_covariance_enu_m2ps2 = state.position_covariance_enu_m2;
    MotionExecutor executor;
    executor.reset(state, limits);
    ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
    if (position_error)
      state.position_enu.z() += .1;
    else
      state.velocity_enu.z() = .1;
    ASSERT_LT(.1, limits.tracking_position_tolerance_m +
                        limits.sigma_multiplier * state.position_sigma_m);
    ASSERT_LT(.1, limits.tracking_velocity_tolerance_mps +
                        limits.sigma_multiplier * state.velocity_sigma_mps);
    const auto rejected = update_at(executor, state, domain, .04);
    EXPECT_FALSE(rejected.valid);
    EXPECT_EQ(rejected.reason, "MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE");
  }
}

TEST(P2Motion, StaleMapCannotCreateTheFirstHoldCertificate) {
  auto domain = free_domain();
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state);
  domain.map_fresh = false;
  const auto waiting = update_at(executor, state, domain, 0);
  EXPECT_FALSE(waiting.valid);
  EXPECT_EQ(waiting.mode, MotionMode::Hold);
  EXPECT_FALSE(waiting.stopping_envelope);
  domain.map_fresh = true;
  const auto certified = update_at(executor, state, domain, .05);
  ASSERT_TRUE(certified.valid);
  EXPECT_TRUE(certified.reason.empty());
  domain.map_fresh = false;
  const auto maintained = update_at(executor, state, domain, .10);
  EXPECT_TRUE(maintained.valid);
  EXPECT_TRUE(maintained.stopped);
  EXPECT_FALSE(maintained.stop_margin_lower_bound_m);
}

// Fore-aft swing scan (GLOSSARY): the HOLD reference follows the certified
// swing, so the ordinary tracking certificate bounds the error against the
// swing and not against a static hover (stage4-r4).
TEST(P2Motion, SwingScanHoldReferenceFollowsTheCertifiedSwing) {
  const auto domain = free_domain();
  MotionLimits limits;
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(update_at(executor, state, domain, 0.).valid);
  SwingScanRun run;
  const auto spec = swing_scan_spec_for_tilt(state.position_enu, Vec3::UnitX(), 0.,
                                             10. * pi / 180., 2., 3., .35);
  ASSERT_TRUE(spec);
  run.spec = *spec;
  run.started_steady_ns = state.receipt_steady_ns;
  double peak_acceleration = 0.;
  for (int i = 1; i <= 60; ++i) {
    const double t = run.spec.duration_s * i / 60.;
    const auto ref = swing_scan_reference(run.spec, t);
    MotionSample sample;
    sample.position_enu = ref.position_enu;
    sample.velocity_enu = ref.velocity_enu;
    sample.yaw_rad = run.spec.yaw_rad;
    track_sample(state, sample, t);
    const auto live = executor.update(state, domain, state.sample_stamp_ns,
                                      state.receipt_steady_ns, &run);
    ASSERT_TRUE(live.valid) << live.reason << " t=" << t;
    EXPECT_NEAR(live.sample.position_enu.x(), ref.position_enu.x(), 1e-6);
    EXPECT_NEAR(live.sample.velocity_enu.x(), ref.velocity_enu.x(), 1e-6);
    peak_acceleration = std::max(peak_acceleration, std::abs(ref.acceleration_enu.x()));
  }
  EXPECT_GT(peak_acceleration, 1.5); // A certified tilt, not a millimetre wobble.
  // The swing's own certified tracking bounds accept the lag SITL measured
  // (stage4-r11: 0.31 m/s velocity error on a ~0.42 m/s reference), while the
  // strict hover certificate would reject the same state.
  run.position_tolerance_m = .3;
  run.velocity_tolerance_mps = .7;
  const double lagged_t = run.spec.duration_s + .02;
  const auto lagged_ref = swing_scan_reference(run.spec, lagged_t);
  MotionSample lagged;
  lagged.position_enu = lagged_ref.position_enu;
  lagged.position_enu.y() += .08;
  lagged.velocity_enu = lagged_ref.velocity_enu;
  lagged.velocity_enu.y() += .31;
  track_sample(state, lagged, lagged_t);
  const auto within_bounds = executor.update(state, domain, state.sample_stamp_ns,
                                             state.receipt_steady_ns, &run);
  EXPECT_TRUE(within_bounds.valid) << within_bounds.reason;
  // Without the swing the static HOLD reference is restored.
  run.position_tolerance_m = 0.;
  run.velocity_tolerance_mps = 0.;
  MotionSample anchor_sample;
  anchor_sample.position_enu = run.spec.anchor_enu;
  track_sample(state, anchor_sample, run.spec.duration_s + .05);
  const auto restored = update_at(executor, state, domain, run.spec.duration_s + .1);
  EXPECT_TRUE(restored.valid) << restored.reason;
  EXPECT_NEAR(restored.sample.position_enu.x(), run.spec.anchor_enu.x(), 1e-9);
}

TEST(P2Motion, QuinticHasBoundedDerivativesAndRestAtEveryCorner) {
  auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  auto obstacle = std::make_shared<PlanningMap>(*domain.map);
  obstacle->occupied.insert(key(Vec3(1, 1, 2), obstacle->resolution));
  domain.map = obstacle;
  const Path route{state.position_enu, Vec3(2, 0, 2), Vec3(2, 2, 2)};
  auto built = build_motion_plan(domain, state, route, .8, limits);
  ASSERT_TRUE(built.plan) << built.reason;
  const auto &plan = *built.plan;
  ASSERT_EQ(plan.legs.size(), 2u);
  EXPECT_NEAR(plan.duration_s, motion_path_time_s(plan.route, state.yaw_rad, .8, limits), 1e-12);
  for (const auto &leg : plan.legs) {
    MotionPlan one;
    one.legs.push_back(leg);
    for (int i = 0; i <= 1000; ++i) {
      const auto sample = sample_motion_plan(one, leg.duration_s * i / 1000);
      EXPECT_LE(sample.velocity_enu.head<2>().norm(), limits.max_horizontal_velocity_mps + 1e-10);
      EXPECT_LE(std::abs(sample.velocity_enu.z()), limits.max_vertical_velocity_mps + 1e-10);
      EXPECT_LE(sample.acceleration_enu.head<2>().norm(), limits.max_horizontal_acceleration_mps2 + 1e-10);
      EXPECT_LE(std::abs(sample.acceleration_enu.z()), limits.max_vertical_acceleration_mps2 + 1e-10);
      EXPECT_LE(std::abs(sample.yaw_rate_radps), limits.max_yaw_rate_radps + 1e-10);
    }
    const auto first = sample_motion_plan(one, 0);
    const auto last = sample_motion_plan(one, leg.duration_s);
    EXPECT_NEAR(first.velocity_enu.norm(), 0, 1e-12);
    EXPECT_NEAR(first.acceleration_enu.norm(), 0, 1e-12);
    EXPECT_NEAR(last.velocity_enu.norm(), 0, 1e-12);
    EXPECT_NEAR(last.acceleration_enu.norm(), 0, 1e-12);
    EXPECT_NEAR((last.position_enu - leg.goal).norm(), 0, 1e-12);
  }
}

TEST(P2Motion, ClosedCollisionEnvelopeRejectsUnknownFaceTouchAndOccupiedColumn) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-10, -10, -10}, Key{10, 10, 10}};
  map->free.insert({1, 0, 0});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  std::string reason;
  EXPECT_FALSE(motion_box_is_authorized(domain, {Vec3(.25, .1, .1), Vec3(.25, .2, .2)}, 100, &reason));
  EXPECT_EQ(reason, "UNKNOWN_MOTION_ENVELOPE");
  ConfirmedColumn column;
  column.center_enu = Vec3::Zero();
  column.radius_m = 2;
  column.z_min_m = -1;
  column.z_max_m = 2;
  column.confirmed = true;
  domain.column = column;
  EXPECT_TRUE(motion_box_is_authorized(domain, {Vec3(.25, .1, .1), Vec3(.25, .2, .2)}, 100));
  map->occupied.insert({0, 0, 0});
  EXPECT_FALSE(motion_box_is_authorized(domain, {Vec3(.25, .1, .1), Vec3(.25, .2, .2)}, 100, &reason));
  EXPECT_EQ(reason, "OCCUPIED_MOTION_ENVELOPE");
}

TEST(P2Motion, ColumnHorizontalContainmentCoversAxisAndRoundedEnvelopes) {
  const ConfirmedColumn column{Vec3(1., 2., 0.), 2., -1., 3., true};
  MotionSafetyBox axis{Vec3(1.5, 1.5, 0.), Vec3(2.8, 2.5, 1.)};
  EXPECT_TRUE(column_horizontally_contains(column, axis));
  // Height is not part of this test: only the surveyed column footprint is.
  axis.maximum.z() = 100.;
  EXPECT_TRUE(column_horizontally_contains(column, axis));
  axis.maximum.x() = 3.1;
  EXPECT_FALSE(column_horizontally_contains(column, axis));

  MotionSafetyBox rounded{Vec3(-10., -10., 0.), Vec3(10., 10., 1.)};
  rounded.rounded = true;
  rounded.reference_minimum = Vec3(1.5, 1.5, 0.);
  rounded.reference_maximum = Vec3(2.8, 2.5, 1.);
  rounded.horizontal_radius_m = .1;
  EXPECT_TRUE(column_horizontally_contains(column, rounded));
  rounded.horizontal_radius_m = .49;
  EXPECT_FALSE(column_horizontally_contains(column, rounded));

  auto unconfirmed = column;
  unconfirmed.confirmed = false;
  EXPECT_FALSE(column_horizontally_contains(unconfirmed, axis));
}

TEST(P2Motion, FirstLegColumnTopAlignmentOnlyOverTheSurveyedColumn) {
  // Free cells stop at 1.75 m, so the band just above the column top is
  // unknown outside the surveyed footprint.
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-12, -12, -4}, Key{12, 12, 12}};
  for (int x = -12; x <= 12; ++x)
    for (int y = -12; y <= 12; ++y)
      for (int z = -4; z <= 6; ++z)
        map->free.insert({x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.column = ConfirmedColumn{Vec3::Zero(), 1.2, -1., 1.9, true};
  const auto state = state_at(Vec3(0., 0., 1.5));
  MotionLimits limits;

  // Inside the column the first-leg certificate aligns with the surveyed top.
  const auto inside = build_motion_plan(domain, state,
                                        {state.position_enu, Vec3(0., 0., 1.6)}, 0., limits);
  ASSERT_TRUE(inside.plan) << inside.reason;
  for (const auto &box : inside.plan->safety_boxes)
    EXPECT_LE(box.maximum.z(), 1.9 + 1e-9);

  // A first leg that reaches outside the column may not discard that band.
  const auto outside = build_motion_plan(domain, state,
                                         {state.position_enu, Vec3(2.6, 0., 1.5)}, 0., limits);
  EXPECT_FALSE(outside.plan);
  EXPECT_EQ(outside.reason, "UNKNOWN_MOTION_ENVELOPE");

  // The same applies when only the envelope, not the goal, leaves the column.
  const auto straddle = build_motion_plan(domain, state,
                                          {state.position_enu, Vec3(1., 0., 1.5)}, 0., limits);
  EXPECT_FALSE(straddle.plan);
  EXPECT_EQ(straddle.reason, "UNKNOWN_MOTION_ENVELOPE");
}

TEST(P2Motion, FirstLegReturnPreferenceRequiresSurveyedColumnFirstLeg) {
  const ConfirmedColumn column{Vec3::Zero(), 2., -1., 3., true};
  const auto box = [](double x) {
    return MotionSafetyBox{Vec3(x - .2, -.2, 1.), Vec3(x + .2, .2, 1.4)};
  };
  AirborneRouteTime back;
  back.duration_s = 1.;
  back.first_leg_footprint = box(0.);
  MotionSafetyDomain domain;
  domain.column = column;
  EXPECT_TRUE(first_leg_return_preferred(domain, back));

  // Envelope reaching past the surveyed footprint loses the preference and is
  // only adopted as the fallback certificate.
  back.first_leg_footprint = box(2.5);
  EXPECT_FALSE(first_leg_return_preferred(domain, back));

  // Without a surveyed column the choice is decided by the map certificate.
  domain.column.reset();
  EXPECT_TRUE(first_leg_return_preferred(domain, back));
  EXPECT_TRUE(first_leg_return_preferred(MotionSafetyDomain{}, AirborneRouteTime{}));
}

TEST(P2Motion, FirstLegDepartureGoalBacksOffTheBoundaryBearing) {
  const Vec3 start(0., 0., 5.), goal(2., 0., 5.);
  const auto backed = first_leg_departure_goal(start, goal, .3, .1);
  ASSERT_TRUE(backed);
  EXPECT_TRUE(backed->isApprox(Vec3(1.7, 0., 5.), 1e-12));
  // The incoming bearing is preserved, not the world axes.
  const auto diagonal = first_leg_departure_goal(start, Vec3(3., 4., 5.), .5, .1);
  ASSERT_TRUE(diagonal);
  EXPECT_TRUE(diagonal->isApprox(Vec3(2.7, 3.6, 5.), 1e-12));
  // A leg that cannot keep a useful remainder is not a candidate.
  EXPECT_FALSE(first_leg_departure_goal(start, Vec3(.3, 0., 5.), .3, .1));
  EXPECT_FALSE(first_leg_departure_goal(start, start, .3, .1));
  EXPECT_FALSE(first_leg_departure_goal(start, goal, -1., .1));
}

TEST(P2Motion, FirstLegReverseBackupRetracesTheLegInsideTheColumn) {
  const ConfirmedColumn column{Vec3(2., 0., 0.), 2.2, -1., 7., true};
  const Vec3 start(0., 0., 4.), departure(3., 0., 4.), home(0., 0., 5.);
  const auto route = first_leg_reverse_backup(column, start, departure, home);
  ASSERT_EQ(route.size(), 3u);
  EXPECT_EQ(route[0], departure);
  EXPECT_EQ(route[1], start);
  EXPECT_EQ(route[2], home);
  // Home at the start: the backup ends with the reversed leg.
  EXPECT_EQ(first_leg_reverse_backup(column, start, departure, start).size(), 2u);
  // Without a confirmed column, or when the start or home is outside it, the
  // shape does not apply and the caller keeps its known-free return search.
  EXPECT_TRUE(first_leg_reverse_backup(std::nullopt, start, departure, home).empty());
  auto unconfirmed = column;
  unconfirmed.confirmed = false;
  EXPECT_TRUE(first_leg_reverse_backup(unconfirmed, start, departure, home).empty());
  EXPECT_TRUE(first_leg_reverse_backup(column, Vec3(-.5, 0., 4.), departure, home).empty());
  EXPECT_TRUE(first_leg_reverse_backup(column, start, departure, Vec3(0., 0., 8.)).empty());
  EXPECT_TRUE(first_leg_reverse_backup(column, start, start, home).empty());
  EXPECT_TRUE(first_leg_reverse_backup(column, start, Vec3(NAN, 0., 4.), home).empty());
}

namespace {
// The outbound first leg starts inside the column and leaves it; the reverse
// backup returns over the same sweep, brakes past the start (the end cap,
// inside the column) and climbs to home inside the column. The radius matches
// the SITL takeoff-region radius (3.0 m) so the column covers the braking tail
// behind the start.
struct ReverseBackupCase {
  ConfirmedColumn column{Vec3(0., 0., 0.), 3.0, -1., 7., true};
  Vec3 start{0., 0., 4.}, departure{2.5, 0., 4.}, home{0., 0., 5.};
  MotionLimits limits;
  ReverseBackupCase() { limits.robust_airborne_admission = true; }
  AirborneRouteTime outbound(const MotionSafetyDomain &domain) const {
    return airborne_route_time(domain, state_at(start), {start, departure}, 0., 0.,
                               false, limits, 4., .5, .2);
  }
  AirborneRouteTime reverse(const MotionSafetyDomain &domain) const {
    return airborne_route_time(domain, state_at(departure),
                               first_leg_reverse_backup(column, start, departure, home),
                               0., 0., true, limits, 4., .5, .2);
  }
};
}  // namespace

TEST(P2MotionAdmission, FirstLegReverseBackupStaysInTheOutboundSweepAndColumn) {
  ReverseBackupCase c;
  auto domain = free_domain();
  domain.column = c.column;
  const auto out = c.outbound(domain);
  const auto back = c.reverse(domain);
  ASSERT_TRUE(out.duration_s && out.footprint) << out.failure_reason;
  ASSERT_TRUE(back.duration_s && back.footprint) << back.failure_reason;
  // Consistency: away from the start, the reverse sweep stays inside the
  // outbound sweep; the only new volume is the end cap at the start, which
  // lies at the column, and the climb to home, which lies inside it.
  const auto &o = *out.footprint, &r = *back.footprint;
  EXPECT_LE(r.maximum.x(), o.maximum.x() + 1e-9);
  EXPECT_GE(r.minimum.y(), o.minimum.y() - 1e-9);
  EXPECT_LE(r.maximum.y(), o.maximum.y() + 1e-9);
  EXPECT_GE(r.minimum.z(), o.minimum.z() - 1e-9);
  // Remove every map cell the outbound sweep does not touch: the column alone
  // must carry the reverse backup's new volume.
  auto sweep_only = std::make_shared<PlanningMap>(*domain.map);
  const double res = sweep_only->resolution;
  for (auto cell = sweep_only->free.begin(); cell != sweep_only->free.end();) {
    const Vec3 lo = Vec3(double((*cell)[0]), double((*cell)[1]), double((*cell)[2])) * res;
    const Vec3 hi = lo + Vec3::Constant(res);
    const bool touched = (hi.array() > o.minimum.array()).all() &&
                         (lo.array() < o.maximum.array()).all();
    cell = touched ? std::next(cell) : sweep_only->free.erase(cell);
  }
  domain.map = sweep_only;
  ASSERT_TRUE(c.outbound(domain).duration_s);
  const auto column_only = c.reverse(domain);
  EXPECT_TRUE(column_only.duration_s) << column_only.failure_reason;
}

TEST(P2MotionAdmission, FirstLegReverseBackupEndCapUnknownOrOccupiedIsRejected) {
  ReverseBackupCase c;
  auto domain = free_domain();
  // Without the column, the end cap behind the start must be observed. Find
  // the cells only the reverse backup touches: past the outbound sweep, behind
  // the start.
  const auto out = c.outbound(domain);
  const auto back = c.reverse(domain);
  ASSERT_TRUE(out.footprint && back.footprint);
  const double res = domain.map->resolution;
  Keys end_cap;
  for (const auto &cell : domain.map->free) {
    const Vec3 lo = Vec3(double(cell[0]), double(cell[1]), double(cell[2])) * res;
    const Vec3 hi = lo + Vec3::Constant(res);
    const auto touches = [&](const MotionSafetyBox &b) {
      return (hi.array() > b.minimum.array()).all() && (lo.array() < b.maximum.array()).all();
    };
    if (touches(*back.footprint) && !touches(*out.footprint) && hi.x() <= c.start.x())
      end_cap.insert(cell);
  }
  // The climb to home extends the footprint upward; the end cap must still
  // include cells behind the start, at flight height.
  ASSERT_FALSE(end_cap.empty());
  // A whole-layer probe keeps the test independent of hull corners: unknown
  // behind the outbound sweep at every height the reverse covers.
  const double behind = out.footprint->minimum.x();
  const auto mutate = [&](bool occupied) {
    auto map = std::make_shared<PlanningMap>(*domain.map);
    for (auto cell = map->free.begin(); cell != map->free.end();) {
      const double hi_x = (double((*cell)[0]) + 1.) * res;
      if (hi_x <= behind + 1e-9) {
        if (occupied)
          map->occupied.insert(*cell);
        cell = map->free.erase(cell);
      } else {
        ++cell;
      }
    }
    auto d = domain;
    d.map = map;
    return d;
  };
  for (const bool occupied : {false, true}) {
    SCOPED_TRACE(occupied ? "occupied" : "unknown");
    const auto d = mutate(occupied);
    // The outbound leg never touches those cells and still proves.
    ASSERT_TRUE(c.outbound(d).duration_s);
    const auto rejected = c.reverse(d);
    EXPECT_FALSE(rejected.duration_s);
    EXPECT_EQ(rejected.failure_reason,
              occupied ? "OCCUPIED_MOTION_ENVELOPE" : "UNKNOWN_MOTION_ENVELOPE");
  }
}

TEST(P2MotionAdmission, CorridorNominallyClearCanLackTheAdmittedStoppingEnvelope) {
  auto domain = free_domain();
  auto corridor = std::make_shared<PlanningMap>(*domain.map);
  for (auto cell = corridor->free.begin(); cell != corridor->free.end();) {
    if ((*cell)[1] < -3 || (*cell)[1] > 2)
      cell = corridor->free.erase(cell);
    else
      ++cell;
  }
  domain.map = corridor;
  const auto state = state_at(Vec3(0., .07, 2.));
  const Path path{state.position_enu, Vec3(1., .07, 2.)};
  MotionLimits limits;
  limits.max_state_age_s = .12;
  limits.tracking_velocity_tolerance_mps = .03;
  const auto nominal = build_motion_plan(domain, state, path, 0., limits);
  ASSERT_TRUE(nominal.plan) << nominal.reason;

  limits.robust_airborne_admission = true;
  const auto rejected = build_motion_plan(domain, state, path, 0., limits);
  EXPECT_FALSE(rejected.plan);
  EXPECT_EQ(rejected.reason, "UNKNOWN_MOTION_ENVELOPE");
  ASSERT_TRUE(rejected.blockage);
  EXPECT_TRUE(rejected.blockage->complete);
  EXPECT_TRUE(rejected.blockage->unknown_only);
  EXPECT_FALSE(rejected.blockage->unknown_keys.empty());
  EXPECT_TRUE(std::is_sorted(rejected.blockage->unknown_keys.begin(),
                             rejected.blockage->unknown_keys.end()));
  // Every reported unknown cell carries exactly one provenance source, and
  // the failing envelope is retained for diagnostics.
  Keys provenance;
  for (const auto *list : {&rejected.blockage->nominal_unknown_keys,
                           &rejected.blockage->stop_unknown_keys,
                           &rejected.blockage->margin_unknown_keys})
    for (const auto &key : *list)
      provenance.insert(key);
  EXPECT_EQ(provenance.size(), rejected.blockage->unknown_keys.size());
  for (const auto &key : rejected.blockage->unknown_keys)
    EXPECT_TRUE(provenance.count(key));
  EXPECT_TRUE(rejected.blockage->envelope.minimum.allFinite());
  EXPECT_TRUE(rejected.blockage->envelope.maximum.allFinite());
  auto ranking = limits;
  ranking.collect_admission_blockage = false;
  const auto ranked = build_motion_plan(domain, state, path, 0., ranking);
  EXPECT_FALSE(ranked.plan);
  EXPECT_EQ(ranked.reason, "UNKNOWN_MOTION_ENVELOPE");
  EXPECT_FALSE(ranked.blockage);

  auto obstructed = std::make_shared<PlanningMap>(*corridor);
  obstructed->occupied.insert({1, 0, 8}); // A later key than the first unknown.
  domain.map = obstructed;
  const auto mixed = build_motion_plan(domain, state, path, 0., limits);
  EXPECT_FALSE(mixed.plan);
  EXPECT_EQ(mixed.reason, "OCCUPIED_MOTION_ENVELOPE");
  ASSERT_TRUE(mixed.blockage);
  EXPECT_FALSE(mixed.blockage->unknown_only);

  domain.map = corridor;
  domain.map_fresh = false;
  const auto stale = build_motion_plan(domain, state, path, 0., limits);
  EXPECT_FALSE(stale.plan);
  EXPECT_EQ(stale.reason, "MOTION_MAP_STALE");
  ASSERT_TRUE(stale.blockage);
  EXPECT_FALSE(stale.blockage->unknown_only);

  domain.map_fresh = true;
  limits.max_check_voxels = 1;
  const auto exhausted = build_motion_plan(domain, state, path, 0., limits);
  EXPECT_FALSE(exhausted.plan);
  EXPECT_EQ(exhausted.reason, "MOTION_CHECK_BUDGET_EXCEEDED");
  ASSERT_TRUE(exhausted.blockage);
  EXPECT_FALSE(exhausted.blockage->complete);
  EXPECT_FALSE(exhausted.blockage->unknown_only);
}

TEST(P2MotionAdmission, IntervalProofContainsLiveDelayedMeasurementsThroughHold) {
  auto domain = free_domain();
  const auto initial = state_at();
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  limits.max_state_age_s = .12;
  const auto plan = make_plan(domain, initial, Vec3(.75, 0., 2.), limits);
  ASSERT_EQ(plan.safety_boxes.size(), 17u);
  ASSERT_TRUE(plan.robust_airborne_admission);

  MotionExecutor executor;
  executor.reset(initial, limits);
  std::string reason;
  EXPECT_FALSE(executor.accept(plan, initial, domain, limits, start_ros,
                               start_steady, &reason));
  EXPECT_EQ(reason, "MOTION_REQUIRES_STOPPED_START");
  ASSERT_TRUE(executor.update(initial, domain, start_ros, start_steady).stopped);
  ASSERT_TRUE(executor.accept(plan, initial, domain, limits, start_ros,
                              start_steady, &reason)) << reason;
  for (double now = .02; now < plan.duration_s + .32; now += .02) {
    auto measured = initial;
    const double sample_time = std::max(0., now - .09);
    track_sample(measured, sample_motion_plan(plan, sample_time), sample_time);
    measured.position_enu.y() += .07;
    measured.velocity_enu.y() -= .03;
    const int64_t nanos = int64_t(std::llround(now * 1e9));
    const auto live = executor.update(measured, domain, start_ros + nanos,
                                      start_steady + nanos);
    ASSERT_TRUE(live.valid) << now << ' ' << live.reason;
    ASSERT_TRUE(live.stopping_envelope);
    const auto &interval = plan.safety_boxes[std::min(16u,
        unsigned(std::floor(now / plan.duration_s * 16)))];
    EXPECT_TRUE((live.stopping_envelope->minimum.array() >= interval.minimum.array()).all());
    EXPECT_TRUE((live.stopping_envelope->maximum.array() <= interval.maximum.array()).all());
  }
  EXPECT_EQ(executor.mode(), MotionMode::Hold);

  auto obstructed = std::make_shared<PlanningMap>(*domain.map);
  obstructed->occupied.insert(key(plan.route.back(), obstructed->resolution));
  domain.map = obstructed;
  ++domain.revision;
  EXPECT_FALSE(motion_plan_is_authorized(domain, plan, plan.duration_s, limits, &reason));
  EXPECT_EQ(reason, "OCCUPIED_MOTION_ENVELOPE");
}

TEST(P2MotionAdmission, AgingNavigationBrakesBeforeTheHardTimeout) {
  const auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  limits.max_state_age_s = 1.;
  const auto plan = make_plan(domain, state, state.position_enu + Vec3(1., 0., 0.), limits);
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(executor.update(state, domain, start_ros, start_steady).stopped);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  for (const double now : {.08, .16, .24}) {
    state.receipt_steady_ns = start_steady + int64_t(now * 1e9);
    const auto live = executor.update(state, domain, start_ros + int64_t(now * 1e9),
                                      state.receipt_steady_ns);
    ASSERT_EQ(live.mode, MotionMode::Tracking) << live.reason;
  }
  const auto stop = executor.update(state, domain, start_ros + 290000000,
                                     start_steady + 290000000);
  EXPECT_TRUE(stop.valid);
  EXPECT_EQ(stop.mode, MotionMode::Braking);
  EXPECT_EQ(stop.reason, "MOTION_ADMISSION_NAVIGATION_AGE_BRAKING");
}

TEST(P2MotionAdmission, VelocityTracksTheTighterContinuationLimitBeforeHardFault) {
  const auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  const auto plan = make_plan(domain, state, state.position_enu + Vec3(1., 0., 0.), limits);
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(executor.update(state, domain, start_ros, start_steady).stopped);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  track_sample(state, sample_motion_plan(plan, .04), .04);
  state.velocity_enu.y() = .16;
  const auto stop = executor.update(state, domain, state.sample_stamp_ns, state.receipt_steady_ns);
  EXPECT_TRUE(stop.valid);
  EXPECT_EQ(stop.mode, MotionMode::Braking);
  EXPECT_EQ(stop.reason, "MOTION_ADMISSION_VELOCITY_ERROR_BRAKING");
}

TEST(P2Motion, SurveyedColumnAllowsTakeoffWithoutFabricatingFreeVoxels) {
  MotionSafetyDomain domain;
  ConfirmedColumn column;
  column.center_enu = Vec3::Zero();
  column.radius_m = 2;
  column.z_min_m = -1;
  column.z_max_m = 6;
  column.confirmed = true;
  domain.column = column;
  auto state = state_at(Vec3::Zero());
  MotionLimits limits;
  auto result = build_motion_plan(domain, state, {Vec3(0, 0, 3)}, 0, limits);
  ASSERT_TRUE(result.plan) << result.reason;
  EXPECT_FALSE(domain.map);
  domain.column->confirmed = false;
  EXPECT_FALSE(build_motion_plan(domain, state, {Vec3(0, 0, 3)}, 0, limits).plan);
  domain.column->confirmed = true;
  EXPECT_FALSE(build_motion_plan(domain, state, {Vec3(3, 0, 3)}, 0, limits).plan);
}

TEST(P2Motion, StartupMicroAscentKeepsConsistentPositiveIntentForMinimumDuration) {
  auto state = state_at();
  MotionLimits limits;
  limits.minimum_leg_duration_s = 4.5;
  const Vec3 goal = state.position_enu + Vec3(0, 0, .02);
  auto built = build_motion_plan(free_domain(), state, {goal}, 0, limits);
  ASSERT_TRUE(built.plan) << built.reason;
  EXPECT_NEAR(built.plan->duration_s, 4.5, 1e-12);
  EXPECT_NEAR(motion_path_time_s({state.position_enu, goal}, 0, 0, limits), 4.5, 1e-12);
  for (int i = 1; i < 100; ++i) {
    const auto sample = sample_motion_plan(*built.plan, 4.5 * i / 100);
    EXPECT_GT(sample.velocity_enu.z(), 0);
    EXPECT_GT(sample.position_enu.z(), state.position_enu.z());
    EXPECT_LT(sample.position_enu.z(), goal.z());
    EXPECT_LE(sample.velocity_enu.z(), limits.max_vertical_velocity_mps);
    EXPECT_LE(std::abs(sample.acceleration_enu.z()), limits.max_vertical_acceleration_mps2);
  }
  const auto end = sample_motion_plan(*built.plan, 4.5);
  EXPECT_NEAR(end.position_enu.z(), goal.z(), 1e-12);
  EXPECT_NEAR(end.velocity_enu.norm(), 0, 1e-12);
  EXPECT_NEAR(end.acceleration_enu.norm(), 0, 1e-12);
}

TEST(P2Motion, InitialUnauthorizedHoldWaitsWithoutPublishingOrInventingDomain) {
  auto state = state_at(Vec3::Zero());
  MotionExecutor executor;
  executor.reset(state);
  MotionSafetyDomain domain;
  auto update = update_at(executor, state, domain, .02);
  EXPECT_EQ(update.mode, MotionMode::Hold);
  EXPECT_FALSE(update.valid);
  EXPECT_NE(update.reason.find("MOTION_WAITING_FOR_SAFE_HOLD"), std::string::npos);
  domain = free_domain();
  update = update_at(executor, state, domain, .04);
  EXPECT_EQ(update.mode, MotionMode::Hold);
  EXPECT_TRUE(update.valid);
  EXPECT_TRUE(update.stopped);
}

// stage4-r59: a transient navigation gap while already holding is waited out
// for a bounded interval; it is not an immediate fault (r58).
TEST(P2Motion, HoldingWaitsBoundedlyThroughNavigationStale) {
  auto state = state_at();
  MotionExecutor executor;
  MotionLimits limits;
  limits.navigation_stale_wait_s = 2.0;
  executor.reset(state, limits);
  const auto domain = free_domain();
  auto update = update_at(executor, state, domain, .02);
  ASSERT_TRUE(update.valid) << update.reason;
  const int64_t ros_now = state.sample_stamp_ns + 600000000;
  const int64_t steady_now = state.receipt_steady_ns + 600000000;
  update = executor.update(state, domain, ros_now, steady_now);
  EXPECT_EQ(update.mode, MotionMode::Hold);
  EXPECT_NE(update.reason.find("MOTION_NAVIGATION_STALE_WAIT"),
            std::string::npos);
  update = executor.update(state, domain, ros_now + 1400000000,
                           steady_now + 1400000000);
  EXPECT_EQ(update.mode, MotionMode::Hold);
  EXPECT_NE(update.reason.find("MOTION_NAVIGATION_STALE_WAIT"),
            std::string::npos);
  update = executor.update(state, domain, ros_now + 2100000000,
                           steady_now + 2100000000);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_EQ(update.reason, "MOTION_NAVIGATION_STALE");
}

// stage4-r60: the bounded stale wait is an early return; it must keep the
// control-loop timestamps current, otherwise the first fresh update sees the
// whole wait as MOTION_CONTROL_DEADLINE_MISSED.
TEST(P2Motion, StaleWaitDoesNotCreateControlDeadlineAfterRecovery) {
  auto state = state_at();
  MotionExecutor executor;
  MotionLimits limits;
  limits.navigation_stale_wait_s = 2.0;
  executor.reset(state, limits);
  const auto domain = free_domain();
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  const int64_t ros_now = state.sample_stamp_ns + 600000000;
  const int64_t steady_now = state.receipt_steady_ns + 600000000;
  const auto waiting = executor.update(state, domain, ros_now, steady_now);
  EXPECT_EQ(waiting.mode, MotionMode::Hold);
  EXPECT_NE(waiting.reason.find("MOTION_NAVIGATION_STALE_WAIT"),
            std::string::npos);
  const auto recovered = update_at(executor, state, domain, .7);
  EXPECT_EQ(recovered.mode, MotionMode::Hold);
  EXPECT_TRUE(recovered.valid) << recovered.reason;
  EXPECT_EQ(recovered.reason.find("MOTION_CONTROL_DEADLINE_MISSED"),
            std::string::npos);
}

// stage4-r61: an unhealthy-but-finite navigation sample while holding is
// waited out boundedly; the next healthy sample resumes without a fault.
TEST(P2Motion, HoldingWaitsBoundedlyThroughUnhealthyFiniteNavigation) {
  auto state = state_at();
  MotionExecutor executor;
  MotionLimits limits;
  limits.navigation_stale_wait_s = 2.0;
  executor.reset(state, limits);
  const auto domain = free_domain();
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  state.healthy = false;
  const auto waiting = update_at(executor, state, domain, .1);
  EXPECT_EQ(waiting.mode, MotionMode::Hold);
  EXPECT_NE(waiting.reason.find("MOTION_NAVIGATION_INVALID_WAIT"),
            std::string::npos);
  state.healthy = true;
  const auto recovered = update_at(executor, state, domain, .2);
  EXPECT_EQ(recovered.mode, MotionMode::Hold);
  EXPECT_TRUE(recovered.valid) << recovered.reason;
}

TEST(P2Motion, UnissuedInitialHoldCanRecoverAfterMeasurementDrift) {
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state);
  MotionSafetyDomain unknown;
  ASSERT_FALSE(update_at(executor, state, unknown, .02).valid);
  state.position_enu += Vec3(.6, -.3, .1);
  state.yaw_rad = .7;
  state.velocity_enu = Vec3(.12, 0, 0);
  auto update = update_at(executor, state, unknown, .04);
  ASSERT_EQ(update.mode, MotionMode::Hold);
  EXPECT_FALSE(update.valid);
  EXPECT_NE(update.reason.find("MOTION_WAITING_FOR_SAFE_HOLD"), std::string::npos);
  EXPECT_NEAR((update.sample.position_enu - state.position_enu).norm(), 0, 1e-12);
  EXPECT_DOUBLE_EQ(update.sample.yaw_rad, state.yaw_rad);

  update = update_at(executor, state, free_domain(), .06);
  ASSERT_TRUE(update.valid) << update.reason;
  EXPECT_FALSE(update.stopped); // The actual nonzero velocity was not erased.
  EXPECT_DOUBLE_EQ(state.velocity_enu.x(), .12);
  EXPECT_DOUBLE_EQ(update.sample.velocity_enu.norm(), 0);

  executor.reset(state_at());
  state = state_at(Vec3(.6, -.3, 2.1));
  state.velocity_enu = Vec3(.5, 0, 0);
  update = update_at(executor, state, unknown, .02);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_EQ(update.reason, "MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE");
}

TEST(P2Motion, AuthorizedHoldDoesNotFollowLaterMeasurementDrift) {
  auto state = state_at();
  const auto initial_position = state.position_enu;
  const double initial_yaw = state.yaw_rad;
  const auto domain = free_domain();
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  state.position_enu += Vec3(.1, 0, 0);
  state.yaw_rad = .3;
  auto update = update_at(executor, state, domain, .04);
  ASSERT_TRUE(update.valid) << update.reason;
  EXPECT_NEAR((update.sample.position_enu - initial_position).norm(), 0, 1e-12);
  EXPECT_DOUBLE_EQ(update.sample.yaw_rad, initial_yaw);
  state.position_enu = initial_position + Vec3(.3, 0, 0);
  update = update_at(executor, state, domain, .06);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_EQ(update.reason, "MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE");
  EXPECT_NEAR((update.sample.position_enu - initial_position).norm(), 0, 1e-12);
}

TEST(P2Motion, BackupCanBeEnteredBeforeNominalEndpointAndBrakesContinuously) {
  auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  const auto plan = make_plan(domain, state, Vec3(2, 0, 2), limits);
  ASSERT_FALSE(plan.legs.empty());
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  MotionUpdate update;
  const double switch_time = 1.0;
  for (int tick = 1; tick <= 50; ++tick) {
    const double time = tick * .02;
    track_sample(state, sample_motion_plan(plan, time), time);
    update = update_at(executor, state, domain, time);
    ASSERT_TRUE(update.valid) << update.reason;
  }
  const auto before = sample_motion_plan(plan, switch_time + .02);
  executor.request_stop("YOLO target preemption");
  track_sample(state, before, switch_time + .02);
  update = update_at(executor, state, domain, switch_time + .02);
  ASSERT_EQ(update.mode, MotionMode::Braking);
  EXPECT_NEAR((update.sample.position_enu - before.position_enu).norm(), 0, 1e-12);
  EXPECT_NEAR((update.sample.velocity_enu - before.velocity_enu).norm(), 0, 1e-12);
  EXPECT_GT(update.stop_time_s, 0);
  EXPECT_LT(update.sample.position_enu.x(), plan.route.back().x());
  const MotionSample initial = update.sample;
  const double b = limits.brake_horizontal_mps2 / std::sqrt(2.0);
  const double stop_x = initial.position_enu.x() +
                        initial.velocity_enu.x() * initial.velocity_enu.x() / (2 * b);
  executor.request_stop("route transition");
  for (int tick = 1; tick <= 150 && update.mode != MotionMode::Hold; ++tick) {
    const double time = switch_time + .02 + tick * .02;
    track_sample(state, update.sample, time);
    update = update_at(executor, state, domain, time);
    ASSERT_TRUE(update.valid) << update.reason;
    EXPECT_LE(update.sample.acceleration_enu.head<2>().norm(), limits.max_horizontal_acceleration_mps2 + 1e-12);
    EXPECT_GE(update.sample.velocity_enu.x(), -1e-12);
  }
  ASSERT_EQ(update.mode, MotionMode::Hold);
  EXPECT_EQ(update.reason, "MOTION_BRAKE_COMPLETE: YOLO target preemption");
  executor.request_stop("route transition");
  const double held_time = (state.sample_stamp_ns - start_ros) * 1e-9 + .02;
  const auto held = update_at(executor, state, domain, held_time);
  EXPECT_EQ(held.reason, "MOTION_BRAKE_COMPLETE: YOLO target preemption");
  EXPECT_NEAR(update.sample.position_enu.x(), stop_x, 1e-10);
  EXPECT_NEAR(update.sample.velocity_enu.norm(), 0, 1e-12);
}

TEST(P2MotionTiming, DelayedNavigationUsesItsSamplingReferenceAndRealErrorStillFaults) {
  const auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  limits.tracking_position_tolerance_m = .02;
  limits.tracking_velocity_tolerance_mps = .05;
  const auto plan = make_plan(domain, state, Vec3(2, 0, 2), limits);
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  for (int i = 1; i <= 100; ++i) {
    track_sample(state, sample_motion_plan(plan, i * .02), i * .02);
    ASSERT_TRUE(update_at(executor, state, domain, i * .02).valid);
  }
  track_sample(state, sample_motion_plan(plan, 2.02), 2.02);
  state.receipt_steady_ns = start_steady + 2120000000LL;
  const auto delayed = executor.update(state, domain, start_ros + 2120000000LL,
                                        state.receipt_steady_ns);
  ASSERT_TRUE(delayed.valid) << delayed.reason;
  EXPECT_EQ(delayed.mode, MotionMode::Tracking);
  EXPECT_GT(delayed.sample.position_enu.x() - state.position_enu.x(), .02);

  track_sample(state, sample_motion_plan(plan, 2.04), 2.04);
  state.position_enu.y() += .03;
  state.receipt_steady_ns = start_steady + 2140000000LL;
  const auto bad = executor.update(state, domain, start_ros + 2140000000LL,
                                    state.receipt_steady_ns);
  EXPECT_EQ(bad.mode, MotionMode::Fault);
  EXPECT_EQ(bad.reason, "MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE");
}

TEST(P2MotionTiming, DelayedSamplesCrossBrakingButCannotConfirmANewerHold) {
  const auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  limits.tracking_position_tolerance_m = .02;
  limits.tracking_velocity_tolerance_mps = .05;
  const auto plan = make_plan(domain, state, Vec3(2, 0, 2), limits);
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  for (int i = 1; i <= 100; ++i) {
    track_sample(state, sample_motion_plan(plan, i * .02), i * .02);
    ASSERT_TRUE(update_at(executor, state, domain, i * .02).valid);
  }
  const double switch_time = 2.02;
  const auto entry = sample_motion_plan(plan, switch_time);
  const double brake = limits.brake_horizontal_mps2 / std::sqrt(2.0);
  auto true_reference = [&](double time) {
    if (time < switch_time)
      return sample_motion_plan(plan, time);
    auto sample = entry;
    const double stop_time = entry.velocity_enu.x() / brake;
    const double dt = std::clamp(time - switch_time, 0.0, stop_time);
    sample.position_enu.x() += entry.velocity_enu.x() * dt - .5 * brake * dt * dt;
    sample.velocity_enu.x() = std::max(0.0, entry.velocity_enu.x() - brake * dt);
    sample.acceleration_enu.setZero();
    return sample;
  };
  executor.request_stop("target preemption");
  bool saw_braking = false, saw_old_sample_in_hold = false, fresh_hold = false;
  double hold_started = 0;
  for (int i = 0; i < 150 && !fresh_hold; ++i) {
    const double now = switch_time + i * .02, sampled = now - .1;
    track_sample(state, true_reference(sampled), sampled);
    state.receipt_steady_ns = start_steady + int64_t(std::llround(now * 1e9));
    const auto update = executor.update(state, domain,
        start_ros + int64_t(std::llround(now * 1e9)), state.receipt_steady_ns);
    ASSERT_TRUE(update.valid) << update.reason;
    saw_braking |= update.mode == MotionMode::Braking;
    if (update.mode == MotionMode::Hold) {
      if (!hold_started)
        hold_started = now;
      if (sampled + 1e-9 < hold_started) {
        saw_old_sample_in_hold = true;
        EXPECT_FALSE(update.stopped);
      } else {
        fresh_hold = update.stopped;
      }
    }
  }
  EXPECT_TRUE(saw_braking);
  EXPECT_TRUE(saw_old_sample_in_hold);
  EXPECT_TRUE(fresh_hold);
}

TEST(P2MotionTiming, ResetCannotReuseAReferenceFromBeforeTheNewEpochAnchor) {
  const auto domain = free_domain();
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(update_at(executor, state, domain, 0).valid);
  state.epoch = 8;
  state.position_enu = Vec3(-1, 1, 2);
  set_time(state, .2);
  executor.reset(state);
  ASSERT_TRUE(update_at(executor, state, domain, .2).valid);
  state.sample_stamp_ns = start_ros + 100000000LL;
  state.receipt_steady_ns = start_steady + 220000000LL;
  const auto before_anchor = executor.update(state, domain, start_ros + 220000000LL,
                                              state.receipt_steady_ns);
  EXPECT_EQ(before_anchor.mode, MotionMode::Fault);
  EXPECT_EQ(before_anchor.reason, "MOTION_REFERENCE_HISTORY_UNAVAILABLE");
}

TEST(P2MotionTiming, AcceptCannotSilentlyReplaceAReferenceAcrossCoordinateEpochs) {
  auto domain = free_domain();
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(update_at(executor, state, domain, 0).valid);
  auto new_frame = state;
  ++new_frame.epoch;
  set_time(new_frame, .02);
  const auto changed = make_plan(domain, new_frame, Vec3(1, 0, 2));
  std::string reason;
  EXPECT_FALSE(executor.accept(changed, new_frame, domain, {},
      start_ros + 20000000, start_steady + 20000000, &reason));
  EXPECT_EQ(reason, "MOTION_START_STATE_OR_EPOCH_CHANGED");
  ++domain.epoch;
  set_time(state, .02);
  const auto new_map = make_plan(domain, state, Vec3(1, 0, 2));
  EXPECT_FALSE(executor.accept(new_map, state, domain, {},
      start_ros + 20000000, start_steady + 20000000, &reason));
  EXPECT_EQ(reason, "MOTION_START_STATE_OR_EPOCH_CHANGED");
}

TEST(P2Motion, FuturePathObstacleBrakesButOccupiedStoppingEnvelopeFaults) {
  auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  const auto plan = make_plan(domain, state, Vec3(3, 0, 2), limits);
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  auto changed = std::make_shared<PlanningMap>(*domain.map);
  changed->occupied.insert(key(Vec3(2.75, 0, 2), changed->resolution));
  domain.map = changed;
  ++domain.revision;
  track_sample(state, sample_motion_plan(plan, .02), .02);
  auto update = update_at(executor, state, domain, .02);
  EXPECT_TRUE(update.valid) << update.reason;
  EXPECT_EQ(update.mode, MotionMode::Braking);
  changed = std::make_shared<PlanningMap>(*domain.map);
  changed->occupied.insert(key(state.position_enu, changed->resolution));
  domain.map = changed;
  ++domain.revision;
  update = update_at(executor, state, domain, .04);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_FALSE(update.valid);
  EXPECT_NE(update.reason.find("STOP_CERTIFICATE_INVALID"), std::string::npos);
}

TEST(P2Motion, NewlyOccupiedExecutedRegionDoesNotInvalidateRemainingTrajectory) {
  auto domain = free_domain();
  auto state = state_at();
  const auto plan = make_plan(domain, state, Vec3(2, 0, 2));
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(executor.accept(plan, state, domain, {}, start_ros, start_steady));
  const int ticks = int(std::ceil(plan.duration_s * .6 / .02));
  MotionUpdate update;
  for (int tick = 1; tick <= ticks; ++tick) {
    const double time = tick * .02;
    track_sample(state, sample_motion_plan(plan, time), time);
    update = update_at(executor, state, domain, time);
    ASSERT_TRUE(update.valid) << update.reason;
  }
  ASSERT_GT(state.position_enu.x(), 1.3);
  auto changed = std::make_shared<PlanningMap>(*domain.map);
  // This obstacle invalidates the original starting-body certificate, but
  // neither the current stopping envelope nor any remaining phase reaches it.
  changed->occupied.insert(key(Vec3(0, 0, 2), changed->resolution));
  domain.map = changed;
  ++domain.revision;
  const double time = (ticks + 1) * .02;
  track_sample(state, sample_motion_plan(plan, time), time);
  update = update_at(executor, state, domain, time);
  EXPECT_TRUE(update.valid) << update.reason;
  EXPECT_EQ(update.mode, MotionMode::Tracking);
}

TEST(P2Motion, DistantChangesReusePlanAndStaleMapOnlyAllowsStopping) {
  auto domain = free_domain();
  auto state = state_at();
  const auto plan = make_plan(domain, state, Vec3(2, 0, 2));
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(executor.accept(plan, state, domain, {}, start_ros, start_steady));
  auto changed = std::make_shared<PlanningMap>(*domain.map);
  changed->occupied.insert(key(Vec3(4, 4, 6), changed->resolution));
  domain.map = changed;
  ++domain.revision;
  track_sample(state, sample_motion_plan(plan, .02), .02);
  auto update = update_at(executor, state, domain, .02);
  EXPECT_TRUE(update.valid);
  EXPECT_EQ(update.mode, MotionMode::Tracking);
  // A column elsewhere must not make a stale route outside that column valid.
  domain.column = ConfirmedColumn{Vec3(4, 4, 0), .5, -1, 6, true};
  domain.map_fresh = false;
  track_sample(state, sample_motion_plan(plan, .04), .04);
  update = update_at(executor, state, domain, .04);
  EXPECT_TRUE(update.valid) << update.reason;
  EXPECT_EQ(update.mode, MotionMode::Braking);
  EXPECT_EQ(update.reason, "MOTION_MAP_STALE_BRAKING");
  EXPECT_FALSE(build_motion_plan(domain, state, {Vec3(2, 0, 2)}, 0, {}).plan);
}

TEST(P2Motion, MeasuredVelocityAndUncertaintyCannotBeReplacedByZeroReference) {
  auto domain = free_domain();
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state);
  state.velocity_enu = Vec3(.5, 0, 0);
  auto update = update_at(executor, state, domain, .02);
  EXPECT_FALSE(update.valid);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_EQ(update.reason, "MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE");
  executor.reset(state_at());
  state = state_at();
  state.velocity_sigma_mps = 10;
  update = update_at(executor, state, domain, .02);
  EXPECT_FALSE(update.valid);
  EXPECT_NE(update.reason.find("MOTION_WAITING_FOR_SAFE_HOLD"), std::string::npos);
}

TEST(P2Motion, EpochClockAndNavigationFailuresLatchUntilExplicitReset) {
  auto domain = free_domain();
  auto state = state_at();
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  ++state.epoch;
  auto update = update_at(executor, state, domain, .04);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_EQ(update.reason, "MOTION_COORDINATE_EPOCH_CHANGED");
  executor.request_stop("route transition");
  state = state_at();
  update = update_at(executor, state, domain, .06);
  EXPECT_FALSE(update.valid);
  EXPECT_EQ(update.reason, "MOTION_COORDINATE_EPOCH_CHANGED");
  executor.reset(state);
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  state.healthy = false;
  update = update_at(executor, state, domain, .04);
  EXPECT_EQ(update.mode, MotionMode::Hold);
  EXPECT_EQ(update.reason, "MOTION_NAVIGATION_INVALID_WAIT");
  update = update_at(executor, state, domain, 2.14);
  EXPECT_EQ(update.mode, MotionMode::Fault);
  EXPECT_EQ(update.reason, "MOTION_NAVIGATION_INVALID");
  executor.reset(state_at());
  state = state_at();
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  update = update_at(executor, state, domain, .01);
  EXPECT_EQ(update.reason, "MOTION_CLOCK_REVERSED");
  executor.reset(state_at());
  state = state_at();
  ASSERT_TRUE(update_at(executor, state, domain, .02).valid);
  for (int tick = 1; tick <= 12; ++tick) {
    state.receipt_steady_ns = start_steady + 20000000LL + tick * 20000000LL;
    update = executor.update(state, domain, start_ros + 20000000LL,
                              state.receipt_steady_ns);
  }
  EXPECT_EQ(update.reason, "MOTION_CLOCK_FROZEN");
}

TEST(P2Motion, InvalidLimitsCancellationAndCheckingBudgetNeverProducePlan) {
  auto domain = free_domain();
  auto state = state_at();
  MotionLimits limits;
  limits.max_check_voxels = 1;
  auto result = build_motion_plan(domain, state, {Vec3(1, 0, 2)}, 0, limits);
  EXPECT_FALSE(result.plan);
  EXPECT_EQ(result.reason, "MOTION_CHECK_BUDGET_EXCEEDED");
  limits = {};
  limits.brake_vertical_mps2 = 100;
  EXPECT_FALSE(build_motion_plan(domain, state, {Vec3(1, 0, 2)}, 0, limits).plan);
  result = build_motion_plan(domain, state, {Vec3(1, 0, 2)}, 0, {}, [] { return true; });
  EXPECT_FALSE(result.plan);
  EXPECT_EQ(result.reason, "MOTION_CANCELLED");
  state.velocity_enu.x() = .2;
  result = build_motion_plan(domain, state, {Vec3(1, 0, 2)}, 0, {});
  EXPECT_FALSE(result.plan);
  EXPECT_EQ(result.reason, "MOTION_REQUIRES_STOPPED_START");
}

TEST(P2Motion, CollinearRunsAndCertifiedShortcutsAvoidPerVoxelStops) {
  auto state = state_at();
  MotionSafetyDomain domain;
  domain.column = ConfirmedColumn{Vec3::Zero(), 30, -2, 6, true};
  MotionLimits limits;
  limits.body_radius_m = .1;
  limits.body_z_min_m = -.1;
  limits.body_z_max_m = .1;
  limits.tracking_position_tolerance_m = .05;
  limits.max_horizontal_velocity_mps = .2;
  limits.max_check_voxels = 300;
  Path points;
  for (int index = 0; index <= 256; ++index)
    points.emplace_back(index * .05, 0, 2);
  auto result = build_motion_plan(domain, state, points, 0, limits);
  ASSERT_TRUE(result.plan) << result.reason;
  EXPECT_EQ(result.plan->legs.size(), 1u);
  EXPECT_EQ(result.plan->route.size(), 2u);
  EXPECT_NEAR(result.plan->duration_s, motion_path_time_s(points, 0, 0, limits), 1e-10);
  EXPECT_EQ(result.plan->safety_boxes.size(), 16u);
  // The per-box budget applies to each bounded query, not to the sum of a
  // long worker job's independently certified intervals.
  size_t total_cells = 0;
  for (const auto &box : result.plan->safety_boxes) {
    const auto first = key(box.minimum - Vec3::Constant(1e-9), .25);
    const auto last = key(box.maximum + Vec3::Constant(1e-9), .25);
    total_cells += size_t(last[0] - first[0] + 1) *
                   size_t(last[1] - first[1] + 1) *
                   size_t(last[2] - first[2] + 1);
  }
  EXPECT_GT(total_cells, limits.max_check_voxels);
  auto free = free_domain();
  result = build_motion_plan(free, state, {state.position_enu, Vec3(1, 0, 2), Vec3(1, 1, 2)}, 0, {});
  ASSERT_TRUE(result.plan) << result.reason;
  EXPECT_EQ(result.plan->legs.size(), 1u);
  EXPECT_NEAR((result.plan->route.back() - Vec3(1, 1, 2)).norm(), 0, 1e-12);
}

TEST(P2Motion, AsyncFutureValidationHasBoundedWaitAcrossNewMapRevisions) {
  auto domain = free_domain();
  auto state = state_at();
  auto plan = make_plan(domain, state, Vec3(2, 0, 2));
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(executor.accept(plan, state, domain, {}, start_ros, start_steady));
  executor.use_async_validation(true);
  track_sample(state, sample_motion_plan(plan, .1), .1);
  ++domain.revision;
  auto update = update_at(executor, state, domain, .1);
  EXPECT_EQ(update.mode, MotionMode::Tracking);
  const auto request = executor.pending_validation(domain);
  ASSERT_TRUE(request);
  std::string reason;
  EXPECT_TRUE(motion_plan_is_authorized(domain, *request->plan, .1, {}, &reason));
  // A newer revision must not restart the first pending proof's deadline.
  ++domain.revision;
  track_sample(state, sample_motion_plan(plan, .2), .2);
  update = update_at(executor, state, domain, .2);
  EXPECT_EQ(update.mode, MotionMode::Tracking);
  track_sample(state, sample_motion_plan(plan, .26), .26);
  update = update_at(executor, state, domain, .26);
  EXPECT_TRUE(update.valid);
  EXPECT_EQ(update.mode, MotionMode::Braking);
  EXPECT_EQ(update.reason, "MOTION_VALIDATION_TIMEOUT_BRAKING");
}

TEST(P2Motion, AsyncFutureObstacleProofTriggersBrakingWithoutDiscardingStop) {
  auto domain = free_domain();
  auto state = state_at();
  auto plan = make_plan(domain, state, Vec3(2, 0, 2));
  MotionExecutor executor;
  executor.reset(state);
  ASSERT_TRUE(executor.accept(plan, state, domain, {}, start_ros, start_steady));
  executor.use_async_validation(true);
  auto changed = std::make_shared<PlanningMap>(*domain.map);
  changed->occupied.insert(key(Vec3(2, 0, 2), changed->resolution));
  domain.map = changed;
  ++domain.revision;
  track_sample(state, sample_motion_plan(plan, .1), .1);
  auto update = update_at(executor, state, domain, .1);
  ASSERT_EQ(update.mode, MotionMode::Tracking);
  const auto request = executor.pending_validation(domain);
  ASSERT_TRUE(request);
  std::string reason;
  EXPECT_FALSE(motion_plan_is_authorized(domain, *request->plan, .1, {}, &reason));
  executor.complete_validation(request->serial, domain, false, reason);
  track_sample(state, sample_motion_plan(plan, .12), .12);
  update = update_at(executor, state, domain, .12);
  EXPECT_TRUE(update.valid);
  EXPECT_EQ(update.mode, MotionMode::Braking);
  EXPECT_NE(update.reason.find("OCCUPIED_MOTION_ENVELOPE"), std::string::npos);
  EXPECT_FALSE(executor.pending_validation(domain));
}

TEST(P2MotionRuntime, DelayedPreparationKeepsPublishingAndLateOldGoalCannotAdopt) {
  std::atomic_bool started{false}, release{false};
  std::atomic<int> calls{0};
  std::atomic_bool old_goal_published{false};
  MotionRuntime runtime(
      monotonic_now,
      [&](const MotionSample &sample, int64_t) {
        if (sample.position_enu.x() > 1e-6)
          old_goal_published = true;
      },
      [&](const MotionSafetyDomain &domain, const MotionState &state,
          const Path &path, double yaw, const MotionLimits &limits,
          const Cancel &cancelled) {
        if (++calls == 1) {
          started = true;
          while (!release && !cancelled())
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return build_motion_plan(domain, state, path, yaw, limits, cancelled);
      });
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  input.domain = free_domain();
  input.limits.max_state_age_s = 2;
  input.settle_dwell_s = 0;
  input.target = Vec3(2, 0, 2);
  input.enabled = input.permit = true;
  input.session = 30;
  input.generation = 1;
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return started.load(); }));
  const auto count = runtime.publications();
  ASSERT_TRUE(eventually([&] { return runtime.publications() >= count + 5; }));
  EXPECT_EQ(runtime.report().mode, MotionMode::Hold);
  input.target = Vec3(-.2, 0, 2);
  input.generation = 2;
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  runtime.input(input);
  release = true;
  ASSERT_TRUE(eventually([&] {
    return runtime.report().mode == MotionMode::Tracking &&
           runtime.report().sample.position_enu.x() < -1e-6;
  }));
  EXPECT_GE(calls.load(), 2);
  EXPECT_FALSE(old_goal_published.load());
}

TEST(P2MotionRuntime, ExplicitDisableClearsFaultEvenWhenTheEmptyInputWasNotObserved) {
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {});
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  input.state.healthy = false;
  input.domain = free_domain();
  input.enabled = true;
  input.session = 5;
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return runtime.report().mode == MotionMode::Fault; }));
  EXPECT_EQ(runtime.report().reason, "MOTION_NAVIGATION_INVALID");
  EXPECT_EQ(runtime.publications(), 0u);
  runtime.disable();
  EXPECT_NE(runtime.report().mode, MotionMode::Fault);
  input.state.healthy = true;
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  input.target = input.state.position_enu;
  // Keep the same external session deliberately: the disable serial must
  // survive an immediate new input between two 20ms execution iterations.
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return runtime.publications() >= 2; }));
  EXPECT_TRUE(runtime.report().valid);
  EXPECT_TRUE(runtime.report().stopped);
  EXPECT_EQ(runtime.report().mode, MotionMode::Hold);
  runtime.disable();
  const auto count = runtime.publications();
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  EXPECT_EQ(runtime.publications(), count);
  EXPECT_NE(runtime.report().mode, MotionMode::Fault);
}

TEST(P2MotionRuntime, WarmupHoldsZeroFeedForwardUntilExplicitMotionPermission) {
  std::mutex samples_mutex;
  std::vector<MotionSample> samples;
  MotionRuntime runtime(monotonic_now, [&](const MotionSample &sample, int64_t) {
    std::lock_guard<std::mutex> lock(samples_mutex);
    samples.push_back(sample);
  });
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  input.domain = free_domain();
  input.target = input.state.position_enu + Vec3(1, 0, 0);
  input.enabled = true;
  input.permit = false;
  input.session = 8;
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return runtime.publications() >= 3; }));
  {
    std::lock_guard<std::mutex> lock(samples_mutex);
    ASSERT_FALSE(samples.empty());
    for (const auto &sample : samples) {
      EXPECT_NEAR((sample.position_enu - input.state.position_enu).norm(), 0, 1e-12);
      EXPECT_NEAR(sample.velocity_enu.norm(), 0, 1e-12);
      EXPECT_NEAR(sample.acceleration_enu.norm(), 0, 1e-12);
    }
  }
  input.permit = true;
  ++input.generation;
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  runtime.input(input);
  ASSERT_TRUE(eventually([&] {
    std::lock_guard<std::mutex> lock(samples_mutex);
    return !samples.empty() && samples.back().velocity_enu.norm() > 1e-8;
  }));
  EXPECT_EQ(runtime.report().mode, MotionMode::Tracking);
  runtime.disable();
}

TEST(P2MotionRuntime, FrequentHealthyNavigationDoesNotStarveThePublisher) {
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {});
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.position_sigma_m = .5;
  input.domain = free_domain();
  input.limits.body_radius_m = 1.5;
  input.target = input.state.position_enu;
  input.enabled = true;
  input.permit = false;
  input.session = 9;
  input.generation = 4;
  // This deliberately makes an envelope query substantial while healthy
  // navigation replaces the input much faster than the 50Hz execution loop.
  std::thread producer([&] {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (std::chrono::steady_clock::now() < until) {
      input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
      runtime.input(input);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  producer.join();
  EXPECT_GE(runtime.publications(), 5u);
  EXPECT_TRUE(runtime.report().valid) << runtime.report().reason;
  EXPECT_EQ(runtime.report().mode, MotionMode::Hold);
  runtime.disable();
}

TEST(P2MotionRuntime, SigmaBoundContainsJitterAndGrowthBrakesBeforeRebuilding) {
  std::mutex sample_mutex;
  MotionSample last_sample;
  last_sample.position_enu = Vec3(0, 0, 2);
  std::atomic<int> preparations{0};
  std::atomic<double> prepared_sigma{0};
  MotionRuntime runtime(
      monotonic_now,
      [&](const MotionSample &sample, int64_t) {
        std::lock_guard<std::mutex> lock(sample_mutex);
        last_sample = sample;
      },
      [&](const MotionSafetyDomain &domain, const MotionState &state,
          const Path &path, double heading, const MotionLimits &limits,
          const Cancel &cancelled) {
        ++preparations;
        prepared_sigma = state.position_sigma_m;
        return build_motion_plan(domain, state, path, heading, limits, cancelled);
      });
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.position_sigma_m = input.state.velocity_sigma_mps = .0102;
  input.domain = free_domain();
  input.target = Vec3(2, 0, 2);
  input.enabled = input.permit = true;
  input.generation = 20;
  input.session = 40;
  input.settle_dwell_s = .1;
  int stage = 0;
  int64_t jitter_started = 0;
  uint64_t jitter_publications = 0;
  bool saw_braking = false, saw_hold = false, resumed = false;
  bool jitter_braked = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (std::chrono::steady_clock::now() < deadline && !resumed) {
    {
      std::lock_guard<std::mutex> lock(sample_mutex);
      input.state.position_enu = last_sample.position_enu;
      input.state.velocity_enu = last_sample.velocity_enu;
      input.state.yaw_rad = last_sample.yaw_rad;
      input.state.yaw_rate_radps = last_sample.yaw_rate_radps;
    }
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    const auto report = runtime.report();
    if (stage == 0 && report.mode == MotionMode::Tracking &&
        input.state.velocity_enu.norm() > .05) {
      EXPECT_DOUBLE_EQ(prepared_sigma.load(), .011);
      input.state.position_sigma_m = input.state.velocity_sigma_mps = .0108;
      jitter_started = monotonic_now();
      jitter_publications = runtime.publications();
      stage = 1;
    }
    if (stage == 1) {
      jitter_braked = jitter_braked || report.mode == MotionMode::Braking;
      if ((monotonic_now() - jitter_started) * 1e-9 > .12) {
        EXPECT_GE(runtime.publications() - jitter_publications, 3u);
        input.state.position_sigma_m = input.state.velocity_sigma_mps = .02;
        stage = 2;
      }
    }
    if (stage == 2 && report.mode == MotionMode::Braking) {
      saw_braking = true;
      EXPECT_EQ(report.reason.rfind("MOTION_UNCERTAINTY_EXCEEDS_PREPARED_CERTIFICATE", 0), 0u);
      stage = 3;
    }
    if (stage == 3 && report.mode == MotionMode::Hold && report.stopped)
      saw_hold = true;
    if (saw_hold && report.mode == MotionMode::Tracking)
      resumed = true;
    runtime.input(input);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_FALSE(jitter_braked);
  EXPECT_TRUE(saw_braking) << runtime.report().reason;
  EXPECT_TRUE(saw_hold);
  EXPECT_TRUE(resumed) << runtime.report().reason;
  EXPECT_GE(preparations.load(), 2);
  EXPECT_GE(prepared_sigma.load(), .02);
  EXPECT_EQ(input.generation, 20u);
  runtime.disable();
}

TEST(P2MotionRuntime, AGrowingAxisBrakesAndRebuildsEvenWhenLargestSigmaIsUnchanged) {
  // Exercise position and velocity separately: a scalar-only comparison would
  // accept both changes because X remains the largest principal direction.
  for (bool grow_position : {true, false}) {
    std::mutex sample_mutex;
    MotionSample last_sample;
    last_sample.position_enu = Vec3(0, 0, 2);
    std::atomic<int> preparations{0};
    std::atomic<double> prepared_z{0};
    MotionRuntime runtime(
        monotonic_now,
        [&](const MotionSample &sample, int64_t) {
          std::lock_guard<std::mutex> lock(sample_mutex);
          last_sample = sample;
        },
        [&](const MotionSafetyDomain &domain, const MotionState &state,
            const Path &path, double heading, const MotionLimits &limits,
            const Cancel &cancelled) {
          ++preparations;
          prepared_z = grow_position ? motion_position_axis_sigma_m(state).z()
                                    : motion_velocity_axis_sigma_mps(state).z();
          return build_motion_plan(domain, state, path, heading, limits, cancelled);
        });
    MotionRuntimeInput input;
    input.state = state_at();
    input.state.position_sigma_m = input.state.velocity_sigma_mps = .05;
    input.state.position_covariance_enu_m2 =
        Vec3(.0025, .00010404, .00010404).asDiagonal();
    input.state.linear_velocity_covariance_enu_m2ps2 = input.state.position_covariance_enu_m2;
    input.domain = free_domain();
    input.target = Vec3(2, 0, 2);
    input.enabled = input.permit = true;
    input.session = 43;
    input.generation = 23;
    input.settle_dwell_s = .05;
    bool grew = false, saw_braking = false, saw_hold = false, resumed = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    while (std::chrono::steady_clock::now() < deadline && !resumed) {
      {
        std::lock_guard<std::mutex> lock(sample_mutex);
        input.state.position_enu = last_sample.position_enu;
        input.state.velocity_enu = last_sample.velocity_enu;
        input.state.yaw_rad = last_sample.yaw_rad;
        input.state.yaw_rate_radps = last_sample.yaw_rate_radps;
      }
      input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
      const auto report = runtime.report();
      if (!grew && report.mode == MotionMode::Tracking &&
          input.state.velocity_enu.norm() > .05) {
        EXPECT_DOUBLE_EQ(prepared_z.load(), .011);
        auto &matrix = grow_position ? input.state.position_covariance_enu_m2
                                    : input.state.linear_velocity_covariance_enu_m2ps2;
        matrix(2, 2) = .0302 * .0302;
        grew = true;
      }
      if (grew && report.mode == MotionMode::Braking) {
        saw_braking = true;
        EXPECT_EQ(report.reason.rfind("MOTION_UNCERTAINTY_EXCEEDS_PREPARED_CERTIFICATE", 0), 0u);
        // The peak vanishes before the next preparation. The replacement
        // must still check it, otherwise the same ordinary oscillation causes
        // a new brake on every return to this already observed uncertainty.
        auto &matrix = grow_position ? input.state.position_covariance_enu_m2
                                    : input.state.linear_velocity_covariance_enu_m2ps2;
        matrix(2, 2) = .00010404;
      }
      if (saw_braking && report.mode == MotionMode::Hold && report.stopped)
        saw_hold = true;
      if (saw_hold && report.mode == MotionMode::Tracking)
        resumed = true;
      runtime.input(input);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_TRUE(saw_braking) << runtime.report().reason;
    EXPECT_TRUE(saw_hold);
    EXPECT_TRUE(resumed) << runtime.report().reason;
    EXPECT_GE(preparations.load(), 2);
    EXPECT_DOUBLE_EQ(prepared_z.load(), .031);
    EXPECT_DOUBLE_EQ(input.state.position_sigma_m, .05);
    EXPECT_DOUBLE_EQ(input.state.velocity_sigma_mps, .05);
    runtime.disable();
  }
}

TEST(P2MotionRuntime, LatePreparedResultCannotAdoptAfterAnAxisGrowsWithSameLargestSigma) {
  std::atomic<int> preparations{0};
  std::atomic<double> prepared_z{0};
  std::atomic<bool> first_started{false};
  MotionRuntime runtime(
      monotonic_now, [](const MotionSample &, int64_t) {},
      [&](const MotionSafetyDomain &domain, const MotionState &state,
          const Path &path, double heading, const MotionLimits &limits,
          const Cancel &cancelled) {
        const auto count = ++preparations;
        if (count == 1) {
          first_started = true;
          std::this_thread::sleep_for(std::chrono::milliseconds(120));
          // Deliberately deliver a successful obsolete result even if cancelled.
          return build_motion_plan(domain, state, path, heading, limits);
        }
        prepared_z = motion_position_axis_sigma_m(state).z();
        return build_motion_plan(domain, state, path, heading, limits, cancelled);
      });
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.position_sigma_m = .05;
  input.state.position_covariance_enu_m2 =
      Vec3(.0025, .00010404, .00010404).asDiagonal();
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  input.domain = free_domain();
  input.target = Vec3(1, 0, 2);
  input.enabled = input.permit = true;
  input.session = 44;
  input.generation = 24;
  input.settle_dwell_s = 0;
  input.limits.max_state_age_s = 2;
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return first_started.load(); }));
  input.state.position_covariance_enu_m2(2, 2) = .0302 * .0302;
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return runtime.report().mode == MotionMode::Tracking; }));
  EXPECT_GE(preparations.load(), 2); // The first successful plan was discarded.
  EXPECT_DOUBLE_EQ(prepared_z.load(), .031);
  EXPECT_DOUBLE_EQ(input.state.position_sigma_m, .05);
  runtime.disable();
}

TEST(P2MotionRuntime, SuccessfulCertificateBoundsDoNotShrinkOnOrdinaryReplanning) {
  std::mutex sample_mutex;
  MotionSample last_sample;
  last_sample.position_enu = Vec3(0, 0, 2);
  std::atomic<int> preparations{0};
  std::atomic<double> prepared_z{0};
  MotionRuntime runtime(
      monotonic_now,
      [&](const MotionSample &sample, int64_t) {
        std::lock_guard<std::mutex> lock(sample_mutex);
        last_sample = sample;
      },
      [&](const MotionSafetyDomain &domain, const MotionState &state,
          const Path &path, double heading, const MotionLimits &limits,
          const Cancel &cancelled) {
        ++preparations;
        prepared_z = motion_position_axis_sigma_m(state).z();
        return build_motion_plan(domain, state, path, heading, limits, cancelled);
      });
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.position_sigma_m = .03;
  input.state.position_covariance_enu_m2 = Vec3(.0009, .00010404, .00014884).asDiagonal();
  input.domain = free_domain();
  input.target = Vec3(1, 0, 2);
  input.enabled = input.permit = true;
  input.session = 45;
  input.generation = 25;
  input.settle_dwell_s = 0;
  bool first_accepted = false, replacement_accepted = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline && !replacement_accepted) {
    {
      std::lock_guard<std::mutex> lock(sample_mutex);
      input.state.position_enu = last_sample.position_enu;
      input.state.velocity_enu = last_sample.velocity_enu;
      input.state.yaw_rad = last_sample.yaw_rad;
      input.state.yaw_rate_radps = last_sample.yaw_rate_radps;
    }
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    const auto report = runtime.report();
    if (!first_accepted && report.mode == MotionMode::Tracking) {
      EXPECT_DOUBLE_EQ(prepared_z.load(), .013);
      // A normal route transition after the estimator improves must not throw
      // away a direction bound already checked successfully in this session.
      first_accepted = true;
      input.state.position_covariance_enu_m2(2, 2) = .00010404;
      input.target = Vec3(0, 1, 2);
      ++input.generation;
    } else if (first_accepted && preparations.load() >= 2 &&
               report.mode == MotionMode::Tracking) {
      replacement_accepted = true;
    }
    runtime.input(input);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(first_accepted);
  ASSERT_TRUE(replacement_accepted) << runtime.report().reason;
  EXPECT_DOUBLE_EQ(prepared_z.load(), .013);
  EXPECT_DOUBLE_EQ(input.state.position_covariance_enu_m2(2, 2), .00010404);
  EXPECT_DOUBLE_EQ(input.state.position_sigma_m, .03);
  runtime.disable();
  const int old_preparations = preparations.load();
  ++input.session;
  ++input.generation;
  input.state.velocity_enu.setZero();
  {
    std::lock_guard<std::mutex> lock(sample_mutex);
    last_sample.velocity_enu.setZero();
  }
  bool new_session_accepted = false;
  const auto reset_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < reset_deadline && !new_session_accepted) {
    {
      std::lock_guard<std::mutex> lock(sample_mutex);
      input.state.position_enu = last_sample.position_enu;
      input.state.velocity_enu = last_sample.velocity_enu;
    }
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    runtime.input(input);
    new_session_accepted = preparations.load() > old_preparations &&
                           runtime.report().mode == MotionMode::Tracking;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(new_session_accepted) << runtime.report().reason;
  EXPECT_DOUBLE_EQ(prepared_z.load(), .011); // Explicit reset clears history.
  runtime.disable();
}

TEST(P2MotionRuntime, SigmaGrowthThatInvalidatesCurrentStopStillFaults) {
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {});
  MotionRuntimeInput input;
  input.state = state_at();
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  input.domain = free_domain();
  input.limits.max_state_age_s = 2;
  input.target = Vec3(2, 0, 2);
  input.enabled = input.permit = true;
  input.settle_dwell_s = 0;
  input.session = 41;
  input.generation = 21;
  runtime.input(input);
  ASSERT_TRUE(eventually([&] {
    return runtime.report().mode == MotionMode::Tracking;
  }));
  input.state.position_sigma_m = 10;
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  runtime.input(input);
  ASSERT_TRUE(eventually([&] {
    return runtime.report().mode == MotionMode::Fault;
  }));
  EXPECT_EQ(runtime.report().reason.rfind("MOTION_STOP_CERTIFICATE_INVALID:", 0), 0u);
  const auto count = runtime.publications();
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  EXPECT_EQ(runtime.publications(), count);
}

TEST(P2MotionRuntime, AutonomousBrakingResumesTheSameGoalAfterMeasuredSettle) {
  std::mutex sample_mutex;
  MotionSample last_sample;
  last_sample.position_enu = Vec3(0, 0, 2);
  MotionRuntime runtime(monotonic_now, [&](const MotionSample &sample, int64_t) {
    std::lock_guard<std::mutex> lock(sample_mutex);
    last_sample = sample;
  });
  MotionRuntimeInput input;
  input.state = state_at();
  input.domain = free_domain();
  input.target = Vec3(2, 0, 2);
  input.enabled = input.permit = true;
  input.generation = 3;
  input.session = 12;
  input.settle_dwell_s = .3;
  bool forced_stale = false, saw_braking = false, restored = false, resumed = false;
  int64_t first_hold = 0, resumed_at = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (std::chrono::steady_clock::now() < deadline && !resumed) {
    MotionSample measured;
    {
      std::lock_guard<std::mutex> lock(sample_mutex);
      measured = last_sample;
    }
    input.state.position_enu = measured.position_enu;
    input.state.velocity_enu = measured.velocity_enu;
    input.state.yaw_rad = measured.yaw_rad;
    input.state.yaw_rate_radps = measured.yaw_rate_radps;
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    const auto report = runtime.report();
    if (!forced_stale && report.mode == MotionMode::Tracking &&
        measured.velocity_enu.norm() > .05) {
      input.domain.map_fresh = false;
      forced_stale = true;
    }
    if (forced_stale && report.mode == MotionMode::Braking) {
      saw_braking = true;
      input.domain.map_fresh = true;
      restored = true;
    }
    if (saw_braking && report.mode == MotionMode::Hold && report.stopped && !first_hold)
      first_hold = monotonic_now();
    if (first_hold && report.mode == MotionMode::Tracking) {
      resumed = true;
      resumed_at = monotonic_now();
    }
    runtime.input(input);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(forced_stale);
  EXPECT_TRUE(saw_braking);
  EXPECT_TRUE(restored);
  EXPECT_TRUE(resumed) << runtime.report().reason;
  if (resumed)
    EXPECT_GE((resumed_at - first_hold) * 1e-9, input.settle_dwell_s - .03);
  EXPECT_EQ(input.generation, 3u);
  runtime.disable();
}

namespace {
MotionSafetyDomain margin_domain() {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = 1;
  map->bounds = Bounds{Key{-4, -4, -4}, Key{4, 4, 4}};
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = -2; z <= 2; ++z)
        map->free.insert({x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 11;
  domain.revision = 1;
  return domain;
}
MotionSafetyBox margin_box() {
  return {Vec3::Constant(.1), Vec3::Constant(.4)};
}
} // namespace

TEST(P2MotionMargin, OpenFreeSpaceReportsOnlyOneVoxelOfAdditionalClearance) {
  const auto domain = margin_domain();
  ASSERT_TRUE(motion_box_is_authorized(domain, margin_box(), 1000));
  const auto margin = motion_stop_margin_lower_bound(domain, margin_box(), 1000);
  ASSERT_TRUE(margin);
  EXPECT_DOUBLE_EQ(*margin, 1);
}

TEST(P2MotionMargin, UnknownDiagonalAndTouchedFaceConservativelyBoundClearance) {
  auto domain = margin_domain();
  auto map = std::make_shared<PlanningMap>(*domain.map);
  map->free.erase({1, 1, 0});
  domain.map = map;
  const auto box = margin_box();
  ASSERT_TRUE(motion_box_is_authorized(domain, box, 1000));
  const auto margin = motion_stop_margin_lower_bound(domain, box, 1000);
  ASSERT_TRUE(margin);
  EXPECT_NEAR(*margin, .6, 1e-8); // L-infinity distance, not Euclidean distance.
  auto touching = box;
  touching.maximum.x() = touching.maximum.y() = 1;
  EXPECT_FALSE(motion_box_is_authorized(domain, touching, 1000));
  const auto zero = motion_stop_margin_lower_bound(domain, touching, 1000);
  ASSERT_TRUE(zero);
  EXPECT_DOUBLE_EQ(*zero, 0);
}

TEST(P2MotionMargin, OccupiedEvidenceOverridesObservedFreeAndSurveyedColumn) {
  auto domain = margin_domain();
  domain.column = ConfirmedColumn{Vec3::Zero(), 10, -3, 3, true};
  auto map = std::make_shared<PlanningMap>(*domain.map);
  map->occupied.insert({1, 0, 0}); // Deliberately also present in map.free.
  domain.map = map;
  ASSERT_TRUE(motion_box_is_authorized(domain, margin_box(), 1000));
  const auto margin = motion_stop_margin_lower_bound(domain, margin_box(), 1000);
  ASSERT_TRUE(margin);
  EXPECT_NEAR(*margin, .6, 1e-8);
}

TEST(P2MotionMargin, PartialSurveyedCellAllowsBoxButProvesNoExtraWholeCellMargin) {
  auto domain = margin_domain();
  auto map = std::make_shared<PlanningMap>(*domain.map);
  map->free.clear();
  domain.map = map;
  domain.column = ConfirmedColumn{Vec3::Zero(), .8, 0, 1, true};
  ASSERT_TRUE(motion_box_is_authorized(domain, margin_box(), 1000));
  const auto margin = motion_stop_margin_lower_bound(domain, margin_box(), 1000);
  ASSERT_TRUE(margin);
  EXPECT_DOUBLE_EQ(*margin, 0);
}

TEST(P2MotionMargin, IncompleteBudgetAndStaleMapsLeaveClearanceUnknown) {
  auto domain = margin_domain();
  EXPECT_FALSE(motion_stop_margin_lower_bound(domain, margin_box(), 26));
  const auto complete = motion_stop_margin_lower_bound(domain, margin_box(), 27);
  ASSERT_TRUE(complete);
  EXPECT_DOUBLE_EQ(*complete, 1);
  domain.map_fresh = false;
  EXPECT_FALSE(motion_stop_margin_lower_bound(domain, margin_box(), 1000));
}

TEST(P2MotionMargin, ExecutorReportsLiveEnvelopeAndClearsFaultedOrResetEvidence) {
  auto domain = margin_domain();
  auto state = state_at(Vec3::Zero());
  MotionExecutor executor;
  executor.reset(state);
  const auto live = update_at(executor, state, domain, 0);
  ASSERT_TRUE(live.valid);
  ASSERT_TRUE(live.stopping_envelope);
  ASSERT_TRUE(live.stop_margin_lower_bound_m);
  EXPECT_TRUE(motion_box_is_authorized(domain, *live.stopping_envelope, 20000));
  domain.map_fresh = false;
  const auto stale = update_at(executor, state, domain, .02);
  EXPECT_TRUE(stale.valid); // The retained map can still authorize stopping.
  EXPECT_TRUE(stale.stopping_envelope);
  EXPECT_FALSE(stale.stop_margin_lower_bound_m);
  executor.invalidate("test navigation fault");
  const auto fault = update_at(executor, state, domain, .04);
  EXPECT_EQ(fault.mode, MotionMode::Fault);
  EXPECT_FALSE(fault.stopping_envelope);
  EXPECT_FALSE(fault.stop_margin_lower_bound_m);

  // A new session with no authorized hold must not inherit old diagnostics.
  auto empty = std::make_shared<PlanningMap>(*domain.map);
  empty->free.clear();
  domain.map = empty;
  domain.map_fresh = true;
  executor.reset(state);
  const auto waiting = update_at(executor, state, domain, .06);
  EXPECT_FALSE(waiting.valid);
  EXPECT_FALSE(waiting.stopping_envelope);
  EXPECT_FALSE(waiting.stop_margin_lower_bound_m);
}

namespace {
MotionLimits ground_limits() {
  MotionLimits l;
  l.body_radius_m=.5; l.body_z_min_m=-.06; l.body_z_max_m=.5;
  l.tracking_position_tolerance_m=.03;
  return l;
}
MotionState ground_state() {
  auto s=state_at(Vec3(.039642,.009336,-.026169));
  s.velocity_enu=Vec3(.018756,.013451,-.017083);
  s.position_covariance_enu_m2=Eigen::Matrix3d::Identity()*.0336*.0336;
  s.position_sigma_m=.035;
  s.linear_velocity_covariance_enu_m2ps2=
      Vec3(.0456*.0456,.0466*.0466,.0376*.0376).asDiagonal();
  s.velocity_sigma_mps=.05;
  s.sample_stamp_ns=start_ros-40000000;
  s.receipt_steady_ns=start_steady-40000000;
  s.landed=true;s.land_sample_stamp_ns=start_ros;
  s.land_receipt_steady_ns=start_steady;
  return s;
}
MotionSafetyDomain ground_domain(const MotionState &s) {
  MotionSafetyDomain d;
  d.epoch=11;d.revision=1;d.authorization_revision=1;
  d.certificate_kind=MotionCertificateKind::GroundContact;
  d.column=ConfirmedColumn{Vec3(0,0,-.008242),1.5,-.358242,6.191758,true};
  GroundSupportAuthorization g;
  g.surveyed=true;g.survey_revision=123;g.session=42;g.localization_epoch=s.epoch;
  g.plane_z_m=0;g.plane_error_m=.01;
  g.ground_reference_enu=Vec3(0,0,-.008242);
  g.contact_points_flu={Vec3(-.1,-.1,.013),Vec3(-.1,.1,.013),
                        Vec3(.1,-.1,.013),Vec3(.1,.1,.013)};
  d.ground_support=g;
  return d;
}
void refresh_ground(MotionState &s,double t) {
  set_time(s,t);s.land_sample_stamp_ns=s.sample_stamp_ns;
  s.land_receipt_steady_ns=s.receipt_steady_ns;
}
void liftoff_domain(MotionSafetyDomain &d,MotionState &s) {
  s.armed=true;d.certificate_kind=MotionCertificateKind::LiftoffTransition;
  ++d.authorization_revision;
  d.ground_support->armed_ros_ns=start_ros;
  d.ground_support->armed_steady_ns=start_steady;
}
} // namespace

TEST(P2GroundMotion, OriginalOneMillimetreUndershootHasDistinctTypedAuthorization) {
  const MotionSafetyBox raw{Vec3(-.813199,-.827977,-.359272),Vec3(.893541,.858850,.753148)};
  auto state=ground_state();auto domain=ground_domain(state);
  auto strict=domain;strict.certificate_kind=MotionCertificateKind::AirborneStrict;
  strict.ground_support.reset();
  std::string reason;
  EXPECT_FALSE(motion_box_is_authorized(strict,raw,20000,&reason));
  EXPECT_EQ(reason,"UNKNOWN_MOTION_ENVELOPE");
  EXPECT_TRUE(motion_box_is_authorized(domain,raw,20000,&reason))<<reason;
  EXPECT_DOUBLE_EQ(raw.minimum.z(),-.359272);
  MotionExecutor executor;executor.reset(state,ground_limits());
  const auto update=executor.update(state,domain,start_ros,start_steady);
  ASSERT_TRUE(update.valid)<<update.reason;
  EXPECT_EQ(update.certificate_kind,MotionCertificateKind::GroundContact);
  ASSERT_TRUE(update.stopping_envelope);
  EXPECT_NEAR(update.stopping_envelope->minimum.z(),-.359272,2e-6);
  EXPECT_FALSE(update.strict_promotion_ready);
}

TEST(P2GroundMotion, GroundPermissionCannotWaiveOccupiedSideOrTop) {
  auto state=ground_state();auto d=ground_domain(state);
  const MotionSafetyBox box{Vec3(-.8,-.8,-.36),Vec3(.8,.8,.76)};
  std::string reason;
  auto map=std::make_shared<PlanningMap>();map->resolution=.25;
  map->bounds=Bounds{Key{-20,-20,-20},Key{20,20,30}};
  map->occupied.insert({0,0,-1});d.map=map;
  EXPECT_FALSE(motion_box_is_authorized(d,box,20000,&reason));
  EXPECT_EQ(reason,"OCCUPIED_MOTION_ENVELOPE");
  d.map.reset();auto side=box;side.maximum.x()=1.6;
  EXPECT_FALSE(motion_box_is_authorized(d,side,20000,&reason));
  auto top=box;top.maximum.z()=6.3;
  EXPECT_FALSE(motion_box_is_authorized(d,top,20000,&reason));
  auto below=box;below.maximum.z()=-.1;
  EXPECT_FALSE(motion_box_is_authorized(d,below,20000,&reason));
  EXPECT_EQ(reason,"GROUND_SUPPORT_ENVELOPE_BELOW_SURFACE");
}

TEST(P2GroundMotion, SupportNeedsActualLandingTimeEpochAndContactGeometry) {
  auto s=ground_state();auto d=ground_domain(s);const auto l=ground_limits();
  EXPECT_TRUE(motion_ground_support_reason(d,s,l,start_ros,start_steady).empty());
  auto stale=s;stale.land_receipt_steady_ns-=3000000000LL;
  EXPECT_EQ(motion_ground_support_reason(d,stale,l,start_ros,start_steady),
            "GROUND_SUPPORT_LANDING_EVIDENCE_STALE");
  auto high=d;high.ground_support->plane_z_m=.5;
  EXPECT_EQ(motion_ground_support_reason(high,s,l,start_ros,start_steady),
            "GROUND_SUPPORT_CONTACT_HEIGHT_INCONSISTENT");
  auto other=d;++other.ground_support->localization_epoch;
  EXPECT_EQ(motion_ground_support_reason(other,s,l,start_ros,start_steady),
            "MOTION_COORDINATE_EPOCH_CHANGED");
  auto missing=d;missing.ground_support->surveyed=false;
  EXPECT_EQ(motion_ground_support_reason(missing,s,l,start_ros,start_steady),
            "GROUND_SUPPORT_MODEL_INVALID");
  auto uncertain=s;
  uncertain.tilt_sigma_rad=d.ground_support->tilt_bound_rad/l.sigma_multiplier+.001;
  EXPECT_EQ(motion_ground_support_reason(d,uncertain,l,start_ros,start_steady),
            "GROUND_SUPPORT_TILT_EXCEEDED");
  s.landed=false;
  EXPECT_EQ(motion_ground_support_reason(d,s,l,start_ros,start_steady),
            "GROUND_SUPPORT_NOT_LANDED");
}

TEST(P2GroundMotion, LandedMayRemainTrueDuringBoundedMicroAscent) {
  auto s=ground_state();s.position_enu.z()=.2;s.velocity_enu.setZero();refresh_ground(s,0);
  auto d=ground_domain(s);liftoff_domain(d,s);
  auto l=ground_limits();l.minimum_leg_duration_s=4.5;
  auto plan=build_motion_plan(d,s,{s.position_enu,s.position_enu+Vec3(0,0,.02)},0,l);
  ASSERT_TRUE(plan.plan)<<plan.reason;
  EXPECT_GE(plan.plan->duration_s,4.5);
  EXPECT_EQ(plan.plan->certificate_kind,MotionCertificateKind::LiftoffTransition);
  EXPECT_GT(plan.plan->safety_boxes.back().maximum.z(),d.ground_support->max_rise_m);
  EXPECT_FALSE(build_motion_plan(d,s,{s.position_enu,s.position_enu+Vec3(.1,0,.02)},0,l).plan);
  EXPECT_FALSE(build_motion_plan(d,s,{s.position_enu,s.position_enu-Vec3(0,0,.01)},0,l).plan);
  EXPECT_FALSE(build_motion_plan(d,s,{s.position_enu,s.position_enu+Vec3(0,0,.02)},.1,l).plan);
  const Vec3 high=s.position_enu+Vec3(0,0,.8);
  EXPECT_FALSE(build_motion_plan(d,s,{s.position_enu,high},0,l).plan);
}

TEST(P2GroundMotion, AcceptedRoundoffCannotCreateForbiddenYawOrLateralMotion) {
  auto s=ground_state();s.position_enu.z()=.2;s.velocity_enu.setZero();refresh_ground(s,0);
  auto d=ground_domain(s);liftoff_domain(d,s);
  auto l=takeoff_transition_limits(ground_limits(),"A");l.minimum_leg_duration_s=4.5;
  const Vec3 goal=s.position_enu+Vec3(5e-7,-3e-7,.02);
  auto built=build_motion_plan(d,s,{s.position_enu,goal},s.yaw_rad+8e-7,l);
  ASSERT_TRUE(built.plan)<<built.reason;
  MotionExecutor executor;executor.reset(s,l);
  std::string reason;
  ASSERT_TRUE(executor.accept(*built.plan,s,d,l,start_ros,start_steady,&reason))<<reason;
  const auto initial=s.position_enu;
  for (int i=0;i<=100;++i) {
    const double t=built.plan->duration_s*i/100.;
    const auto ref=sample_motion_plan(*built.plan,t);
    EXPECT_DOUBLE_EQ(ref.position_enu.x(),initial.x());
    EXPECT_DOUBLE_EQ(ref.position_enu.y(),initial.y());
    EXPECT_DOUBLE_EQ(ref.velocity_enu.x(),0.);
    EXPECT_DOUBLE_EQ(ref.velocity_enu.y(),0.);
    EXPECT_DOUBLE_EQ(ref.yaw_rate_radps,0.);
    s.position_enu=ref.position_enu;s.velocity_enu=ref.velocity_enu;
    s.yaw_rad=ref.yaw_rad;s.yaw_rate_radps=ref.yaw_rate_radps;refresh_ground(s,t);
    const auto report=executor.update(s,d,s.sample_stamp_ns,s.receipt_steady_ns);
    EXPECT_TRUE(report.valid)<<report.reason;
  }
  const Vec3 invalid=initial+Vec3(2e-6,0,.02);
  s.position_enu=initial;s.velocity_enu.setZero();refresh_ground(s,0);
  EXPECT_FALSE(build_motion_plan(d,s,{initial,invalid},s.yaw_rad,l).plan);
  EXPECT_FALSE(build_motion_plan(d,s,{initial,initial+Vec3(0,0,.02)},s.yaw_rad+2e-6,l).plan);
}

TEST(P2GroundMotion, ExpiredTransitionCannotBeRenewedByFreshNavigation) {
  auto s=ground_state();s.velocity_enu.setZero();refresh_ground(s,0);
  auto d=ground_domain(s);liftoff_domain(d,s);d.ground_support->max_transition_s=.1;
  MotionExecutor e;e.reset(s,ground_limits());
  ASSERT_TRUE(e.update(s,d,start_ros,start_steady).valid);
  MotionUpdate result;
  for(int i=1;i<=6;++i) {
    refresh_ground(s,i*.02);
    result=e.update(s,d,s.sample_stamp_ns,s.receipt_steady_ns);
  }
  EXPECT_EQ(result.mode,MotionMode::Fault);
  EXPECT_EQ(result.reason,"GROUND_SUPPORT_TRANSITION_TIMEOUT");
}

TEST(P2GroundMotion, StrictPromotionWaitsForRealAirborneFullBoxAndPreservesReference) {
  auto s=ground_state();s.velocity_enu.setZero();s.position_enu.z()=.5;
  refresh_ground(s,0);auto d=ground_domain(s);liftoff_domain(d,s);
  MotionExecutor e;e.reset(s,ground_limits());
  auto initial=e.update(s,d,start_ros,start_steady);
  ASSERT_TRUE(initial.valid)<<initial.reason;
  EXPECT_FALSE(initial.strict_promotion_ready); // landed still true
  std::string error;
  EXPECT_FALSE(e.promote_to_strict(s,d,start_ros,start_steady,&error));
  EXPECT_EQ(e.mode(),MotionMode::Hold);
  s.landed=false;refresh_ground(s,.02);
  const auto ready=e.update(s,d,s.sample_stamp_ns,s.receipt_steady_ns);
  ASSERT_TRUE(ready.strict_promotion_ready)<<ready.strict_promotion_reason;
  ASSERT_TRUE(e.promote_to_strict(s,d,s.sample_stamp_ns,s.receipt_steady_ns,&error))<<error;
  auto strict=d;strict.certificate_kind=MotionCertificateKind::AirborneStrict;
  ++strict.authorization_revision;strict.ground_support.reset();strict.column->z_min_m=.01;
  refresh_ground(s,.04);const auto accepted=e.update(s,strict,s.sample_stamp_ns,s.receipt_steady_ns);
  ASSERT_TRUE(accepted.valid)<<accepted.reason;
  EXPECT_EQ(accepted.certificate_kind,MotionCertificateKind::AirborneStrict);
  EXPECT_TRUE(accepted.sample.position_enu.isApprox(ready.sample.position_enu,1e-14));
  EXPECT_TRUE(accepted.sample.velocity_enu.isApprox(ready.sample.velocity_enu,1e-14));
  EXPECT_TRUE(accepted.sample.acceleration_enu.isApprox(ready.sample.acceleration_enu,1e-14));
  refresh_ground(s,.06);const auto rollback=e.update(s,d,s.sample_stamp_ns,s.receipt_steady_ns);
  EXPECT_EQ(rollback.mode,MotionMode::Fault);
  EXPECT_EQ(rollback.reason,"MOTION_AUTHORIZATION_REGRESSION");
}

TEST(P2GroundMotion, AuthorizationRevisionAndSurveyIdentityBindEveryPlan) {
  auto s=ground_state();s.velocity_enu.setZero();refresh_ground(s,0);
  auto d=ground_domain(s);liftoff_domain(d,s);auto l=ground_limits();
  auto result=build_motion_plan(d,s,{s.position_enu,s.position_enu+Vec3(0,0,.02)},0,l);
  ASSERT_TRUE(result.plan)<<result.reason;
  auto later=d;++later.authorization_revision;
  EXPECT_FALSE(motion_plan_is_authorized(later,*result.plan,0,l));
  later=d;++later.ground_support->survey_revision;
  EXPECT_FALSE(motion_plan_is_authorized(later,*result.plan,0,l));
  later=d;later.certificate_kind=MotionCertificateKind::AirborneStrict;later.ground_support.reset();
  EXPECT_FALSE(motion_plan_is_authorized(later,*result.plan,0,l));
}

TEST(P2GroundRuntime, StrictAckLatchesUntilTaskAcknowledgesAndNeverRegresses) {
  std::atomic<int> publications{0};
  MotionRuntime runtime([]{return monotonic_now();},[&](const MotionSample &,int64_t){++publications;});
  MotionRuntimeInput input;input.state=ground_state();input.state.position_enu.z()=.5;
  input.state.velocity_enu.setZero();input.state.armed=true;input.state.landed=false;
  input.domain=ground_domain(input.state);input.domain.certificate_kind=MotionCertificateKind::LiftoffTransition;
  input.domain.authorization_revision=2;input.domain.ground_support->armed_ros_ns=monotonic_now();
  input.domain.ground_support->armed_steady_ns=input.domain.ground_support->armed_ros_ns;
  input.session=42;input.enabled=true;input.permit=false;input.request_strict_promotion=true;
  auto strict=ground_limits();strict.tracking_position_tolerance_m=.1;
  strict.policy_id="airborne-strict-v2";strict.policy_revision=2;
  input.strict_limits=strict;
  input.limits=takeoff_transition_limits(strict,"C");input.settle_dwell_s=.05;input.target=input.state.position_enu;
  auto feed=[&]{const auto now=monotonic_now();input.state.sample_stamp_ns=now;
    input.state.receipt_steady_ns=now;input.state.land_sample_stamp_ns=now;
    input.state.land_receipt_steady_ns=now;runtime.input(input);};
  ASSERT_TRUE(eventually([&]{feed();return runtime.report().certificate_kind==MotionCertificateKind::AirborneStrict;}));
  EXPECT_EQ(runtime.report().authorization_revision,3u);
  ASSERT_TRUE(runtime.report().strict_ack);
  const auto committed=runtime.report().strict_ack;
  EXPECT_EQ(committed->limits.policy_id,"airborne-strict-v2");
  for(int i=0;i<6;++i){feed();std::this_thread::sleep_for(std::chrono::milliseconds(20));}
  EXPECT_EQ(runtime.report().certificate_kind,MotionCertificateKind::AirborneStrict);
  EXPECT_EQ(runtime.report().strict_ack,committed);
  EXPECT_EQ(runtime.report().policy_id,"airborne-strict-v2");
  EXPECT_GT(publications,0);
  input.domain.authorization_revision=9; // a new ground policy is not an old ACK
  ASSERT_TRUE(eventually([&]{feed();return runtime.report().mode==MotionMode::Fault;}));
  EXPECT_EQ(runtime.report().reason,"MOTION_AUTHORIZATION_REGRESSION");
}

TEST(P2GroundRuntime, PreparedGroundPlanCannotCrossAuthorizationRevision) {
  std::atomic<int> attempts{0};
  MotionRuntime runtime([]{return monotonic_now();},[](const MotionSample &,int64_t){},
    [&](const MotionSafetyDomain &domain,const MotionState &state,const Path &path,
        double yaw,const MotionLimits &limits,const Cancel &cancel){
      ++attempts;auto obsolete=domain;--obsolete.authorization_revision;
      return build_motion_plan(obsolete,state,path,yaw,limits,cancel);
    });
  MotionRuntimeInput input;input.state=ground_state();input.state.velocity_enu.setZero();
  input.domain=ground_domain(input.state);liftoff_domain(input.domain,input.state);
  input.domain.ground_support->armed_ros_ns=monotonic_now();
  input.domain.ground_support->armed_steady_ns=input.domain.ground_support->armed_ros_ns;
  input.domain.authorization_revision=3;input.session=42;input.enabled=input.permit=true;
  input.target=input.state.position_enu+Vec3(0,0,.02);input.limits=ground_limits();input.settle_dwell_s=0;
  ASSERT_TRUE(eventually([&]{const auto now=monotonic_now();input.state.sample_stamp_ns=now;
    input.state.receipt_steady_ns=now;input.state.land_sample_stamp_ns=now;
    input.state.land_receipt_steady_ns=now;runtime.input(input);
    return runtime.report().reason.rfind("MOTION_PLAN_UNAVAILABLE:",0)==0;}));
  EXPECT_GT(attempts,0);EXPECT_EQ(runtime.report().mode,MotionMode::Hold);
  EXPECT_TRUE(runtime.report().sample.position_enu.isApprox(input.state.position_enu,1e-12));
}

TEST(P2GroundRuntime, ProvenReserveAbsorbsAxisBinJitterWithoutRestartingBootstrap) {
  std::atomic<int> preparations{0};
  std::atomic<double> proved_z{0.};
  MotionRuntime runtime([]{return monotonic_now();},[](const MotionSample &,int64_t){},
    [&](const MotionSafetyDomain &domain,const MotionState &state,const Path &path,
        double yaw,const MotionLimits &limits,const Cancel &cancel){
      ++preparations;
      proved_z=motion_position_axis_sigma_m(state).z();
      return build_motion_plan(domain,state,path,yaw,limits,cancel);
    });
  MotionRuntimeInput input;input.state=ground_state();input.state.velocity_enu.setZero();
  input.state.armed=true;input.domain=ground_domain(input.state);
  input.domain.certificate_kind=MotionCertificateKind::LiftoffTransition;
  input.domain.ground_support->armed_ros_ns=monotonic_now();
  input.domain.ground_support->armed_steady_ns=input.domain.ground_support->armed_ros_ns;
  input.session=42;input.enabled=input.permit=true;input.generation=1;
  input.limits=ground_limits();input.limits.minimum_leg_duration_s=4.5;
  input.settle_dwell_s=.02;input.target=input.state.position_enu+Vec3(0,0,.02);
  auto feed=[&]{const auto now=monotonic_now();input.state.sample_stamp_ns=now;
    input.state.receipt_steady_ns=now;input.state.land_sample_stamp_ns=now;
    input.state.land_receipt_steady_ns=now;runtime.input(input);};
  ASSERT_TRUE(eventually([&]{feed();return runtime.report().mode==MotionMode::Tracking;}));
  EXPECT_GE(proved_z.load(),.04);
  const int accepted_preparations=preparations.load();
  input.state.position_covariance_enu_m2(2,2)=.0348*.0348;
  input.state.position_sigma_m=.036;
  for (int i=0;i<12;++i) {feed();std::this_thread::sleep_for(std::chrono::milliseconds(20));}
  EXPECT_EQ(runtime.report().mode,MotionMode::Tracking)<<runtime.report().reason;
  EXPECT_EQ(preparations.load(),accepted_preparations);
  EXPECT_DOUBLE_EQ(input.state.position_covariance_enu_m2(2,2),.0348*.0348);
}

TEST(P2TrackingGuard, PredictiveRiskUsesNormAndEveryDirectionalBound) {
  auto state = state_at();
  MotionLimits limits;
  limits.tracking_position_tolerance_m = .10;
  limits.tracking_velocity_tolerance_mps = .25;
  MotionSample reference;
  reference.position_enu = state.position_enu + Vec3(.03, .04, 0);
  reference.velocity_enu = Vec3(0, 0, .10);
  EXPECT_NEAR(motion_tracking_risk_ratio(state, reference, limits), .8, 1e-12);
  // Correlated uncertainty may provide a large scalar bound while a vertical
  // projection stays narrow. The soft guard must honor that narrow axis too.
  state.position_sigma_m = .05;
  state.position_covariance_enu_m2 = Vec3(.0025, .0025, .0001).asDiagonal();
  reference.position_enu = state.position_enu + Vec3(0, 0, .06);
  EXPECT_NEAR(motion_tracking_risk_ratio(state, reference, limits), .75, 1e-12);
}

TEST(P2TrackingGuard, GroundedVehicleBrakesBeforeHardGateWithoutReanchoring) {
  auto state = state_at();
  auto domain = free_domain();
  MotionLimits limits;
  limits.tracking_position_tolerance_m = .10;
  limits.minimum_leg_duration_s = 4.5;
  limits.tracking_guard.enabled = true;
  const auto plan = make_plan(domain, state, state.position_enu + Vec3(0, 0, .20), limits);
  MotionExecutor executor;
  executor.reset(state, limits);
  ASSERT_TRUE(executor.accept(plan, state, domain, limits, start_ros, start_steady));
  bool braked = false, held = false;
  uint64_t serial = 0;
  double hold_height = 0;
  for (int step = 1; step <= 500; ++step) {
    const double time = step * .02;
    const auto out = update_at(executor, state, domain, time);
    ASSERT_TRUE(out.valid) << out.reason;
    ASSERT_NE(out.mode, MotionMode::Fault) << out.reason;
    if (!braked && out.mode == MotionMode::Braking) {
      braked = true;
      serial = out.tracking_soft_stop_serial;
      EXPECT_EQ(serial, 1u);
      EXPECT_GE(out.tracking_risk_ratio, .60);
      EXPECT_LT((out.sample.position_enu - state.position_enu).norm(), .10);
      const auto nominal = sample_motion_plan(plan, time);
      EXPECT_TRUE(out.sample.position_enu.isApprox(nominal.position_enu, 1e-12));
      EXPECT_TRUE(out.sample.velocity_enu.isApprox(nominal.velocity_enu, 1e-12));
    }
    if (braked && out.mode == MotionMode::Hold) {
      if (!held) hold_height = out.sample.position_enu.z();
      held = true;
      EXPECT_DOUBLE_EQ(out.sample.position_enu.z(), hold_height);
      EXPECT_GT(hold_height, state.position_enu.z());
      EXPECT_EQ(out.tracking_soft_stop_serial, serial);
      EXPECT_TRUE(out.sample.velocity_enu.isZero());
    }
  }
  EXPECT_TRUE(braked);
  EXPECT_TRUE(held);
  // The original hard gate remains active during recovery HOLD.
  state.position_enu.z() -= .11;
  const auto fault = update_at(executor, state, domain, 10.02);
  EXPECT_EQ(fault.mode, MotionMode::Fault);
  EXPECT_EQ(fault.reason, "MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE");
}

TEST(P2TrackingGuard, RecoveryNeedsNewLowRiskSamplesAndNeverRenewsDeadline) {
  MotionTrackingRecovery recovery;
  MotionTrackingGuardPolicy policy;
  auto state = state_at();
  MotionUpdate report;
  report.valid = true;
  report.mode = MotionMode::Braking;
  report.tracking_soft_stop_serial = 1;
  recovery.update(report, state, policy, start_steady, 2);
  ASSERT_TRUE(recovery.blocked());
  EXPECT_EQ(report.tracking_recovery_attempts, 1u);
  report.mode = MotionMode::Hold;
  report.stopped = true;
  report.tracking_risk_ratio = .2;
  recovery.update(report, state, policy, start_steady + 100000000, 2);
  // Many loop ticks carrying the same navigation sample are one observation.
  recovery.update(report, state, policy, start_steady + 600000000, 2);
  EXPECT_TRUE(recovery.blocked());
  state.sample_stamp_ns += 100000000;
  recovery.update(report, state, policy, start_steady + 700000000, 2);
  state.sample_stamp_ns += 300000000;
  recovery.update(report, state, policy, start_steady + 800000000, 2);
  EXPECT_FALSE(recovery.blocked());
  EXPECT_EQ(report.tracking_recovery_reason, "MOTION_TRACKING_RECOVERED_REPLAN");
  report.tracking_soft_stop_serial = 2;
  report.tracking_risk_ratio = .5;
  recovery.update(report, state, policy, start_steady + 1000000000, 2);
  state.sample_stamp_ns += 100000000;
  recovery.update(report, state, policy, start_steady + 3900000000, 2);
  EXPECT_FALSE(report.tracking_recovery_failed);
  // A fresh sample or new planner/mission generation cannot refresh the wait.
  state.sample_stamp_ns += 100000000;
  recovery.update(report, state, policy, start_steady + 4100000000, 2);
  EXPECT_TRUE(report.tracking_recovery_failed);
  EXPECT_EQ(report.tracking_recovery_reason, "MOTION_TRACKING_RECOVERY_TIMEOUT");
  report.tracking_risk_ratio = 0;
  state.sample_stamp_ns += 1000000000;
  recovery.update(report, state, policy, start_steady + 6000000000, 2);
  EXPECT_TRUE(recovery.blocked());
  EXPECT_TRUE(report.valid); // Trusted navigation permits controlled landing.
}

TEST(P2TrackingGuard, ThirdRecoveryCannotAcquireANewTakeoffBudget) {
  MotionTrackingRecovery recovery;
  MotionTrackingGuardPolicy policy;
  policy.recovery_dwell_s = 0;
  auto state = state_at();
  MotionUpdate report;
  report.valid = report.stopped = true;
  report.mode = MotionMode::Hold;
  for (uint64_t serial = 1; serial <= 3; ++serial) {
    report.tracking_soft_stop_serial = serial;
    for (int sample = 0; sample < 3; ++sample) {
      state.sample_stamp_ns += 10000000;
      recovery.update(report, state, policy,
                      start_steady + int64_t(serial * 100000000 + sample * 10000000), 2);
    }
    EXPECT_EQ(report.tracking_recovery_attempts, serial);
    EXPECT_EQ(report.tracking_recovery_failed, serial == 3);
  }
  EXPECT_EQ(report.tracking_recovery_reason,
            "MOTION_TRACKING_RECOVERY_ATTEMPTS_EXHAUSTED");
}

TEST(P2TrackingGuard, RuntimeCannotRestartGroundedGoalAcrossRecoveryLatch) {
  std::atomic<int> preparations{0};
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {},
      [&](const MotionSafetyDomain &domain, const MotionState &state, const Path &path,
          double yaw, const MotionLimits &limits, const Cancel &cancel) {
        ++preparations;
        return build_motion_plan(domain, state, path, yaw, limits, cancel);
      });
  MotionRuntimeInput input;
  input.state = state_at();
  input.domain = free_domain();
  input.target = input.state.position_enu + Vec3(0, 0, .20);
  input.enabled = input.permit = true;
  input.session = 42;
  input.generation = 1;
  input.settle_dwell_s = 0;
  input.max_tracking_recovery_attempts = 2;
  input.limits.tracking_position_tolerance_m = .10;
  input.limits.tracking_guard.enabled = true;
  input.limits.tracking_guard.recovery_wait_s = .4;
  input.limits.tracking_guard.recovery_dwell_s = .3;
  bool saw_recovery = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (std::chrono::steady_clock::now() < deadline) {
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    const auto report = runtime.report();
    if (report.tracking_recovery_active) {
      saw_recovery = true;
      input.generation = 2; // A new task cannot bypass the execution latch.
    }
    runtime.input(input);
    if (report.tracking_recovery_failed) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto failed = runtime.report();
  EXPECT_TRUE(saw_recovery);
  EXPECT_TRUE(failed.valid) << failed.reason;
  // The settle-based recovery may clear the latch while the vehicle is at the
  // hold point; the runtime still refuses the unreachable goal and exhausts
  // the bounded attempts instead of accepting it silently.
  EXPECT_TRUE(failed.tracking_recovery_failed);
  EXPECT_GE(failed.tracking_recovery_attempts, 1u);
  EXPECT_GE(preparations.load(), 1);
  EXPECT_GT(failed.sample.position_enu.z(), input.state.position_enu.z());
  runtime.disable();
}

TEST(P2TrackingGuard, RebindingExecutionCannotClearFailedSessionRecovery) {
  MotionTrackingRecovery recovery;
  MotionTrackingGuardPolicy policy;
  policy.recovery_wait_s = .3;
  auto state = state_at();
  MotionUpdate report;
  report.valid = true;
  report.mode = MotionMode::Hold;
  report.tracking_soft_stop_serial = 1;
  report.tracking_risk_ratio = .6;
  recovery.update(report, state, policy, start_steady, 2);
  recovery.update(report, state, policy, start_steady + 400000000, 2);
  ASSERT_TRUE(report.tracking_recovery_failed);
  recovery.rebind_execution_serial();
  report.tracking_soft_stop_serial = 0;
  report.tracking_risk_ratio = 0;
  report.stopped = true;
  recovery.update(report, state, policy, start_steady + 500000000, 2);
  EXPECT_TRUE(recovery.blocked());
  EXPECT_TRUE(report.tracking_recovery_failed);
  EXPECT_EQ(report.tracking_recovery_attempts, 1u);
  recovery.reset(); // Only a new task session is allowed to do this.
  recovery.update(report, state, policy, start_steady + 600000000, 2);
  EXPECT_FALSE(recovery.blocked());
  EXPECT_EQ(report.tracking_recovery_attempts, 0u);
}

TEST(P2RoundedEnvelope, RemovesOnlyFictitiousCornersAndStillRejectsRealContact) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .05;
  MotionSafetyDomain domain;
  domain.map = map;
  domain.column = ConfirmedColumn{Vec3::Zero(), 1.5, 0., 4., true};
  MotionSafetyBox box{Vec3(-1.15, -1.15, 1.5), Vec3(1.15, 1.15, 2.5)};
  EXPECT_FALSE(motion_box_is_authorized(domain, box, 300000));
  box.rounded = true;
  box.reference_minimum = Vec3(-.6, -.6, 2);
  box.reference_maximum = Vec3(.6, .6, 2);
  box.horizontal_radius_m = .55;
  // Farthest physical point: sqrt(.6^2+.6^2)+.55 < 1.5.
  EXPECT_TRUE(motion_box_is_authorized(domain, box, 300000));
  map->occupied.insert({-23,-23,40}); // nearest disc distance sqrt(.5^2+.5^2) > .55
  EXPECT_TRUE(motion_box_is_authorized(domain, box, 300000));
  map->occupied.insert({22,0,40}); // real swept footprint reaches x=1.15
  EXPECT_FALSE(motion_box_is_authorized(domain, box, 300000));
  map->occupied.clear();
  domain.column->radius_m = 1.3; // genuinely insufficient, even after removing corners
  EXPECT_FALSE(motion_box_is_authorized(domain, box, 300000));
}

TEST(P2RoundedEnvelope, ClosedTangencyAndUnknownAreNotRoundedAway) {
  auto map = std::make_shared<PlanningMap>(); map->resolution = .25;
  MotionSafetyDomain domain; domain.map = map;
  domain.column = ConfirmedColumn{Vec3::Zero(), 1.5, 0, 4, true};
  MotionSafetyBox box{Vec3(-.5,-.5,1.5),Vec3(.5,.5,2.5)};
  box.rounded = true; box.reference_minimum = box.reference_maximum = Vec3(0,0,2);
  box.horizontal_radius_m = .5;
  ASSERT_TRUE(motion_box_is_authorized(domain,box,20000));
  map->occupied.insert({2,0,8}); // closed tangency at x=.5
  EXPECT_FALSE(motion_box_is_authorized(domain,box,20000));
  map->occupied.clear(); domain.column.reset();
  EXPECT_FALSE(motion_box_is_authorized(domain,box,20000));
  box.horizontal_radius_m = .2; // inconsistent broad-phase metadata cannot shrink checks
  EXPECT_FALSE(motion_box_is_authorized(domain,box,20000));
}

TEST(P2TransitionPolicy, NamedProfilesDoNotAlterStrictDefaultsOrMeasurements) {
  MotionLimits strict; strict.tracking_position_tolerance_m=.1;strict.body_radius_m=.5;
  strict.policy_id="airborne-strict-v2";strict.policy_revision=2;
  for (const auto &id : {"A","B","C","D"}) {
    const auto transition=takeoff_transition_limits(strict,id);
    EXPECT_DOUBLE_EQ(transition.tracking_guard.trigger_ratio,.8);
    EXPECT_DOUBLE_EQ(transition.tracking_guard.recover_ratio,.55);
    EXPECT_DOUBLE_EQ(transition.tracking_guard.recovery_wait_s,5.);
    EXPECT_DOUBLE_EQ(transition.sigma_multiplier,strict.sigma_multiplier);
    EXPECT_DOUBLE_EQ(transition.map_margin_m,strict.map_margin_m);
    EXPECT_GE(transition.body_radius_m,.48);
  }
  EXPECT_DOUBLE_EQ(strict.tracking_position_tolerance_m,.1);
  EXPECT_DOUBLE_EQ(strict.tracking_guard.trigger_ratio,.6);
  EXPECT_THROW(takeoff_transition_limits(strict,"unbounded"),std::invalid_argument);
}

TEST(P2TransitionPolicy, StrictAckRecertifiesTighterPolicyWithoutReferenceJump) {
  auto s=ground_state();s.position_enu.z()=.7;s.velocity_enu.setZero();s.landed=false;
  refresh_ground(s,0);auto domain=ground_domain(s);liftoff_domain(domain,s);
  auto strict=ground_limits();strict.tracking_position_tolerance_m=.1;
  strict.policy_id="airborne-strict-v2";strict.policy_revision=2;
  auto relaxed=takeoff_transition_limits(strict,"C");
  MotionExecutor executor;executor.reset(s,relaxed);
  const auto first=executor.update(s,domain,start_ros,start_steady);
  ASSERT_TRUE(first.valid)<<first.reason;
  s.position_enu.x()+=.14;refresh_ground(s,.02);
  const auto shifted=executor.update(s,domain,s.sample_stamp_ns,s.receipt_steady_ns);
  ASSERT_TRUE(shifted.valid)<<shifted.reason;
  std::string error;
  EXPECT_FALSE(executor.can_promote_to_strict(s,domain,strict,s.sample_stamp_ns,s.receipt_steady_ns,&error));
  EXPECT_EQ(executor.mode(),MotionMode::Hold);
  s.position_enu.x()-=.14;refresh_ground(s,.04);
  ASSERT_TRUE(executor.update(s,domain,s.sample_stamp_ns,s.receipt_steady_ns).valid);
  ASSERT_TRUE(executor.promote_to_strict(s,domain,strict,s.sample_stamp_ns,s.receipt_steady_ns,&error))<<error;
  auto airborne=domain;airborne.certificate_kind=MotionCertificateKind::AirborneStrict;
  ++airborne.authorization_revision;airborne.ground_support.reset();airborne.column->z_min_m=.01;
  refresh_ground(s,.06);
  const auto ack=executor.update(s,airborne,s.sample_stamp_ns,s.receipt_steady_ns);
  ASSERT_TRUE(ack.valid)<<ack.reason;
  EXPECT_EQ(ack.policy_id,strict.policy_id);
  EXPECT_EQ(ack.strict_promotion_stamp_ns, start_ros + 40000000);
  EXPECT_DOUBLE_EQ(ack.effective_limits.tracking_position_tolerance_m,.1);
  EXPECT_TRUE(ack.sample.position_enu.isApprox(first.sample.position_enu,1e-14));
  EXPECT_TRUE(ack.sample.velocity_enu.isApprox(first.sample.velocity_enu,1e-14));
  EXPECT_TRUE(ack.sample.acceleration_enu.isApprox(first.sample.acceleration_enu,1e-14));
  ASSERT_TRUE(ack.strict_ack);
  const auto proof=ack.strict_ack;
  EXPECT_EQ(proof->ros_stamp_ns,start_ros+40000000);
  EXPECT_EQ(proof->state.sample_stamp_ns,start_ros+40000000);
  EXPECT_EQ(proof->authorization_revision,airborne.authorization_revision);
  EXPECT_TRUE(proof->reference.position_enu.isApprox(first.sample.position_enu,1e-14));
  s.velocity_enu.x()=strict.stop_speed_mps+.01;refresh_ground(s,.08);
  const auto later=executor.update(s,airborne,s.sample_stamp_ns,s.receipt_steady_ns);
  ASSERT_TRUE(later.valid)<<later.reason;
  EXPECT_FALSE(later.stopped);
  EXPECT_EQ(later.strict_ack,proof);
  EXPECT_TRUE(proof->state.velocity_enu.isZero());
  executor.reset(s,strict);
  EXPECT_FALSE(executor.update(s,airborne,s.sample_stamp_ns,s.receipt_steady_ns).strict_ack);
}

TEST(P2ReferenceGovernor, PreviewIsAdvisoryAndTimesAreFixedWithConsistentDerivatives) {
  auto state=state_at(); MotionLimits limits;
  limits.minimum_leg_duration_s=4.5;limits.tracking_position_tolerance_m=.1;
  auto nominal=make_plan(free_domain(),state,state.position_enu+Vec3(0,0,.2),limits);
  limits.reference_duration_scale=1.25;
  auto slow=make_plan(free_domain(),state,state.position_enu+Vec3(0,0,.2),limits);
  EXPECT_NEAR(slow.duration_s,nominal.duration_s*1.25,1e-12);
  const auto n=sample_motion_plan(nominal,nominal.duration_s*.3);
  const auto s=sample_motion_plan(slow,slow.duration_s*.3);
  EXPECT_TRUE(n.position_enu.isApprox(s.position_enu,1e-12));
  EXPECT_TRUE((n.velocity_enu/1.25).isApprox(s.velocity_enu,1e-12));
  EXPECT_TRUE((n.acceleration_enu/(1.25*1.25)).isApprox(s.acceleration_enu,1e-12));
  EXPECT_LT(motion_reference_preview_risk(slow,state,limits,0),
            motion_reference_preview_risk(nominal,state,limits,0));
  auto stale_policy=limits;stale_policy.policy_revision=1;
  EXPECT_FALSE(motion_plan_is_authorized(free_domain(),slow,0,stale_policy));
}

TEST(P2ReferenceGovernor, NoCandidateUsesBoundedRecoveryAndKeepsIssuedHold) {
  std::atomic<int> preparations{0};
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {},
      [&](const MotionSafetyDomain &domain, const MotionState &state, const Path &path,
          double yaw, const MotionLimits &limits, const Cancel &cancel) {
        ++preparations;
        return build_motion_plan(domain, state, path, yaw, limits, cancel);
      });
  MotionRuntimeInput in;
  in.state = ground_state();
  in.state.velocity_enu.setZero();
  in.state.armed = true;
  in.domain = ground_domain(in.state);
  in.domain.certificate_kind = MotionCertificateKind::LiftoffTransition;
  in.domain.ground_support->armed_ros_ns = monotonic_now();
  in.domain.ground_support->armed_steady_ns = in.domain.ground_support->armed_ros_ns;
  in.session = 42;
  in.enabled = in.permit = true;
  in.generation = 1;
  in.settle_dwell_s = 0.;
  in.max_tracking_recovery_attempts = 2;
  in.target = in.state.position_enu + Vec3(0, 0, .2);
  in.limits = takeoff_transition_limits(ground_limits(), "A");
  in.limits.reference_governor = true;
  // Force both advisory previews to reject while the stationary HOLD remains
  // valid. An unattainable sample count tests the finite recovery deadline.
  in.limits.tracking_guard.trigger_ratio = .0001;
  in.limits.tracking_guard.recover_ratio = .00001;
  in.limits.tracking_guard.recovery_wait_s = .2;
  in.limits.tracking_guard.recovery_dwell_s = .1;
  in.limits.tracking_guard.recovery_min_samples = 1000;
  ASSERT_TRUE(eventually([&] {
    const auto now = monotonic_now();
    in.state.sample_stamp_ns = in.state.receipt_steady_ns = now;
    in.state.land_sample_stamp_ns = in.state.land_receipt_steady_ns = now;
    runtime.input(in);
    return runtime.report().tracking_recovery_failed;
  }));
  const auto failed = runtime.report();
  EXPECT_TRUE(failed.valid) << failed.reason;
  EXPECT_EQ(failed.mode, MotionMode::Hold);
  EXPECT_EQ(failed.tracking_recovery_attempts, 1u);
  EXPECT_EQ(preparations.load(), 2); // Exactly the two fixed-duration previews.
  EXPECT_TRUE(failed.sample.position_enu.isApprox(in.state.position_enu, 1e-12));
  EXPECT_TRUE(failed.sample.velocity_enu.isZero());
}

TEST(P2MotionAdmission, TriesTimingBeforeShorteningAndPreservesTheChosenProof) {
  const auto hold = state_at();
  const Vec3 goal = hold.position_enu + Vec3(2, 0, 0);
  auto limits = MotionLimits{};
  limits.robust_airborne_admission = true;
  const auto domain = free_domain();
  std::vector<std::pair<double, double>> trials;
  const auto prepare = [&](const auto &map, const auto &anchor, const Path &path,
                           double yaw, const auto &timing, const auto &cancel) {
    const double length = (path.back() - anchor.position_enu).norm();
    trials.emplace_back(length, timing.reference_duration_scale);
    if (length == 1. && timing.reference_duration_scale == 1.25)
      return build_motion_plan(map, anchor, path, yaw, timing, cancel);
    MotionPlanResult rejected;
    rejected.reason = "UNKNOWN_MOTION_ENVELOPE";
    return rejected;
  };
  const auto result = prepare_airborne_leg(domain, hold, goal, 0., limits, .7, {}, prepare);
  const std::vector<std::pair<double, double>> expected{{2., 1.}, {2., 1.25},
                                                        {1., 1.}, {1., 1.25}};
  EXPECT_EQ(trials, expected);
  ASSERT_TRUE(result.plan) << result.reason;
  EXPECT_DOUBLE_EQ(result.plan->route.back().x(), 1.);
  EXPECT_DOUBLE_EQ(result.plan->reference_duration_scale, 1.25);
}

TEST(P2MotionRuntime, LockedAdmissionDoesNotReuseLateProofOrTryAlternatives) {
  const Vec3 goal(.65, 0., 2.);
  std::atomic<bool> first_started{false}, unexpected_request{false};
  std::atomic<int> preparations{0};
  MotionRuntime runtime(
      monotonic_now, [](const MotionSample &, int64_t) {},
      [&](const MotionSafetyDomain &domain, const MotionState &hold,
          const Path &path, double heading, const MotionLimits &limits,
          const Cancel &) {
        if (++preparations == 1) {
          unexpected_request = limits.reference_duration_scale != 1.25 ||
              (path.back() - goal).norm() > 1e-9;
          first_started = true;
          // Deliberately produce an old successful result after cancellation.
          std::this_thread::sleep_for(std::chrono::milliseconds(120));
          return build_motion_plan(domain, hold, path, heading, limits);
        }
        if (limits.reference_duration_scale != 1. || (path.back() - goal).norm() > 1e-9)
          unexpected_request = true;
        MotionPlanResult rejected;
        rejected.reason = "UNKNOWN_MOTION_ENVELOPE";
        return rejected;
      });
  MotionRuntimeInput input;
  input.state = state_at();
  input.domain = free_domain();
  input.target = goal;
  input.enabled = input.permit = true;
  input.session = 42;
  input.generation = 1;
  input.settle_dwell_s = 0.;
  input.minimum_short_leg_m = .25;
  input.limits.robust_airborne_admission = true;
  input.admission_duration_scale = 1.25;
  input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
  runtime.input(input);
  ASSERT_TRUE(eventually([&] { return first_started.load(); }));

  // Use the same generation so the duration lock itself has to reject the old
  // proof. A failed exact candidate must never shorten or change scale.
  input.admission_duration_scale = 1.;
  ASSERT_TRUE(eventually([&] {
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    runtime.input(input);
    return runtime.report().reason == "MOTION_PLAN_UNAVAILABLE: UNKNOWN_MOTION_ENVELOPE";
  }));
  const auto report = runtime.report();
  EXPECT_TRUE(report.valid);
  EXPECT_EQ(report.mode, MotionMode::Hold);
  EXPECT_FALSE(report.admission_generation);
  EXPECT_EQ(preparations.load(), 2);
  EXPECT_FALSE(unexpected_request.load());
  runtime.disable();
}

TEST(P2MotionRuntime, LockedAdmissionPreflightPublishesHoldUntilReleased) {
  std::atomic<bool> released{false}, moved_in_preflight{false};
  std::atomic<int> preparations{0};
  const Vec3 start(0., 0., 2.);
  MotionRuntime runtime(
      monotonic_now,
      [&](const MotionSample &sample, int64_t) {
        if (!released && (sample.position_enu - start).norm() > 1e-9)
          moved_in_preflight = true;
      },
      [&](const MotionSafetyDomain &domain, const MotionState &hold,
          const Path &path, double heading, const MotionLimits &limits,
          const Cancel &cancelled) {
        ++preparations;
        return build_motion_plan(domain, hold, path, heading, limits, cancelled);
      });
  MotionRuntimeInput input;
  input.state = state_at(start);
  input.domain = free_domain();
  input.target = Vec3(.65, 0., 2.);
  input.enabled = input.permit = true;
  input.session = 42;
  input.generation = 3;
  input.settle_dwell_s = 0.;
  input.limits.robust_airborne_admission = true;
  input.admission_duration_scale = 1.25;
  input.admission_preflight = true;
  const auto feed = [&] {
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    runtime.input(input);
  };
  ASSERT_TRUE(eventually([&] {
    feed();
    return runtime.report().admission_prepared_generation == input.generation;
  }));
  const auto ready = runtime.report();
  EXPECT_TRUE(ready.valid && ready.stopped);
  EXPECT_EQ(ready.mode, MotionMode::Hold);
  EXPECT_FALSE(ready.admission_generation);
  EXPECT_FALSE(moved_in_preflight.load());
  EXPECT_EQ(preparations.load(), 1);

  released = true;
  input.admission_preflight = false;
  ASSERT_TRUE(eventually([&] {
    feed();
    return runtime.report().admission_generation == input.generation;
  }));
  const auto flown = runtime.report();
  EXPECT_EQ(flown.mode, MotionMode::Tracking);
  EXPECT_FALSE(flown.admission_prepared_generation);
  EXPECT_DOUBLE_EQ(flown.reference_duration_scale, 1.25);
  EXPECT_TRUE(flown.admission_goal_enu.isApprox(input.target));
  EXPECT_FALSE(moved_in_preflight.load());
  EXPECT_EQ(preparations.load(), 2);
  runtime.disable();
}

TEST(P2MotionAdmission, ObservationRanksVisibleUnknownAndKeepsTheStationDeadline) {
  PlanningMap map;
  map.resolution = 1.;
  map.bounds = {Key{-2, -2, -2}, Key{3, 2, 2}};
  map.free = {{0, 0, 0}, {1, 0, 0}};
  const Vec3 hold(.5, .5, .5);
  ExplorationConfig config;
  config.camera_calibrated = true;
  const Keys missing{{2, 0, 0}};
  const auto options = targeted_observation_poses(map, config, hold, 0., missing);
  ASSERT_FALSE(options.empty());
  EXPECT_TRUE(options.front().position.isApprox(hold));
  EXPECT_EQ(options.front().visible_count, 1u);
  map.occupied.insert({1, 0, 0});
  const auto alternate = targeted_observation_poses(map, config, hold, 0., missing);
  ASSERT_FALSE(alternate.empty());
  EXPECT_TRUE(std::none_of(alternate.begin(), alternate.end(),
                           [&](const auto &pose) { return pose.position.isApprox(hold); }));

  ObservationStay stay{start_ros};
  EXPECT_FALSE(stay.can_try(start_ros, 20., 10., 9., 2.));
  EXPECT_TRUE(stay.can_try(start_ros, 30., 10., 9., 2.));
  stay.record_result(true);
  // 1.5 s of the 60 s station budget remains at 58.5 s.
  EXPECT_FALSE(stay.can_try(start_ros + 58500000000LL, 30., 10., 9., 2.));
  EXPECT_TRUE(stay.can_try(start_ros + 58500000000LL, 30., 10., 9., 1.));
  stay.record_result(false);
  EXPECT_FALSE(stay.can_try(start_ros + 58500000000LL, 30., 10., 9., 1.));
}

TEST(P2Motion, ProbePlanAdmitsConnectedPredictedCells) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-40, -40, -20}, Key{40, 40, 20}};
  // The robust stop envelope of this short leg reaches ~1.3 m horizontally,
  // so the observed free block must cover the whole swept footprint.
  for (int x = -10; x <= 10; ++x)
    for (int y = -10; y <= 10; ++y)
      for (int z = 4; z <= 16; ++z)
        map->free.insert({x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 11;
  domain.revision = 1;
  domain.certificate_kind = MotionCertificateKind::AirborneStrict;
  const auto state = state_at(Vec3(0., 0., 2.));
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  const Path step{state.position_enu, Vec3(0., 0., 2.5)};
  PredictionConfig pc;
  pc.window_m = 6.;
  pc.evidence_range_m = 2.;
  pc.cell_threshold = .1;
  const auto snapshot = build_prediction_snapshot(*map, state.position_enu, pc, 1);

  // Strict admission rejects the unknown band above the free block.
  const auto strict = build_motion_plan(domain, state, step, 0., limits);
  EXPECT_FALSE(strict.plan);
  EXPECT_EQ(strict.reason, "UNKNOWN_MOTION_ENVELOPE");

  // The probe plan may admit the connected predicted-free band.
  const auto probe = build_probe_plan(domain, state, step, 0., limits, snapshot,
                                      pc);
  ASSERT_TRUE(probe.plan) << probe.reason;
  EXPECT_TRUE(probe.plan->prediction_probe);
  EXPECT_FALSE(probe.plan->safety_boxes.empty());

  // Observed occupation inside the envelope always vetoes.
  map->occupied.insert({0, 0, 11});
  const auto vetoed = build_probe_plan(domain, state, step, 0., limits, snapshot,
                                       pc);
  EXPECT_FALSE(vetoed.plan);
  EXPECT_EQ(vetoed.reason, "OCCUPIED_PROBE_ENVELOPE");
}

TEST(P2Motion, ProbeContradictionDetectsNewlyOccupiedPredictedCell) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-40, -40, -20}, Key{40, 40, 20}};
  for (int x = -10; x <= 10; ++x)
    for (int y = -10; y <= 10; ++y)
      for (int z = 4; z <= 16; ++z)
        map->free.insert({x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 11;
  domain.revision = 1;
  domain.certificate_kind = MotionCertificateKind::AirborneStrict;
  const auto state = state_at(Vec3(0., 0., 2.));
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  const Path step{state.position_enu, Vec3(0., 0., 2.5)};
  PredictionConfig pc;
  pc.window_m = 6.;
  pc.evidence_range_m = 2.;
  pc.cell_threshold = .1;
  const auto snapshot = build_prediction_snapshot(*map, state.position_enu, pc, 1);
  const auto probe = build_probe_plan(domain, state, step, 0., limits, snapshot, pc);
  ASSERT_TRUE(probe.plan) << probe.reason;
  EXPECT_FALSE(probe_plan_contradiction(*probe.plan, *map, snapshot, pc).found);
  map->occupied.insert({0, 0, 17});
  const auto contradiction = probe_plan_contradiction(*probe.plan, *map, snapshot, pc);
  EXPECT_TRUE(contradiction.found);
  EXPECT_EQ(contradiction.key, (Key{0, 0, 17}));
}

TEST(P2PredictionProbe, RuntimeAdoptsAProbePlanOnlyWithPredictionEvidence) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-40, -40, -20}, Key{40, 40, 20}};
  for (int x = -10; x <= 10; ++x)
    for (int y = -10; y <= 10; ++y)
      for (int z = 4; z <= 16; ++z)
        map->free.insert({x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 11;
  domain.revision = 1;
  domain.certificate_kind = MotionCertificateKind::AirborneStrict;
  auto state = state_at(Vec3(0., 0., 2.));
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  const Path step{state.position_enu, Vec3(0., 0., 2.5)};
  PredictionConfig pc;
  pc.window_m = 6.;
  pc.evidence_range_m = 2.;
  pc.cell_threshold = .1;
  const auto snapshot = build_prediction_snapshot(*map, state.position_enu, pc, 1);
  auto probe = build_probe_plan(domain, state, step, 0., limits, snapshot, pc);
  ASSERT_TRUE(probe.plan) << probe.reason;
  ASSERT_TRUE(probe.plan->prediction_probe);
  // Force the executor's geometry revalidation path (plan older than map).
  probe.plan->revision = 0;
  const auto prediction = std::make_shared<const PredictionSnapshot>(snapshot);
  const auto run = [&](bool with_prediction) {
    MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {});
    MotionRuntimeInput input;
    input.state = state;
    input.domain = domain;
    input.limits = limits;
    input.target = Vec3(0., 0., 2.5);
    input.enabled = input.permit = true;
    input.session = 42;
    input.generation = 1;
    input.settle_dwell_s = 0;
    input.prepared = probe;
    input.prepared_state = state;
    if (with_prediction) {
      input.prediction = prediction;
      input.prediction_config = pc;
    }
    bool adopted = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
      runtime.input_prepared(input);
      const auto report = runtime.report();
      if (report.mode == MotionMode::Tracking) {
        adopted = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    runtime.disable();
    return adopted;
  };
  EXPECT_TRUE(run(true));
  EXPECT_FALSE(run(false));
}

TEST(P2PredictionProbe, RuntimeStopsOnObservedOccupationOfPredictedCell) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-40, -40, -20}, Key{40, 40, 20}};
  for (int x = -10; x <= 10; ++x)
    for (int y = -10; y <= 10; ++y)
      for (int z = 4; z <= 16; ++z)
        map->free.insert({x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 11;
  domain.revision = 1;
  domain.certificate_kind = MotionCertificateKind::AirborneStrict;
  auto state = state_at(Vec3(0., 0., 2.));
  MotionLimits limits;
  limits.robust_airborne_admission = true;
  const Path step{state.position_enu, Vec3(0., 0., 2.5)};
  PredictionConfig pc;
  pc.window_m = 6.;
  pc.evidence_range_m = 2.;
  pc.cell_threshold = .1;
  const auto snapshot = build_prediction_snapshot(*map, state.position_enu, pc, 1);
  auto probe = build_probe_plan(domain, state, step, 0., limits, snapshot, pc);
  ASSERT_TRUE(probe.plan) << probe.reason;
  probe.plan->revision = 0;
  const auto prediction = std::make_shared<const PredictionSnapshot>(snapshot);
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {});
  MotionRuntimeInput input;
  input.state = state;
  input.domain = domain;
  input.limits = limits;
  input.target = Vec3(0., 0., 2.5);
  input.enabled = input.permit = true;
  input.session = 42;
  input.generation = 1;
  input.settle_dwell_s = 0;
  input.prepared = probe;
  input.prepared_state = state;
  input.prediction = prediction;
  input.prediction_config = pc;
  bool adopted = false;
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline) {
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    runtime.input_prepared(input);
    if (runtime.report().mode == MotionMode::Tracking) {
      adopted = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(adopted);
  // Observed occupation of a cell the probe admitted as predicted-free is a
  // contradiction and must stop the leg immediately.
  map->occupied.insert({0, 0, 17});
  input.domain.revision = 2;
  bool contradiction = false;
  deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < deadline) {
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    runtime.input_prepared(input);
    const auto report = runtime.report();
    if (report.reason.rfind("PREDICTION_CONTRADICTION", 0) == 0) {
      contradiction = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(contradiction);
  runtime.disable();
}

TEST(P2ScanAction, ChoosesAboveCellWithinTheAttitudeEnvelope) {
  const Vec3 position(0., 0., 2.);
  const std::vector<Vec3> cells{Vec3(0.5, 0., 3.0)};
  const auto action = choose_scan_action(position, 0., cells, 1.2, .5);
  ASSERT_TRUE(action.valid);
  EXPECT_NEAR(action.yaw_rad, 0., 1e-9);
  EXPECT_GT(action.pitch_rad, .5);
  EXPECT_LT(action.pitch_rad, 1.2);
}

TEST(P2ScanAction, RejectsCellsOutsideTheYawOrTiltEnvelope) {
  const Vec3 position(0., 0., 2.);
  EXPECT_FALSE(choose_scan_action(position, 0., {Vec3(-1., 0., 2.2)}, 1.0, .5).valid);
  EXPECT_FALSE(choose_scan_action(position, 0., {Vec3(0.1, 0., 3.5)}, .5, 1.0).valid);
}

TEST(P2ScanAction, PrefersVerticalBlindSpotsNearTheHeading) {
  const Vec3 position(0., 0., 2.);
  const std::vector<Vec3> cells{Vec3(1., .6, 2.1), Vec3(.8, .1, 2.5)};
  const auto action = choose_scan_action(position, 0., cells, 1.0, .8);
  ASSERT_TRUE(action.valid);
  EXPECT_GT(action.pitch_rad, .5);
  EXPECT_NEAR(action.cell.x(), .8, 1e-9);
}

TEST(P2ScanAction, RayGainReordersVisibleTargetsWithoutExpandingTheEnvelope) {
  const Vec3 position(0., 0., 2.);
  const Vec3 first(1., 0., 2.), height_gap(1., .1, 2.1), out_of_view(-1., 0., 2.);
  const auto action = choose_scan_action(position, 0., {first, height_gap, out_of_view},
      1., .5, [&](const Vec3 &point) {
        return point.x() < 0. ? 10. : (point.y() > 0. ? .25 : 0.);
      });
  ASSERT_TRUE(action.valid);
  EXPECT_EQ(action.cell, height_gap);
}

TEST(MotionSafetyDomain, DeclaredSafeRegionAuthorizesAdditionalCorridorBox) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = {key(Vec3(-2, -2, -1), .25), key(Vec3(8, 8, 2), .25)};
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 3;
  DeclaredSafeRegion region;
  region.minimum = Vec3(-1, -1, -.5);
  region.maximum = Vec3(1, 1, 1.5);
  region.additional.emplace_back(Vec3(5, 5, 0), Vec3(7, 7, 1.5));
  domain.safe_region = region;
  std::string reason;
  const MotionSafetyBox corridor{Vec3(5.4, 5.4, .4), Vec3(5.9, 5.9, .8)};
  EXPECT_TRUE(motion_box_is_authorized(domain, corridor, 100000, &reason));
  const MotionSafetyBox outside{Vec3(4, 4, .4), Vec3(4.5, 4.5, .8)};
  EXPECT_FALSE(motion_box_is_authorized(domain, outside, 100000, &reason));
  map->occupied.insert(key(Vec3(5.6, 5.6, .6), .25));
  EXPECT_FALSE(motion_box_is_authorized(domain, corridor, 100000, &reason));
}
TEST(MotionSafetyDomain, DeclaredSafeRegionAuthorizesUnobservedAir) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = {key(Vec3(-2, -2, -1), .25), key(Vec3(4, 4, 2), .25)};
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 3;
  DeclaredSafeRegion region;
  region.minimum = Vec3(-1, -1, -.5);
  region.maximum = Vec3(2, 2, 1.5);
  domain.safe_region = region;
  const MotionSafetyBox inside{Vec3(.4, .4, .4), Vec3(.9, .9, .8)};
  std::string reason;
  EXPECT_TRUE(motion_box_is_authorized(domain, inside, 100000, &reason));
  const MotionSafetyBox outside{Vec3(2.6, .4, .4), Vec3(3.1, .9, .8)};
  EXPECT_FALSE(motion_box_is_authorized(domain, outside, 100000, &reason));
  // An observed occupied cell always vetoes, even inside the declaration.
  map->occupied.insert(key(Vec3(.6, .6, .6), .25));
  EXPECT_FALSE(motion_box_is_authorized(domain, inside, 100000, &reason));
}

namespace {

class RollingTestFlight {
public:
  void start() {
    limits.robust_airborne_admission = true;
    limits.max_state_age_s = .12;
    executor.reset(state, limits);
    ASSERT_TRUE(executor.update(state, domain, start_ros, start_steady).stopped);
    plan = std::make_shared<const MotionPlan>(
        make_plan(domain, state, Vec3(0., 0., 2.), limits));
    std::string reason;
    ASSERT_TRUE(executor.accept(*plan, state, domain, limits, start_ros,
                                start_steady, &reason)) << reason;
  }

  MotionSample reference_at(int64_t when) const {
    return sample_motion_plan(*plan, double(when - plan_start) * 1e-9);
  }

  int64_t steady_at(int64_t when) const {
    return start_steady + (when - start_ros);
  }

  void measure(const MotionSample &sample, int64_t when) {
    track_sample(state, sample, double(when - start_ros) * 1e-9);
  }

  MotionUpdate track_at(int64_t when) {
    measure(reference_at(when), when);
    return executor.update(state, domain, when, steady_at(when));
  }

  void track_until(int64_t when) {
    for (int64_t tick = now + 20'000'000; tick < when; tick += 20'000'000) {
      const auto update = track_at(tick);
      ASSERT_EQ(update.mode, MotionMode::Tracking) << update.reason;
    }
    now = when;
    measure(reference_at(when), when);
  }

  MotionSafetyDomain domain = free_domain();
  MotionState state = state_at(Vec3(-2., 0., 2.));
  MotionLimits limits;
  MotionExecutor executor;
  std::shared_ptr<const MotionPlan> plan;
  int64_t plan_start = start_ros;
  int64_t now = start_ros;
};

}  // namespace

TEST(P2MotionRolling, SuccessiveSplicesMaintainReferenceAndFinishInStrictHold) {
  RollingTestFlight flight;
  ASSERT_NO_FATAL_FAILURE(flight.start());
  int splices = 0;
  while (flight.plan->route.back().x() < 2.1 && splices < 5) {
    const auto anchor = flight.executor.rolling_anchor(flight.now, .25);
    ASSERT_TRUE(anchor);
    ASSERT_GT(anchor->sample.velocity_enu.x(), flight.limits.stop_speed_mps);
    const auto proof = flight.state;
    const auto proof_domain = flight.domain;
    const Vec3 goal = anchor->sample.position_enu + Vec3(1.95, 0., 0.);
    auto built = build_rolling_motion_plan(proof_domain, proof, *anchor, goal,
                                           flight.state.yaw_rad, flight.limits);
    ASSERT_TRUE(built.plan) << built.reason;
    const auto suffix = std::make_shared<const MotionPlan>(std::move(*built.plan));
    ASSERT_NO_FATAL_FAILURE(flight.track_until(anchor->splice_ros_ns));
    const auto prior = flight.reference_at(flight.now);
    const auto next = sample_motion_plan(*suffix, 0.);
    EXPECT_TRUE(next.position_enu.isApprox(prior.position_enu, 1e-9));
    EXPECT_TRUE(next.velocity_enu.isApprox(prior.velocity_enu, 1e-9));
    EXPECT_NEAR((next.acceleration_enu - prior.acceleration_enu).norm(), 0., 1e-9);
    EXPECT_NEAR(wrap_pi(next.yaw_rad - prior.yaw_rad), 0., 1e-9);
    EXPECT_NEAR(next.yaw_rate_radps, prior.yaw_rate_radps, 1e-9);

    // Keep a navigation sample collected before the splice. Its reference
    // must still resolve against the prior plan on the following update.
    const auto delayed = flight.reference_at(flight.now - 20'000'000);
    if (!splices) {
      auto changed_map = std::make_shared<PlanningMap>(*flight.domain.map);
      changed_map->occupied.insert(key(Vec3(4., 4., 6.), changed_map->resolution));
      flight.domain.map = changed_map;
      ++flight.domain.revision;
    }
    std::string reason;
    ASSERT_TRUE(flight.executor.accept_rolling_plan(
        *anchor, suffix, proof, flight.state, proof_domain, flight.domain,
        flight.now, flight.steady_at(flight.now), &reason)) << reason;
    flight.plan = suffix;
    flight.plan_start = flight.now;
    flight.measure(delayed, flight.now - 20'000'000);
    const auto update = flight.executor.update(
        flight.state, flight.domain, flight.now, flight.steady_at(flight.now));
    ASSERT_EQ(update.mode, MotionMode::Tracking) << update.reason;
    EXPECT_GT(update.sample.velocity_enu.x(), flight.limits.stop_speed_mps);
    ++splices;
  }

  ASSERT_GE(splices, 2);
  ASSERT_GT(flight.plan->route.back().x() + 2., 4.);
  const int64_t finish = flight.plan_start +
      int64_t(std::ceil(flight.plan->duration_s * 1e9));
  ASSERT_NO_FATAL_FAILURE(flight.track_until(finish));
  const auto stop = flight.track_at(finish);
  EXPECT_EQ(stop.mode, MotionMode::Hold) << stop.reason;
  EXPECT_TRUE(stop.sample.position_enu.isApprox(flight.plan->route.back(), 1e-9));
  EXPECT_NEAR(stop.sample.velocity_enu.norm(), 0., 1e-9);
}

TEST(P2MotionRolling, NewObstacleInSuccessorPreservesCurrentParkingTail) {
  RollingTestFlight flight;
  ASSERT_NO_FATAL_FAILURE(flight.start());
  const auto anchor = flight.executor.rolling_anchor(flight.now, .25);
  ASSERT_TRUE(anchor);
  const auto proof = flight.state;
  const auto proof_domain = flight.domain;
  const Vec3 goal = anchor->sample.position_enu + Vec3(1.95, 0., 0.);
  auto built = build_rolling_motion_plan(proof_domain, proof, *anchor, goal,
                                         0., flight.limits);
  ASSERT_TRUE(built.plan) << built.reason;
  auto suffix = std::make_shared<const MotionPlan>(std::move(*built.plan));
  ASSERT_NO_FATAL_FAILURE(flight.track_until(anchor->splice_ros_ns));
  auto changed_map = std::make_shared<PlanningMap>(*flight.domain.map);
  const auto farthest_x = [](const MotionPlan &plan) {
    double result = -std::numeric_limits<double>::infinity();
    for (const auto &box : plan.safety_boxes)
      result = std::max(result, box.maximum.x());
    return result;
  };
  const double resolution = changed_map->resolution;
  const double occupied_x = (std::floor(farthest_x(*flight.plan) / resolution) + 1.5) *
                            resolution;
  ASSERT_LT(occupied_x, farthest_x(*suffix));
  changed_map->occupied.insert(key(Vec3(occupied_x, goal.y(), goal.z()), resolution));
  flight.domain.map = changed_map;
  ++flight.domain.revision;
  std::string reason;
  EXPECT_FALSE(flight.executor.accept_rolling_plan(
      *anchor, suffix, proof, flight.state, proof_domain, flight.domain,
      flight.now, flight.steady_at(flight.now), &reason));
  EXPECT_FALSE(reason.empty());
  // Continue on the old plan after the rejection. The occupied voxel is
  // outside that plan's parking tail and must not poison the active plan.
  const int64_t finish = flight.plan_start +
      int64_t(std::ceil(flight.plan->duration_s * 1e9));
  ASSERT_NO_FATAL_FAILURE(flight.track_until(finish));
  const auto stop = flight.track_at(finish);
  EXPECT_EQ(stop.mode, MotionMode::Hold) << stop.reason;
  EXPECT_TRUE(stop.sample.position_enu.isApprox(flight.plan->route.back(), 1e-9));
}

TEST(P2MotionRolling, RuntimeAcceptsPendingSuccessorWithoutReplacingTheActiveIntent) {
  MotionRuntime runtime(monotonic_now, [](const MotionSample &, int64_t) {});
  const Vec3 origin(-2., 0., 2.);
  MotionRuntimeInput input;
  input.state = state_at(origin);
  input.domain = free_domain();
  input.limits.robust_airborne_admission = true;
  input.limits.max_state_age_s = .12;
  input.target = Vec3(0., 0., 2.);
  input.enabled = input.permit = true;
  input.generation = 3;
  input.session = 42;
  input.settle_dwell_s = 0.;
  const auto feed = [&] {
    const auto last = runtime.report();
    if (last.valid) {
      input.state.position_enu = last.sample.position_enu;
      input.state.velocity_enu = last.sample.velocity_enu;
      input.state.yaw_rad = last.sample.yaw_rad;
      input.state.yaw_rate_radps = last.sample.yaw_rate_radps;
    }
    input.state.sample_stamp_ns = input.state.receipt_steady_ns = monotonic_now();
    runtime.input(input);
  };
  ASSERT_TRUE(eventually([&] {
    feed();
    const auto report = runtime.report();
    return report.admission_generation == input.generation &&
           report.mode == MotionMode::Tracking &&
           runtime.rolling_report().execution_serial != 0;
  })) << runtime.report().reason;

  auto pending = std::make_shared<MotionRollingRequest>();
  pending->id = 12;
  pending->parent_execution_serial = runtime.rolling_report().execution_serial;
  pending->goal = Vec3(.75, 0., 2.);
  pending->return_path = {pending->goal, origin};
  pending->remaining_s = 100.;
  input.rolling = pending;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
  MotionRollingStatus status;
  while (std::chrono::steady_clock::now() < deadline) {
    feed();
    status = runtime.rolling_report();
    if (status.result_id == pending->id)
      break;
    const auto report = runtime.report();
    ASSERT_EQ(report.mode, MotionMode::Tracking) << report.reason;
    ASSERT_TRUE(report.admission_goal_enu.isApprox(input.target));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(status.result_id, pending->id) << runtime.report().reason;
  ASSERT_TRUE(status.accepted) << status.reason;
  EXPECT_NE(status.execution_serial, pending->parent_execution_serial);
  EXPECT_TRUE(status.goal.isApprox(pending->goal));
  EXPECT_GT(status.measured_velocity.x(), input.limits.stop_speed_mps);
  EXPECT_GT(status.splice_ros_ns, 0);
  ASSERT_TRUE(eventually([&] {
    feed();
    const auto report = runtime.report();
    return report.mode == MotionMode::Tracking &&
           report.admission_goal_enu.isApprox(pending->goal) &&
           report.sample.velocity_enu.x() > input.limits.stop_speed_mps;
  })) << runtime.report().reason;
  input.rolling.reset();
  input.domain.safe_region = DeclaredSafeRegion{Vec3(7., 7., 7.), Vec3(8., 8., 8.)};
  EXPECT_TRUE(eventually([&] {
    feed();
    return runtime.report().mode == MotionMode::Braking &&
           runtime.rolling_report().execution_serial == 0;
  })) << runtime.report().reason;
  ASSERT_TRUE(eventually([&] {
    feed();
    return runtime.report().mode == MotionMode::Hold && runtime.report().stopped;
  }, std::chrono::seconds(4))) << runtime.report().reason;
  // A local interruption consumed the initial target under this generation.
  // Leaving that input present must not fly it again from the new HOLD.
  const auto recovery_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
  while (std::chrono::steady_clock::now() < recovery_deadline) {
    feed();
    ASSERT_EQ(runtime.report().mode, MotionMode::Hold) << runtime.report().reason;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  runtime.disable();
}

TEST(P2MotionRolling, SeamOffsetReanchorsAndDecaysOntoSuccessor) {
  RollingTestFlight flight;
  ASSERT_NO_FATAL_FAILURE(flight.start());
  const auto anchor = flight.executor.rolling_anchor(flight.now, .25);
  ASSERT_TRUE(anchor);
  const auto proof = flight.state;
  const auto proof_domain = flight.domain;
  const Vec3 goal = anchor->sample.position_enu + Vec3(1.95, 0., 0.);
  auto built = build_rolling_motion_plan(proof_domain, proof, *anchor, goal,
                                         flight.state.yaw_rad, flight.limits);
  ASSERT_TRUE(built.plan) << built.reason;
  auto suffix = std::make_shared<const MotionPlan>(std::move(*built.plan));
  ASSERT_NO_FATAL_FAILURE(flight.track_until(anchor->splice_ros_ns));
  MotionState measured = flight.state;
  measured.position_enu += Vec3(.08, 0., 0.);
  measured.velocity_enu += Vec3(.05, 0., 0.);
  std::string reason;
  ASSERT_TRUE(flight.executor.accept_rolling_plan(
      *anchor, suffix, proof, measured, proof_domain, flight.domain,
      flight.now, flight.steady_at(flight.now), &reason)) << reason;
  const int64_t splice = anchor->splice_ros_ns;
  flight.state = measured;
  auto update = flight.executor.update(flight.state, flight.domain, splice,
                                       flight.steady_at(splice));
  ASSERT_EQ(update.mode, MotionMode::Tracking) << update.reason;
  EXPECT_NEAR((update.sample.position_enu - measured.position_enu).norm(), 0., .05);
  const double end_s = std::min(1.4, suffix->duration_s - .1);
  for (int64_t t = splice + 20'000'000;
       t <= splice + int64_t(end_s * 1e9); t += 20'000'000) {
    track_sample(flight.state, update.sample, double(t - start_ros) * 1e-9);
    update = flight.executor.update(flight.state, flight.domain, t,
                                    flight.steady_at(t));
    ASSERT_EQ(update.mode, MotionMode::Tracking) << update.reason;
  }
  const auto raw = sample_motion_plan(*suffix, end_s);
  EXPECT_NEAR((update.sample.position_enu - raw.position_enu).norm(), 0., .03);
  EXPECT_NEAR((update.sample.velocity_enu - raw.velocity_enu).norm(), 0., .03);
}

TEST(P2MotionRolling, LargeSeamOffsetIsReanchoredAfterRecertification) {
  RollingTestFlight flight;
  ASSERT_NO_FATAL_FAILURE(flight.start());
  const auto anchor = flight.executor.rolling_anchor(flight.now, .25);
  ASSERT_TRUE(anchor);
  const auto proof = flight.state;
  const auto proof_domain = flight.domain;
  const Vec3 goal = anchor->sample.position_enu + Vec3(3.5, 0., 0.);
  auto built = build_rolling_motion_plan(proof_domain, proof, *anchor, goal,
                                         flight.state.yaw_rad, flight.limits);
  ASSERT_TRUE(built.plan) << built.reason;
  auto suffix = std::make_shared<const MotionPlan>(std::move(*built.plan));
  ASSERT_NO_FATAL_FAILURE(flight.track_until(anchor->splice_ros_ns));
  MotionState measured = flight.state;
  measured.position_enu += Vec3(.60, .20, 0.);
  measured.velocity_enu += Vec3(.20, .10, 0.);
  std::string reason;
  ASSERT_TRUE(flight.executor.accept_rolling_plan(
      *anchor, suffix, proof, measured, proof_domain, flight.domain,
      flight.now, flight.steady_at(flight.now), &reason)) << reason;
  const int64_t splice = anchor->splice_ros_ns;
  flight.state = measured;
  auto update = flight.executor.update(flight.state, flight.domain, splice,
                                       flight.steady_at(splice));
  ASSERT_EQ(update.mode, MotionMode::Tracking) << update.reason;
  const double end_s = std::min(4.6, suffix->duration_s - .1);
  for (int64_t t = splice + 20'000'000;
       t <= splice + int64_t(end_s * 1e9); t += 20'000'000) {
    track_sample(flight.state, update.sample, double(t - start_ros) * 1e-9);
    update = flight.executor.update(flight.state, flight.domain, t,
                                    flight.steady_at(t));
    if (update.mode != MotionMode::Tracking)
      break;
  }
  const double elapsed = end_s;
  const auto raw = sample_motion_plan(*suffix, elapsed);
  EXPECT_NEAR((update.sample.position_enu - raw.position_enu).norm(), 0., .05);
  EXPECT_NEAR((update.sample.velocity_enu - raw.velocity_enu).norm(), 0., .05);
}

TEST(P2MotionAdmission, CertifiedTimeMemoReturnsTheIdenticalProofOncePerExactKey) {
  const auto domain = free_domain();
  const auto hold = state_at();
  const MotionLimits limits;
  size_t proofs = 0;
  const auto prove = [&](const Path &route, double initial, double goal, bool face) {
    return [&, route, initial, goal, face] {
      ++proofs;
      return airborne_route_time(domain, hold, route, initial, goal, face, limits,
                                 2., .5, .2);
    };
  };
  CertifiedTimeMemo memo;
  const Path route{Vec3(0, 0, 2), Vec3(1.5, 0, 2), Vec3(1.5, 1, 2)};
  const auto direct = airborne_route_time(domain, hold, route, 0., .5, false, limits,
                                          2., .5, .2);
  ASSERT_TRUE(direct.duration_s) << direct.failure_reason;
  const auto first = memo.get(route, 0., .5, false, prove(route, 0., .5, false));
  const auto again = memo.get(route, 0., .5, false, prove(route, 0., .5, false));
  EXPECT_EQ(proofs, 1u);
  EXPECT_EQ(memo.hits(), 1u);
  for (const auto *proof : {&first, &again}) {
    ASSERT_TRUE(proof->duration_s);
    EXPECT_EQ(*proof->duration_s, *direct.duration_s);
    ASSERT_TRUE(proof->first_leg && direct.first_leg);
    EXPECT_EQ(proof->first_leg->goal, direct.first_leg->goal);
    EXPECT_EQ(proof->first_leg->duration_s, direct.first_leg->duration_s);
    ASSERT_TRUE(proof->footprint && direct.footprint);
    EXPECT_EQ(proof->footprint->minimum, direct.footprint->minimum);
    EXPECT_EQ(proof->footprint->maximum, direct.footprint->maximum);
  }
  // Any differing key component is a separate proof.
  memo.get(route, 0., .5, true, prove(route, 0., .5, true));
  memo.get(route, .1, .5, false, prove(route, .1, .5, false));
  memo.get(route, 0., .6, false, prove(route, 0., .6, false));
  const Path moved{Vec3(0, 0, 2), Vec3(1.5, 0, 2), Vec3(1.5, 1, 2.25)};
  memo.get(moved, 0., .5, false, prove(moved, 0., .5, false));
  EXPECT_EQ(proofs, 5u);
  EXPECT_EQ(memo.hits(), 1u);
  EXPECT_EQ(memo.size(), 5u);
  // A non-finite key is proved every time and never stored.
  memo.get(route, NAN, .5, false, [&] { ++proofs; return AirborneRouteTime{}; });
  memo.get(route, NAN, .5, false, [&] { ++proofs; return AirborneRouteTime{}; });
  EXPECT_EQ(proofs, 7u);
  EXPECT_EQ(memo.size(), 5u);
  // A cancelled proof throws and leaves no entry behind.
  const Path other{Vec3(0, 0, 2), Vec3(-1, 0, 2)};
  EXPECT_THROW(memo.get(other, 0., 0., false, []() -> AirborneRouteTime {
    throw PlanningCancelled();
  }), PlanningCancelled);
  EXPECT_EQ(memo.size(), 5u);
}

// stage4-r27: EXPLORE tracking legs certify the actual body sweep plus the
// measured tracking error (nominal_swept_envelope), so a narrow known-free
// corridor whose unknown ring is only touched by the tracking/sigma admission
// margin or the braking tail is authorized. The strict stop envelope still
// rejects the same leg.
TEST(P2Motion, NominalSweptEnvelopeCertifiesTheBodySweepOnly) {
  auto map = std::make_shared<PlanningMap>();
  map->resolution = .25;
  map->bounds = Bounds{Key{-8, -8, -8}, Key{12, 8, 16}};
  // Narrow known-free corridor: y and z admit the body+map footprint plus the
  // nominal margin, but not the tracking/sigma admission margin.
  for (int x = -3; x <= 8; ++x)
    for (int y = -2; y <= 1; ++y)   // [-0.5, 0.5]
      for (int z = 6; z <= 10; ++z) // [1.5, 2.75]
        map->free.insert(Key{x, y, z});
  MotionSafetyDomain domain;
  domain.map = map;
  domain.map_fresh = true;
  domain.epoch = 7;
  domain.revision = 1;
  domain.certificate_kind = MotionCertificateKind::AirborneStrict;
  MotionState state = state_at(Vec3(0, 0, 2));
  state.position_sigma_m = .06;
  MotionLimits strict;
  const Path path{Vec3(0, 0, 2), Vec3(1, 0, 2)};
  EXPECT_FALSE(build_motion_plan(domain, state, path, 0., strict).plan);
  MotionLimits nominal = strict;
  nominal.nominal_swept_envelope = true;
  nominal.nominal_sweep_margin_m = .05;
  const auto plan = build_motion_plan(domain, state, path, 0., nominal);
  ASSERT_TRUE(plan.plan) << plan.reason;
}

// stage4-r43: a 0.78 m EXPLORE step must use the slower reference so PX4's
// deceleration overshoot stays inside the unchanged 0.1 m tracking certificate.
TEST(P2Motion, ShortExploreLegCapsReferenceSpeedAndAcceleration) {
  MotionLimits limits;
  // The cap is opt-in and does not affect other phases or long legs.
  EXPECT_FALSE(limits.short_leg_limit_enabled);
  const auto off = cap_short_leg_limits(limits, .783);
  EXPECT_DOUBLE_EQ(off.max_horizontal_velocity_mps,
                   limits.max_horizontal_velocity_mps);
  limits.short_leg_limit_enabled = true;
  const auto short_leg = cap_short_leg_limits(limits, .783);
  EXPECT_DOUBLE_EQ(short_leg.max_horizontal_velocity_mps,
                   limits.short_leg_max_horizontal_velocity_mps);
  EXPECT_DOUBLE_EQ(short_leg.max_horizontal_acceleration_mps2,
                   limits.short_leg_max_horizontal_acceleration_mps2);
  EXPECT_LE(short_leg.brake_horizontal_mps2,
            short_leg.max_horizontal_acceleration_mps2);
  EXPECT_LE(short_leg.brake_vertical_mps2,
            short_leg.max_vertical_acceleration_mps2);
  // The r45 first leg was 1.30 m and also needs the cap.
  const auto medium_leg = cap_short_leg_limits(limits, 1.3);
  EXPECT_DOUBLE_EQ(medium_leg.max_horizontal_velocity_mps,
                   limits.short_leg_max_horizontal_velocity_mps);
  EXPECT_DOUBLE_EQ(medium_leg.max_horizontal_acceleration_mps2,
                   limits.short_leg_max_horizontal_acceleration_mps2);
  EXPECT_LE(medium_leg.brake_horizontal_mps2,
            medium_leg.max_horizontal_acceleration_mps2);
  const auto long_leg = cap_short_leg_limits(limits, 2.0);
  EXPECT_DOUBLE_EQ(long_leg.max_horizontal_velocity_mps,
                   limits.max_horizontal_velocity_mps);
  EXPECT_DOUBLE_EQ(long_leg.max_horizontal_acceleration_mps2,
                   limits.max_horizontal_acceleration_mps2);
}
