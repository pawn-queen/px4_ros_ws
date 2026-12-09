#pragma once
#include "px4_powerplant_mission_cpp/targeted_observation.hpp"
#include "px4_powerplant_mission_cpp/inspection.hpp"
#include "px4_powerplant_mission_cpp/map_snapshot.hpp"
#include "px4_powerplant_mission_cpp/motion_runtime.hpp"
#include "px4_powerplant_mission_cpp/prediction_probe.hpp"
#include "px4_powerplant_mission_cpp/scan_coverage.hpp"
#include "px4_powerplant_mission_cpp/topology.hpp"
#include "px4_powerplant_mission_cpp/worker.hpp"
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include "px4_powerplant_mission_cpp/attitude_controller.hpp"
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <atomic>
#include <mutex>
#include <set>
#include <std_srvs/srv/trigger.hpp>

namespace powerplant {
enum class Phase {
  Idle,
  Start,
  Takeoff,
  Scan,
  Explore,
  Target,
  Return,
  Landing,
  Complete,
  Fault
};
const char *phase_name(Phase p);
enum class TakeoffProgress {
  StartupIntent, ResponseProbe, HandoffAscent, StrictClimb
};
const char *takeoff_progress_name(TakeoffProgress);
struct TargetObservation {
  std::string class_name;
  double confidence = 0;
  Vec3 position = Vec3::Zero();
  int64_t stamp = 0;
};
struct PlanResult {
  struct Observation {
    struct Candidate {
      TargetedObservationPose pose;
      double required_s, return_s;
      std::optional<MotionSafetyBox> return_footprint;
      double duration_scale = 1.;
    };
    Path blocked_route;
    double yaw_rad = 0.;
    Keys missing;
    std::vector<Candidate> candidates;
    std::shared_ptr<const PredictionSnapshot> ray_prediction;
  };
  std::optional<Observation> observation;
  std::optional<RoiBottleneck> bottleneck;
  bool bottleneck_probed = false;
  std::string bottleneck_reason;
  size_t observation_candidate_count = 0;
  size_t observation_pose_attempts = 0;
  size_t observation_pose_unknown = 0;
  struct Approach {
    Vec3 goal;
    double yaw_rad, required_s;
    std::optional<MotionSafetyBox> return_footprint;
    double duration_scale = 1.;
    std::optional<MotionSafetyBox> outbound_footprint;
    std::optional<MotionSafetyBox> first_leg_footprint;
  };
  struct ProbeLeg {
    ProbeStepPlan step;
    Keys observation_missing;
    ProbeBlindness blindness;
    size_t candidates_evaluated = 0;
    size_t candidates_rejected = 0;
  };
  std::optional<ProbeLeg> probe_leg;
  // Probe candidate diagnostics (emitted by the mission thread; the worker
  // cannot call event()).
  size_t probe_candidates_total = 0, probe_candidates_evaluated = 0,
         probe_candidates_rejected = 0;
  size_t probe_nominal_blind = 0, probe_stop_blind = 0, probe_margin_blind = 0;
  // Attribution of outbound first-leg UNKNOWN_MOTION_ENVELOPE rejections,
  // sampled over a bounded set of failed candidates (stage4-r80 diagnostic).
  size_t outbound_diagnostic_samples = 0;
  size_t outbound_nominal_unknown = 0, outbound_stop_unknown = 0,
         outbound_margin_unknown = 0;
  std::optional<Approach> approach;
  std::optional<Approach> initial_departure;
  std::optional<Approach> rolling_departure;
  size_t predicted_scan_poses = 0, scan_motion_proofs = 0, scan_retreat_proofs = 0;
  struct RouteEvidence {
    double outbound_s, return_s;
    std::optional<MotionSafetyBox> outbound_footprint, return_footprint;
  };
  std::optional<RouteEvidence> explore_route_evidence;
  std::map<int, RouteEvidence> inspection_route_evidence;
  std::map<std::string, size_t> admission_rejections;
  // Plan profile (GLOSSARY), diagnostic only. Shared so the worker can finish
  // the totals after `return out` has already copied the result.
  struct Profile {
    double queue_s = 0, total_s = 0, topology_s = 0, frontier_s = 0, access_s = 0,
           route_evidence_s = 0, first_leg_s = 0, observation_s = 0,
           certified_time_s = 0;
    uint64_t certified_time_calls = 0, certified_time_cache_hits = 0,
             unpruned_reselections = 0, authorize_box_calls = 0,
             authorize_box_voxels = 0, reverse_backup_adopted = 0,
             reverse_backup_rejected = 0;
  };
  std::shared_ptr<Profile> profile = std::make_shared<Profile>();
  Phase phase = Phase::Idle;
  int64_t revision = -1;
  std::optional<ExplorationPlan> frontier;
  Path path;
  std::map<size_t, int> goal_ids;
  std::string error;
  PlanningFailure failure = PlanningFailure::None;
  int64_t map_epoch = 0, camera_revision = 0;
  int64_t navigation_domain_revision = 0, task_roi_revision = 0;
  double variance = 0;
  double variance_growth = 0;
  ExplorationConfig configuration;
  Bounds bounds{};
  Vec3 source_start = Vec3::Zero(), home = Vec3::Zero();
  size_t frontier_count = 0, candidate_count = 0;
  size_t roi_unknown_remaining = 0;
  TaskRoiMode roi_mode = TaskRoiMode::Work;
  std::string detail;
  std::string probe_shadow_reason;
  bool probe_shadow_candidate_passed = false;
  size_t probe_shadow_predicted_cells = 0;
  std::shared_ptr<const TopologySnapshot> topology;
  // Motion-feasible geometry establishes the monotonically growing coverage
  // scope even when the remaining flight budget cannot fund another photo.
  std::vector<InspectionView> inspection_classification_views;
  std::vector<InspectionView> inspection_views;
  uint64_t inspection_model_revision = 0;
};
struct PhotoResult {
  JsonValue event;
  bool success = false;
  bool quality_accepted = false;
  PhotoCoverageToken coverage_token;
  int64_t camera_revision = 0;
};
struct RegisteredFrame {
  std::optional<RegisteredTargetObservation> observation;
  sensor_msgs::msg::Image::ConstSharedPtr source;
  double speed_mps = inf, yaw_rate_radps = inf;
  std::string reason;
  int64_t camera_revision = 0, received_steady_ns = 0;
  InspectionCamera depth_camera, rgb_camera;
};
class MotionRuntime;
struct MotionRollingRequest;
// ROS callbacks and the mission state have a single writer. Workers receive
// copied inputs only.
class OffboardMissionNode : public ParameterNode {
public:
  OffboardMissionNode();
  ~OffboardMissionNode();

private:
  friend struct MissionTestAccess;
  friend struct P1MissionTestAccess;
  friend struct P2MissionTestAccess;
  friend struct RoiMissionTestAccess;
  friend struct GroundMissionTestAccess;
  friend struct Px4TakeoffMissionTestAccess;
  void subscribe_vehicle();
  void subscribe_map();
  void subscribe_camera();
  using Status = px4_msgs::msg::VehicleStatus;
  using Command = px4_msgs::msg::VehicleCommand;
  using Ack = px4_msgs::msg::VehicleCommandAck;
  using Trigger = std_srvs::srv::Trigger;
  Phase phase_ = Phase::Idle;
  bool active_ = false;
  std::optional<Vec3> position_, home_, return_goal_, explore_goal_,
      scan_anchor_;
  Quat orientation_ = Quat::Identity();
  double yaw_ = 0, speed_ = inf, yaw_rate_ = inf;
  Vec3 velocity_enu_ = Vec3::Zero();
  Eigen::Matrix3d position_covariance_enu_ =
      Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
  Eigen::Matrix3d velocity_covariance_enu_ =
      Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
  double position_sigma_m_ = inf, velocity_sigma_mps_ = inf;
  int64_t odom_stamp_ = 0;
  int64_t odom_sample_ = 0, odom_seen_ = 0, odom_steady_ = 0, last_clock_ = 0;
  double xy_variance_ = inf, z_variance_ = inf, tilt_variance_ = inf,
         yaw_variance_ = inf;
  std::string input_reject_reason_, fault_reason_;
  uint64_t rejected_odom_ = 0;
  int64_t localization_epoch_ = 0, localization_sequence_ = 0,
          localization_stamp_ = 0, localization_steady_ = 0,
          localization_boundary_sample_ = 0;
  bool independent_healthy_ = false;
  std::set<int64_t> retired_localization_epochs_;
  Status vehicle_;
  px4_msgs::msg::VehicleLandDetected land_;
  int64_t vehicle_stamp_ = 0, vehicle_steady_ = 0, land_stamp_ = 0,
          land_steady_ = 0, landed_since_ = 0;
  int64_t land_sample_ = 0;
  bool flight_armed_ = false, flight_offboard_ = false,
       landing_timeout_reported_ = false;
  px4_msgs::msg::FailsafeFlags failsafe_;
  std::optional<Ack> ack_;
  SlewState slew_;
  int warmup_ = 0;
  int64_t offboard_request_ = 0, arm_request_ = 0;
  std::string command_wait_, return_reason_, explore_wait_, scan_wait_,
      safety_reason_;
  bool safety_stop_ = false, avoidance_gate_ = false;
  MapSnapshotReceiver maps_;
  std::optional<Grid2D> grid_;
  int64_t grid_stamp_ = 0;
  size_t grid_known_ = 0;
  cv::Mat depth_;
  int64_t depth_stamp_ = 0, lidar_stamp_ = 0;
  int64_t depth_sample_ = 0, lidar_sample_ = 0, grid_sample_ = 0,
          rgb_sample_ = 0, depth_steady_ = 0, lidar_steady_ = 0,
          grid_steady_ = 0, rgb_steady_ = 0;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  std::optional<CameraViewGeometry> fused_camera_;
  int64_t camera_revision_ = 0;
  sensor_msgs::msg::Image::ConstSharedPtr rgb_;
  std::optional<TargetObservation> target_;
  Path waypoints_, navigation_goals_;
  std::vector<int> navigation_ids_;
  size_t waypoint_ = 0;
  std::map<size_t, int> goal_ids_;
  std::set<int> captured_;
  int photos_ = 0;
  int64_t mission_started_ = 0, mission_steady_ = 0, search_started_ = 0,
          landing_started_ = 0, landing_started_steady_ = 0;
  bool landing_sent_ = false;
  std::optional<YawScan> scan_;
  int64_t scan_entered_ = 0, hover_since_ = 0;
  bool rotating_ = false;
  HeadingCoverage scan_coverage_;
  int64_t scan_observation_id_ = 0, scan_observation_epoch_ = 0;
  size_t scan_accepted_observations_ = 0;
  double scan_heading_ = 0;
  int64_t scan_last_accepted_sample_ = 0, scan_heading_started_ = 0;
  double scan_last_accepted_yaw_ = 0;
  std::optional<int64_t> scan_depth_base_, scan_lidar_base_, step_depth_base_,
      step_lidar_base_;
  Keys visited_;
  KeyMap<uint64_t> visited_views_;
  int64_t visited_views_revision_ = 0;
  double explore_yaw_ = 0, explore_score_ = 0;
  int64_t viewpoint_entered_ = 0, viewpoint_depth_base_ = 0;
  int64_t viewpoint_aligned_since_ = 0;
  int64_t viewpoint_revision_ = 0, viewpoint_observation_id_ = 0;
  int64_t latest_depth_observation_id_ = 0,
          latest_depth_observation_sample_ = 0;
  Vec3 latest_depth_observation_position_ = Vec3::Zero();
  double latest_depth_observation_yaw_ = 0;
  struct FusedDepthEvidence {
    int64_t id, sample_ns, sequence;
    Vec3 position;
    double yaw_rad, tilt_rad;
    std::optional<double> pitch_rad;
  };
  std::deque<FusedDepthEvidence> admission_depth_evidence_;
  int64_t explore_revision_ = -1, return_revision_ = -1, target_revision_ = -1;
  int64_t explore_task_started_ = 0, explore_task_steady_ = 0;
  // stage4-r45: bounded re-probe of the first exploration leg when no
  // viewpoint has been selected yet (r44: one 0.48 m leg then no plan).
  unsigned explore_viewpoints_selected_ = 0;
  unsigned explore_reprobe_attempts_ = 0;
  // stage4-r57: bounded known-free step toward the nearest surface frontier
  // when the planner finds no certifiable local step. It moves along known
  // free space only; it does not authorize unknown cells.
  unsigned explore_frontier_anchor_attempts_ = 0;
  // stage4-r59: bounded mission-level wait for a transient navigation gap while
  // the executor is already holding; no new leg may be planned during it.
  int64_t navigation_stale_since_steady_ns_ = 0;
  // Proven strict HOLD stops, newest last; used for the bounded retreat when
  // no strictly certified return path exists.
  std::deque<std::pair<Vec3, double>> proven_stops_;
  // Unknown cells that blocked more than once at this station; a repeated
  // blocker forces a different viewpoint/search direction.
  KeyMap<int> failed_cell_counts_;
  int64_t admission_deadline_stay_ns_ = 0;
  bool admission_deadline_handled_ = false;
  // Bounded station-deadline retries before returning. A deadline is a
  // planning/observation stall, not necessarily a flight-time emergency.
  unsigned explore_station_restarts_ = 0;
  bool explore_force_probe_ = false;
  // One-shot widened search before declaring ROI_NOT_REACHABLE: raise the
  // candidate cap and search radius instead of returning on a blocked frontier.
  bool explore_widened_search_ = false;
  bool return_retreat_active_ = false;
  std::optional<Vec3> return_retreat_target_;
  double return_retreat_yaw_ = 0.;
  int return_retreat_attempts_ = 0;
  // The proven stop the active retreat targets, recorded so an executor
  // rejection can blacklist that stop instead of spending the bounded
  // recovery budget on the same uncertifiable leg again (stage4-r9).
  std::optional<Vec3> return_retreat_proven_stop_;
  std::vector<Vec3> return_retreat_rejected_stops_;
  // Fallback landing leg (GLOSSARY: return column landing): a certified leg to
  // the nearest point inside the confirmed takeoff column when no certified
  // return or retreat exists. One attempt per return; the leg ends inside the
  // only ground area whose descent has been surveyed.
  bool column_landing_attempted_ = false;
  bool return_retreat_to_column_ = false;
  // Return recovery budget (GLOSSARY): at most this many retreats per mission.
  static constexpr int kReturnRecoveryBudget = 2;
  // Return global deadline (GLOSSARY): set once when RETURN starts. Braking,
  // retreats, replanned legs and executor rejections must never extend it.
  int64_t return_deadline_ns_ = 0;
  bool return_deadline_handled_ = false;
  int64_t explore_plan_stamp_ = 0, return_plan_stamp_ = 0,
          target_plan_stamp_ = 0;
  bool planning_ = false;
  bool explore_global_search_ = false;
  // Return decision hold (GLOSSARY): the pending non-emergency return trigger.
  struct ReturnDecision {
    std::string reason, key;
    bool problem = false, resume_allowed = false;
    int64_t started_ns = 0, healthy_since_ns = 0, map_revision = 0,
            last_sample_ns = 0;
    int64_t healthy_samples = 0;
  };
  std::optional<ReturnDecision> return_decision_;
  // Trigger keys that already resumed exploration once in this mission.
  std::set<std::string> return_decision_resumed_;
  TaskRoiMode roi_mode_ = TaskRoiMode::Work;
  double roi_access_elapsed_s_ = 0;
  int64_t roi_access_last_steady_ = 0;
  size_t roi_unknown_remaining_ = 0;
  int64_t roi_count_revision_ = 0;
  // Last time the ROI unknown count actually fell. A stalled count is the
  // trigger for proactive ROI_ACCESS; failure-only entry is too weak.
  int64_t roi_progress_stamp_ns_ = 0;
  size_t roi_progress_count_ = 0;
  int64_t roi_bottleneck_stamp_ns_ = 0;
  Keys roi_bottleneck_cells_;
  Keys roi_bottleneck_exclude_;
  std::optional<Vec3> roi_bottleneck_anchor_;
  Keys roi_bottleneck_observed_;
  size_t roi_bottleneck_attempts_ = 0;
  mutable std::string roi_access_trigger_;
  KeyMap<size_t> roi_recent_observations_;
  mutable std::optional<TaskRoi> configured_task_roi_;
  mutable std::array<double, 3> configured_roi_access_policy_{{NAN, NAN, NAN}};
  mutable int64_t task_roi_revision_ = 0;
  mutable std::shared_ptr<const PlanningMap> navigation_map_;
  mutable int64_t navigation_map_observation_ = -1,
                  navigation_map_epoch_ = -1, navigation_domain_revision_ = 0;
  mutable size_t navigation_map_free_count_ = 0,
                 navigation_map_occupied_count_ = 0;
  mutable std::optional<Bounds> navigation_column_bounds_;
  mutable std::optional<Bounds> navigation_observed_bounds_;
  mutable std::vector<double> navigation_column_signature_;
  // Surveyed column + declared safe region view derived from navigation_map_;
  // rebuilt only when the base view or the domain parameters change.
  mutable std::shared_ptr<const PlanningMap> domain_map_, domain_map_base_;
  mutable std::vector<double> domain_map_signature_;
  PlanningFailure explore_failure_ = PlanningFailure::WaitingForMap;
  uint64_t reused_plan_results_ = 0, rejected_plan_results_ = 0;
  int64_t plan_submitted_ns_ = 0;
  int64_t return_stopped_since_ = 0;
  Phase planning_phase_ = Phase::Idle;
  std::shared_ptr<const TopologySnapshot> topology_;
  uint64_t selected_region_id_ = 0;
  int64_t topology_built_ = 0;
  std::deque<std::pair<int64_t, uint64_t>> recent_regions_;
  PoseHistory inspection_history_;
  struct TimedKinematics {
    int64_t stamp;
    double speed, yaw_rate;
  };
  std::deque<TimedKinematics> inspection_kinematics_;
  struct DepthFrame {
    int64_t stamp;
    cv::Mat image;
    std::string frame;
  };
  std::deque<DepthFrame> depth_frames_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> source_frames_;
  std::deque<sensor_msgs::msg::CameraInfo::ConstSharedPtr> depth_infos_,
      rgb_infos_;
  std::optional<JsonValue> pending_detection_;
  bool registration_busy_ = false;
  int64_t submitted_observation_ = 0, last_capture_attempt_ = 0;
  InspectionSession inspection_;
  std::optional<RegisteredFrame> registered_frame_;
  std::optional<InspectionView> inspection_view_;
  uint64_t inspection_classified_revision_ = 0;
  std::set<int> attempted_inspection_views_;
  std::string inspection_result_ = "UNCONFIRMED", inspection_wait_;
  int64_t inspection_aligned_since_ = 0;
  int scan_moves_ = 0;
  bool initial_scan_descent_attempted_ = false;
  std::optional<Vec3> initial_scan_rescan_target_;
  std::optional<Vec3> initial_scan_descent_target_;
  // The next explore step proved once from the strict HOLD reference and
  // handed to the executor, which validates this certificate instead of
  // deriving a second one from a later measured state.
  std::optional<MotionPlanResult> prepared_leg_;
  std::optional<MotionPlanResult> prepared_leg_backup_;
  std::optional<MotionState> prepared_leg_state_;
  Vec3 prepared_leg_target_ = Vec3::Zero();
  double prepared_leg_yaw_ = 0;
  int64_t prepared_leg_revision_ = -1;
  int64_t prepared_leg_built_ns_ = 0;
  int64_t prepared_attach_logged_generation_ = -1;
  // Evidence for the committed short/probe leg, used by the task-layer
  // continuation check (short prefix + retreat, same approved cells).
  struct CommittedLegEvidence {
    Path route;
    Vec3 origin = Vec3::Zero();
    bool probe = false;
    std::shared_ptr<const PredictionSnapshot> prediction;
    PredictionConfig config;
    int64_t evidence_expires_ns = 0;
    int64_t map_epoch = 0, map_revision = -1;
    Path backup_route;
    Vec3 backup_stop = Vec3::Zero();
    Keys prediction_keys;
    Keys tolerated_keys;
  };
  std::optional<CommittedLegEvidence> committed_leg_;
  std::optional<ProbeStepPlan> explore_probe_leg_;
  Vec3 explore_probe_target_ = Vec3::Zero();
  double explore_probe_yaw_ = 0.;
  int64_t explore_probe_built_ns_ = 0;
  KeyMap<unsigned> probe_scan_attempts_;
  std::optional<ProbeStepPlan> probe_backup_pending_;
  int probe_backup_attempts_ = 0;
  bool try_probe_backup();
  // stage4-r64: executed EXPLORE corridor reused by RETURN. It is evidence of
  // the route and nominal swept boxes actually flown, not a blanket unknown
  // permission.
  std::shared_ptr<ReturnCorridor> return_corridor_;
  Path corridor_return_path(std::string *reason = nullptr) const;
  // stage4-r88: mission-side mirror of the executor's corridor exemption.
  // Occupied cells always veto; a free cell passes; an unknown cell passes
  // only inside a recorded nominal swept box of the executed route.
  bool corridor_path_authorized(const Path &path) const;
  struct RollingExploreRoute {
    Path onward;
    Path return_path;
    Path pending_onward;
    Vec3 command_goal = Vec3::Zero();
    double command_yaw = 0.;
    double command_duration_scale = 1.;
    uint64_t attempted_parent = 0;
    size_t next_candidate = 0;
    bool continued = false;
    std::shared_ptr<const MotionRollingRequest> pending;
  };
  std::optional<RollingExploreRoute> rolling_explore_route_;
  uint64_t rolling_request_sequence_ = 0;
  bool update_rolling_explore();
  int64_t input_logged_generation_ = -1;
  std::shared_ptr<const PredictionSnapshot> prepared_leg_prediction_;
  PredictionConfig prepared_leg_prediction_config_;
  int prediction_contradictions_ = 0;
  bool prediction_disabled_station_ = false;
  Vec3 last_motion_target_ = Vec3::Zero();
  bool last_motion_target_valid_ = false;
  bool prediction_contradiction_active_ = false;
  int64_t scan_move_started_ = 0;
  std::optional<Vec3> scan_original_anchor_;
  Vec3 route_origin_ = Vec3::Zero();
  mutable int64_t motion_stop_since_ = 0;
  uint64_t motion_generation_ = 0, motion_publication_base_ = 0;
  std::shared_ptr<const PlanningMap> motion_map_;
  int64_t motion_map_revision_ = -1, motion_map_epoch_ = -1;
  int64_t motion_map_domain_revision_ = -1;
  Vec3 motion_target_ = Vec3::Zero();
  double motion_target_yaw_ = 0;
  // The runtime treats a change of admission duration scale as a changed
  // admission intent and stops the accepted plan. The scale is only a hint
  // from the current observation/scan lock, so keep the last value while the
  // commanded target is unchanged instead of dropping it mid-leg when the
  // lock source disappears (stage4-r65/r66 "motion configuration changed").
  std::optional<double> motion_duration_scale_;
  bool motion_permit_ = false;
  std::string motion_input_reason_;
  struct ActiveAirborneObservation {
    PlanResult::Observation plan;
    size_t candidate = 0;
    int64_t aligned_ns = 0, observation_id = 0;
    int64_t map_epoch = 0, localization_epoch = 0, authorization_revision = 0, camera_revision = 0;
    int64_t return_proof_revision = 0, start_map_revision = 0;
    uint64_t generation = 0;
    int64_t tracking_sample_ns = 0, stop_sample_ns = 0;
    std::string action;
    bool aborting = false;
  };
  std::optional<ActiveAirborneObservation> airborne_observation_;
  ObservationStay admission_stay_;
  // Target-level observation budget (GLOSSARY): the EXPLORE goal the current
  // unknown-cell attempt budget belongs to. Changing legs to the same goal
  // keeps the budget; selecting a different goal resets it.
  std::optional<Vec3> admission_budget_goal_;
  std::optional<TargetedObservationPose> last_admission_scan_pose_;
  std::optional<PlanResult::Observation> admission_retry_;
  uint64_t stopped_admission_generation_ = 0;
  bool admission_approach_ = false;
  struct InitialScanHandoff {
    PlanResult::Approach departure;
    Vec3 anchor;
    double anchor_yaw;
    int64_t map_epoch, map_revision, localization_epoch, camera_revision;
    uint64_t authorization_revision;
    std::optional<ExplorationPlan> viewpoint;
    bool dispatched = false;
  };
  std::optional<InitialScanHandoff> initial_scan_handoff_;
  std::vector<TargetedObservationPose> initial_scan_attempted_;
  bool initial_scan_probe_used_ = false;
  // stage4-r45: a failed/too-short first-leg probe at one scan heading may be
  // retried at the next heading, bounded. r44 committed at -150 deg, while
  // r42/r43 found a 1.3-1.6 m leg at -120 deg.
  unsigned initial_scan_probe_retries_ = 0;
  // Separate from the strict first-leg check flag: that one is set when the
  // targeted scan starts its first-leg check, long before the deadline.
  bool initial_scan_probe_fallback_used_ = false;
  bool targeted_initial_scan_enabled() const;
  bool update_targeted_initial_scan(bool coverage_ok);
  bool try_explore_reprobe(const PlanResult &);
  bool try_explore_frontier_anchor(const PlanResult &);
  bool handle_initial_scan_handoff();
  void reject_initial_scan_handoff(const std::string &);
  bool airborne_admission_enabled() const;
  void note_airborne_blockage();
  bool begin_initial_scan_descent();
  bool begin_attitude_scan_sweep();
  bool begin_scan_action(PlanResult &);
  bool update_bottleneck_scan_action();
  bool update_attitude_scan_sweep();
  // Fore-aft swing scan (GLOSSARY): one certified swing segment. The start
  // builds the swing from the requested tilt and refuses it unless its single
  // envelope is authorized; the running check owns the segment dwell; the stop
  // returns the HOLD reference to the static anchor.
  bool start_swing_scan_segment(const Vec3 &axis_enu, double tilt_rad, double yaw_rad);
  bool swing_scan_segment_running() const;
  void stop_swing_scan_segment();
  bool begin_next_attitude_scan_segment();
  void finish_attitude_scan_sweep();
  bool begin_airborne_observation(PlanResult &);
  bool begin_airborne_approach(const PlanResult &);
  bool admission_evidence_still_valid(int64_t, const std::optional<MotionSafetyBox> &) const;
  bool update_airborne_observation(const MotionUpdate &);
  bool finish_airborne_leg(const MotionUpdate &, const Vec3 &);
  // Admission window and budget (GLOSSARY): a new leg closes the window and
  // the EXPLORE attempt budget is bound to the selected target.
  void note_admission_leg_stopped();
  bool update_admission_deadline();
  bool update_admission_deadline(const MotionUpdate &report);
  // Return global deadline (GLOSSARY): the outer bound of a return. Unlike the
  // admission window it is never reset by braking, retreats or new legs.
  bool update_return_deadline();
  // Deadline sufficiency for one retreat leg; false means the retreat would be
  // stopped mid-leg by the return global deadline.
  bool return_retreat_fits_deadline(double duration_s) const;
  // An executor-rejected retreat leg blacklists its proven stop for the rest
  // of the mission; the same proof would be rejected again.
  bool return_retreat_stop_rejected(const Vec3 &proven_stop) const;
  // Fallback landing leg (GLOSSARY): certify one leg to the nearest point
  // inside the confirmed takeoff column. False keeps the existing fault.
  bool try_column_landing_leg();
  MotionLimits motion_limits() const;
  MotionLimits strict_motion_limits() const;
  MotionState motion_state() const;
  MotionSafetyDomain motion_domain() const;

  bool motion_brake_requested_ = false;
  bool takeoff_bootstrap_active_ = false;
  bool px4_takeoff_handoff_started_ = false, px4_takeoff_strict_ack_ = false;
  std::optional<Vec3> px4_takeoff_anchor_;
  Px4TakeoffConfig px4_takeoff_config_;
  std::string px4_takeoff_abort_reason_;
  int64_t px4_takeoff_started_ros_ = 0, px4_takeoff_started_steady_ = 0;
  void initialize_px4_takeoff();
  bool update_px4_takeoff();
  void update_px4_takeoff_input();
  void append_px4_takeoff_evidence(JsonValue &) const;
  TakeoffProgress takeoff_progress_ = TakeoffProgress::StartupIntent;
  double takeoff_transition_budget_s_ = 12.;
  double takeoff_support_clearance_lower_m_ = -inf;
  double takeoff_handoff_rise_m_ = 0.;
  int64_t takeoff_response_since_ = 0, takeoff_response_last_sample_ = 0;
  uint32_t takeoff_response_samples_ = 0;
  bool takeoff_response_confirmed_ = false;
  std::string takeoff_budget_reason_;
  double takeoff_transition_budget_s() const;
  double takeoff_lowest_support_clearance_m() const;
  void update_takeoff_response_evidence();
  std::optional<double> predict_takeoff_handoff_rise() const;
  MotionCertificateKind takeoff_safety_stage_ = MotionCertificateKind::AirborneStrict;
  uint64_t takeoff_authorization_revision_ = 1;
  Vec3 takeoff_ground_reference_ = Vec3::Zero();
  double takeoff_ground_yaw_ = 0;
  int64_t takeoff_armed_ros_ = 0, takeoff_armed_steady_ = 0;
  bool takeoff_strict_requested_ = false;
  std::string takeoff_handoff_reason_;
  std::string ground_support_parameter_reason(
      const std::vector<rclcpp::Parameter> &overrides = {}) const;
  void reset_takeoff_safety();
  void update_takeoff_safety();
  bool handle_motion_failure(const MotionUpdate &);
  bool takeoff_strict_ready() const;
  double takeoff_ground_remaining_s() const;
  int64_t warmup_started_ = 0;
  bool photo_pending_ = false;
  int photo_goal_ = 0;
  bool photo_final_ = false;
  bool battery_connected_ = false;
  double battery_fraction_ = NAN, battery_time_ = NAN;
  int64_t battery_stamp_ = 0;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, land_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      roi_parameter_callback_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr
      heartbeat_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleAttitudeSetpoint>::SharedPtr
      attitude_setpoint_pub_;
  bool attitude_scan_active_ = false;
  // The PX4 publisher runs on the MotionRuntime control thread; it reads only
  // this snapshot, which the ROS executor refreshes on odometry and on every
  // attitude-scan state change. The callback may clear `active` itself when
  // the tracking error nears the certificate and reports it via the flag.
  struct AttitudeCommand {
    bool active = false;
    AttitudeOffset offset;
    AttitudeControllerConfig config;
    Vec3 position_enu = Vec3::Constant(NAN), velocity_enu = Vec3::Zero();
    int64_t navigation_steady_ns = 0;
    double position_limit_m = 0., velocity_limit_mps = 0.;
    double max_navigation_age_s = 0.;
    std::string abort_reason;
    double abort_position_error_m = 0., abort_velocity_error_mps = 0.;
  };
  std::mutex attitude_command_mutex_;
  AttitudeCommand attitude_command_;
  std::atomic<bool> attitude_scan_abort_pending_{false};
  bool attitude_scan_aborted_ = false;
  void sync_attitude_command();
  bool clear_attitude_scan();
  void consume_attitude_scan_abort();
  // Stage-1 timing/metrics: hover -> first-leg ready / stop, and the 1 Hz
  // in-scan prediction update.
  int64_t takeoff_hover_steady_ns_ = 0;
  int64_t scan_prediction_stamp_ns_ = 0;
  int64_t scan_prediction_ray_revision_ = -1;
  bool scan_prediction_running_ = false;
  Keys scan_prediction_targets_;
  Keys calibration_reported_;
  // Calibration keys queried without a materialized prediction (blind cells).
  // Excluded from the next shadow sample so the 512-key window advances; the
  // set is cleared once the unreported pool is exhausted, giving them another
  // turn after new ray evidence.
  Keys calibration_deferred_;
  // calibration_reported_ plus calibration_deferred_.
  Keys calibration_excluded() const;
  KeyMap<unsigned> scan_ray_attempts_;
  std::optional<Vec3> scan_ray_attempt_origin_;
  std::optional<PredictionSnapshot> scan_prediction_;
  struct ScanRayResult {
    PredictionSnapshot snapshot;
    size_t queried_cells = 0;
    double processing_ms = 0.;
    bool rotating = false, attitude_scan_active = false;
    double tilt_rad = 0.;
    bool calibration_only = false;
    bool calibration_exhausted = false;
    Keys queried_keys;
  };
  bool scan_action_active_ = false;
  int64_t scan_action_started_ = 0;
  std::string scan_action_skip_reason_;
  int64_t short_leg_stamp_ = 0;
  uint64_t hover_reference_serial_ = 0;
  bool last_hold_valid_ = false;
  Vec3 last_hold_position_ = Vec3::Zero();
  double last_hold_yaw_ = 0.;
  Vec3 scan_action_cell_ = Vec3::Zero();
  AttitudeOffset attitude_offset_;
  std::vector<AttitudeOffset> attitude_scan_offsets_;
  size_t attitude_scan_index_ = 0;
  int64_t attitude_scan_segment_started_ = 0;
  bool attitude_scan_sweep_ = false;
  bool attitude_scan_done_ = false;
  // Fore-aft swing scan (GLOSSARY): the active swing, its steady-clock start
  // and its one certified envelope. While active, the runtime's HOLD reference
  // follows this swing and the static attitude command stays off.
  bool swing_scan_active_ = false;
  SwingScanSpec swing_scan_spec_;
  int64_t swing_scan_started_steady_ns_ = 0;
  // Attitude scan start margin (GLOSSARY): when the first start attempt finds
  // the HOLD not stopped or outside the margin, the start is retried each tick
  // from this time; after kAttitudeScanStartWaitS the scan is skipped.
  int64_t attitude_scan_start_pending_since_ = 0;
  static constexpr double kAttitudeScanStartWaitS = 3.0;
  AttitudeControllerConfig attitude_controller_config_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, event_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
  // Workers are declared last and therefore stop before state/message members
  // are destroyed.
  int64_t map_job_epoch_ = 0, map_job_sequence_ = 0, map_job_stamp_ = 0;
  const sensor_msgs::msg::PointCloud2 *map_job_cloud_ = nullptr;
  double map_job_clearance_ = -1;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> ray_clouds_;
  std::optional<MapRayEvidenceRequest> ray_job_;
  AsyncMapCommitter map_committer_;
  LatestWorker<ScanRayResult> scan_predictor_;
  LatestWorker<PlanResult> planner_;
  LatestWorker<PhotoResult> recorder_;
  LatestWorker<RegisteredFrame> registration_;
  std::unique_ptr<MotionRuntime> motion_;
  void update_motion_input(const Vec3 &, double, bool permit,
                           const std::string &reason = "");
  void stop_motion(const std::string &);
  bool motion_stopped() const;
  void refresh_motion_geometry();
  TaskRoi task_roi() const;
  TaskRoi roi_access_region() const;
  void update_roi_access_budget();
  void set_roi_mode(TaskRoiMode);
  void record_roi_count(size_t count, int64_t revision);
  void reset_roi_task();
  const PlanningMap &planning_domain_map() const;
  void invalidate_inspection_calibration(const std::string &);
  void try_registered_observation();
  void consume_registered_observation();
  void cache_depth_frame(const sensor_msgs::msg::Image &, const cv::Mat &);
  void cache_source_frame(sensor_msgs::msg::Image::ConstSharedPtr);
  InspectionConfig inspection_config() const;
  InspectionCamera inspection_camera(const sensor_msgs::msg::CameraInfo &,
                                     bool rgb) const;
  void consume_photo_result();
  void finish_inspection(const std::string &reason);

  void schedule_map_commit();
  void consume_map_commit();
  void schedule_ray_commit();
  PredictionConfig prediction_config() const;
  std::optional<DeclaredSafeRegion> declared_safe_region() const;
  void update_scan_ray_prediction();
  void reset_scan_ray_prediction();
  void record_probe_shadow(const PlanResult &);
  void record_probe_acceptance();
  void reset_p2_epoch();
  void on_odom(const nav_msgs::msg::Odometry &);
  void on_localization_status(const std::string &);
  void on_vehicle(const Status &);
  void on_land_detected(const px4_msgs::msg::VehicleLandDetected &);
  bool observe_clock();
  bool receipt_fresh(int64_t stamp, int64_t steady, double max_age) const;
  bool vehicle_fresh() const;
  std::string motion_health_reason() const;
  std::string takeoff_space_reason() const;
  void fault(const std::string &);
  void on_grid(const nav_msgs::msg::OccupancyGrid &);
  void on_fusion(const std::string &);
  void observe_fused_camera(const JsonValue &);
  void observe_scan_depth(const JsonValue &);
  void observe_viewpoint_depth(const JsonValue &);
  bool scan_first_segment_ready() const;
  bool camera_ready() const;
  bool plan_changes_relevant(const PlanResult &, std::string *why = nullptr) const;
  void refresh_view_memory();
  void on_detection(const std::string &);
  void start(Trigger::Response &);
  void tick();
  void initialize();
  void reset_scan();
  void enter_scan(const Vec3 &);
  // Observation-only: prefer a heading that looks at frontier space with
  // clearance; fall back to the coverage-driven unseen sector.
  double preferred_scan_heading(double fallback) const;
  bool update_scan();
  std::pair<bool, std::string> scan_pose_ready(bool hover) const;
  std::pair<bool, std::string> scan_data_ready() const;
  bool localization_ready() const;
  bool tilt_ready() const;
  bool map_fresh() const;
  double remaining_flight() const;
  bool battery_low() const;
  bool reached(const Vec3 &, double tolerance = -1) const;
  bool target_recent() const;
  std::optional<Vec3> home_air() const;
  double face(const Vec3 &) const;
  ExplorationConfig config() const;
  const PlanningMap &planning_map() const;
  void cancel_jobs();
  void enter_explore();
  bool exploration_task_budget_exhausted() const;
  void enter_target();
  void enter_return(const std::string &);
  // Non-emergency return: hold and re-check before enter_return (GLOSSARY
  // "return decision hold"). problem=false marks a budget trigger.
  void request_return(const std::string &reason, bool problem);
  bool update_return_decision();
  void enter_landing(const std::string &);
  void update_landing();
  void prepare_explore();
  void prepare_return();
  // Strict bounded retreat to an earlier proven HOLD when no certified return
  // path exists. Returns true when a retreat leg was dispatched.
  bool try_return_retreat();
  // Distance at which a retreat counts as complete. Candidate stops inside it
  // are skipped: in stage4-r8 a stop 0.4 m away (inside the 0.45 m target
  // acceptance) "completed" on the dispatch tick and used up both attempts.
  double return_retreat_tolerance() const;
  // Releases an active retreat whose leg was rejected or has no route left,
  // so the bounded retry and the deadline fallback can run (stage4-r7).
  void abandon_return_retreat(const std::string &why);
  // Return fallback after the last retreat: the measured pose, widened by the
  // body radius, is inside the confirmed takeoff column, so PX4 descent there
  // uses the same surveyed evidence as the normal landing at home.
  bool inside_confirmed_column_for_landing() const;
  bool inside_confirmed_column(const Vec3 &position) const;
  void prepare_target();
  void submit_plan(Phase phase, const Path &goals = {},
                   const std::vector<int> &ids = {});
  bool remaining_path_safe() const;
  bool set_local_route(const Path &, double length);
  Path inspection_goals(const Vec3 &) const;
  std::pair<Path, std::vector<int>> remaining_goals() const;
  std::pair<Vec3, double> select_target();
  void update_phase(const Vec3 &, double);
  void update_target(const Vec3 &, double);
  bool capture_photo(size_t, int);
  std::pair<bool, std::string> safety_required(const Vec3 &);
  bool avoidance_enabled();
  void safety(bool, const std::string &);
  void reset_setpoint();
  void setpoint(const Vec3 &, double);
  void engage();
  std::string preflight_reason() const;
  void command(uint16_t, double p1 = 0, double p2 = 0);
  void publish_status(std::optional<Vec3> target = {},
                      std::optional<Vec3> setpoint = {});
  void publish_path();
  void event(const std::string &, JsonValue fields = object());
  static std::string command_name(int);
  static std::string result_name(int);
};
} // namespace powerplant
