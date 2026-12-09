// Shared defaults plus native P0 safety and P1 mapping/observation parameters.
// YAML overrides remain authoritative.
#pragma once
#include <rclcpp/rclcpp.hpp>
namespace powerplant {
inline void declare_voxel_mapper_parameters(rclcpp::Node &n) {
  n.declare_parameter<std::string>("localized_odom_topic",
                                   "/powerplant/localization/odom");
  n.declare_parameter<std::string>("depth_image_topic", "/depth_camera");
  n.declare_parameter<std::string>("depth_camera_info_topic",
                                   "/depth_camera/camera_info");
  n.declare_parameter<std::string>("laser_scan_topic", "/scan");
  n.declare_parameter<std::string>("pointcloud_topic", "/points");
  n.declare_parameter<std::string>("occupied_voxels_topic",
                                   "/powerplant/map/occupied_voxels");
  n.declare_parameter<std::string>("observed_voxels_topic",
                                   "/powerplant/map/observed_voxels");
  n.declare_parameter<std::string>("ray_evidence_topic",
                                   "/powerplant/map/ray_evidence");
  n.declare_parameter<std::string>("occupancy_grid_topic",
                                   "/powerplant/map/occupancy_grid");
  n.declare_parameter<std::string>("voxel_marker_topic",
                                   "/powerplant/map/voxel_markers");
  n.declare_parameter<std::string>("fusion_status_topic",
                                   "/powerplant/map/fusion_status");
  n.declare_parameter<std::string>("map_frame", "map");
  n.declare_parameter<std::string>("base_frame", "base_link");
  n.declare_parameter<std::string>("localization_status_topic",
                                   "/powerplant/localization/status");
  n.declare_parameter<double>("max_position_variance_m2", 4.0);
  n.declare_parameter<double>("max_localization_age_s", 0.5);
  n.declare_parameter<double>("max_sensor_age_s", 2.0);
  n.declare_parameter<double>("max_future_stamp_skew_s", 0.1);
  n.declare_parameter<double>("voxel_resolution_m", 0.25);
  n.declare_parameter<double>("hit_log_odds", 0.85);
  n.declare_parameter<double>("miss_log_odds", -0.4);
  n.declare_parameter<double>("occupied_log_odds_threshold", 0.0);
  n.declare_parameter<double>("free_log_odds_threshold", -0.2);
  n.declare_parameter<bool>("ground_filter_enabled", false);
  n.declare_parameter<double>("ground_plane_z_m", 0.0);
  n.declare_parameter<double>("ground_clearance_m", 0.08);
  n.declare_parameter<bool>("surface_filter_enabled", false);
  n.declare_parameter<bool>("occupancy_temporal_filter_enabled", true);
  n.declare_parameter<double>("surface_min_radius_m", 0.06);
  n.declare_parameter<double>("surface_max_radius_m", 2.0);
  n.declare_parameter<double>("surface_radius_multiplier", 2.8);
  n.declare_parameter<double>("surface_min_span_m", 0.04);
  n.declare_parameter<double>("surface_cloud_angle_step_rad", 0.017453292519943295);
  n.declare_parameter<int64_t>("surface_cloud_max_points", 12000);
  n.declare_parameter<double>("occupancy_evidence_half_life_s", 1.0);
  n.declare_parameter<double>("occupancy_confirmation_log_odds", 1.35);
  n.declare_parameter<double>("occupancy_ambiguous_hit_weight", 0.65);
  n.declare_parameter<double>("occupancy_isolated_hit_weight", 0.35);
  n.declare_parameter<bool>("ray_clear_enabled", true);
  n.declare_parameter<bool>("ray_evidence_enabled", true);
  n.declare_parameter<int64_t>("ray_evidence_max_frames_per_sensor", 8);
  n.declare_parameter<int64_t>("ray_evidence_max_rays_per_frame", 1024);
  n.declare_parameter<double>("ray_evidence_max_age_s", 30.0);
  // Depth viewpoint-keyframe spacing: frames closer than this rotation refresh
  // the same keyframe (ADR-0005 revision 4).
  n.declare_parameter<double>("ray_evidence_depth_view_angle_deg", 10.0);
  n.declare_parameter<double>("publish_rate_hz", 2.0);
  n.declare_parameter<int64_t>("depth_stride_px", 8);
  n.declare_parameter<bool>("depth_adaptive_sampling_enabled", true);
  n.declare_parameter<int64_t>("depth_min_stride_px", 1);
  n.declare_parameter<double>("depth_max_ray_spacing_m", 0.20);
  n.declare_parameter<double>("depth_edge_threshold_m", 0.25);
  n.declare_parameter<int64_t>("depth_max_rays_per_frame", 12000);
  n.declare_parameter<double>("depth_min_valid_fraction", 0.05);
  n.declare_parameter<double>("depth_fusion_rate_hz", 3.0);
  n.declare_parameter<double>("lidar_fusion_rate_hz", 3.0);
  n.declare_parameter<double>("cloud_fusion_rate_hz", 3.0);
  n.declare_parameter<double>("max_depth_range_m", 18.0);
  n.declare_parameter<double>("min_depth_range_m", 0.25);
  n.declare_parameter<double>("camera_fx", 430.0);
  n.declare_parameter<double>("camera_fy", 430.0);
  n.declare_parameter<double>("camera_cx", 320.0);
  n.declare_parameter<double>("camera_cy", 240.0);
  n.declare_parameter<std::vector<double>>("camera_rotation_rpy_rad",
                                           {0., 0., 0.});
  n.declare_parameter<std::vector<double>>("camera_translation_flu",
                                           {0.12, -0.03, 0.24});
  n.declare_parameter<std::vector<double>>("lidar_rotation_rpy_rad",
                                           {0., 0., 0.});
  n.declare_parameter<std::vector<double>>("lidar_translation_flu",
                                           {0.0, 0.0, 0.0});
  n.declare_parameter<std::string>("pointcloud_frame", "base_link");
  n.declare_parameter<std::vector<double>>("pointcloud_sensor_origin_flu",
                                           std::vector<double>{});
  n.declare_parameter<int64_t>("max_publish_points", 60000);
  n.declare_parameter<double>("grid_z_min_m", 0.3);
  n.declare_parameter<double>("grid_z_max_m", 6.0);
  n.declare_parameter<bool>("use_flight_height_grid_band", true);
  n.declare_parameter<double>("grid_z_band_below_m", 0.8);
  n.declare_parameter<double>("grid_z_band_above_m", 0.8);
  n.declare_parameter<bool>("startup_gate_enabled", true);
  n.declare_parameter<double>("startup_gate_min_height_m", 2.0);
  n.declare_parameter<double>("startup_gate_max_tilt_rad", 0.35);
  n.declare_parameter<double>("max_orientation_variance_rad2", 0.5);
  n.declare_parameter<bool>("startup_gate_clear_on_enable", true);
  n.declare_parameter<bool>("use_fixed_grid_bounds", false);
  n.declare_parameter<double>("grid_min_x_m", -25.0);
  n.declare_parameter<double>("grid_max_x_m", 35.0);
  n.declare_parameter<double>("grid_min_y_m", -10.0);
  n.declare_parameter<double>("grid_max_y_m", 50.0);
}
inline void declare_offboard_mission_parameters(rclcpp::Node &n) {
  n.declare_parameter<bool>("px4_takeoff_enabled", false);
  n.declare_parameter<double>("px4_takeoff_timeout_s", 60.);
  n.declare_parameter<double>("px4_takeoff_arrival_tolerance_m", .20);
  n.declare_parameter<bool>("motion_model_configured", false);
  n.declare_parameter<bool>("motion_rounded_envelope_enabled", false);
  n.declare_parameter<std::string>("takeoff_transition_policy_id", "legacy");
  n.declare_parameter<bool>("takeoff_reference_governor_enabled", false);
  n.declare_parameter<double>("motion_max_horizontal_velocity_mps", .6);
  n.declare_parameter<double>("motion_max_vertical_velocity_mps", .3);
  n.declare_parameter<double>("motion_max_horizontal_acceleration_mps2", .5);
  n.declare_parameter<double>("motion_max_vertical_acceleration_mps2", .3);
  n.declare_parameter<double>("motion_brake_horizontal_mps2", .4);
  n.declare_parameter<double>("motion_brake_vertical_mps2", .25);
  n.declare_parameter<double>("motion_reaction_time_s", .3);
  n.declare_parameter<double>("motion_navigation_stale_wait_s", 2.0);
  n.declare_parameter<double>("motion_tracking_position_tolerance_m", .2);
  n.declare_parameter<double>("motion_tracking_velocity_tolerance_mps", .25);
  // Certificate-only tracking relaxation (stage4-r79 decoupling). Widens the
  // tracking risk bound without enlarging the envelope admission margin.
  n.declare_parameter<double>("motion_tracking_certificate_margin_m", 0.0);
  // Navigation-age window for the airborne admission (stage4-r79 decoupling).
  // Zero keeps the historical behaviour (min(max_state_age, reaction_time)).
  n.declare_parameter<double>("motion_admission_navigation_age_s", 0.0);
  n.declare_parameter<bool>("motion_tracking_soft_guard_enabled", false);
  n.declare_parameter<bool>("motion_envelope_admission_enabled", false);
  // Prediction probe: default off; enabling still requires the ADR-0005
  // validation gate and is only exposed for the SITL experiment.
  n.declare_parameter<bool>("prediction_probe_enabled", false);
  n.declare_parameter<std::string>("prediction_probe_model", "ray_kernel");
  // Planner-side probe closed loop. Default off; SITL C-group only.
  n.declare_parameter<bool>("prediction_probe_selection_enabled", false);
  n.declare_parameter<int>("prediction_probe_candidate_limit", 8);
  n.declare_parameter<int>("prediction_probe_scan_attempt_limit", 2);
  n.declare_parameter<double>("prediction_ray_free_bandwidth_voxels", .5);
  n.declare_parameter<double>("prediction_ray_hit_bandwidth_voxels", 1.);
  n.declare_parameter<double>("prediction_ray_view_weight", 8.);
  n.declare_parameter<double>("prediction_ray_max_age_s", 30.);
  // Kernel posterior confidence and additive probability margin; the upper
  // bound is the (confidence) quantile plus margin. Stage-4 calibration.
  n.declare_parameter<double>("prediction_ray_confidence", .95);
  n.declare_parameter<double>("prediction_ray_probability_margin", .02);
  // ADR-0005 revision 4: restricted-sensor evidence aggregation. Defaults keep
  // the original strict behaviour; the stage-4 SITL profile enables them.
  n.declare_parameter<bool>("prediction_ray_cross_sensor_views", false);
  n.declare_parameter<double>("prediction_ray_frame_weight", 0.);
  n.declare_parameter<int64_t>("prediction_ray_frame_cap", 0);
  n.declare_parameter<double>("prediction_ray_frame_interval_s", .2);
  n.declare_parameter<int64_t>("prediction_ray_lidar_vertical_voxels", 0);
  n.declare_parameter<double>("prediction_ray_lidar_vertical_weight", .5);
  n.declare_parameter<bool>("prediction_ray_safe_region_prior", false);
  // Offline false-free calibration: log every predicted-free scan cell.
  n.declare_parameter<bool>("prediction_calibration_log_enabled", false);
  // Stage-1 A/B switch: when false, the old full-coverage scan gate and the
  // planner-only first leg are restored.
  n.declare_parameter<bool>("first_leg_fast_path_enabled", true);
  // stage4-r45: do not commit to a first exploration leg shorter than this.
  // r44 committed a 0.48 m leg at a coverage-ok heading and then could not
  // certify any next step; a failed/too-short probe must retry another heading.
  n.declare_parameter<double>("first_leg_min_departure_m", 1.0);
  // A first leg must make horizontal progress toward a frontier; a purely
  // vertical/short departure does not expose new frontier space (r55:
  // 0.07 m horizontal + 0.23 m descent, then no plan).
  n.declare_parameter<double>("first_leg_min_horizontal_m", 0.5);
  n.declare_parameter<bool>("first_leg_in_scan_prediction_enabled", true);
  // First-leg reverse backup (GLOSSARY). An audited A/B switch: enabled it can
  // only accept more plans; disabled restores the pre-r6 known-free return
  // search, which the initial-scan sweep check profile uses to reproduce a
  // rejected first leg.
  n.declare_parameter<bool>("first_leg_reverse_backup_enabled", true);
  // Operator-declared, surveyed-clear AABB (ENU offsets from the takeoff
  // anchor). Inside it cells are free unless observed occupied; this is a
  // declared evidence class like the confirmed takeoff column.
  n.declare_parameter<bool>("safe_region_enabled", false);
  // Progress reward toward the nearest unobserved surface (EXPLORE: map
  // surface frontier; TARGET: nearest uncovered inspection patch).
  n.declare_parameter<bool>("explore_progress_enabled", true);
  n.declare_parameter<double>("explore_progress_weight", 0.5);
  n.declare_parameter<double>("safe_region_min_x_m", -3.0);
  n.declare_parameter<double>("safe_region_max_x_m", 3.0);
  n.declare_parameter<double>("safe_region_min_y_m", -3.0);
  n.declare_parameter<double>("safe_region_max_y_m", 3.0);
  n.declare_parameter<double>("safe_region_min_z_m", -2.0);
  n.declare_parameter<double>("safe_region_max_z_m", 2.0);
  // Optional operator-declared ROI access corridor (anchor-relative AABB).
  // It is additional declared evidence, never a licence to ignore occupied.
  n.declare_parameter<bool>("roi_corridor_enabled", false);
  n.declare_parameter<double>("roi_corridor_min_x_m", -3.0);
  n.declare_parameter<double>("roi_corridor_max_x_m", 3.0);
  n.declare_parameter<double>("roi_corridor_min_y_m", -3.0);
  n.declare_parameter<double>("roi_corridor_max_y_m", 3.0);
  n.declare_parameter<double>("roi_corridor_min_z_m", -2.0);
  n.declare_parameter<double>("roi_corridor_max_z_m", 2.0);
  n.declare_parameter<double>("prediction_probe_cell_threshold", .1);
  // Relaxed prediction connectivity (ADR-0005 §14/§16 amendment, stage4-r27):
  // authorize a predicted cell that has its own free ray evidence and an upper
  // bound below the threshold even when it is not BFS-connected to observed
  // free. Stage4 SITL failure cells sit in unknown pockets with no free path,
  // so the connectivity gate authorized nothing.
  n.declare_parameter<bool>("prediction_allow_disconnected_free_evidence", true);
  // Nominal swept envelope for EXPLORE legs (GLOSSARY, stage4-r27): certify the
  // body sweep plus the measured tracking error, without the tracking/sigma
  // admission margin or the reaction/braking stop. HOLD and all non-EXPLORE
  // motion keep the full stop certificate.
  n.declare_parameter<double>("motion_nominal_sweep_margin_m", .05);
  n.declare_parameter<bool>("motion_targeted_initial_scan_enabled", true);
  n.declare_parameter<double>("motion_tracking_soft_trigger_ratio", .60);
  n.declare_parameter<double>("motion_tracking_soft_recover_ratio", .35);
  n.declare_parameter<double>("motion_tracking_recovery_wait_s", 3.);
  n.declare_parameter<double>("motion_tracking_recovery_dwell_s", .3);
  n.declare_parameter<int64_t>("motion_tracking_recovery_min_samples", 3);
  n.declare_parameter<int64_t>("takeoff_tracking_max_recoveries", 2);
  n.declare_parameter<double>("motion_sigma_multiplier", 2.);
  n.declare_parameter<double>("motion_map_margin_m", .05);
  n.declare_parameter<double>("motion_body_radius_m", .35);
  n.declare_parameter<double>("motion_body_z_min_m", 0.);
  n.declare_parameter<double>("motion_body_z_max_m", .5);
  // Airborne/attitude planning envelope; takeoff/ground keeps motion_body_*.
  n.declare_parameter<double>("motion_airborne_body_radius_m", .489);
  n.declare_parameter<double>("motion_airborne_body_z_min_m", -.184);
  n.declare_parameter<double>("motion_airborne_body_z_max_m", .489);
  n.declare_parameter<int64_t>("motion_max_check_voxels", 20000);
  n.declare_parameter<double>("motion_max_velocity_variance_m2ps2", 1.);
  n.declare_parameter<double>("motion_yaw_rate_radps", .2);
  n.declare_parameter<double>("motion_yaw_acceleration_radps2", .3);
  n.declare_parameter<double>("motion_settle_speed_mps", .08);
  n.declare_parameter<double>("motion_settle_dwell_s", .3);
  n.declare_parameter<double>("motion_takeoff_bootstrap_height_m", 0.0);
  n.declare_parameter<double>("motion_takeoff_bootstrap_duration_s", 0.0);
  n.declare_parameter<bool>("takeoff_ground_support_enabled", false);
  n.declare_parameter<std::string>("px4_timestamp_domain", "system");
  n.declare_parameter<double>("takeoff_ground_plane_z_m", 0.0);
  n.declare_parameter<double>("takeoff_ground_plane_error_m", .01);
  n.declare_parameter<std::vector<double>>("takeoff_ground_contact_points_flu", std::vector<double>{});
  n.declare_parameter<int64_t>("takeoff_ground_model_revision", 0);
  n.declare_parameter<double>("takeoff_ground_land_max_age_s", 2.0);
  n.declare_parameter<double>("takeoff_ground_transition_timeout_s", 12.0);
  n.declare_parameter<double>("takeoff_ground_max_rise_m", .75);
  // Explicit opt-in; hardware retains its calibrated strict/default policy.
  n.declare_parameter<bool>("takeoff_response_sync_enabled", false);
  n.declare_parameter<bool>("takeoff_transition_budget_enabled", false);
  n.declare_parameter<std::string>("sitl_controller_profile_id", "");
  n.declare_parameter<double>("takeoff_transition_hard_limit_s", 35.);
  n.declare_parameter<double>("takeoff_response_probe_height_m", .20);
  n.declare_parameter<double>("takeoff_response_clearance_m", .05);
  n.declare_parameter<double>("takeoff_response_dwell_s", .3);
  n.declare_parameter<int64_t>("takeoff_response_min_samples", 3);
  n.declare_parameter<double>("takeoff_handoff_min_rise_m", .25);
  n.declare_parameter<double>("takeoff_handoff_step_m", .05);
  n.declare_parameter<double>("takeoff_transition_planning_budget_s", .3);
  n.declare_parameter<double>("motion_input_timeout_s", .3);
  n.declare_parameter<double>("motion_landing_reserve_s", 10.);
  n.declare_parameter<double>("offboard_warmup_min_s", 2.);
  n.declare_parameter<int64_t>("initial_scan_max_moves", 4);
  n.declare_parameter<double>("initial_scan_descent_m", .5);
  n.declare_parameter<bool>("motion_attitude_scan_enabled", false);
  // SITL scan validation only: start the attitude sweep even when the first
  // leg is authorized, so the swing scan is exercised in the powerplant
  // scenario. Never enabled outside the scan-check profile.
  n.declare_parameter<bool>("initial_scan_force_attitude_sweep", false);
  n.declare_parameter<double>("motion_attitude_scan_kp_xy", 1.6);
  n.declare_parameter<double>("motion_attitude_scan_kd_xy", 1.2);
  n.declare_parameter<double>("motion_attitude_scan_kp_z", 2.0);
  n.declare_parameter<double>("motion_attitude_scan_kd_z", 1.4);
  n.declare_parameter<double>("motion_attitude_scan_hover_thrust", .5);
  n.declare_parameter<double>("motion_attitude_scan_max_tilt_rad", 1.0471975511965976);
  n.declare_parameter<double>("motion_attitude_scan_dwell_s", 1.5);
  n.declare_parameter<double>("motion_attitude_scan_step_deg", 10.0);
  n.declare_parameter<double>("motion_attitude_scan_max_deg", 60.0);
  // Fraction of the motion tracking position/velocity tolerance at which the
  // control thread ends the attitude scan and returns to the position loop;
  // 0 disables attitude commands entirely.
  n.declare_parameter<double>("motion_attitude_scan_abort_fraction", 0.5);
  // Vertical half FOV credited when choosing a failed cell beyond the tilt
  // envelope; 0 keeps the original "cell must be inside the tilt" rule.
  n.declare_parameter<double>("motion_attitude_scan_view_half_fov_deg", 0.0);
  // Fore-aft swing scan (GLOSSARY): replaces the static attitude offset with a
  // bounded horizontal position oscillation whose acceleration produces the
  // tilt, covered by one certified stop envelope. Off by default until the
  // SITL scan-check profile has validated it; the static offset alone cannot
  // stay inside the tracking certificate (stage4-r4).
  n.declare_parameter<bool>("motion_swing_scan_enabled", false);
  // Swing period and duration; the duration must be a whole number of half
  // periods (3.0 s at a 2.0 s period is 1.5 oscillations) so the reference,
  // velocity and acceleration are zero at both ends.
  n.declare_parameter<double>("motion_swing_scan_period_s", 2.0);
  n.declare_parameter<double>("motion_swing_scan_duration_s", 3.0);
  // Certified amplitude bound. The tilt is a = A*omega^2 = g*tan(tilt), so the
  // bound caps the reachable tilt: 0.75 m covers ~40 deg single-sided
  // (A = g*tan40/(omega^2+2*pi^2/d^2) ~= 0.682 m at period 2 s, duration 3 s).
  n.declare_parameter<double>("motion_swing_scan_max_amplitude_m", 0.75);
  // The swing's own tracking bounds (GLOSSARY: swing envelope). The tilt is
  // the reference acceleration g*tan(tilt); the PX4 position controller lags
  // it by ~0.24 s, so the velocity error scales as g*tan(tilt)*lag: ~2.0 m/s
  // and ~0.7 m at 40 deg. These bounds cover that with margin.
  n.declare_parameter<double>("motion_swing_scan_position_tolerance_m", 1.0);
  n.declare_parameter<double>("motion_swing_scan_velocity_tolerance_mps", 2.5);
  n.declare_parameter<double>("initial_scan_move_length_m", .3);
  n.declare_parameter<double>("initial_scan_move_wait_s", 4.);
  n.declare_parameter<bool>("explore_topology_enabled", true);
  n.declare_parameter<double>("topology_core_extra_clearance_m", .5);
  n.declare_parameter<double>("topology_switch_hysteresis", .1);
  n.declare_parameter<double>("inspection_sync_tolerance_s", .05);
  n.declare_parameter<double>("inspection_max_observation_age_s", 2.);
  n.declare_parameter<int64_t>("inspection_cache_max_bytes", 100663296);
  n.declare_parameter<double>("inspection_coverage_threshold", .9);
  n.declare_parameter<double>("inspection_surfel_resolution_m", .1);
  n.declare_parameter<int64_t>("inspection_max_view_attempts", 3);
  n.declare_parameter<int64_t>("inspection_min_roi_pixels", 1024);
  n.declare_parameter<double>("inspection_min_laplacian_variance", 40.);
  n.declare_parameter<double>("inspection_max_exposure_fraction", .25);
  n.declare_parameter<double>("inspection_min_depth_support_fraction", .2);
  n.declare_parameter<double>("inspection_capture_timeout_s", 2.);
  n.declare_parameter<double>("inspection_min_modeled_area_m2", .02);
  n.declare_parameter<int64_t>("inspection_max_viewpoints", 32);
  n.declare_parameter<double>("topology_rebuild_interval_s", 2.);
  n.declare_parameter<std::string>("yolo_source_image_topic",
                                   "/powerplant/perception/yolo_source_image");
  n.declare_parameter<std::string>("rgb_camera_info_topic",
                                   "/camera/camera_info");
  n.declare_parameter<std::vector<double>>("rgb_camera_translation_flu",
                                           {0.12, -0.03, 0.24});
  n.declare_parameter<std::vector<double>>("rgb_camera_rotation_rpy_rad",
                                           {0., 0., 0.});
  n.declare_parameter<std::string>("localized_odom_topic",
                                   "/powerplant/localization/odom");
  n.declare_parameter<std::string>("occupancy_grid_topic",
                                   "/powerplant/map/occupancy_grid");
  n.declare_parameter<std::string>("map_fusion_status_topic",
                                   "/powerplant/map/fusion_status");
  n.declare_parameter<std::string>("observed_voxels_topic",
                                   "/powerplant/map/observed_voxels");
  n.declare_parameter<std::string>("ray_evidence_topic",
                                   "/powerplant/map/ray_evidence");
  n.declare_parameter<std::string>("planned_path_topic",
                                   "/powerplant/control/planned_path");
  n.declare_parameter<std::string>("yolo_detections_topic",
                                   "/powerplant/perception/yolo_detections");
  n.declare_parameter<std::string>("target_position_topic",
                                   "/powerplant/perception/target_position");
  n.declare_parameter<std::string>("inspection_event_topic",
                                   "/powerplant/control/inspection_events");
  n.declare_parameter<std::string>("depth_image_topic", "/depth_camera");
  n.declare_parameter<std::string>("laser_scan_topic", "/mapping_lidar");
  n.declare_parameter<std::string>("depth_camera_info_topic",
                                   "/depth_camera/camera_info");
  n.declare_parameter<std::string>("rgb_image_topic", "/camera");
  n.declare_parameter<std::string>("vehicle_status_topic",
                                   "/fmu/out/vehicle_status");
  n.declare_parameter<std::string>("vehicle_land_detected_topic",
                                   "/fmu/out/vehicle_land_detected");
  n.declare_parameter<std::string>("localization_status_topic",
                                   "/powerplant/localization/status");
  n.declare_parameter<std::string>("battery_status_topic",
                                   "/fmu/out/battery_status");
  n.declare_parameter<std::string>("failsafe_flags_topic",
                                   "/fmu/out/failsafe_flags");
  n.declare_parameter<std::string>("vehicle_command_ack_topic",
                                   "/fmu/out/vehicle_command_ack");
  n.declare_parameter<std::string>("offboard_control_mode_topic",
                                   "/fmu/in/offboard_control_mode");
  n.declare_parameter<std::string>("trajectory_setpoint_topic",
                                   "/fmu/in/trajectory_setpoint");
  n.declare_parameter<std::string>("attitude_setpoint_topic",
                                   "/fmu/in/vehicle_attitude_setpoint");
  n.declare_parameter<std::string>("vehicle_command_topic",
                                   "/fmu/in/vehicle_command");
  n.declare_parameter<std::string>("mission_status_topic",
                                   "/powerplant/control/mission_status");
  n.declare_parameter<std::string>("map_frame", "map");
  n.declare_parameter<std::string>("base_frame", "base_link");
  n.declare_parameter<bool>("auto_start", false);
  n.declare_parameter<bool>("arm_on_start", true);
  n.declare_parameter<double>("command_retry_interval_s", 1.0);
  n.declare_parameter<int64_t>("offboard_warmup_setpoints", 20);
  n.declare_parameter<bool>("require_localization_for_start", true);
  n.declare_parameter<double>("max_localization_age_s", 0.5);
  n.declare_parameter<double>("max_future_stamp_skew_s", 0.1);
  n.declare_parameter<double>("max_vehicle_status_age_s", 1.0);
  n.declare_parameter<double>("max_land_detection_age_s", 1.0);
  n.declare_parameter<double>("max_start_yaw_variance_rad2", 0.5);
  n.declare_parameter<double>("max_start_position_variance_m2", 4.0);
  n.declare_parameter<double>("max_start_height_variance_m2", 4.0);
  n.declare_parameter<bool>("require_preflight_checks", true);
  n.declare_parameter<bool>("require_accepts_offboard_setpoints", false);
  n.declare_parameter<double>("takeoff_height_m", 5.0);
  n.declare_parameter<bool>("takeoff_region_confirmed", false);
  n.declare_parameter<double>("takeoff_region_radius_m", 1.0);
  n.declare_parameter<double>("takeoff_region_height_m", 0.0);
  n.declare_parameter<double>("initial_scan_hover_s", 2.0);
  n.declare_parameter<int64_t>("initial_scan_yaw_steps", 12);
  n.declare_parameter<int64_t>("initial_scan_coverage_bins", 72);
  n.declare_parameter<double>("initial_scan_required_coverage_fraction", 0.9);
  n.declare_parameter<double>("initial_scan_min_valid_depth_fraction", 0.2);
  n.declare_parameter<double>("initial_scan_min_free_path_m", 0.75);
  n.declare_parameter<double>("initial_scan_heading_timeout_s", 3.0);
  n.declare_parameter<double>("initial_scan_yaw_rate_radps", 0.2);
  n.declare_parameter<double>("initial_scan_yaw_dwell_s", 0.3);
  n.declare_parameter<double>("initial_scan_yaw_tolerance_rad", 0.12);
  // Maximum body tilt the navigation tolerates before declaring it unhealthy
  // (motion_state().healthy). The fore-aft swing scan reaches its design tilt,
  // so the practical scan cap (40 deg) must fit under this gate (stage4-r16:
  // a 30 deg swing faulted at 20 deg, exactly this 0.35 rad gate).
  n.declare_parameter<double>("initial_scan_max_tilt_rad", 0.7);
  // Maximum body tilt for the ground-contact takeoff/landing support cone. The
  // takeoff and landing are level, so this stays at the original 20 deg bound
  // while initial_scan_max_tilt_rad covers the airborne swing scan (40 deg).
  // Raising the support cone to 40 deg would let the camera/rotors sweep below
  // the landing gear (support-first contact is unproven).
  n.declare_parameter<double>("takeoff_ground_max_tilt_rad", 0.35);
  n.declare_parameter<double>("initial_scan_max_tilt_variance_rad2", 0.5);
  n.declare_parameter<double>("initial_scan_max_speed_mps", 0.35);
  n.declare_parameter<double>("initial_scan_max_hover_yaw_rate_radps", 0.12);
  n.declare_parameter<double>("initial_scan_max_position_error_m", 0.5);
  n.declare_parameter<double>("initial_scan_max_horizontal_setpoint_speed_mps",
                              0.3);
  n.declare_parameter<double>("initial_scan_max_sensor_age_s", 2.0);
  n.declare_parameter<int64_t>("initial_scan_min_valid_lidar_ranges", 10);
  n.declare_parameter<int64_t>("initial_scan_min_known_grid_cells", 10);
  n.declare_parameter<double>("initial_scan_timeout_s", 90.0);
  n.declare_parameter<double>("return_home_height_m", 5.0);
  n.declare_parameter<double>("target_acceptance_m", 0.45);
  n.declare_parameter<double>("yaw_acceptance_rad", 0.25);
  n.declare_parameter<double>("cruise_yaw_enu_rad", 0.0);
  n.declare_parameter<double>("max_horizontal_setpoint_speed_mps", 2.0);
  n.declare_parameter<double>("max_vertical_setpoint_speed_mps", 0.8);
  n.declare_parameter<double>("max_yaw_rate_radps", 0.6);
  n.declare_parameter<bool>("avoidance_startup_gate_enabled", true);
  n.declare_parameter<double>("avoidance_startup_min_height_m", 2.0);
  n.declare_parameter<double>("avoidance_startup_max_tilt_rad", 0.35);
  n.declare_parameter<double>("replan_interval_s", 2.0);
  n.declare_parameter<bool>("safety_stop_enabled", true);
  n.declare_parameter<double>("safety_stop_distance_m", 1.2);
  n.declare_parameter<double>("safety_stop_width_m", 0.5);
  n.declare_parameter<bool>("safety_stop_treat_unknown_as_blocked", false);
  n.declare_parameter<std::string>("target_class_name", "gas_cylinders");
  n.declare_parameter<double>("min_target_confidence", 0.35);
  n.declare_parameter<double>("target_memory_s", 8.0);
  n.declare_parameter<bool>("lock_target_after_acquisition", true);
  n.declare_parameter<double>("explore_max_duration_s", 300.0);
  n.declare_parameter<double>("explore_task_duration_s", 0.0);
  n.declare_parameter<double>("explore_min_replan_interval_s", 1.0);
  n.declare_parameter<double>("explore_max_map_age_s", 6.0);
  n.declare_parameter<double>("explore_min_x_m", -24.0);
  n.declare_parameter<double>("explore_max_x_m", 34.0);
  n.declare_parameter<double>("explore_min_y_m", -9.0);
  n.declare_parameter<double>("explore_max_y_m", 49.0);
  n.declare_parameter<double>("explore_min_z_m", 3.5);
  n.declare_parameter<double>("explore_max_z_m", 7.0);
  n.declare_parameter<double>("roi_access_max_duration_s", 60.0);
  n.declare_parameter<double>("roi_access_margin_m", 10.0);
  n.declare_parameter<double>("roi_access_revisit_penalty_s", 5.0);
  n.declare_parameter<double>("explore_min_return_margin_s", 0.0);
  // Enter ROI_ACCESS proactively when the ROI unknown count has not fallen
  // for this long; the old behaviour only entered Access after a planner
  // failure, which local frontier plans can avoid indefinitely.
  n.declare_parameter<double>("roi_access_stall_s", 30.0);
  n.declare_parameter<int>("roi_bottleneck_max_attempts", 3);
  n.declare_parameter<double>("roi_bottleneck_target_radius_m", 1.0);
  n.declare_parameter<double>("explore_clearance_radius_m", 0.35);
  n.declare_parameter<double>("explore_max_search_radius_m", 10.0);
  n.declare_parameter<double>("explore_sensor_range_m", 8.0);
  n.declare_parameter<double>("explore_local_path_length_m", 2.0);
  n.declare_parameter<bool>("explore_rolling_continuation_enabled", false);
  // stage4-r83 A/B: rank EXPLORE outbound candidates with the same nominal
  // swept envelope the executor proves for tracking legs. Default off keeps
  // the strict stop envelope for ranking. Applies after the initial scan
  // (R84: nominal initial-scan ranking selected undepartable first legs); the
  // initial scan keeps its strict ranking and departure proofs.
  n.declare_parameter<bool>("explore_nominal_outbound_ranking_enabled", false);
  n.declare_parameter<double>("explore_viewpoint_dwell_s", 0.4);
  n.declare_parameter<double>("explore_view_yaw_rate_radps", 0.6);
  n.declare_parameter<bool>("explore_require_camera_info", true);
  n.declare_parameter<int64_t>("explore_max_candidates", 96);
  n.declare_parameter<int64_t>("explore_max_frontier_targets", 400);
  n.declare_parameter<int64_t>("explore_yaw_bins", 12);
  n.declare_parameter<double>("explore_candidate_spacing_m", 0.75);
  n.declare_parameter<double>("explore_min_goal_distance_m", 0.75);
  n.declare_parameter<double>("explore_information_weight", 3.0);
  n.declare_parameter<double>("explore_surface_weight", 2.0);
  n.declare_parameter<double>("explore_travel_time_weight", 0.12);
  n.declare_parameter<double>("explore_clearance_weight", 0.5);
  n.declare_parameter<double>("explore_localization_weight", 0.5);
  n.declare_parameter<double>("explore_reserve_weight", 0.5);
  n.declare_parameter<double>("explore_cruise_speed_mps", 1.0);
  n.declare_parameter<double>("explore_return_speed_mps", 1.0);
  n.declare_parameter<double>("explore_return_reserve_s", 30.0);
  n.declare_parameter<double>("explore_max_position_variance_m2", 1.0);
  n.declare_parameter<double>("explore_localization_variance_growth_m2_per_m",
                              0.01);
  n.declare_parameter<double>("explore_min_battery_fraction", 0.2);
  n.declare_parameter<double>("explore_battery_max_age_s", 3.0);
  n.declare_parameter<double>("target_standoff_m", 2.2);
  n.declare_parameter<double>("inspection_altitude_m", 5.0);
  n.declare_parameter<int64_t>("inspection_orbit_points", 4);
  n.declare_parameter<int64_t>("inspection_required_photos", 4);
  n.declare_parameter<std::string>("inspection_photo_dir",
                                   "/home/pawn/px4_ros_ws/inspection_photos");
  n.declare_parameter<bool>("require_image_for_photo", true);
  n.declare_parameter<double>("max_photo_age_s", 1.0);
  n.declare_parameter<double>("camera_fx", 430.0);
  n.declare_parameter<double>("camera_fy", 430.0);
  n.declare_parameter<double>("camera_cx", 320.0);
  n.declare_parameter<double>("camera_cy", 240.0);
  n.declare_parameter<std::vector<double>>("camera_rotation_rpy_rad",
                                           {0., 0., 0.});
  n.declare_parameter<std::vector<double>>("camera_translation_flu",
                                           {0.12, -0.03, 0.24});
  n.declare_parameter<double>("bbox_depth_sample_fraction", 0.45);
  n.declare_parameter<double>("min_detection_depth_m", 0.25);
  n.declare_parameter<double>("max_detection_depth_m", 18.0);
  n.declare_parameter<double>("max_depth_age_s", 1.0);
  n.declare_parameter<double>("land_complete_height_m", 0.25);
  n.declare_parameter<double>("land_complete_timeout_s", 20.0);
  n.declare_parameter<double>("landing_confirm_dwell_s", 1.0);
  // A short verified stop at the return target before the landing command, so
  // the stop itself is observable evidence rather than a single transition tick.
  n.declare_parameter<double>("return_stop_dwell_s", 0.5);
  // Return decision hold (GLOSSARY): a non-emergency return trigger first holds
  // a strict stop this long and re-checks health before deciding; 0 disables.
  n.declare_parameter<double>("return_decision_hold_s", 3.0);
  // Return global deadline (GLOSSARY): once RETURN starts, braking, retreats
  // and replanned legs must all fit inside this flight-time budget. It is set
  // once and never extended, so a churning return cannot outlast it.
  n.declare_parameter<double>("return_deadline_s", 240.0);
}
} // namespace powerplant
