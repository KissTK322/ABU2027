-- Localization on a frozen map, made from the seniors' mapping Lua (wlr722z_aggressive_mapping.lua) and tuned
-- offline on the real bag lift1 (no odometry): min_score 0.48, scan matcher rotation_weight 50 -> 10.
-- Frames as on the real robot (laser_imu, base_link). Provisional: see docs/localization_howto.md section 12.
-- Pure localization against the frozen lift1_A map; replay/test with the same bag.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
	map_builder = MAP_BUILDER,
	trajectory_builder = TRAJECTORY_BUILDER,
	map_frame = "map",
	tracking_frame = "laser_imu",
	published_frame = "base_link",
	odom_frame = "odom",
	provide_odom_frame = false,
	publish_frame_projected_to_2d = false,
	use_pose_extrapolator = true,
	use_odometry = false,
	use_nav_sat = false,
	use_landmarks = false,
	num_laser_scans = 0,
	num_multi_echo_laser_scans = 0,
	num_subdivisions_per_laser_scan = 1,
	num_point_clouds = 1,
	lookup_transform_timeout_sec = 0.1,
	submap_publish_period_sec = 0.5,
	pose_publish_period_sec = 2e-2,
	trajectory_publish_period_sec = 0.1,
	publish_tracked_pose = true,
	rangefinder_sampling_ratio = 1.0,
	odometry_sampling_ratio = 1.0,
	fixed_frame_pose_sampling_ratio = 1.0,
	imu_sampling_ratio = 1.0,
	landmarks_sampling_ratio = 1.0,
}

MAP_BUILDER.use_trajectory_builder_3d = true
MAP_BUILDER.num_background_threads = 2
TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 1
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 50
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 1.0
TRAJECTORY_BUILDER_3D.min_range = 1.0
TRAJECTORY_BUILDER_3D.max_range = 35.0
TRAJECTORY_BUILDER_3D.use_online_correlative_scan_matching = false
TRAJECTORY_BUILDER_3D.imu_gravity_time_constant = 15.0
TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false
TRAJECTORY_BUILDER_3D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 15.0
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 1
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 5.0
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 10.0
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 50
TRAJECTORY_BUILDER_3D.motion_filter.max_distance_meters = 0.5
TRAJECTORY_BUILDER_3D.motion_filter.max_angle_radians = math.rad(5)
TRAJECTORY_BUILDER_3D.motion_filter.max_time_seconds = 5.0

TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }
POSE_GRAPH.optimize_every_n_nodes = 10
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1.1e3
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 5e1
POSE_GRAPH.constraint_builder.sampling_ratio = 0.1
POSE_GRAPH.constraint_builder.min_score = 0.48
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.50
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 5.0
POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.ceres_solver_options.max_num_iterations = 50
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 100
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2
POSE_GRAPH.optimization_problem.acceleration_weight = 5e-3
POSE_GRAPH.optimization_problem.rotation_weight = 1.6e-5
POSE_GRAPH.global_constraint_search_after_n_seconds = 10
POSE_GRAPH.log_residual_histograms = false
POSE_GRAPH.constraint_builder.log_matches = false
POSE_GRAPH.optimization_problem.log_solver_summary = false

return options
