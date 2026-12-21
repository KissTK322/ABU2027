-- br_map_3d_sim.lua: Cartographer 3D mapping of the Gazebo field (br_map_gz.launch.xml)
-- Values of wlr722z_mapping.lua (E12) with the sim frames and a lighter solver for the VM
-- Frames: imu_link is at base_link, the gz odometry (odom -> base_link) is used as wheel odometry for the map
-- The map frame starts at the start_B pose (identity there), the sim puts the field map frame on it with a static transform (map -> cmap)

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "base_link",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = false,
  use_pose_extrapolator = true,
  use_odometry = true,       -- the gz odometry (truth) helps the mapping only, the localization runs on lidar and IMU
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 0,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.5,
  pose_publish_period_sec = 2e-2,
  publish_tracked_pose = true,
  trajectory_publish_period_sec = 0.1,
  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_3d = true
MAP_BUILDER.num_background_threads = 2

TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 1
-- 5 Hz scans (WLR-722Z, 9600 points): 15 scans are about 3 s of a submap
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 15
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 0.2
TRAJECTORY_BUILDER_3D.min_range = 0.3
-- 15 m: far points of the sparse sim field are noise, no far junk cells
TRAJECTORY_BUILDER_3D.max_range = 15.0

TRAJECTORY_BUILDER_3D.use_online_correlative_scan_matching = false

TRAJECTORY_BUILDER_3D.imu_gravity_time_constant = 10.0
TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = true
TRAJECTORY_BUILDER_3D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 5.0
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_translation_weight = 1e1
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_rotation_weight = 5e1
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.imu_acceleration_weight = 5e0
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.imu_rotation_weight = 3e0

TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 2
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 1e0
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 2e0
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 50

TRAJECTORY_BUILDER_3D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_3D.motion_filter.max_angle_radians = math.rad(5)
TRAJECTORY_BUILDER_3D.motion_filter.max_time_seconds = 5.0


POSE_GRAPH.optimize_every_n_nodes = 10
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1.1e3
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.55
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 5.0
POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.ceres_solver_options.max_num_iterations = 50
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 50
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2
POSE_GRAPH.optimization_problem.acceleration_weight = 1e-2
POSE_GRAPH.optimization_problem.rotation_weight = 1.6e-3
POSE_GRAPH.global_constraint_search_after_n_seconds = 3

POSE_GRAPH.log_residual_histograms = false
POSE_GRAPH.constraint_builder.log_matches = false
POSE_GRAPH.optimization_problem.log_solver_summary = false

return options
