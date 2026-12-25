-- br_localize_3d.lua: Cartographer 3D PURE LOCALIZATION on a frozen pbstream (T14a, design D5).
-- Used with:  cartographer_node -load_state_filename <map>.pbstream -load_frozen_state=true
--                              -start_trajectory_with_default_topics=false
-- and a trajectory started via /start_trajectory (br_autonomy localization_client, Option S).
-- Values follow docs/cpu_bottlenecks.md sections 1, 2 and 4. Frames follow wlr722z_mapping.lua.
-- No occupancy grid node is used with this file (3D has no native grid; tier slices are made offline, T14b).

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
  publish_frame_projected_to_2d = false,   -- keep full 3D pose: the tier (z) matters to br_autonomy
  use_pose_extrapolator = true,
  use_odometry = true,     -- wheel odometry keeps the pose on L1 where the upright lidar sees little (sim: 6.4 m -> 0.2 m)
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 0,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,
  lookup_transform_timeout_sec = 0.1,
  -- CPU doc section 2: publishers are O(graph size); the frozen map is big and static.
  submap_publish_period_sec = 1.0,
  pose_publish_period_sec = 0.04,          -- 25 Hz is enough for the 20 Hz tracker
  trajectory_publish_period_sec = 2.0,     -- node markers: nobody needs them fast on the robot
  publish_tracked_pose = false,            -- set true only if something subscribes to /tracked_pose
  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,                -- all of the ~200 Hz IMU (seniors want 200 Hz; a 0.5 run on the real bag gave no result)
  landmarks_sampling_ratio = 1.0,
}

-- CPU doc section 1: backend and local matcher
MAP_BUILDER.use_trajectory_builder_3d = true
MAP_BUILDER.num_background_threads = 3   -- 4-core Pi: leave one core for ROS/driver (OPi5: 4-6)

TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 1
TRAJECTORY_BUILDER_3D.min_range = 0.3
TRAJECTORY_BUILDER_3D.max_range = 20.0                -- = submaps.high_resolution_max_range
TRAJECTORY_BUILDER_3D.voxel_filter_size = 0.2
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 60
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 0.3
TRAJECTORY_BUILDER_3D.use_online_correlative_scan_matching = false
TRAJECTORY_BUILDER_3D.imu_gravity_time_constant = 10.0

-- CPU doc section 4: IMU-based extrapolator is KEPT (needed for the fork's initial_poses, Option L), but shrunk.
TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = true
TRAJECTORY_BUILDER_3D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 5.0
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_queue_duration = 1.0
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.solver_options.max_num_iterations = 5
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_translation_weight = 1e1
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_rotation_weight = 5e1
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.imu_acceleration_weight = 5e0
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.imu_rotation_weight = 3e0

TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 1
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 1e0
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 2e0

TRAJECTORY_BUILDER_3D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_3D.motion_filter.max_angle_radians = math.rad(5)
-- Keep it small: cartographer_node stops when a trajectory with less than 3 nodes is finished
TRAJECTORY_BUILDER_3D.motion_filter.max_time_seconds = 0.5

-- RAM advice (found in the Gazebo sim, see docs/localization_howto.md 6.2, not tested on the robot):
--  * The global search (global_sampling_ratio default 0.003 after global_constraint_search_after_n_seconds)
--    matches a whole frozen submap and allocated 4 GB in one block in the sim. With a known start pose
--    set POSE_GRAPH.global_sampling_ratio = 0 (and a large search time) unless re-localization is needed.
--  * Submap grids with cells far from the submap origin (diverged mapping) grow the loaded map to GBs.
--    Check the map with docs/localization_howto.md 6.2 before use. The Orange Pi 5 Pro RAM size is unknown,
--    measure RSS of cartographer_node with the real map (sim: 130 MB with a clean map, 650 MB with junk).
--  * Few lidar points (upright fan): use_odometry = true with the wheel odometry (or the EKF, params/ekf.yaml),
--    scan matcher translation_weight 10 and rotation_weight 400 (the sim values) keep the pose on L1.
-- Pure localization: keep only the newest local submaps of this trajectory (bounds backend work).
TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }

-- Backend (frozen map + this trajectory)
POSE_GRAPH.optimize_every_n_nodes = 20            -- NOT 1: that would run a global optimisation per node
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2   -- default is 7
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 30
POSE_GRAPH.optimization_problem.acceleration_weight = 1e-2
POSE_GRAPH.optimization_problem.rotation_weight = 1.6e-3
POSE_GRAPH.optimization_problem.log_solver_summary = false
POSE_GRAPH.constraint_builder.sampling_ratio = 0.1
POSE_GRAPH.constraint_builder.max_constraint_distance = 6.0
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.55
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1.1e3
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 2.5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.angular_search_window = math.rad(10.)
POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.ceres_solver_options.max_num_iterations = 50
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e9   -- global search off, it took 4 GB in one call in the sim
POSE_GRAPH.global_sampling_ratio = 0.                       -- lost pose: press retry to send the zone pose again
POSE_GRAPH.log_residual_histograms = false
POSE_GRAPH.constraint_builder.log_matches = false

return options
