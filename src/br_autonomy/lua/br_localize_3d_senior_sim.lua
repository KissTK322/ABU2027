-- br_localize_3d_senior_sim.lua: the seniors' 3D mapping Lua with pure localization on the frozen sim map
-- Source: ~/br_stack/bags_real/lua/lift1_A_senior.lua (the seniors' file, made a clean map from the real
-- lidar + IMU bag lift1, no odometry). Their numbers are kept. Changes are marked with "BR:" below:
--  * frames of the Gazebo sim (like br_localize_3d_sim.lua): map_frame cmap, tracking_frame imu_link, published_frame odom
--  * pure localization on the frozen map (like br_localize_3d.lua): trimmer, backend on, global search off
-- use_odometry stays false here (their setting). br_localize_3d_senior_sim_odom.lua turns it on (odom_source not none).
-- Use: br_drive_gz lua:=senior (the launch file picks this file or the _obs / _odom variant)
include "map_builder.lua"  
include "trajectory_builder.lua"  

options = {
  map_builder = MAP_BUILDER,  
  trajectory_builder = TRAJECTORY_BUILDER,  
  map_frame = "cmap",  -- BR: Cartographer map frame of the sim, map -> cmap is a static transform (br_drive_gz)
  tracking_frame = "imu_link",  -- BR: sim IMU frame (senior: laser_imu)
  published_frame = "odom",  -- BR: gz gives odom -> base_link, Cartographer gives cmap -> odom (senior: base_link)
  odom_frame = "odom",  -- name of the odometer frame
  provide_odom_frame = false,  -- whether to provide the odometer frame
  publish_frame_projected_to_2d = false,  -- whether to publish 2d gesture  
  use_pose_extrapolator = true, -- Benefits from IMU to help predict the pose more frequent
  use_odometry = false,  -- whether use odometry
  use_nav_sat = false,  -- whether use the navigation satellite 
  use_landmarks = false,  -- whether use the landmark
  num_laser_scans = 0,  -- LiDAR number  
  num_multi_echo_laser_scans = 0,  -- number of multi-echo LiDAR  
  num_subdivisions_per_laser_scan = 1,  -- number of subdivisions for each laser scan
  num_point_clouds = 1,  -- Single point cloud source from the WLR-722Z lidar
  lookup_transform_timeout_sec = 0.1,  -- timeout for finding transformations (seconds)  
  submap_publish_period_sec = 0.3,  -- submap release cycle (seconds)
  pose_publish_period_sec = 2e-2,  -- Publish pose (position+orientation) at 50Hz
  publish_tracked_pose = true, -- publish tracked pose (trajectory server)
  trajectory_publish_period_sec = 40e-3,  -- trajectory release period (seconds)
  rangefinder_sampling_ratio = 1.0,  -- rangefinder sampling ratio
  odometry_sampling_ratio = 1.0,  -- odometer sampling rate
  fixed_frame_pose_sampling_ratio = 1.,  -- fixed frame attitude sampling ratio  
  imu_sampling_ratio = 1.0,  -- IMU sampling ratio
  landmarks_sampling_ratio = 1.,  -- landmarks sampling ratio
}
 
MAP_BUILDER.num_background_threads = 2 -- normally 8 threads but using 2 to simulate processing power constraint.
 
MAP_BUILDER.use_trajectory_builder_3d = true  -- use 3D tranjectory builder
TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 1 -- 1 cloud msg per one scan
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 50 -- 50
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 1.0 -- 0.6
TRAJECTORY_BUILDER_3D.min_range = 1.0  -- ignore anything smaller than the robot radius, limiting it to the minimum scan range of the lidar
TRAJECTORY_BUILDER_3D.max_range = 35.0  -- the maximum scanning range of the lidar

TRAJECTORY_BUILDER_3D.use_online_correlative_scan_matching = false  -- Whether to scan for matches using real-time loopback detection
-- TRAJECTORY_BUILDER_3D.real_time_correlative_scan_matcher.linear_search_window = 0.2
-- TRAJECTORY_BUILDER_3D.real_time_correlative_scan_matcher.angular_search_window = math.rad(180.)
-- TRAJECTORY_BUILDER_3D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e4 -- 1e-1
-- TRAJECTORY_BUILDER_3D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1

TRAJECTORY_BUILDER_3D.imu_gravity_time_constant = 15.0 -- gravity observer filtering
TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false -- true
TRAJECTORY_BUILDER_3D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 15.0
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_translation_weight = 1e0 -- 5e5
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.pose_rotation_weight = 1e0 -- 5e5
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.imu_acceleration_weight = 5e-3 -- 5e-2
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.imu_rotation_weight = 5e-3 -- 5e-3
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.solver_options.max_num_iterations = 700
TRAJECTORY_BUILDER_3D.pose_extrapolator.imu_based.solver_options.num_threads = 1  -- 4

TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 1
--TRAJECTORY_BUILDER_3D.ceres_scan_matcher.occupied_space_weight_1  = 8e0 -- seems to affect the elevation changes (more weight, more z worping)
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 5e0 -- 0.9e-1
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 5e1 -- last best 1e-1
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 50

TRAJECTORY_BUILDER_3D.motion_filter.max_distance_meters = 0.5
TRAJECTORY_BUILDER_3D.motion_filter.max_angle_radians = math.rad(5)
TRAJECTORY_BUILDER_3D.motion_filter.max_time_seconds = 5.0

-- TODO - Tune the backend slam, running only the front end somehow produce the better result. The backend slam kind of screw up.

-- BR: the senior line was "POSE_GRAPH.optimize_every_n_nodes = 0" (backend off, fine for mapping).
-- With a frozen map the backend must run, or the pose never follows the map. 20 as in br_localize_3d.lua (NOT 1)
POSE_GRAPH.optimize_every_n_nodes = 20

-- POSE_GRAPH.global_sampling_ratio = 0.05

-- Non-loop closure constraints
-- POSE_GRAPH.matcher_translation_weight = 5e2 -- default 5e2 
-- POSE_GRAPH.matcher_rotation_weight = 5e3 -- default 0.825e8
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1.1e3 -- last good 1.1e3
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 5e1

POSE_GRAPH.constraint_builder.sampling_ratio = 0.1 -- 0.6
--POSE_GRAPH.constraint_builder.max_constraint_distance = 45.0
POSE_GRAPH.constraint_builder.min_score = 0.48  -- 0.52
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.50 -- 0.55

-- POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.branch_and_bound_depth = 16
-- POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.min_low_resolution_score = 0.50
-- POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.min_rotational_score = 0.50
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 5.0 -- 2.5
-- POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_z_search_window = 1.0
-- POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.angular_search_window = math.rad(180.)

POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.ceres_solver_options.max_num_iterations = 50
POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.ceres_solver_options.num_threads = 2
-- POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.occupied_space_weight_0 = 4e0
-- POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.occupied_space_weight_1 = 6e0
-- POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.only_optimize_yaw = true
-- POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.translation_weight = 1
-- POSE_GRAPH.constraint_builder.ceres_scan_matcher_3d.rotation_weight = 2e0

POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 30  -- BR: 500 in the senior file, a short problem needs less (as in br_localize_3d.lua)
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2  -- BR: default is 7
POSE_GRAPH.optimization_problem.acceleration_weight = 5e-3 -- Accelerometer noise causing jump in RPY estimation, turning this down helps a lot.
POSE_GRAPH.optimization_problem.rotation_weight = 1.6e-5 -- Gyro causing Z axis drift because of small introduction of pitch angle. turning this down helps a lot.
-- POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e10
-- BR: global search off (it took 4 GB in one call in the sim, docs/localization_howto.md 6.2), the start pose is given
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e9
POSE_GRAPH.global_sampling_ratio = 0.
-- POSE_GRAPH.max_num_final_iterations = 50

-- Logging
POSE_GRAPH.log_residual_histograms = false
POSE_GRAPH.constraint_builder.log_matches = false
POSE_GRAPH.optimization_problem.log_solver_summary = false  -- BR: no log spam in the sim


-- BR: pure localization, keep only the newest local submaps of this trajectory (as in br_localize_3d.lua)
TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }

return options
