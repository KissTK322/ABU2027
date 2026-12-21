-- br_localize_3d_sim.lua: br_localize_3d.lua with the Gazebo frames (br_drive_gz pose_source:=cartographer)
-- gz gives odom -> base_link and the IMU is imu_link at base_link, Cartographer gives cmap -> odom
-- The sim map starts at the start_B pose: a static transform puts the field frame map on cmap, see br_drive_gz.launch.xml
include "br_localize_3d.lua"

options.map_frame = "cmap"
options.tracking_frame = "imu_link"
options.published_frame = "odom"
-- The sim IMU is 200 Hz like the WLR-722Z (br_gz_imu), use all of it (the real robot uses 0.5 = 100 Hz of it, br_localize_3d.lua)
options.imu_sampling_ratio = 1.0
-- 5 Hz scans (WLR-722Z): 30 scans are about 6 s of a submap, same as br_localize_3d.lua at 10 Hz
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 30
-- Constant velocity extrapolator: the start pose comes from /start_trajectory, no initial_poses needed here
-- Tested against the IMU based one on the recorded sim run: the z on L1 stays in the tier band
TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false

-- RAM: no global localization search. The start pose is given to /start_trajectory, so the search over
-- whole frozen submaps is not needed, and it allocated 4 GB in one block (cartographer_node reached
-- 2.5 GB and was killed by the memory cap within seconds of the first motion). Now about 650 MB flat.
POSE_GRAPH.global_sampling_ratio = 0
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e6

-- Wheel odometry (/odom_wheel of br_gz_mecanum: slip and yaw drift, planar, no gz truth)
options.use_odometry = true
options.odometry_sampling_ratio = 1.0
-- Few lidar points on L1 (upright, no ceiling in the sim): follow the odometry prior, lidar and map correct it
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 1e1
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 4e2   -- yaw comes from the IMU gyro
-- Planar wheel odometry has no z and no roll / pitch: a weak constraint in the backend
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e1
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e1

return options
