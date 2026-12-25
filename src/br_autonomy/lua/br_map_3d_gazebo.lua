-- br_map_3d_gazebo.lua: br_map_3d_sim.lua for the Gazebo Classic field (br_map_gazebo.launch.xml)
-- The odometry is the true pose here (map_odom /odom), so the map only follows it: no loop closing and
-- high scan matcher weights. Error of the map about 0.01 m. With loop closing it was 0.10 m, and with the
-- weights of br_map_3d_sim.lua it ran away on L1. Do not use this file with a real wheel odometry

include "br_map_3d_sim.lua"

TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false
-- The acceleration of the robot looks like a tilt, with 5 s here the map was 0.2 m too high on L1
TRAJECTORY_BUILDER_3D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 200.
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 1e4
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 4e5

POSE_GRAPH.optimize_every_n_nodes = 0
POSE_GRAPH.constraint_builder.sampling_ratio = 0.
POSE_GRAPH.optimization_problem.rotation_weight = 3e2

return options
