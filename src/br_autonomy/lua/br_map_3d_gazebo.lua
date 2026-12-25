-- br_map_3d_gazebo.lua: br_map_3d_sim.lua for the Gazebo Classic field (br_map_gazebo.launch.xml)
-- The odometry is the true pose here (map_odom /odom), so the map stays near it: 2 to 4 cm error.
-- With the low scan matcher weights of br_map_3d_sim.lua the map ran away on L1, where the
-- lidar sees only about 66 points per scan. Do not use this file with a real wheel odometry

include "br_map_3d_sim.lua"

TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 1e3
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 4e4

-- The odometry weights of the backend are not here: Cartographer 3D reads them only with fix_z_in_3d
POSE_GRAPH.optimization_problem.rotation_weight = 3e2
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1e1
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e1

return options
