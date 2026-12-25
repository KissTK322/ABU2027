-- br_localize_3d_gazebo.lua: br_localize_3d_sim.lua for Gazebo Classic (br_drive_gazebo lua:=ours)
-- Tuned on recorded drives, see br_gazebo/README.md. Not tested on the real robot
include "br_localize_3d_sim.lua"

-- The sim gyro has no bias, so the gravity can be slow. A real gyro may need less (br_localize_3d.lua has 5 s)
TRAJECTORY_BUILDER_3D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 50.
-- The scan matcher pulls the pose away on this open field, so trust the odometry and the gyro a bit more
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 3e1
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.rotation_weight = 1e3

-- Look at the frozen map more often, but only near the pose
POSE_GRAPH.optimize_every_n_nodes = 5
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1e3
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e3
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 0.6
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.angular_search_window = math.rad(5.)

return options
