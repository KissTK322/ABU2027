-- br_localize_3d_sim.lua: br_localize_3d.lua with the Gazebo frames (br_drive_gz pose_source:=cartographer)
-- gz gives odom -> base_link and the IMU is imu_link at base_link, Cartographer gives cmap -> odom
-- The sim map starts at the start_B pose: a static transform puts the field frame map on cmap, see br_drive_gz.launch.xml
include "br_localize_3d.lua"

options.map_frame = "cmap"
options.tracking_frame = "imu_link"
options.published_frame = "odom"
-- The sim IMU is 50 Hz, use all of it
options.imu_sampling_ratio = 1.0
-- Constant velocity extrapolator: the start pose comes from /start_trajectory, no initial_poses needed here
-- Tested against the IMU based one on the recorded sim run: the z on L1 stays in the tier band
TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false

return options
