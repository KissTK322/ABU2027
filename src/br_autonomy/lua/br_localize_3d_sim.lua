-- br_localize_3d_sim.lua: br_localize_3d.lua with the Gazebo frames (br_drive_gz pose_source:=cartographer)
-- gz gives odom -> base_link and the IMU is imu_link at base_link, Cartographer gives map -> odom
include "br_localize_3d.lua"

options.tracking_frame = "imu_link"
options.published_frame = "odom"

return options
