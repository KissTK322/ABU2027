-- br_localize_3d_sim_noodom.lua: br_localize_3d_sim.lua without odometry (br_drive_gz odom_source:=none, lua:=ours)
-- Lidar and IMU only, the odometry weights of the included file do not matter then
include "br_localize_3d_sim.lua"

options.use_odometry = false

return options
