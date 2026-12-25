-- br_localize_3d_gazebo_noodom.lua: Gazebo Classic without odometry (odom_source:=none)
-- The weights of br_localize_3d_gazebo.lua trust the odometry, without it the pose
-- runs away (1 m), so this is br_localize_3d_sim_noodom.lua
include "br_localize_3d_sim_noodom.lua"

return options
