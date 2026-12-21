-- br_localize_3d_sim_obs_noodom.lua: br_localize_3d_sim_obs.lua without odometry (pose_source:=observe, odom_source:=none, lua:=ours)
include "br_localize_3d_sim_obs.lua"

options.use_odometry = false

return options
