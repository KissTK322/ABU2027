-- br_localize_3d_senior_sim_obs_odom.lua: br_localize_3d_senior_sim_odom.lua as an observer (pose_source:=observe)
include "br_localize_3d_senior_sim_odom.lua"

options.published_frame = "base_link"

return options
