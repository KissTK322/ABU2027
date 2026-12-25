-- br_localize_3d_gazebo_obs_noodom.lua: br_localize_3d_gazebo_noodom.lua as an observer
include "br_localize_3d_gazebo_noodom.lua"

options.published_frame = "base_link"

return options
