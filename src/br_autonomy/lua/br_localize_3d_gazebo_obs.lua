-- br_localize_3d_gazebo_obs.lua: br_localize_3d_gazebo.lua as an observer (pose_source:=observe)
include "br_localize_3d_gazebo.lua"

options.published_frame = "base_link"

return options
