-- br_localize_3d_senior_sim_obs.lua: br_localize_3d_senior_sim.lua as an observer (br_drive_gz pose_source:=observe)
-- Same idea as br_localize_3d_sim_obs.lua: the pose is published for base_link on /tf_carto
include "br_localize_3d_senior_sim.lua"

options.published_frame = "base_link"

return options
