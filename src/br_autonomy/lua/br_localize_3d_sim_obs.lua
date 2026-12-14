-- br_localize_3d_sim_obs.lua: br_localize_3d_sim.lua as an observer (br_drive_gz pose_source:=observe)
-- The robot drives on the gz truth, this node only localizes and publishes cmap -> base_link on /tf_carto
-- It cannot read the odom -> base_link TF there, so the pose is published for base_link directly
include "br_localize_3d_sim.lua"

options.published_frame = "base_link"

return options
