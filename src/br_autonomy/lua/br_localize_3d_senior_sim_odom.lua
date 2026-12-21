-- br_localize_3d_senior_sim_odom.lua: br_localize_3d_senior_sim.lua with odometry on (br_drive_gz odom_source not none, lua:=senior)
-- The seniors have no odometry in their file. Only the switch and the backend odometry weights of
-- br_localize_3d_sim.lua are added here, the front end weights stay theirs
include "br_localize_3d_senior_sim.lua"

options.use_odometry = true
options.odometry_sampling_ratio = 1.0
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e1
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e1

return options
