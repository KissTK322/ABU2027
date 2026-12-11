-- br_start_blue_A.lua: EXAMPLE of design D5.3 "Option L" (cartographer_e12 fork option `initial_poses`).
--
-- REQUIREMENTS / WARNINGS (read before using):
--  * Needs TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = true (inherited from br_localize_3d.lua and
--    re-asserted below). With use_imu_based = false the fork IGNORES initial_poses silently.
--  * MUST NOT be combined with use_initial_pose = true in the start_trajectory request (the offset would be
--    applied twice). Start with use_initial_pose = false and this file as configuration_basename.
--  * Fork semantics: only initial_poses[1] is used and `time` is ignored (any int). The pose is that of the LOCAL
--    trajectory frame, i.e. it is only right when the trajectory starts at this pose in the map frame with no
--    relative_to_trajectory_id transform.
--  * transform = { translation = {x, y, z}, rotation = {roll, pitch, yaw} } (radians, map frame).
--  * Values below are PLACEHOLDERS: Blue start zone A, base_link height z and yaw = +pi/2 must be surveyed
--    (design D5.2 uses (5.15, -5.15) for start_B; edit to the real Start A pose once measured).
include "br_localize_3d.lua"

TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = true

TRAJECTORY_BUILDER_3D.initial_poses = {
  {
    time = -1,
    transform = {
      translation = { 5.15, -5.15, 0.30 },   -- PLACEHOLDER x, y, z (m)
      rotation = { 0.0, 0.0, math.pi / 2 },  -- roll, pitch, yaw (rad)
    },
  },
}

return options
