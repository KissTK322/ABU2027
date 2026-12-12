# 3D localization how-to (T14a, design D5)

Files: `br_autonomy/lua/br_localize_3d.lua` (localization), `lua/br_start_blue_A.lua` (Option L example),
`launch/br_localization.launch.xml`. Build notes: `docs/cartographer_build.md`.

## 1. Mapping (once, all tiers, with the mapping Lua `wlr722z_mapping.lua`)
1. Put the lidar head at the BR `base_link` height. Start `carto_mapping.launch.py` WITHOUT the occupancy-grid node.
2. Optional (design D5.2): make the map frame equal the field frame by starting the trajectory with the fork's
   `TRAJECTORY_BUILDER_3D.initial_poses` at the surveyed start pose (needs `use_imu_based = true`; see
   `lua/br_start_blue_A.lua` for the syntax). Otherwise measure `field_T_map` afterwards (T14b).
3. Drive or carry the head over: ground route, ramp and stairs, own L1 half + Transfer Area, all of L2. Revisit places
   so the tiers close loops (boundary walls, pillars).
4. Finish and save (the pbstream must contain a finished, optimised trajectory):
   ```
   ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
   ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/abs/path/map3d.pbstream', include_unfinished_submaps: true}"
   ```
5. Check: `cartographer_pbstream_info map3d.pbstream` shows 1 trajectory; run the tier slices (T14b).

## 2. Run localization
```
ros2 launch br_autonomy br_localization.launch.xml pbstream:=/abs/path/map3d.pbstream
```
Starts `cartographer_node -load_state_filename ... -load_frozen_state=true -start_trajectory_with_default_topics=false`
and no trajectory. Topics: `imu`, `cloud` (remap with `imu_topic:=`, `points_topic:=`). The node publishes
`map -> base_link` in full 3D (`publish_frame_projected_to_2d=false`).

## 3. Initial pose (pick ONE per trajectory, never both)
- **Option S (default)**: `br_autonomy` `localization.mode: cartographer` calls `/start_trajectory` with
  `configuration_basename=br_localize_3d.lua`, `use_initial_pose=true`, the zone pose with z, `relative_to_trajectory_id=0`.
  Retries: `/finish_trajectory(id)` then a new `/start_trajectory`. Manual test:
  ```
  ros2 service call /start_trajectory cartographer_ros_msgs/srv/StartTrajectory \
   "{configuration_directory: '<share>/br_autonomy/lua', configuration_basename: 'br_localize_3d.lua',
     use_initial_pose: true, initial_pose: {position: {x: 5.15, y: -5.15, z: 0.30}, orientation: {z: 0.7071, w: 0.7071}},
     relative_to_trajectory_id: 0}"
  ```
  Status code 0 = OK (code 3 INVALID_ARGUMENT if the quaternion is not normalised; 5/9 if trajectory 0 is not frozen/loaded).
- **Option L (fork Lua)**: `launch ... configuration_basename:=br_start_blue_A.lua start_trajectory:=true` (bench only; one Lua per
  start pose, `use_initial_pose=false`). Needs `use_imu_based=true`, uses only `initial_poses[1]` (time ignored, rotation =
  roll,pitch,yaw), must NOT be combined with `use_initial_pose=true`.

Place the robot on the zone within about 5 cm and 5 deg before starting.

## 4. Checks on the robot (T18)
`ros2 run tf2_ros tf2_echo map base_link` is stable and z matches the tier (+ `base_link_height`) after 3 s;
CPU of `cartographer_node` stays under about one core when stationary; no "queue has N items" warnings.

## 5. Notes from the build check
- Real `cartographer_ros_msgs` (ros2 branch, 2.0.9003): `StartTrajectory` has exactly the fields used above; both services answer
  `status.code` (`StatusCode.OK` = 0). `localization_client` was checked against them and builds with them.
- The Lua files were checked with a plain Lua 5.4 interpreter against the fork's default `configuration_files` (all keys exist;
  `pure_localization_trimmer` is optional in the C++). `cartographer_node` is now built (patched fork copy, see `cartographer_build.md`): it starts with `br_localize_3d.lua`, `/start_trajectory` accepts the file (code 0) and `br_localization.launch.xml` runs.
- `rotation = {roll, pitch, yaw}` in `initial_poses` is read by the fork as `RollPitchYaw` (3 values) or a quaternion with x,y,z,w keys.
- The pbstream must be a 3D map. The 2D `abu2027_map.pbstream` of the simulator makes `cartographer_node` abort with `std::out_of_range map::at`
  when loaded with `br_localize_3d.lua`; with a 2D Lua (`R1_localize_sim.lua`) it loads and accepts a trajectory (planar pose only).
- Run with the build of `cartographer_build.md`: `source /opt/ros/jazzy/setup.bash` and the sysroot env (`env_cb.sh`), then the install `setup.bash`.
  `ros2 run cartographer_ros cartographer_node ...` finds the executable (it is in `lib/cartographer_ros`, not on `PATH`).

## 6. Simulation (Gazebo, phase C)
`br_gz` runs this localization on a simulated field, files in `br_autonomy/lua` (`br_map_3d_sim.lua`, `br_localize_3d_sim.lua`) and `br_gz` (README, section Cartographer in the loop).
1. Map: `ros2 launch br_gz br_map_gz.launch.xml` writes `~/br_stack/maps/abu2027_sim_3d.pbstream` (about 8 minutes).
2. Localize and play: `ros2 launch br_gz br_drive_gz.launch.xml pose_source:=cartographer lidar_mode:=3d pose_check:=true` (web profile `carto_gz`).
   The autonomy starts the trajectory with the zone pose relative to the map origin: `localization.origin` = start_B in the field frame (set by the launch). The sim map
   starts at start_B, so the relative pose is the zone pose minus that origin. On the real robot the origin stays 0 (the map starts at the field origin).
3. Lessons that apply to the real robot too: (a) do not feed the whole flat floor to the 3D scan matcher together with a few wall points, it pins xy; (b) points inside the body
   range (self hits) and inf / nan points must be removed before Cartographer; (c) the IMU must not see teleports of the robot; (d) `relative_to_trajectory_id` composes with the
   first node pose of that trajectory, so a map whose first node is not at the identity doubles the start pose.
Measured in the sim: ground mean error 0.07 m after 20 s, ramp top / L1 / L2 not reliable (z off 0.2 to 0.4 m), Cartographer 7 to 12 % of one core, 96 to 137 MB.
