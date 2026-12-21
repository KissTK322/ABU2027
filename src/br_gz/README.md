# br_gz

Gazebo Harmonic (gz sim 8, ROS 2 Jazzy vendor packages) simulation of the ABU Robocon 2027 field with the Builder Robot.
World with the field mesh, the BR visual mesh (or the old box) driven by cmd_vel (holonomic), IMU, camera and a lidar in two modes:
`2d` (LaserScan, like the E12 sim) or `3d` (16 beams, WLR-722Z like, PointCloud2).
Plan: `docs/tasks_gz.md`, `docs/design_gz_drive_carto.md` (phase A viewer and phase B real drive are done, phase C Cartographer not yet).

Build :
```
colcon build --packages-up-to br_gz
```
Run :
```
ros2 launch br_gz br_gz.launch.xml lidar_mode:=2d team:=blue zone:=B gui:=false rviz:=true
```
Launch arguments: `lidar_mode` 2d|3d, `lidar_tilt` (rad, 0 upright, + nose down), `team` blue|red, `zone` A|B|R (start_A, start_B, L1_retry on L1), `gui` (also open the gz GUI, default false),
`env` (field, diamond_hall or diamond_hall_noceil, see Diamond Hall below), `field_pos`, `rviz`, `camera` (true, false = no camera sensor), `footprint_width` (0.60, same as `grid_params.yaml` of br_core), `base_link_height` (0.50), `body_mesh` (true by default; false uses the old box visual), `software_render`
(true), `static_map_odom` (true), `camera_params`, `world`.

Test :
```
colcon test --packages-select br_gz
```
`test/smoke_test.sh 2d|3d` starts the launch file headless (own process group, stopped by group), waits for the bridged topics,
drives 2 s with cmd_vel and checks odom moved > 0.3 m, scan or cloud, imu, image and camera_info, and that the image and
the scan are not empty. It waits until 2000 MB of RAM are free first.

## How it works
- The robot is one rigid body moved by the gz `VelocityControl` system (cmd_vel in the body frame, like planar_move in the E12 sim),
  gravity off, `OdometryPublisher` gives odom -> base_link (in the field frame, because the robot spawns at the start pose).
  `map -> odom` is a static identity transform until a localization is started.
- `base_link` is the lidar head (like the real robot): z = `base_link_height` above the floor (0.50 here, lidar on a mast over
  the 0.4 m box so it does not see the robot). Set `base_link_height` of br_autonomy / the fake tracker to the same value.
- The camera pose is `mount_xyz` / `mount_rpy` of br_vision on base_link, intrinsics from the C270 calibration scaled to the
  sim image size (`config/camera.yaml`, copied from br_vision, change both together).
- The field is the mesh only (visual). Collision is a floor and four outer walls. Ramp, stairs and tiers are NOT in the
  physics (same limit as the E12 sim), the robot stays on the floor and drives through the towers and platforms.
- Game objects are static models (no physics): Earth (0.35 m cube, red or blue), Sky (0.20 m cube, red half up, blue half down).
  Initial layout in `worlds/abu_2027.sdf`: 12 Sky blocks on the 5x5 chessboard (200 mm pitch, centre (0, -4.25)), 20 Earth
  blocks per team in the Storage Area, 5 columns in x, 2 in y, 2 high. Pick and place is not simulated yet. The block models have no collision (visual only).
- `model://` is found through `GZ_SIM_RESOURCE_PATH`, set by an ament environment hook and again in the launch file.
- Rendering: this PC only has the virtual VMware GPU (SVGA3D), gz renders black with it. The launch file sets
  `MESA_LOADER_DRIVER_OVERRIDE=kms_swrast` (llvmpipe, software GL). Set `software_render:=false` on a machine with a real GPU.
  The server is always `gz sim -s -r --headless-rendering` (EGL, no X display needed), the GUI is a separate `gz sim -g`.

## Related ROS topics
### Published topics (bridge, `config/bridge*.yaml`)
- `/clock` `/odom` (nav_msgs/Odometry, 50 Hz) `/tf` (odom -> base_link) `/imu` (200 Hz like the WLR-722Z, made by `br_gz_imu` from the 250 Hz gz odometry `/odom_fast`, the gz sensor is `/imu_gz`)
- `/scan` (2d, LaserScan 10 Hz, frame lidar_link) or `/cloud` (3d, PointCloud2 5 Hz, 16 x 600 points, frame lidar_link)
- `/image_raw` (640 x 360, 10 Hz) `/camera_info` (frame camera_optical_frame)
- `/robot_description` and the static TF of the robot from robot_state_publisher
### Subscribed topics
- `/cmd_vel` `geometry_msgs/Twist` holonomic, body frame

## Files
- `worlds/abu_2027.sdf` world (physics, systems, floor, field, blocks)
- `models/abu2027` field mesh, `models/earth_red`, `earth_blue`, `sky_block`, `mustika`, `carry_earth_red`, `carry_earth_blue`, `carry_sky`, `config/gui.config` gz GUI
- `urdf/br.urdf.xacro` robot (args `footprint_width`, `body_height`, `base_link_height`, `lidar_mode`, `camera_params`, `body_mesh`), `urdf/field.urdf` field mesh for RViz
- `meshes/br_body.obj` and `br_body.mtl` are the visual-only BR CAD exported from the user's Google Drive `ABU 2027/br_body_approx.dae`. The OBJ keeps the 12 part materials and 18,540 triangles; its size is about 0.60 x 0.60 x 0.90 m. The mesh visual is rotated to restore the original Z-up orientation. Set `body_mesh:=false` to switch back to the original box. The mesh changes only the chassis visual; collisions, inertials, links, joints and sensor poses stay as before. The CAD dimensions are not a verified measurement of the built robot.
- `config/bridge.yaml` common bridge, `bridge_2d.yaml`, `bridge_3d.yaml` lidar topic
- `config/camera.yaml` camera, `config/spawn.yaml` start poses (from `br_core/config/field_2027.yaml`)
- `config/hall_diamond.yaml` Diamond Hall sizes, `src/br_gz_hall.cpp`, `src/br_gz_hall_gen.cpp` world generator, `include/br_gz/br_gz_hall.hpp`
- `launch/br_gz.launch.xml`, `rviz/br_gz.rviz` (robot, field, scan, cloud, camera, TF, `/br/poses`)

## Measured on this PC (6 GB, 8 cores, software rendering, headless, 30 s)
gz sim server only (bridge, RViz and the test tools not counted), pidstat 1 s x 30 after 45 s of run, camera 640 x 360:

| mode | CPU of the gz process | RSS | real time factor |
|---|---|---|---|
| 2d (360 samples, 10 Hz) | 124 % of one core (8 cores) | 641 MB | 0.97 |
| 3d (16 x 360, 10 Hz, old fan) | 137 % of one core | 640 MB | 0.97 |

Most of the CPU is the camera (software rendering): with 320 x 180 the 2d mode needs 71 %. The ros side rates seen with
`ros2 topic hz` (wall clock, real time factor 0.97 to 0.99): scan or cloud 9.8 Hz (3d 4.9 Hz), imu 195 Hz (200 Hz in sim time), odom 49 Hz.

## Diamond Hall (`env:=diamond_hall`)
The ABU 2027 field inside a model of the Zeer Rangsit Diamond Hall (event hall, about 2,200 m2), to test the 3D localization with a big room
round the field (far walls, a 7 m ceiling with a truss and light rig, a stage, barriers, judge tables, standing people). `env:=field` (default) is the field world as before.
```
ros2 launch br_gz br_drive_gz.launch.xml env:=diamond_hall field_pos:=near_stage lidar_mode:=3d
ros2 launch br_gz br_map_gz.launch.xml env:=diamond_hall field_pos:=centre
```
`env` and `field_pos` (centre, near_stage, near_wall, corner) are arguments of `br_gz`, `br_drive_gz` and `br_map_gz` launch files (`br_match_gz` only has the field).
- All sizes are in ONE file, `config/hall_diamond.yaml`: hall 55 x 40 m, ceiling 7 m, truss and lights at 6.2 m, stage 12 x 6 x 1 m on the short side at -x, optional columns (none),
  barriers 1.1 m high 2 m outside the field wall, two judge tables, 20 people (cylinders 1.7 m high, 1 or 2 rows behind the barrier), and the field centre of every `field_pos`.
  The values are guesses until we have photos and a measurement of the real hall.
- `br_gz_hall_gen` (C++, yaml-cpp) makes the world at every launch: it copies `worlds/abu_2027.sdf` (not changed) and adds one static model `diamond_hall`
  (written to `~/.ros/br_gz/world_hall_<field_pos>.sdf`, no rebuild needed after a change of the yaml with `--symlink-install`). The field stays at the world origin and the hall is shifted
  by minus the field position, so the field frame, the spawn poses, the start pose of Cartographer and `br_gz_terrain` keep their numbers and the maps stay in the field frame.
- Static visuals only (no collision, no physics, people do not move): the lidar sees them, the robot does not collide with them (the barriers are 2 m outside the field wall). The floor
  and walls of the field world still give the physics, the hall floor is 1 cm under the field floor. A person outside the hall or on the stage is left out (a preset near a wall).
- The default map of the launch files follows from the pair: `maps/abu2027_sim_3d_U2.pbstream` for `field`, `maps/abu2027_sim_3d_hall_<field_pos>.pbstream` for `diamond_hall`, `maps/abu2027_sim_3d_hall_noceil_<field_pos>.pbstream` for `diamond_hall_noceil`.
  The web Launch page picks the environment and the field position and passes the matching map (a missing map is refused with a message).
- The 3D lidar is the same (16 x 600, 5 Hz, max range 30 m). The mapping Lua cuts at 15 m, so the far walls are seen only by the upper beams that hit the ceiling and the truss.

## IMU rate (200 Hz)
The real WLR-722Z IMU is 200 Hz. `/imu` of the sim came at about 50 Hz because `br_gz_imu` makes it from `/odom` (gz OdometryPublisher at `odom_publish_frequency` 50), not from the gz sensor
(whose spikes at the z and pitch teleports of `br_gz_terrain` are the reason, see above). The gz IMU sensor (`update_rate` now 200 in `br.urdf.xacro`, was 100) is only `/imu_gz`.
The OdometryPublisher checks its period once per physics step (0.004 s, 250 Hz), so a setting of 200 gives 125 Hz (measured 122 Hz). So there is a second publisher, `/model/br/odometry_fast`
at 250 Hz (every step, bridged as `/odom_fast`), and `br_gz_imu` (param `rate` 200, `odom_topic` `/odom_fast`) puts one message at every multiple of 5 ms with linear
interpolation of the low passed rate and force. `/odom` and `/odom_wheel` stay 50 Hz. The rates are in `docs/localization_howto.md` section 10.

## Known limits
- Camera: gz publishes 640 x 360 at 9.7 Hz (97 messages in 10 s), but `ros2 topic hz` (Python subscriber, 0.7 MB images)
  only sees 5 to 6 Hz. A C++ subscriber was not measured. 320 x 180 (`camera_params:=` own yaml) is seen at 10 Hz and costs half the CPU.
- The lidar intensity, the per channel horizontal offsets of the real WLR-722Z and its 16 x 600 scan timing are not modelled (see the lidar model section).
- `br_gz_mech` (Mechanism action by creating and deleting entities with the ros_gz services) is not written, next step (GZ3).
  Static blocks are named like `earth_blue_<col>_<row>_<layer>` and `sky_r<r>c<c>`, so they can be removed by name.
- GZ2 (Cartographer, tracker, autonomy in one launch) is not done. The static `map -> odom` is for that.

## Origin and licence
The field mesh `models/abu2027/meshes/ABU_Robocon_2027_Gamefield.obj` and `.mtl` are copied unchanged from
`robotclub_playground2026` (`models/abu2027`, author Thipok Jiamjarapan, GPL-3.0-only). The world idea, the scale (cm to m)
and the sensor settings follow `worlds/abu_2027.xml` and `R1/description_r1` of that repo (read only, not edited).
Because of the copied mesh this package is GPL-3.0-only.

## Play match (Gazebo), `br_match_gz.launch.xml`
The real autonomy (br_autonomy tree, planner, grid A*, br_traj) plays a full match on the fake hardware of br_fake_hw and Gazebo only
shows it (kinematic viewer, no wheel physics). One command, one window:
```
ros2 launch br_gz br_match_gz.launch.xml team:=blue gui:=true rviz:=false
```
Arguments: `team`, `zone` (0 start_A, 1 start_B), `gui` (true), `rviz` (false), `software_render` (true), `time_scale` (1.0, faster fake robot),
`t_end` (180.0), `start_delay` (20.0 s, so the gz world is up when the match starts), `strategy`.
- `br_gz.launch.xml` runs with `viewer:=true`: the robot model has no collision, no velocity control, no sensors, no odometry, and
  no ros_gz bridge, no static `map -> odom`. The only `map -> base_link` TF is the one of the fake tracker (wall clock, no sim time).
- `br_gz_bridge` (C++, gz-transport) follows the TF `map -> base_link` at 20 Hz and calls `/world/abu_2027/set_pose` for the model `br`
  (z follows the tier, so the box climbs the ramp and L2). It sets the world step to 0.02 s once (`physics_step`).
- Blocks: `/br/world` is compared with the last message. A new layer on a spot creates an Earth or Sky model at the spot centre
  (spot poses from `field_2027.yaml` through the br_core FieldSpec, red is mirrored; Earth 0.35 m, Sky 0.20 m, tier z plus the layers
  below; Sky is flipped when the placing team is blue). `/world/abu_2027/create` and `/remove` are used, a name map makes it idempotent
  and it retries when the world is not up yet.
- Carried blocks: the `carry` list of `/br/world` (1 Earth, 2 Sky, two slots) makes the entities `carry_<slot>_<n>` (models `carry_earth_red`, `carry_earth_blue`, `carry_sky`,
  not static, no gravity, no collision) on the robot top, 0.2 m to the rear and to the front of base_link. `br_gz_bridge` moves them with one `set_pose_vector` call per tick
  and removes them when the carry list changes (a PLACE creates the tower block as before). In `br_drive_gz` the same code runs (pose from TF, tilt on the ramp). The 2d lidar
  plane (0.5 m) cuts these blocks, so a carried block shows in `/scan` at 0.1 to 0.4 m.
- Mustika: the model `mustika` (0.21 m sphere, white with a blue and a yellow band) is in the world file on its pillar (0, 4.25, centre 0.605). `mustika_state` and
  `carrying_mustika` of `/br/world` move it: 0 on the pillar, 1 at the Transfer Area (z 0.705), 2 or `carrying_mustika` on the robot top, 3 enshrined on the central pillar (z 1.805), 4 under the floor.
- Fake TR (`fake_tr` in br_fake_hw): first delivery 8 s after the match start, then one Earth and one Sky every 12 s (divided by
  `time_scale`), up to 6 blocks. It publishes `/br/transfer_area` (what br_autonomy reads) and takes blocks out when the BR carry grows.
  `br_gz_bridge` follows `/br/transfer_area`: a delivery removes one Earth of the team storage or one Sky of the Sky grid and creates
  it in the Transfer Area, a pick removes it again.
- Heights: `base_link_height` 0.50 m (placeholder, same in br_fake_hw, br_autonomy and the xacro), so the model origin is the tier floor plus 0.50.
- GUI: `gz sim -g` draws the 3D scene on this VM with `MESA_LOADER_DRIVER_OVERRIDE=kms_swrast` (the launch file sets it for the server and the GUI).
  The stock gz GUI config cost about 3 cores, `config/gui.config` (3D scene only, 800 x 520, flat light, no shadows) with `gui_threads:=1` (llvmpipe threads of the GUI, `gui_config:=` to use another file) about 1 core. `rviz:=true` shows the robot box and the blocks as markers on `/br/gz_markers` (`rviz/br_match_gz.rviz`).
- Test: `test/match_test.sh` (ctest `gz_match`) plays 60 s at time_scale 2, server only, and checks the model moves and reaches the L1 floor, a carried block (`carry_0_*`) rides on the robot top and moves with it,
  a block is created by a PLACE, the score is above 0, the TR blocks appear, and no process is left.

### Measured (GUI open, 30 s, 8 cores)
gz GUI stock config 314 % of one core and 793 MB RSS, with `config/gui.config` and `gui_threads:=1` 100 % and 712 MB. gz server 7 % in both, all ROS nodes together about 7 % and 350 MB.
What helped: llvmpipe threads 8 -> 1 (314 -> 101 %), the small window and the 3D scene only plugins (291 -> 227 %). The `ogre` engine (97 %) and the field mesh LOD (27 k vertices) do not matter. The GUI renders as fast as it can, there is no frame rate setting in gz-gui, so the frame rate is lower than before. The server `state_hertz` is 10.

## Play match (Gazebo, real drive), `br_drive_gz.launch.xml` (phase B)
Same autonomy as the match viewer, but nothing moves the model by set_pose: the E12 tracker (`iRob_maneuv3r_tracker`) drives the gz robot
through `cmd_vel`, like on the real robot. One command, one window:
```
ros2 launch br_gz br_drive_gz.launch.xml team:=blue zone:=1 gui:=true rviz:=false
```
Arguments: `team`, `zone` (0 start_A, 1 start_B, 2 L1_retry), `gui` (true), `rviz` (false), `lidar_mode` (2d, 3d), `camera` (false, nothing reads the
image in this mode and it is most of the CPU), `software_render` (true), `time_scale` (1.0), `t_end` (180.0), `start_delay` (15.0, sim time),
`strategy`, `tracker_params` (default `config/irob_maneuv3r_sim_br.yaml`), `autonomy` (true, false = only the tracker chain, used by `test/path_test.sh`).

Chain: `br_autonomy` -> `/br/poses` -> `br_traj` -> `/br/path` -> `iRob_maneuv3r_tracker` -> `/br/cmd_vel` (remapped to `/cmd_vel`) -> ros_gz_bridge -> gz
`VelocityControl` (holonomic, body frame) -> `OdometryPublisher` -> `/tf` odom -> base_link. `map -> odom` is the static identity, so the pose source is
the gz ground truth. Everything runs on the sim clock (`use_sim_time`, `/clock` from gz). The tracker answers `running` (the autonomy accepts it and `starting`).
- `br_gz_terrain` (C++): subscribes to the gz pose of the model and sets z, roll and pitch with `set_pose` from the field model: ground 0, ramp linear from 0 to
  0.6 m along the ramp (Blue x 3 .. 4, y 2.7 -> -0.8, Red mirrored), L1 0.6, L2 0.9 (inside the 3 x 3 m square). x, y and yaw are left to the physics. It only sends a
  pose when z or the tilt are off by more than 3 mm / 0.004 rad (nothing on a flat tier), at most every 30 ms. The ramp slope gives the roll and pitch of the box.
  A robot put on another tier with a `set_pose` (tests) is detected by its height and the tier is taken over.
- Tier parameter: the node holds the int parameter `tier` (0 ground, 1 L1, 2 L2) like the fake tracker did, `fake_mechanism` reads it before a climb and writes it after
  (`tracker_node:=br_gz_terrain`). A write 1 <-> 2 moves the robot 0.9 m along its heading, smoothly over `climb_time` (1.6 s, smoothstep, so the IMU and the lidar see a motion, not a jump) (the grid climb stations, outer 0.45 m outside the L2 edge, inner 0.45 m
  inside) and sets z, 0 -> 1 (stairs) puts it on the Transfer Area (3.5, -1.5). The node follows the ramp ends by itself (y > 2.65 ground, y < -0.75 L1).
- Collision: the robot model has the box collision again. `worlds/abu_2027.sdf` has the model `tier_walls`, static boxes on the sides of the solid blocks (L1 block 0.6 m high,
  L2 block 0.9 m high, stairs front of the ramp column). A robot standing on a tier (body 0.02 m above its floor) is not blocked by the wall of its own tier. The ramp has side rails (model `ramp_rails`, four tilted static boxes, inner faces at |x| 3.0 and 4.0, 0.5 m above the ramp surface). The robot keeps its yaw on the ramp, a 0.70 m square leaves 0.15 m each side, `test/drive_test.sh` measured a minimum of 0.139 m. The Transfer Area gate has no wall. The block models (Earth, Sky) lost their collision, they are not simulated (pick, place and the TR deliveries are fake), otherwise the
  BR stops at the first Earth that the fake TR puts in the Transfer Area, which is on the ramp route.
- `br_gz_bridge` runs as `br_gz_blocks` with `follow_pose:=false` and `physics_step:=0`: only block creation and removal, no pose following.
- Pick, place and climb are the fake mechanism, the TR is the fake TR (`br_fake_hw`), `time_scale` only speeds those two up, the robot drives at real speed.
- Tracker parameters: `config/irob_maneuv3r_sim_br.yaml` is the R1 sim file with the frame `base_link`, `lookahead_distance` 0.15 (R1 value 0.6, which cuts the
  corners of the cell centre paths by 0.24 m) and `lookahead_ff_points` 15. The E12 code is not changed.
- `br_gz_terrain` parameters: `world`, `model`, `team`, `base_link_height` 0.5, `ramp_x_min/max`, `ramp_y_ground`, `ramp_y_top`, `l2_half`, `climb_shift` 0.9,
  `stairs_x/y`, `tier`, `z_tol`, `angle_tol`, `min_period`, `hold` (ignore the pose for 0.25 s after a climb), `latency` (extrapolate x y by v * latency, 0).

### Tests (ctest, gz server only, one at a time, each waits for 1500 MB free RAM)
- `gz_drive_path` (`test/path_test.sh [max_err]`): no autonomy, paths are sent to `/br/poses` and followed by br_traj and the tracker. Path B on L1 (the robot is put on
  the L1 floor by `set_pose`, a 4 x 4 m loop around the L2 block) and path A on the ground (start zone, along the field to the ramp, up the ramp to the Transfer Area).
  Prints the max and mean distance of the gz robot pose to the polyline of the cell centres (limit 0.10 m), checks that the tracker reports done and the L1 floor at the end of the ramp.
- `gz_drive_match` (`test/drive_test.sh`): a 90 s match with `time_scale:=2.0`. Checks the robot moves, reaches the L1 floor (z of the floor >= 0.59) with samples on the ramp line,
  the side clearance to the ramp rails above 0 (square robot with its yaw, measured min 0.139 m), at least one PLACE entity, score > 0, TR blocks, no stray process.

## Cartographer in the loop (phase C), `br_map_gz.launch.xml` and `pose_source:=cartographer`
Design: `ws/docs/design_gz_drive_carto.md`. Blue only (the sim map starts at the blue start_B pose).
- **Map the field**: `ros2 launch br_gz br_map_gz.launch.xml` (about 8 minutes, 2000 MB RAM free). The tracker chain drives `scripts/br_map_route.sh`
  (ground lap, ramp, L1 loop, L2 climb and loop, back down), `cartographer_node` maps with `br_autonomy/lua/br_map_3d_sim.lua`, at the end
  `/finish_trajectory` and `/write_state` write `~/br_stack/maps/abu2027_sim_3d_U2.pbstream` (8 MB). The tracker uses the gz truth (static `map -> odom`), Cartographer
  publishes on `/tf_carto` and uses the gz odometry as wheel odometry, so the map is close to the truth. Without the odometry and with Cartographer in the drive loop the
  robot got lost on the ramp (est 0.3 to 1 m ahead of the truth) and the map was warped.
- **Localize**: `br_drive_gz.launch.xml pose_source:=cartographer lidar_mode:=3d` (the web profile `carto_gz`, launcher mode `carto_gz`). `br_localize_3d_sim.lua`
  on the frozen map, lidar and IMU only. Frames: `map` (field) -> static -> `cmap` (Cartographer map, origin at start_B, z = 0.5) -> `odom` (Cartographer) -> `base_link` (gz).
  The autonomy sends the zone pose relative to the map origin (`localization.origin`, `localization_origin` in `br_fake.launch.xml`; zeros on the real robot, where the
  map starts at the field origin). `pose_check:=true` logs `POSE_CHECK` (mean / max xy error, max yaw, tier from z with the detector thresholds) against the gz truth.
- **Sensors for Cartographer** (what was needed, found by replaying recorded runs):
  - `/imu` is made from the gz odometry (`br_gz_imu`, low passed derivative). The gz IMU sensor shows the z / pitch set_pose teleports of `br_gz_terrain` as spikes
    (78 % of the samples above 5 m/s^2 while driving, up to 250), and Cartographer then diverged (hybrid grid overflow). The climb is also smooth now (`climb_time`).
  - `/cloud` is filtered (`br_gz_cloud_filter`, from `/cloud_raw`): inf / nan points out, range under 0.9 m out (the lidar sees the top of the 0.4 m body at 0.3 m), and only
    one floor point in 100 is kept. With the whole flat floor (about 5000 of 5800 points) the scan matcher stays at the start pose while the robot drives away (the floor matches at
    any xy). Without the floor the xy was good (0.04 to 0.1 m) but z drifted.
- **Result** (this VM): ground localization works (test below, mean 0.07 m after 20 s). The ramp top and L1 / L2 do not: z is off by 0.2 to 0.4 m and the xy by 0.3 to 0.6 m
  there (a plane and few vertical features, 16 beams of +-15 deg), the detector then sees the wrong tier. In a full match with `pose_source:=cartographer` the robot gets up the
  ramp, misses the top, ends on the ground at (3.1, -1.3) while Cartographer says L1 and the match goes on with score 30 but mostly wrong tier. See `ws/docs/localization_howto.md`, section Simulation.
- **Per-tier 2D fallback**: not built. The 2D lidar plane is at base_link height (0.5 m above the floor), on L1 it is at 1.1 m and on L2 at 1.4 m, above every wall of the field (outer wall
  1.0 m, L2 block 0.9 m), so it sees nothing there and 2D maps of L1 and L2 cannot be made with this robot model.
- CPU / RAM (30 s): `cartographer_node` 7 to 12 % of one core, RSS 96 to 137 MB; the whole mode (gz server 50 %, bridges, tracker, autonomy, Cartographer) about 1.2 cores, 1.3 GB RSS.
  The target is the Orange Pi 5 Pro, not measured there.
- Test `gz_localize` (`test/localize_test.sh`): frozen sim map, trajectory at start_B, tracker drives on the Cartographer pose for 20 s, mean pose error of the last 2 s under 0.15 m. Skipped (77) without the map.

## Lidar model (3d) and mounting
Real sensor, from the E12 driver `wlr722z_ros2/src/wlr_ros2.cpp`: 16 channels, 600 azimuth steps per revolution (9600 points per
scan), 5 revolutions per s (5 Hz, 48000 points/s). Vertical angles CH1 -0.267 deg ... CH16 +40.244 deg (about 2.7 deg apart),
each channel has a small horizontal offset (-3.8 .. +1.7 deg). The driver adds an optical center compensation (0.0207 m in xy,
0.00795 m in z) and publishes x = -r cos(az) cos(v), y = r sin(az) cos(v) in the frame `<laser_frame_id>_cloud`, so its azimuth is
mirrored against the sim frame (lidar_link, x forward, counter clockwise).

Sim (`lidar_mode:=3d`): 16 vertical samples from -0.267 to +40.244 deg with equal spacing (2.70 deg). The max error against the
real table is 0.11 deg, 600 horizontal samples over 360 deg, 5 Hz, range 0.3 .. 30 m, noise 0.01 m.
That is the same 9600 points per scan and 48000 points/s as the real sensor, and less than the old 16 x 360 at 10 Hz (57600
points/s), so the CPU is not higher than before (the old fan measured 137 % of one core, table above). Not modelled: the per channel
horizontal offsets, the optical center offset, intensity, the mirrored azimuth.

`lidar_tilt` (xacro and launch arg, rad): pitch of `lidar_link` on `base_link`. 0 (default) is upright as on the real robot,
positive tilts the nose down, e.g. `lidar_tilt:=0.35` (20 deg) to compare. `base_link_height` stays 0.50 (placeholder).

Mounting question: upright, the fan looks only up (0 .. 40 deg), almost nothing hits the floor. With the robot on L1 the lidar is
1.1 m above the ground, higher than the 1.0 m outer wall and the 0.9 m L2 top, so the upright beams see over the field walls
(only the beams of 40 deg reach near objects, far walls are not seen at all). Tilted 20 deg nose down the fan covers -20 .. +20 deg
and sees the walls and the floor, as the old sim fan did. Decide the real mounting with this in mind, and remake the sim map for
the fan that is used.

`br_gz_cloud_filter`: min_range 0.9 (body top) and floor thinning (floor_z -0.40 in the sensor frame, keep 1 in 100) are kept.
Upright, no beam goes down, so the thinning does nothing. With a tilt the sensor frame is tilted too, so floor_z is only a rough
limit there, change `cloud_floor_keep` / the node param if the floor must be thinned for a tilted mount.

The localize test (`test/localize_test.sh`) is skipped (exit 77) until the map is remade with the new fan
(`BR_SIM_MAP_REMADE=1` runs it).

## Lidar like the real driver (`lidar_driver_like`, `lidar_skew`, `lidar_delay`)
gz casts all 9600 rays at one instant and gives that stamp. The real E12 driver (`wlr_ros2.cpp`) sends the points packet by packet (600 packets of 16 rings),
and stamps the scan with `now()` after the last packet. `br_drive_gz` / `br_gz` args (default off, same as before):
- `lidar_driver_like:=true`: `br_gz_cloud_filter` puts the points in packet order (600 columns, clockwise from +pi, 16 rings each) and stamps the cloud
  with the scan end + `lidar_delay` (0.01 s, a guess). It waits for the sim odometry (`/odom`, gz truth) to reach that stamp before it publishes.
- `lidar_skew:=true` (needs driver_like): packet k is seen from the truth pose at `end - (599 - k) * 0.2 / 600`. The gz point at the azimuth the world has from
  the end pose is moved to that pose, so the scan is skewed by the robot motion as the real one is. The azimuth of every moved point is the azimuth of its packet.
- `deskew:=true` (`br_drive_gz`): starts `br_deskew` (package `br_deskew`) on `/cloud` with the wheel odometry, Cartographer reads `/cloud_deskew`. It sets
  driver_like and skew too (deskew of a cloud that is not skewed makes it worse).
Results: `docs/localization_howto.md` section 8.

## Diamond Hall without ceiling (`env:=diamond_hall_noceil`)
`config/hall_diamond_noceil.yaml` is `hall_diamond.yaml` with the ceiling at 25 m (out of lidar reach) and no truss or lights, selected by `env:=diamond_hall_noceil` in `br_gz`, `br_drive_gz` and `br_map_gz`
(`hall_config:=<yaml>` overrides the file, empty = the yaml of the env). A flat ceiling in lidar reach collapses the Cartographer map (`docs/localization_howto.md` 10.4).
Map name `maps/abu2027_sim_3d_hall_noceil_<field_pos>.pbstream`, only `centre` exists yet (the Launch page shows Map not found for the others).
The real hall has no barrier round the field, so `barrier.enabled` is false in both hall yamls (the people still stand on its ring). Building `columns` (0.8 m, 9 m grid, none within 3 m of the field wall) are an option, `enabled: false` until the real hall is checked; size and spacing are guesses until photos.
The 3-run numbers in `docs/localization_howto.md` 10.4 were made WITH the yellow barrier. That map is kept as `results/sim_runs/abu2027_sim_3d_hall_centre_noceil_barrier.pbstream`.
New map `maps/abu2027_sim_3d_hall_noceil_centre.pbstream` (no barrier, no ceiling in reach, people on, columns off; copy in `results/sim_runs/..._noceil_nobarrier.pbstream`).
Localization, same settings as 10.4 (observe, full route, 1.0 m/s, mecanum_a, wheel odometry, old Lua), xy error mean / max in m, csv `results/sim_runs/pose_hall_noceil_nobarrier_run1..3.csv`:

| run | ground | ramp | L1 |
|---|---|---|---|
| 1 | 0.205 / 0.375 | 0.335 / 0.360 | 0.227 / 0.392 |
| 2 | 0.153 / 0.336 | 0.264 / 0.295 | 0.175 / 0.320 |
| 3 | 0.203 / 0.432 | 0.270 / 0.291 | 0.128 / 0.301 |
| mean | 0.187 / 0.381 | 0.290 / 0.315 | 0.177 / 0.338 |
| barrier map, mean (10.4, 3 runs) | 0.123 | 0.119 | 0.137 |

Without the barrier the error is larger (ramp 0.29 against 0.12 m): the barrier gave the lidar close geometry round the field.
