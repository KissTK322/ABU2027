# br_gz

Gazebo Harmonic (gz sim 8, ROS 2 Jazzy vendor packages) simulation of the ABU Robocon 2027 field with the Builder Robot.
World with the field mesh, a box robot W x W x 0.4 m driven by cmd_vel (holonomic), IMU, camera and a lidar in two modes:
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
Launch arguments: `lidar_mode` 2d|3d, `team` blue|red, `zone` A|B|R (start_A, start_B, L1_retry on L1), `gui` (also open the gz GUI, default false),
`rviz`, `camera` (true, false = no camera sensor), `footprint_width` (0.70, same as `grid_params.yaml` of br_core), `base_link_height` (0.50), `software_render`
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
- `/clock` `/odom` (nav_msgs/Odometry, 50 Hz) `/tf` (odom -> base_link) `/imu` (100 Hz)
- `/scan` (2d, LaserScan 10 Hz, frame lidar_link) or `/cloud` (3d, PointCloud2 10 Hz, 16 x 360 points, frame lidar_link)
- `/image_raw` (640 x 360, 10 Hz) `/camera_info` (frame camera_optical_frame)
- `/robot_description` and the static TF of the robot from robot_state_publisher
### Subscribed topics
- `/cmd_vel` `geometry_msgs/Twist` holonomic, body frame

## Files
- `worlds/abu_2027.sdf` world (physics, systems, floor, field, blocks)
- `models/abu2027` field mesh, `models/earth_red`, `earth_blue`, `sky_block`
- `urdf/br.urdf.xacro` robot (args `footprint_width`, `body_height`, `base_link_height`, `lidar_mode`, `camera_params`), `urdf/field.urdf` field mesh for RViz
- `config/bridge.yaml` common bridge, `bridge_2d.yaml`, `bridge_3d.yaml` lidar topic
- `config/camera.yaml` camera, `config/spawn.yaml` start poses (from `br_core/config/field_2027.yaml`)
- `launch/br_gz.launch.xml`, `rviz/br_gz.rviz` (robot, field, scan, cloud, camera, TF, `/br/poses`)

## Measured on this PC (6 GB, 8 cores, software rendering, headless, 30 s)
gz sim server only (bridge, RViz and the test tools not counted), pidstat 1 s x 30 after 45 s of run, camera 640 x 360:

| mode | CPU of the gz process | RSS | real time factor |
|---|---|---|---|
| 2d (360 samples, 10 Hz) | 124 % of one core (8 cores) | 641 MB | 0.97 |
| 3d (16 x 360, 10 Hz) | 137 % of one core | 640 MB | 0.97 |

Most of the CPU is the camera (software rendering): with 320 x 180 the 2d mode needs 71 %. The ros side rates seen with
`ros2 topic hz`: scan or cloud 9.8 Hz, imu 98 Hz, odom 50 Hz.

## Known limits
- Camera: gz publishes 640 x 360 at 9.7 Hz (97 messages in 10 s), but `ros2 topic hz` (Python subscriber, 0.7 MB images)
  only sees 5 to 6 Hz. A C++ subscriber was not measured. 320 x 180 (`camera_params:=` own yaml) is seen at 10 Hz and costs half the CPU.
- The lidar noise, intensity and the real WLR-722Z pattern (non repeating, 360 deg x 16 lines at 10 Hz is close) are not modelled.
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
  and it retries when the world is not up yet. Mustika is not shown.
- Fake TR (`fake_tr` in br_fake_hw): first delivery 8 s after the match start, then one Earth and one Sky every 12 s (divided by
  `time_scale`), up to 6 blocks. It publishes `/br/transfer_area` (what br_autonomy reads) and takes blocks out when the BR carry grows.
  `br_gz_bridge` follows `/br/transfer_area`: a delivery removes one Earth of the team storage or one Sky of the Sky grid and creates
  it in the Transfer Area, a pick removes it again.
- Heights: `base_link_height` 0.50 m (placeholder, same in br_fake_hw, br_autonomy and the xacro), so the model origin is the tier floor plus 0.50.
- GUI: `gz sim -g` draws the 3D scene on this VM with `MESA_LOADER_DRIVER_OVERRIDE=kms_swrast` (the launch file sets it for the server and the GUI).
  It costs about 2.5 cores. `rviz:=true` shows the robot box and the blocks as markers on `/br/gz_markers` (`rviz/br_match_gz.rviz`).
- Test: `test/match_test.sh` (ctest `gz_match`) plays 60 s at time_scale 2, server only, and checks the model moves and reaches the L1 floor,
  a block is created by a PLACE, the score is above 0, the TR blocks appear, and no process is left.

### Measured (GUI open, 30 s, 8 cores)
gz GUI about 250 % of one core and 786 MB RSS, gz server 7 % and 347 MB, all ROS nodes together about 7 % and 350 MB.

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
  (`tracker_node:=br_gz_terrain`). A write 1 <-> 2 moves the robot 0.9 m along its heading (the grid climb stations, outer 0.45 m outside the L2 edge, inner 0.45 m
  inside) and sets z, 0 -> 1 (stairs) puts it on the Transfer Area (3.5, -1.5). The node follows the ramp ends by itself (y > 2.65 ground, y < -0.75 L1).
- Collision: the robot model has the box collision again. `worlds/abu_2027.sdf` has the model `tier_walls`, static boxes on the sides of the solid blocks (L1 block 0.6 m high,
  L2 block 0.9 m high, stairs front of the ramp column). A robot standing on a tier (body 0.02 m above its floor) is not blocked by the wall of its own tier. The ramp and the
  Transfer Area gate have no wall. The block models (Earth, Sky) lost their collision, they are not simulated (pick, place and the TR deliveries are fake), otherwise the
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
  at least one PLACE entity, score > 0, TR blocks, no stray process.
