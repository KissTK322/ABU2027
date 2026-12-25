# br_gazebo

Gazebo Classic 11 simulation (ROS 2 Humble) of the ABU Robocon 2027 field with the Builder Robot. Same frames, topics and launch
arguments as `br_gz` (Gazebo Harmonic, ROS 2 Jazzy). Field, robot, `cmd_vel` with mecanum limits, ramp and tiers, wheel odometry, 3D lidar, IMU and camera.

Build :
```
colcon build --packages-select br_gazebo
```
The meshes, the drive nodes (`br_gz_mecanum`, `br_gz_wheel_odom`, `br_gz_dead_wheel_odom`, `br_gz_imu`) and their params are taken from
the source folder of `br_gz` (next to this folder), so do not delete `br_gz`. It does not have to build. CMake stops with a message when
a file is missing. A change there changes both sims.

Run :
```
ros2 launch br_gazebo br_gazebo.launch.xml team:=blue zone:=A gui:=true
```
The camera and `gpu_ray` need a display (WSLg is enough), also with `gui:=false`. Without one: `lidar_type:=ray camera:=false`.

Test (gzserver only, no window) :
```
colcon test --packages-select br_gazebo
```

## Full match
```
ros2 launch br_gazebo br_drive_gazebo.launch.xml team:=blue zone:=1
```
Like `br_drive_gz`: the autonomy plays, the E12 tracker (not edited) drives through the limiter, the mechanism and the TR are fake.
Arguments `team`, `zone` 0|1|2, `gui`, `rviz`, `time_scale`, `t_end`, `start_delay`, `strategy`, `drive_model`, `odom_source`, `tracker_params`.
The robot drives on its true pose, there is no `pose_source` yet. So a match shows the driving and the plan, not the localization.
- `br_gazebo_blocks` (model plugin, `blocks:=true`) moves the blocks of the world file: storage -> Transfer Area -> robot -> spot.
  Nothing is created or removed. The blocks have no physics, the robot drives through them.
  An upper block always lies on the one below. On the robot the two blocks are one stack on the lowest arm (placeholder, the real arm may
  hold them in another way). Two Earth blocks are 1.08 m high, they hide the view of the placeholder camera (1.15 m).
- The body mesh is turned by half a turn, `br_gz` does not do that. The arm of the CAD is on its -x side and the BR works with +x to the spots.
- The small white box over the robot is the camera at its placeholder mount.
- The E12 tracker says `done` from the distance only. At the first pick the yaw is still 9 - 11 deg off, later 2 deg.
- Do not start many sims at the same moment. In 2 of about 110 starts, both with 6 sims at once, the robot did not appear or did not move.
  The cause is not known (it looks like a lost DDS connection at the start). Start again.
  With 9 test sims at once `gazebo_ramp` also failed one time, no answer from the `tier` parameter. Alone it passes.

## /odom is not wheel odometry
`/odom` and the TF `odom -> base_link` of `planar_move` are the true pose of the robot in the sim, in the field frame, with no error.
Do not use them to say how good the localization is, and do not give them to Cartographer as wheel odometry. Only use them as the truth to compare with.

## Drive limits
`/cmd_vel` -> `br_gz_mecanum` -> `/cmd_vel_limited` -> `planar_move`. Limits in `config/mecanum_a.yaml` of `br_gz`, all placeholders:
1.0 m/s x, 0.7 m/s y, 2.0 rad/s, |vx| + |vy| + 0.70 |wz| below 1.0 m/s, 1 m/s2, 3 rad/s2, sideways slip 0.9.
- No command for 0.5 s (`cmd_timeout`): the robot brakes and stands. It still moves 0.18 m after 0.3 m/s and 0.95 m after 1.0 m/s.
- Over 0.7 m/s sideways only vy is cut, so the direction changes. On the ramp with a turned robot this leads to the rail.
- `drive_model:=ideal` has no limits and no timeout: after 0.3 m/s and 3 s without a command the robot moved 0.90 m. So every script
  still sends a zero command when it ends, also on Ctrl+C, see `test/br_gazebo_drive_check.cpp`.

## Ramp and tiers
`br_gazebo_terrain` is a model plugin. In every physics step it sets z, roll and pitch from the field model: ground 0, ramp 0 to 0.6 m
(|x| 3 .. 4, y 2.7 to -0.8, 9.73 deg), L1 0.6, L2 0.9. x, y and yaw stay with `planar_move`. Formulas of `br_gz_terrain`.
- The tier follows the ramp ends. Parameter `tier` 0|1|2 of the node `br_gazebo_terrain`: the mechanism writes it at the end of a
  climb, then the robot moves there in 1.6 s and the answer comes after that. For `br_fake.launch.xml`: `tier_node:=/br_gazebo_terrain`.
- It is not a drive test of the ramp: no gravity, no wheel slip on the slope, no tipping.

## Wheel odometry
`odom_source`, same names as `br_drive_gz`. Start at the zone pose, `ekf` and `fused` start at 0 with yaw 0 (as in `br_gz`).

## Sensors
All mounts (xyz and angle) are in `config/sensors.yaml`, the only place to change them. They are placeholders, the same as in `br_gz`.
- Lidar: 16 beams x 600, 5 Hz, -0.267 .. +40.244 deg, 0.3 .. 30 m, noise 0.01 m. Points without a hit are not in the cloud.
- `lidar_type` `gpu_ray` (default) or `ray`:

| | gpu_ray | ray (CPU) |
|---|---|---|
| gzserver, all sensors on | 25 - 27 % of one core, 570 MB | 35 - 39 % of one core, 1420 MB |
| real time factor | 1.00 | 0.89 - 0.93 (0.60 in one run with the lidar alone) |
| beam angles | one step off (2.70 deg up, 0.60 deg sideways), `br_gazebo_cloud` corrects it | right |
| own body | about 420 points per scan, `br_gazebo_cloud` drops them (`self_half` 0.32 m) | 0 |
| needs a display | yes | no |

- `gpu_ray` sees the visuals, `ray` sees the collisions. So the field mesh and the blocks also have a collision that only the
  lidar feels (`collide_bitmask` 0), then both see the same field. The invisible outer walls are 0.4 m high, below the lidar.
  If the lidar is mounted lower than 0.45 m, `ray` will see these walls (the real border is 0.1 m high).
- Own body: `gpu_ray` does not see things closer than 0.3 m. With the placeholder mount the lidar is inside of the robot frame, and
  the body mesh would hide 47 % of the rays. Measure the real mount before the maps from this sim are trusted.
- IMU: `/imu` is made by `br_gz_imu` from the true motion (`/odom_fast`, 200 Hz), like in `br_gz`: no noise, always level at `base_link`.
  The IMU sensor of Gazebo is on `/imu_gz`, only to look at: `planar_move` gives it peaks (100 m/s2 for 0.5 m/s in one step).
- `config/fastdds.xml`: larger shared memory for DDS. Without it a best effort subscriber (like `br_vision`) lost 1 image of 4.

## Related ROS topics
### Subscribed topics
- `/cmd_vel` `geometry_msgs/Twist` holonomic, body frame (argument `cmd_vel_topic`), input of the limiter
### Published topics
- `/odom` `nav_msgs/Odometry` 50 Hz, true pose (argument `odom_topic`)
- `/tf` odom -> base_link (argument `odom_tf`), `/tf_static` map -> odom identity (argument `static_map_odom`)
- `/cloud_raw` `sensor_msgs/PointCloud2` 5 Hz, frame `lidar_link` (`lidar_mode` 3d). `/scan` `sensor_msgs/LaserScan` 10 Hz (`lidar_mode` 2d)
- `/imu` `sensor_msgs/Imu` 200 Hz, frame `imu_link`. `/imu_gz` the same from the Gazebo sensor
- `/odom_fast` `nav_msgs/Odometry` 200 Hz, true pose, only for `br_gz_imu`
- `/cmd_vel_limited`, `/cmd_vel_wheel` `geometry_msgs/Twist` 50 Hz, body motion and wheel motion (before the slip)
- `/odom_wheel` 50 Hz, and one of `/odom_ekf`, `/odom_mecanum`, `/odom_deadwheel`, `/odom_fused` (argument `odom_source`)
- `/image_raw` `sensor_msgs/Image` 640 x 360, 10 Hz and `/camera_info`, frame `camera_optical_frame`
- `/clock` 200 Hz (`config/gazebo.yaml`)
- `/gazebo/model_states` true pose of all models

## Launch arguments
- `team` blue|red, `zone` A|B|R (start_A, start_B, L1_retry on L1)
- `gui` Gazebo window (false), `rviz` (false), `software_render` (false, true for a PC without a GPU)
- `lidar_mode` 3d|2d|none (3d), `lidar_type` gpu_ray|ray, `imu`, `camera` (true), `sensor_params` (`config/sensors.yaml`)
- `spawn_delay` (0 s, spawn_entity.py waits for the world by itself), `dds_profile`
- `drive_model` mecanum_a|ideal (mecanum_a), `mecanum_params` (`mecanum_a.yaml`, or `mecanum_map.yaml` for slow mapping)
- `odom_source` wheel|truth_wheel|ekf|mecanum|deadwheel|fused|none (wheel), `wheel_odom_params`, `dead_wheel_params`, `ekf_fused_params`
- `cmd_vel_topic`, `odom_topic`, `odom_tf`
- `drive_rate` update rate of `planar_move` in Hz (50, the seniors use 20)
- `footprint_width` (0.60), `base_link_height` (0.50, placeholder), `body_mesh`, `static_map_odom`, `world`

## How it works
- One rigid body moved by `planar_move`, like the seniors' sim. No gravity and 0.02 m over the floor, so no friction (same as `br_gz`).
- The robot looks 0.60 x 0.60 x 0.90 m, but the collision box is only 0.10 .. 0.42 m over the floor: the lidar will be at 0.5 m
  (placeholder) and must be outside of the box, and lower the tilted box would scrape on the ground at the lower ramp end.
- The robot does not touch the field mesh. It touches the floor, the outer walls, the sides of L1 and L2 and the ramp rails, same boxes as `br_gz`.
- The robot drives through the blocks.
- The robot is placed with `spawn_entity.py` of `gazebo_ros`.

## Measured on the development PC (WSL2, GTX 1660 Ti)
`test/drive_test.sh`, headless, 50 Hz `drive_rate`. Speed from the position and the sim time, after 0.5 s, `drive_model:=ideal`.

| test | command | real | error |
|---|---|---|---|
| x forward, x back | 0.5 m/s | 0.500 | below 0.01 % |
| y left, y right | 0.5 m/s | 0.500 | below 0.01 % |
| turn left, turn right | 1.0 rad/s | 1.000 | below 0.01 % |
| x and y, fast | 1.2 m/s | 1.200 | below 0.01 % |
| x, slow | 0.1 m/s | 0.100 | below 0.01 % |
| x and y together, yaw 30 deg | 0.5 m/s | 0.500 | below 0.01 % |
| arc 0.5 m/s with 1.0 rad/s, 3 s | end point | 0.010 m off | 0.67 % of the way (1.66 % with 20 Hz) |

Start pose error 0.000 m in all 6 zones. The robot stops at the wall, z stays at 0.500 m. Odometry 50.0 Hz, clock 200 Hz, real time factor 1.00.
With the window open: gzserver 20 % and gzclient 39 % of one core, 425 and 408 MB, 62 fps.

Lidar in the test room (`test/sensor_room.world`), 4 walls, 3 places, `gpu_ray`: distance error at most 0.004 m, mean distance of all
points to the walls 0.006 - 0.011 m. IMU at rest: acc z 9.81 m/s2, turning with 1 rad/s: gyro z 1.000 rad/s.
Rates in sim time, counted by a C++ subscriber: `/cloud_raw` 5.00, `/imu` 200.0, `/image_raw` 10.0 Hz.

With the limits (`drive_test.sh limits`): 1.000 m/s x, 0.630 m/s y (0.7 with slip 0.9), 1.429 rad/s, 0 to 1 m/s in 1.10 s, IMU peak 1.0 m/s2.

Ramp (`drive_test.sh ramp`), Blue and Red: ground, ramp, L1 around the L2 block, back down turned by 0.3 rad. Largest height error below 0.0001 m,
tilt 9.73 deg on the ramp. Stairs and L2 climb: z 1.100, 1.400, 1.100 m, 1.60 s, IMU peak 1.7 - 3.6 m/s2.
Error of the wheel odometry on this route, one run each (the error values in the params are placeholders):

| odom_source | L1, after 19.0 m | end, after 28.3 m | yaw at the end |
|---|---|---|---|
| wheel | 0.10 m | 0.41 m | 6.9 deg |
| ekf | 0.25 m | 0.50 m | 0.02 deg |
| mecanum | 0.24 m | 1.10 m | 11.6 deg |
| deadwheel | 0.25 m | 0.28 m | 6.4 deg |
| fused | 0.34 m | 0.19 m | 0.2 deg |

Full match, 180 s, 2 to 6 sims at once:

| start | score | blocks | way | stuck |
|---|---|---|---|---|
| Blue B (3 runs) | 310, 310, 300 | 10 | 45 m | 0 |
| Blue A (2 runs) | 285, 295 | 9 | 49 m | 0 |
| Blue L1 retry | 290 | 9 | 44 m | 0 |
| Red B (3 runs) | 305, 305, 305 | 10 | 54 m | 0 |

Older full matches (also in `br_gz`) have a too high score: PLACE did not name its block, so the robot never got empty
(2 blocks picked, 12 placed, score 330 - 340). Fixed in `br_bt`.
Way off the path: mean 0.01 m, max 0.08 - 0.24 m (max at the Transfer Area). Gap to the ramp rails: 0.19 m on the ramp, but only
0.03 - 0.04 m at the rail ends on L1. With the window: gzserver 41 %, gzclient 47 %, tracker 5 %, autonomy 5 % of one core.

# TODO
- The path passes the rail end (3.0, -0.80) with 0.03 m, a pose error of the localization will touch it
- Real mount of the lidar and the camera in `config/sensors.yaml`
- `/cloud` without the points of the own body, like `br_gz_cloud_filter`
