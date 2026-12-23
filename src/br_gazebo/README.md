# br_gazebo

Gazebo Classic 11 simulation (ROS 2 Humble) of the ABU Robocon 2027 field with the Builder Robot. Same frames, topics and launch
arguments as `br_gz` (Gazebo Harmonic, ROS 2 Jazzy). Step A: field, robot and `cmd_vel`. No sensors yet, no ramp and no height change yet.

Build :
```
colcon build --packages-select br_gazebo
```
The field mesh and the robot mesh are taken from the source folder of `br_gz` (next to this folder), so do not delete `br_gz`.
It does not have to build. CMake stops with a message when a mesh is missing.

Run :
```
ros2 launch br_gazebo br_gazebo.launch.xml team:=blue zone:=A gui:=true
```
Test (gzserver only, no window) :
```
colcon test --packages-select br_gazebo
```

## /odom is not wheel odometry
`/odom` and the TF `odom -> base_link` of `planar_move` are the true pose of the robot in the sim, in the field frame, with no error.
Do not use them to say how good the localization is, and do not give them to Cartographer as wheel odometry. Only use them as the truth to compare with.

## The robot keeps the last command
`planar_move` has no timeout: when the commands stop (tracker closed or crashed) the robot drives on with the last one.
Measured: 0.3 m/s, then 3 s without a command, the robot moved 0.90 m. Always send a zero command at the end.
The mecanum limiter of step C will stop the robot when no command comes for 0.5 s (`cmd_timeout`, like in `br_gz`).
Until then every script must send a zero command when it ends, also on Ctrl+C, see `test/br_gazebo_drive_check.cpp`.

## Related ROS topics
### Subscribed topics
- `/cmd_vel` `geometry_msgs/Twist` holonomic, body frame (argument `cmd_vel_topic`)
### Published topics
- `/odom` `nav_msgs/Odometry` 50 Hz, true pose (argument `odom_topic`)
- `/tf` odom -> base_link (argument `odom_tf`), `/tf_static` map -> odom identity (argument `static_map_odom`)
- `/clock` 200 Hz (`config/gazebo.yaml`)
- `/gazebo/model_states` true pose of all models

## Launch arguments
- `team` blue|red, `zone` A|B|R (start_A, start_B, L1_retry on L1)
- `gui` Gazebo window (false), `rviz` (false), `software_render` (false, true for a PC without a GPU)
- `cmd_vel_topic`, `odom_topic`, `odom_tf`: to put a limiter in front of `planar_move`, give it the output topic of the limiter
- `drive_rate` update rate of `planar_move` in Hz (50, the seniors use 20)
- `footprint_width` (0.60), `base_link_height` (0.50, placeholder), `body_mesh`, `static_map_odom`, `world`

## How it works
- One rigid body moved by `planar_move`, like the seniors' sim. No gravity and 0.02 m over the floor, so no friction (same as `br_gz`).
- The robot looks 0.60 x 0.60 x 0.90 m, but the collision box is 0.4 m high: the lidar will be at 0.5 m (placeholder) and must be outside of the box.
- The field mesh is visual only. Collision is the floor, the outer walls, the sides of L1 and L2 and the ramp rails, same boxes as `br_gz`.
- The blocks have no collision. The robot stays at the height of its start tier.
- The robot is placed with `spawn_entity.py` of `gazebo_ros`.

## Measured on the development PC (WSL2, GTX 1660 Ti)
`test/drive_test.sh`, headless, 50 Hz `drive_rate`. Speed from the position and the sim time, after 0.5 s.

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

# TODO
- Step B: lidar 16 x 600 at 5 Hz, IMU 200 Hz, camera
- Step C: mecanum limiter, height on the ramp and L1, dead wheels
