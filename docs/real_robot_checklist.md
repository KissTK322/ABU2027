# Real robot bring-up checklist

Everything below is a placeholder in the code today. Measure on the real BR, put the value in the file named in
the last column, rebuild, and run the tests again (`br_launcher/build_all.sh`, then `colcon test`).

## 1. Size and mounting

| What | How to measure | Where it goes |
|---|---|---|
| Footprint (stowed, at the start) | Tape, outer frame incl. bumpers. Must be <= 700 x 700 mm (rule) | `br_core/config/grid_params.yaml` `robot_radius` (half width) and `footprint_width` |
| Footprint (deployed, during play) | Same, arms/lift out | Note it in `docs/footprint.md`; the grid uses the stowed size |
| Lidar head height above the floor | Floor to the optical centre of the WLR-722Z | `base_link_height` in `br_autonomy/params/br_autonomy.yaml`, `br_fake_hw` tracker yaml, `br_gz` launch default |
| Lidar mounting angle | Upright or tilted? Inclinometer on the lidar top | `lidar_tilt` (br_gz), Cartographer Lua `tracking_frame`/TF. See `docs/localization_howto.md` (Lidar mounting) |
| Camera height and pitch | Floor to lens, angle to horizontal | `br_vision/params/br_vision.yaml` `mount_xyz`, `mount_rpy`; `br_gz/config/camera.yaml` |
| Camera calibration | Calibrate at the resolution you run | `br_vision/params/camera_*.yaml` |

Note: the camera must be higher than a complete tower top (0.9 m above its floor) to see the Sky colour from above.

## 2. Motion

| What | How | Where |
|---|---|---|
| Max speed forward / sideways / turn | Drive with the Drive page, log `/odom` | `br_core/config/time_model.yaml`, `br_gz/config/mecanum_a.yaml` |
| Acceleration | Step command, log speed | same files (`a_max`) |
| Mecanum side slip | Command 1 m sideways, measure real distance | `br_gz/config/mecanum_a.yaml` (`slip_y`) |
| Odometry scale | Drive 3 m straight, compare with tape | iRob controller params (after the measured-dt patch, odometry reads about half of before on the 100 Hz ETH interface) |
| Tracker tuning | Follow a grid path (cell centres) | iRob tracker yaml: in the sim `lookahead_distance` 0.15 (E12 sim value 0.6 cut corners by 0.24 m) |
| Ramp | Drive up and down with the yaw held on the ramp axis | check the robot never turns on the 1.0 m ramp |

## 3. Mechanism times

Time each 10 times, take the mean. Put them in `br_core/config/time_model.yaml` (pick_one, pick_two,
place_earth_layer0/1, place_sky, enter/leave Transfer Area, climb if used). The strategy results depend on these
most (place time +50 % cost about 64 points in the sim study).

Also time the TR: first delivery and time per block (`br_sim` scenarios `tr:` part).

## 4. Localization

1. Map the real field with the WLR-722Z (`docs/localization_howto.md`), all areas the BR uses (ground, ramp, L1).
2. Check the pose on L1: with an upright lidar the beams go over the field walls when the robot is on L1.
3. Check the start pose and the L1 retry pose with `/start_trajectory`.
4. Watch `localization_suspect` in `/br/world` (web Match page) during a test match.

## 5. Computer (Orange Pi 5 Pro)

| What | How | Target |
|---|---|---|
| CPU per process | `pidstat -u -p ALL 5` during a test match | br_autonomy < 3 %, total < 70 % |
| RAM | `free -m`, peak RSS of cartographer_node | stays well below the board RAM |
| Temperature | `cat /sys/class/thermal/thermal_zone*/temp` | no throttling during 3 min |
| Build | `build_all.sh` on the board (or cross build) | Release, no warnings |

## 6. Settings to check before a match

- `max_tier` (L1 now: ground + L1 only, no climb, no Mustika).
- `match_mode: true` in `br_web/config/web.yaml` (web test commands refused).
- PIN changed from the default.
- Team colour on the Launch/Ready page.
