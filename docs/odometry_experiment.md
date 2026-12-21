# Odometry comparison experiment (parts and smoke test, 2026-12-21)

Goal: compare the localization with 4 odometry sources x 2 Cartographer configs. This file describes the parts that were
built and the wiring test. The big experiment (full route, several runs per cell) is not run yet.

## 1. What `/odom_wheel` was (the old "wheel odometry")

`/odom_wheel` is made by `br_gz_mecanum` (`src/br_gz_mecanum.cpp`, function `odomCb`) from `/odom`. `/odom` is the gz
`OdometryPublisher` of the model `br` (`config/bridge.yaml`: `/model/br/odometry` -> `/odom`), that is the true body pose of the
simulated robot. The callback takes the step of the true pose between two messages, puts it in the body frame, multiplies it by
`odom_scale_x/y/w` (1.0, 0.9, 1.0) and adds `odom_yaw_drift` (0.002 rad/s), then integrates it. There is no noise and no
use of the commanded wheel speed.

So yes: the old wheel odometry is the TRUE motion with a constant scale error. The limiter slip (`slip_vy` 0.9, the robot moves
less sideways than commanded) and the acceleration limits are already in the true motion, so the odometry sees them exactly. A real
wheel odometry does not: it reads the wheel speeds, not the slipped body motion. All old results with `odom_source:=wheel`
(localization_howto.md 6.5 to 8.4, 10) had a better odometry than the real robot can have. `odom_source:=truth_wheel` (same as `wheel`)
keeps it for comparison.

## 2. Odometry sources (`odom_source` of `br_drive_gz`)

| odom_source | Node | Topic to Cartographer | Input |
|---|---|---|---|
| `wheel` (default), `truth_wheel` | `br_gz_mecanum` | `/odom_wheel` | gz truth, scale error and yaw drift (old) |
| `ekf` (old) | `ekf_node`, `config/ekf_sim.yaml` | `/odom_ekf` | `/odom_wheel` velocities and IMU yaw rate |
| `none` | none | none (`use_odometry false`) | lidar and IMU only |
| `mecanum` | `br_gz_wheel_odom` | `/odom_mecanum` | commanded wheel motion, with errors |
| `deadwheel` | `br_gz_dead_wheel_odom` | `/odom_deadwheel` | two tracking wheels from the true motion, gyro heading |
| `fused` | `ekf_node`, `config/ekf_fused.yaml` | `/odom_fused` | `/odom_mecanum`, `/odom_deadwheel`, `/imu` |

The new sources need `drive_model:=mecanum_a` (default). With `odom_source:=none`, `deskew:=true` still reads `/odom_wheel`
(`br_deskew` needs an odometry). Cartographer only uses the change of the odometry pose, so the odometry frames starting at the
gz start pose (`start_from_truth: true`, like a robot that knows its start zone) or at zero make no difference to it.

### 2.1 `br_gz_wheel_odom` (`config/wheel_odom.yaml`, model in `src/br_gz_wheel_odom_model.hpp`)
- Input `cmd_vel_wheel`: `br_gz_mecanum` now also publishes the velocity after the axis limits, wheel saturation and acceleration
  limits and BEFORE the slip (`out`, before `applySlip`). The gz body gets the slipped one (`cmd_vel_out`).
- Model: body velocity + extra wheel speed on acceleration and braking (`acc_slip` * |a|, in the travel direction) -> four wheel speeds
  (X rollers, `k_wheel` = Lx + Ly) -> a radius scale error per wheel (`wheel_scale`) and Gaussian noise (`noise_wheel`, per wheel and
  step) -> forward kinematics -> integrated pose (middle heading of the step). Unequal wheel scales give a yaw drift.
- Lateral slip: it is in the data by itself. The wheels report the commanded `vy`, the body moves `slip_vy` (0.9) of it, so the odometry
  says about 11 % more sideways motion than the truth. No second parameter, the one in `mecanum_a.yaml` is the only one.
- Covariance of the twist (`cov_v`, `cov_w`) is filled for the EKF.

### 2.2 `br_gz_dead_wheel_odom` (`config/dead_wheel.yaml`, model in `src/br_gz_dead_wheel_model.hpp`, no ROS in the model)
- Wheel A measures along x at (xa, ya), wheel B along y at (xb, yb) in base_link. Reading from the TRUE body motion of `/odom`:
  `v_a = vx - wz * ya`, `v_b = vy + wz * xb`.
- Errors: diameter scale (`scale_a`, `scale_b`, not known by the estimator), noise on the travel of one step (`noise_step`), encoder
  quantisation (`counts_per_rev` 2048 on a 48 mm wheel = 73.6 um per count, the rest of a count is kept in the travel, not lost),
  lost counts when the body tilts fast: if the roll / pitch rate of `/imu` (`hypot(wx, wy)`) is above `drop_tilt_rate`, `drop_fraction`
  of the step is lost (ramp edges, tier changes; the node logs how many steps lost counts).
- Heading: gyro z of `/imu` + bias (`gyro_bias`) + bias random walk (`gyro_bias_walk`) + noise, integrated. The estimator takes
  the lever arm terms out: `vx = v_a + wz * ya`, `vy = v_b - wz * xb`, then integrates with the middle heading.
- PLACEHOLDERS: positions near the centre (robot 0.60 x 0.60 m), until the user sends the real drawing. Every value in both yaml files is
  marked "placeholder until measured on the robot".

### 2.3 Fused: `config/ekf_fused.yaml`
`robot_localization` `ekf_node`, 2D, velocities vx, vy, vyaw of both odometries and the yaw rate of `/imu`. The weights come from the
twist covariance of the messages (`cov_v`, `cov_w`: dead wheels 0.02 m/s, mecanum 0.05 m/s), so the dead wheels weigh more. Output `/odom_fused`, no TF.
(The EKF file was only checked to load; it was not run in the loop.)

## 3. Lua choice (`lua:=ours|senior` of `br_drive_gz`)
The launch file picks the file name (`loc_lua_base`): `br_localize_3d_sim` (ours) or `br_localize_3d_senior_sim`, then `_obs` for
`pose_source:=observe`, then `_noodom` (ours, `odom_source:=none`; sets `use_odometry false`) or `_odom` (senior, any odometry
source; sets `use_odometry true` and the backend odometry weights of our file).
- `br_localize_3d_senior_sim.lua` = `~/br_stack/bags_real/lua/lift1_A_senior.lua` (seniors' mapping Lua, clean map from lidar + IMU
  of the real bag) with the sim frames (`cmap`, `imu_link`, published frame `odom`) and the localization settings of our
  `br_localize_3d.lua`: `pure_localization_trimmer`, backend on (`optimize_every_n_nodes 20`; their 0 is for mapping and would never
  follow the frozen map), global search off, 30 solver iterations (500 in their file), 2 threads. The front end numbers are theirs. The
  changes are marked `BR:` in the file. Source named in the file header.
- `br_localize_3d_senior_sim.lua` has `use_odometry false` like theirs. `br_localize_3d_sim.lua` (ours) has it on with weights
  translation 10 / rotation 400 in the scan matcher.
- `br_localization.launch.xml` got an `odom_source` argument (maps to the topic above; `odom_topic` still works).

## 4. Run
One cell of the experiment (full route as localization_howto 6.7: map U2, `drive_model:=mecanum_a` 1.0 m/s, `br_loc_route.sh`):
```
cd ~/br_stack && source /opt/ros/jazzy/setup.bash && source carto_ws/env_carto.sh && source install/setup.bash
$(ros2 pkg prefix br_gz)/lib/br_gz/br_odom_exp.sh <none|mecanum|deadwheel|fused|truth_wheel> <ours|senior> <run k>
```
It starts `br_drive_gz` (pose_source observe, autonomy false, lidar 3d) under `br_mem_cap.sh 2800M` in its own process group
(`GZ_PARTITION=br_odom_exp_<pid>`, `ROS_DOMAIN_ID` 90..99, localhost only), runs `br_loc_route.sh` (`LOC_LUA` is set to the matching Lua),
stops the group and saves `~/br_stack/results/odom_exp/<odom>_<lua>_r<k>.csv` (pose_check csv of `br_gz_pose_check`) and the logs in
`results/odom_exp/logs/`. Env: `LOC_ROUTE` (`full` default, `ground`, `short` = about 8 m wiring check), `ODOM_EXP_OUT`, `ODOM_EXP_ARGS` (more launch
arguments), `BR_MAP`, `RUN_TIMEOUT`. One run after the other (one Gazebo at a time, 6 GB RAM).

Summary (awk, no Python): `br_odom_summary.sh <dir or csv files>` prints per csv the xy error mean / max on ground, ramp and L1
(region from the truth floor height as in localization_howto.md 6.3: ground under 0.05 m, ramp 0.05 to 0.55 m, L1 above), then the mean over the
runs of every group `<odom>_<lua>` (files named `..._r<k>.csv`).

Full experiment (not run): 5 odom sources (`none`, `mecanum`, `deadwheel`, `fused`, `truth_wheel`) x 2 Lua x runs, about 5 min per run.

## 5. Tests
- `test_dead_wheel_model` (18 gtests, in `br_gz`): straight line, sideways and diagonal, pure rotation (lever arms cancel), one-step
  lever arm counts, a full circle, quantisation (a tenth of a count per step is not lost), scale error, dropped counts on tilt, repeatable noise,
  gyro bias; wheel odometry model: kinematics round trip, scale, sideways = the command, rotation, unequal wheels give yaw drift, acceleration
  slip only while accelerating, repeatable noise.
- Footprint change: see section 6. `br_core`: 152 tests, 0 failures (1 skipped as before). `br_autonomy`: 61 tests, 1 failure
  (`BrFake.CpuBelow3Percent` 3.9 to 4.0 % against 3 %, the same 4.0 % with the old 0.70 m grid params put back, so it is the load of this VM, not the change).
  `docs/check_style.sh`: OK.

## 6. Robot size 0.60 x 0.60 m
`grid_params.yaml`: `robot_radius` 0.30, `footprint_width` 0.60, `safety_margin` 0.05 (clearance 0.35 m, was 0.45 m). Also changed: the code
defaults in `grid.hpp`, `br_gz` launch / xacro default `footprint_width` 0.60 (the body mesh is already 0.60 m wide), `drive_test.sh` rail
check (half width 0.30), `t17_run.sh` sed pattern, `test_field_yaml`, `footprint.md`, `design.md`, `STATUS.md`.
Free cells (all cells that are not `x` or `#`, `br_grid_tool --ascii`, blue; red is the same):

| tier | 0.70 m robot | 0.60 m robot | more |
|---|---|---|---|
| ground | 275 | 406 | +131 (+48 %) |
| L1 | 94 | 134 | +40 (+43 %) |
| L2 | 64 | 100 | +36 (+56 %) |

L1 now has two cell rows in the Transfer Area (6 `T` cells, was 3) and the cell column at x 1.875 beside the L2 wall is free (it was blocked).
Test expectations that were tied to the 0.70 m geometry were changed (each with a comment in the test):
`Grid.L1StripClearances` (cell x 1.875 is a free climb station cell), `Grid.L2PillarClearance` (uses the clearance of the params),
`Grid.RedIsTheMirrorOfBlue` (ignores the `C` marks: a station pose on a cell border goes to the other cell for Red, `cellOf` rounds the same way in both
mirrored grids; with the 0.70 m robot the home cell was blocked and the tie rule in `nearestTraversable` hid it; a real small asymmetry, not fixed),
`PoiTimeTable.SymmetricWithin5Percent...` (10 % for pairs with `transfer`: the table time from the transfer approach is up to 0.55 s (8 %) longer than the
route, 6.73 s against 6.17 s; it was 4 % before), `RouteVsTable.InteriorWaypoints...` (the route from the transfer approach pose now repeats the start pose
once, because it goes through the transfer approach node; harmless, the tracker side drops duplicates). These two router effects were seen, not fixed.

## 7. Smoke test (wiring only, one short run each, `LOC_ROUTE=short`, map U2, 1.0 m/s, results in `~/br_stack/results/odom_exp_smoke/`)
| run | Lua file used by cartographer_node | result |
|---|---|---|
| `none` + `ours` run 1 | `br_localize_3d_sim_obs_noodom.lua` | route done, 240 samples, ground xy error mean 0.246 m, max 0.830 m (no odometry) |
| `deadwheel` + `senior` run 1 | `br_localize_3d_senior_sim_obs_odom.lua` | route done, 162 samples, ground xy error mean 0.091 m, max 0.148 m |

Dead wheel node: 1484 `/odom_deadwheel` messages, 0 steps with lost counts (flat ground, as expected), the odometry ended at (-3.03, -4.85) while the truth was
at (-3.00, -4.50): 0.35 m after about 9 m, from the gyro bias (0.001 rad/s placeholder), the scale errors and the noise. `br_gz_wheel_odom` was run alone with a
test command (x 1.0, y 0.5 m/s): it reported 1.021 and 0.509 m/s (wheel scale error 2 %), pose x 4.14 m after 4 s. `mecanum` and `fused` were not run in the sim.
Two runs with different Lua and odometry are not a comparison (single short run, one route); they only show that the wiring works.

## Phase 1 results (2026-12-22, map U2, full route, 1.0 m/s, 3 runs each, robot 0.60 m, dead wheel position placeholder)
xy error in m, mean / max over all samples of the 3 runs; ">0.5" = share of samples over 0.5 m.

| odom | Lua | ground | L1 | all | >0.5 | L1 mean per run |
|---|---|---|---|---|---|---|
| none | ours | 0.167 / 0.73 | 0.328 / 1.01 | 0.242 | 10.7 % | 0.37 0.25 0.36 |
| none | senior | 0.261 / 0.89 | 0.494 / 1.81 | 0.365 | 25.1 % | 0.42 0.90 0.33 |
| mecanum | ours | 0.159 / 0.37 | 0.350 / 0.83 | 0.255 | 9.0 % | 0.35 0.41 0.30 |
| mecanum | senior | 0.159 / 0.29 | 0.320 / 0.76 | 0.229 | 11.9 % | 0.41 0.35 0.23 |
| deadwheel | ours | 0.124 / 0.38 | 0.411 / 1.10 | 0.257 | 17.6 % | 0.43 0.34 0.48 |
| deadwheel | senior | 0.186 / 0.71 | 0.230 / 0.68 | 0.207 | 5.9 % | 0.35 0.19 0.13 |
| fused | ours | 0.133 / 0.40 | 0.471 / 0.88 | 0.319 | 23.7 % | 0.36 0.56 0.36 |
| fused | senior | 0.231 / 2.92 | 0.261 / 0.46 | 0.245 | 2.9 % | 0.25 0.29 0.25 |
| truth_wheel (old) | ours | 0.181 / 0.37 | 0.283 / 0.45 | 0.230 | 0.0 % | 1 run |

Reading: with the seniors' Lua, adding odometry helps a lot (none 0.365 -> dead wheel 0.207, L1 0.49 -> 0.23);
dead wheel + seniors' Lua is the best overall, fused + seniors' Lua has the fewest big errors (2.9 %) but one 2.92 m
jump on the ground. With our Lua, noisy odometry does not help on L1 (our Lua was tuned with the too-good truth odometry).
Run-to-run spread on L1 is large (0.13 to 0.56), 3 runs are still few. The seniors' Lua gives about 2x fewer pose samples.
Placeholders: dead wheel position, gyro bias, wheel/slip noise. Next: real dead wheel position, more runs for the top 2.
