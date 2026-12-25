# 3D localization how-to (T14a, design D5)

Files: `br_autonomy/lua/br_localize_3d.lua` (localization), `lua/br_start_blue_A.lua` (Option L example),
`launch/br_localization.launch.xml`. Build notes: `docs/cartographer_build.md`.

> Note (2026-12-21): in all sim results of sections 6.5 to 8.4 and 10 the wheel odometry (`/odom_wheel`) was made from
> the gz truth body motion (scale error and yaw drift only, no noise, slip seen perfectly), so it was better than the
> real robot can have. Realistic odometry models and the comparison are in `docs/odometry_experiment.md`.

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
1. Map: `ros2 launch br_gz br_map_gz.launch.xml` writes `~/br_stack/maps/abu2027_sim_3d_U.pbstream` (about 8 minutes).
2. Localize and play: `ros2 launch br_gz br_drive_gz.launch.xml pose_source:=cartographer lidar_mode:=3d pose_check:=true` (web profile `carto_gz`).
   The autonomy starts the trajectory with the zone pose relative to the map origin: `localization.origin` = start_B in the field frame (set by the launch). The sim map
   starts at start_B, so the relative pose is the zone pose minus that origin. On the real robot the origin stays 0 (the map starts at the field origin).
3. Lessons that apply to the real robot too: (a) do not feed the whole flat floor to the 3D scan matcher together with a few wall points, it pins xy; (b) points inside the body
   range (self hits) and inf / nan points must be removed before Cartographer; (c) the IMU must not see teleports of the robot; (d) `relative_to_trajectory_id` composes with the
   first node pose of that trajectory, so a map whose first node is not at the identity doubles the start pose.
Measured in the sim: ground mean error 0.07 m after 20 s, ramp top / L1 / L2 not reliable (z off 0.2 to 0.4 m), Cartographer 7 to 12 % of one core, 96 to 137 MB.

### 6.1 RAM and CPU of cartographer_node (lidar mounting study, this VM: 6 GB, 8 cores)
Run: `br_drive_gz pose_source:=observe lidar_mode:=3d`, 60 s ground lap on the gz truth, `cartographer_node` RSS and CPU read from `/proc` every second.
Every run under `br_mem_cap.sh 2800M`. Maps: U (lidar upright), T (tilted 20 deg nose down). `_crop40` is the same map without the grid cells farther than 40 m from the
submap origin (see 6.2).

| run | Lua | map | peak RSS | CPU (mean, max of one core) | result |
|---|---|---|---|---|---|
| before | original `br_localize_3d_sim.lua` | U | 2.1 to 2.5 GB, killed by the cap (or std::bad_alloc) 2 to 5 s after the first motion (5 runs) | 110 to 165 % at the peak | OOM kill |
| before | original | T | over 2.4 GB, killed by the cap while loading the map | 94 % | OOM kill (the map alone needs 2.65 GB, measured with cartographer_node alone) |
| after | global search off | U | 646 MB | 7.2 %, 37 % | lap done, mean xy error 0.17 m |
| after | global search off | U_crop40 | 127 MB | 7.4 %, 15 % | lap done, mean xy error 0.16 m |
| after | global search off | T_crop40 | 141 MB | 8.1 %, 14 % | lap done, mean xy error 0.19 m |
| (check) | original (global search on) | U_crop40 | 175 MB | 9.5 %, 39 % | lap done, mean xy error 0.18 m |

### 6.2 Why cartographer_node grew (found with a malloc trace, no guess)
Two causes, both in the data and the pose graph, not in the local scan matching:
1. Global localization search. `br_localize_3d.lua` keeps the Cartographer default `global_sampling_ratio` and `global_constraint_search_after_n_seconds = 20`.
   Once the robot moves, the first node triggers `MatchFullSubmap` against the frozen submaps: one `std::vector` of 4 GB (`GenerateLowestResolutionCandidates`) in one call.
   The trajectory start pose is given, so the search is not needed. `br_localize_3d_sim.lua` now sets `global_sampling_ratio = 0`.
2. The two sim maps contain junk. In map U the submaps 22 and higher, in map T the submaps 35 and higher (the L1 and L2 part of the mapping route, where the local
   scan matcher had diverged) have grid cells hundreds of metres from the submap origin (extents up to 328 m in U, 558 m in T, the lidar reaches 30 m). Cartographer
   doubles the grid index range for every far cell, so one submap needs 128 MB. Loading U takes 630 MB, loading T takes 2.65 GB (cartographer_node alone).
   55 % (U) and 63 % (T) of the grid cells are such far cells. Cells farther than 40 m from the submap origin cannot be real data, so the files
   `abu2027_sim_3d_U_crop40.pbstream` and `abu2027_sim_3d_T_crop40.pbstream` were made from U and T with a throwaway script (not in the repo, nothing else changed:
   same submaps, nodes, constraints and poses). Loading then takes 50 to 90 MB. The originals are untouched.
   The junk submaps themselves (inside 40 m but wrong) are still in the maps. A remap with a stable L1 / L2 part is the real fix.
Other values checked and not the cause: `branch_and_bound_depth`, `max_constraint_distance`, `sampling_ratio`, `optimize_every_n_nodes` (no optimization at all still grew),
voxel filter sizes, `max_range`, `num_range_data`, trimmer. Accuracy did not change with `sampling_ratio` 0.3, `optimize_every_n_nodes` 10, voxel 0.1 or lower match scores
(ground lap mean error 0.17 to 0.18 m in all of them), so the original values are kept. Only 77 to 96 points per scan are left for the constraint matching
(upright lidar, after the 0.2 m voxel filter).

### 6.3 Measurement U vs T (localization only on the frozen maps, 3D lidar WLR-722Z fan)
Run: `br_drive_gz pose_source:=observe autonomy:=false lidar_mode:=3d`, `br_loc_route.sh` (ground lap, ramp, L1 loop), gz truth drives, `br_gz_pose_check` csv
(estimate on `/tf_carto` against the gz truth), maps `_crop40`, tilt 0 (U) and 0.349 rad (T). Region from the truth floor height: ground under 0.05 m, ramp 0.05 to 0.55 m, L1 above.
z error = estimated z minus truth z. "z off" = share of the region time that |z error| is above 0.3 m for a run longer than 3 s. The ground time includes the standing time
(start, waits between paths), so it is longer than the driving time.

| lidar | region | time (s) | xy mean (m) | xy max (m) | yaw max (deg) | z error mean (m) | z error max abs (m) | z off > 0.3 m for > 3 s |
|---|---|---|---|---|---|---|---|---|
| U upright | ground | 99.2 | 0.223 | 0.432 | 5.6 | -0.04 | 0.20 | 0 % |
| U upright | ramp | 3.1 | 0.228 | 0.620 | 6.8 | +0.02 | 0.08 | 0 % |
| U upright | L1 | 66.9 | 6.42 | 14.04 | 178.7 | +0.97 | 2.74 | 43 % |
| T tilted 20 deg | ground | 78.4 | 0.199 | 0.692 | 10.9 | -0.46 | 1.14 | 66 % |
| T tilted 20 deg | ramp | 3.3 | 1.31 | 3.55 | 30.6 | -1.20 | 2.57 | 100 % |
| T tilted 20 deg | L1 | 76.2 | 202.9 | 404.6 | 53.3 | +195 | 396.8 | 100 % |

Lidar points per scan (9600 beams, 600 x 16) that hit anything (finite points before the br_gz_cloud_filter), by truth region, mean over the scans:

| lidar | region | scans | points that hit | share of 9600 | after min range 0.9 m (kept) |
|---|---|---|---|---|---|
| U upright | ground | 499 | 715 | 7.4 % | 445 |
| U upright | L1 | 335 | 59 | 0.6 % | 59 |
| T tilted | ground | 394 | 1782 | 18.6 % | 673 |
| T tilted | L1 | 382 | 1074 | 11.2 % | 207 |

Reading: upright on L1 sees almost nothing in the sim (59 points per scan). The sim has no venue and no ceiling, the beams go up (0 to 40 deg) and leave over the
field walls; the real hall has a ceiling and walls that would give points. This number must not be carried to the real robot. T sees 10 to 20 times more points on L1,
but in this sim run T lost the pose (z drifted down 0.5 m already on the ground, then the estimate ran away on the ramp and L1: it was not stopped, so the L1 rows
of T are the error of a lost localization, not a drift rate). The T result may come from this map (floor dominated, junk submaps) and the sim Lua tuned on U, not from the tilt itself.

### 6.4 Full match with Cartographer as the pose source (`pose_source:=cartographer`, `drive_model:=mecanum_a`, `t_end:=180.0`, blue, start_B)
One run each, maps `_crop40`, 3D lidar fan, `br_mem_cap.sh 2800M`, `max_tier L1`. The score is `score_estimate` of `/br/world` polled every 8 s (final value after the autonomy ended).
Stayed localized = `br_gz_pose_check` against the gz truth. Stall = the truth stands still (under 0.03 m/s, 1 s mean) for 10 s or longer.

| lidar | final score | localized until | xy error then | tier (z) wrong | stalls | cartographer_node peak RSS, CPU |
|---|---|---|---|---|---|---|
| U upright | 40 | 35 s into the match (sim t = 50 s, on the ramp); error 0.5 m, then 1.0 m within 1 s; max 2.9 m | 0.08 m on the ground, 0.34 m on the ramp, 1.7 m mean on L1 | 74 % of the checked time (from t = 48 s, z of the estimate was 2.2 m too high on L1) | 11 s (t = 53), 19 s (t = 65), 10 s (t = 89) and one from t = 123 s to the end (190 s, the robot on L1 at (1.3, -2.7), 5 paths sent, 2 reached) | 130 MB, 7.7 % mean, 16 % max |
| T tilted 20 deg | 30 | 3 s into the match (sim t = 18 s, when the robot starts to drive); error 9.9 m afterwards, the z of the estimate 2.4 m too high | lost from the first move | 99 % | one from t = 54 s to the end (245 s, robot on the ground at (-1.6, -3.4), 1 path sent, 0 reached) | 117 MB, 7.0 % mean, 13 % max |

The score is only the fake mechanism and fake TR driven by wrong tier decisions, it is not a measure of the lidar. Neither mounting plays a match on the cartographer pose here.

Note on the T rows (6.1, 6.3, 6.4): not continued. The team keeps the lidar upright, the default map is U. The T numbers look like a configuration error (the tilt is not
reflected in the TF / Lua of the localization run: z of the estimate drifts 0.5 m on the ground already), not a mounting result. Do not use them to compare mountings.

### 6.5 Wheel odometry in the localization (upright lidar, map U_crop40, full route, `drive_model:=mecanum_a` at 1.0 / 0.7 m/s)
`br_localize_3d_sim.lua` now has `use_odometry = true` fed with `/odom_wheel` of `br_gz_mecanum` (slip, yaw drift; z set to 0 as real wheels give no height;
`br_localization.launch.xml` arg `odom_topic`, set by `br_drive_gz` to `/odom_wheel`). Scan matcher translation_weight 10, rotation_weight 400, backend odometry weights 10.
Global search stays off. Per region (the full route, same method as 6.3):

| run | ground xy mean / max (m) | ramp xy mean / max (m) | L1 xy mean / max (m) | L1 yaw max (deg) | L1 z error max (m) | cartographer_node RSS peak, CPU mean |
|---|---|---|---|---|---|---|
| before (lidar + IMU) | 0.223 / 0.432 | 0.228 / 0.620 | 6.42 / 14.04 | 178.7 | 2.74 | 127 MB, 7.4 % |
| odometry, TW 10, RW 400 | 0.222 / 0.480 | 0.113 / 0.362 | 0.282 / 0.446 | 11.5 | 0.23 | 132 MB, 7.6 % |
| odometry, TW 10, RW 400, optimize every 5 nodes, sampling 0.3, loop weight 1e4 | 0.211 / 0.500 | 0.140 / 0.299 | 0.275 / 0.499 | 12.0 | 0.26 | not sampled |
| odometry, TW 1, RW 400 | 0.150 / 0.582 | 0.208 / 0.336 | 0.378 / 0.724 | 11.9 | 0.61 (35 % of L1 time z off) | not sampled |

The odometry removes the lost tracking on L1. Pose rate on `/tf_carto`: 25.0 Hz (`ros2 topic hz`, min 0.021 s, max 0.059 s between messages).

Why the ground error stays near 0.2 m: it is the map, not the tuning. The nodes of the U map trajectory (map frame moved to the field frame) are 0.1 to 0.25 m off the driven
route in the north part and their z is 0.37 to 0.47 m instead of 0.5 m. The matcher constraints differ by 0.07 to 0.11 m from the start on, and a standing robot at (3.5, 3.2)
sits 0.35 m and 4.7 deg off the truth because the map is warped there. Tuning the weights, the sampling ratio or the voxel size did not move it (0.15 to 0.22 m).
A remade map with a 10 times stronger odometry weight in `br_map_3d_sim.lua` was tried (53 submaps, no far junk) and was worse (map nodes up to 1.0 m off the route,
z up to 0.79 m): not kept, the Lua is back to the old values. The target ground / ramp mean xy < 0.10 m is NOT reached with the existing map; it needs a better mapping run.

### 6.6 Final Lua (odometry on) at full speed, wheel odometry directly vs EKF (`odom_source:=ekf`, `br_gz/config/ekf_sim.yaml`)
Full route, map U_crop40, 1.0 / 0.7 m/s (tracker walk_max_vel 1.0), one run each, so differences of 0.03 m are noise. Pose check `age` = sim now minus the stamp of the newest pose
(sampled by a 10 Hz timer, so up to 0.1 s of the number is the sampling).

| odometry input | ground xy mean / max (m) | ramp xy mean / max (m) | L1 xy mean / max (m) | max yaw (deg) | z error max (m) ground / ramp / L1 | wrong tier samples | RSS peak, CPU mean |
|---|---|---|---|---|---|---|---|
| wheel `/odom_wheel` | 0.267 / 0.537 | 0.266 / 0.368 | 0.209 / 0.451 | 11.9 | 0.09 / 0.12 / 0.14 | 0 of 1158 | 133 MB, 8.0 % |
| EKF `/odom_ekf` | 0.209 / 0.569 | 0.185 / 0.370 | 0.158 / 0.381 | 10.4 | 0.16 / 0.36 / 0.37 | 235 of 1228 | 134 MB, 9.0 % |

The EKF gives a little smaller xy error but a worse z (ramp and L1 z up to 0.37 m off, tier wrong 19 % of the time). Both are planar (z = 0 in the odometry), so the z
difference is the scan matcher using a different prior, not the EKF itself. Default stays `odom_source:=wheel` for now.

### 6.7 Speed sweep (final Lua, `odom_source:=wheel`, full route, map U_crop40, one run per row)
Speed = `vmax_x` (forward) with `vmax_y` scaled 0.7 times and the tracker `walk_max_vel` set to the same value in temporary copies of `mecanum_a.yaml` and `irob_maneuv3r_sim_br.yaml`
(the repo files are not changed; 1.0 m/s is the repo default). Slip case: `slip_vy` 0.8 and `odom_scale_x` 0.95 (the model has no forward slip parameter, this makes the
wheel odometry report 5 % less forward motion than the truth).

| speed | ground xy mean / max (m) | ramp xy mean / max (m) | L1 xy mean / max (m) | max yaw (deg) | pose age (s) mean / max |
|---|---|---|---|---|---|
| 0.5 m/s (0.35 sideways) | 0.202 / 0.418 | 0.130 / 0.277 | 0.249 / 0.512 | 12.6 | 0.027 / 0.044 |
| 1.0 m/s (0.7 sideways) | 0.267 / 0.537 | 0.266 / 0.368 | 0.209 / 0.451 | 11.9 | 0.018 / 0.040 |
| 1.5 m/s (1.0 sideways) | 0.231 / 0.493 | 0.281 / 0.391 | 0.319 / 0.636 | 12.2 | 0.019 / 0.044 |
| 1.5 m/s, stronger slip | 0.229 / 0.440 | 0.217 / 0.293 | 0.266 / 0.569 | 13.1 | 0.023 / 0.356 |
| 1.5 m/s, EKF input | 0.281 / 0.557 | 0.304 / 0.417 | 0.364 / 0.664 | 15.0 | not read |

Reading: the error does not grow clearly with the speed (0.2 to 0.3 m everywhere, the single runs differ by about 0.05 m), it is set by the map (6.5). L1 is a little worse at 1.5 m/s
(0.32 against 0.21 to 0.25 m). The EKF gave no gain at 1.5 m/s, so `odom_source` stays `wheel`. The robot speed was not reduced anywhere; what limits it in the sim is the tracker and
mecanum limits (acceleration 1 m/s^2), not the localization. Pose rate on `/tf_carto` 25.0 Hz (`pose_publish_period_sec` 0.04). Pose age when the tracker reads it
(the newest pose stamp against the sim clock, read by a 10 Hz timer): about 0.02 s mean, up to 0.044 s, once 0.36 s in the strong slip run. Not measured: the latency between the lidar scan time and the pose.

Lidar stamping (finding, not implemented, next task): the real WLR-722Z driver (`wlr_ros2.cpp`, around line 965) fills x, y, z, intensity and ring per point, no per-point time,
and stamps the whole 0.2 s scan with the publish time (`now()` after the 600th packet). At 1 m/s the scan is skewed by up to 0.2 m and the stamp is about 0.1 s late
(mean time of the points is 0.1 s earlier). The sim lidar does neither: gz raycasts all 9600 beams at one instant and `br_gz_cloud_filter` copies that stamp, so no skew and no delay.
The sim is therefore too good on this point; a stamp delay of 0.1 s and a motion skew should be added to the sim cloud before the real Lua weights are trusted. Done in section 8 (`br_deskew`, driver like sim lidar).

### 6.8 Full match, final configuration (U upright, map U, `pose_source:=cartographer`, `drive_model:=mecanum_a` 1.0 / 0.7 m/s, `t_end:=180.0`, wheel odometry input)
| result | value |
|---|---|
| score (`score_estimate`, fake mechanism and TR) | 250 (was 40 with lidar + IMU only) |
| stayed localized | yes, the whole match: xy error max 0.53 m, never over 0.5 m for 5 s; L1 252 s (truth) mean 0.216 m, max 0.529 m; ramp mean 0.235 m; ground (27 s) mean 0.131 m, max 0.443 m |
| yaw error max | 13.1 deg (on L1) |
| tier from the estimated z wrong | 86 of 2806 samples (3 %); on the ground the z of the estimate is 0.22 m low (the map z is off, 6.5) for 12.7 s with error over 0.3 m |
| stalls (truth still, 10 s or more) | one, from t = 183 s to the end (the match is over at 180 s) |
| paths | 19 sent, 15 goals reached |
| cartographer_node | map U (not cropped, global search off): peak RSS 655 MB, CPU 8.1 % mean, 22 % max of one core |

Targets of the lead: ground and ramp mean xy < 0.10 m not reached (0.13 to 0.27 m, map limited, 6.5), L1 mean xy < 0.15 m not reached (0.16 to 0.32 m, 0.216 m in the match),
no lost tracking in the full match: reached. RAM below 1 GB: reached (130 MB with the cropped map, 655 MB with the original map U).

## 7. Better sim map U2 and the reference point reset

### 7.1 Map U2 (`maps/abu2027_sim_3d_U2.pbstream`, `br_map_gz.launch.xml`, now the default of `br_drive_gz`, `carto_gz` and `localize_test.sh`)
Made with the repo route (`scripts/br_map_route.sh`): both directions on the ground (two laps against each other), L1 three times (clockwise, anticlockwise, clockwise), the L2 loop and the way down
with one more ground lap, so every part is seen at least twice. Tracker and mecanum model at 0.5 m/s (`irob_maneuv3r_sim_map.yaml`, `mecanum_map.yaml`), wheel odometry `/odom_wheel` as the odometry input
(the same input as the localization), `max_range` 15 m in `br_map_3d_sim.lua` (was 30 m, the field is 11 x 11 m). All other Lua values are the old ones. About 11 minutes, RAM about 1.4 GB for the whole run
(`br_mem_cap.sh 2800M`). Junk check with a small tool that reads the pbstream (cells of every submap against the submap origin, not in the repo):

| | map U (old) | map U2 |
|---|---|---|
| submaps | 111 | 45 |
| file | 6.9 MB | 8.9 MB |
| far cells (more than 40 m from the submap origin) | 55 % of the cells, submaps 22 and higher, up to 345 m | 0 |
| farthest cell | 345 m | 18.0 m |
| node z (map frame, ground 0, L1 0.6) | 0.37 to 0.47 m instead of 0.5 m in the north part (6.5) | ground mean -0.02 m (-0.16 .. +0.27), L1 and ramp nodes mean 0.66 m |

So U2 needs no crop (`_crop40`), loading takes about the same RAM as the cropped U. Measured with the method of 6.3 / 6.5 (`pose_source:=observe`, `br_loc_route.sh` full route, `drive_model:=mecanum_a` 1.0 / 0.7 m/s,
wheel odometry, the old Lua, same day, one run each, the pose check csv against the gz truth; z error = estimate minus truth):

| map | ground xy mean / max (m) | ramp xy mean / max (m) | L1 xy mean / max (m) | z error max ground / ramp / L1 (m) | max yaw (deg) |
|---|---|---|---|---|---|
| U_crop40 | 0.228 / 0.533 | 0.159 / 0.375 | 0.198 / 0.363 | 0.142 / 0.339 / 0.310 | 11.4 |
| U2 | 0.115 / 0.459 | 0.177 / 0.272 | 0.206 / 0.357 | 0.101 / 0.136 / 0.123 | 7.1 |
| U2, second run | 0.083 / 0.457 | 0.237 / 0.374 | 0.159 / 0.403 | 0.166 / 0.314 / 0.237 | 6.5 |

Reading: the ground error halves (0.23 to 0.08 .. 0.12 m) and the z error on the ramp and L1 is smaller, the ramp and L1 xy error is the same. The two U2 runs show the run to run spread
(0.03 to 0.06 m). The target ground and ramp mean xy < 0.10 m is reached once (0.083 on the ground), not in the other run (0.115); L1 < 0.15 m is not reached (0.16 to 0.21 m). U2 is the default because
the ground and z are better and nothing is worse by more than the spread. A second U2 made earlier on the same route without the L2 loop (and with a tuned mapping Lua) gave 0.109 / 0.164 / 0.238 m; it is not kept.

### 7.2 Lua tries on the map U2 (not kept)
Same map, same route (`br_loc_route.sh` full, 1.0 m/s), one run each. The variants changed the localization Lua only (gravity time constant 100 and rotation weight 1e4 in the scan matcher, a small search window
0.6 m / 0.3 m / 5 deg for the constraints to the frozen map, `max_range` 15, and combinations of these; the exact files of b, c and e are not in the repo).

| Lua | ground xy mean (m) | ramp xy mean (m) | L1 xy mean (m) | L1 xy max (m) |
|---|---|---|---|---|
| old (in the repo), run 1 | 0.083 | 0.237 | 0.159 | 0.403 |
| old, run 2 (7.1) | 0.115 | 0.177 | 0.206 | 0.357 |
| new (gravity 100, rotation 1e4, small search window, max_range 15) | 0.128 | 0.212 | 0.193 | 0.296 |
| lua_b | 0.134 | 0.302 | 0.287 | 0.472 |
| lua_c | 0.146 | 0.233 | 0.189 | 0.305 |
| lua_e | 0.129 | 0.242 | 0.218 | 0.387 |

No variant is better than the old Lua beyond the run to run spread of 0.03 to 0.06 m, so the Lua files are as before (only `max_range` 15 in the mapping Lua).

### 7.3 Reset at a reference point (`loc_reset`, `ref_reset.cpp`, test `test_ref_reset`, 12 tests)
When the BT has driven to the Transfer Area, the robot stands for 1 s, the scan has enough points and the localization is suspect or the estimate is off the expected pose (xy 0.12 m, z 0.12 m),
the autonomy finishes the trajectory and starts a new one at the expected pose. One check per arrival, every check is logged (`LOC_RESET_CHECK`).
Found in the first full match with it on (map U2): the reset fired at 63.9 s with xy residual 0.041 m, z 0.07 m and yaw residual 0.42 rad. The robot stands off the yaw of the path end, the truth yaw was
-0.34 rad, the reset put the yaw at 0, the estimate was then 0.4 to 0.6 m off for the rest of the match and the robot stalled on L1 (score 70). So: yaw is no longer a trigger (`loc_reset.yaw_rad` 0 = off, the old 0.09 is gone)
and the reset keeps the estimated yaw; x, y and z are taken from the expected pose. Two new unit tests cover this.

Full match, `pose_source:=cartographer`, map U2, old Lua, `drive_model:=mecanum_a` 1.0 / 0.7 m/s, `t_end:=180.0`, `loc_reset` as given, one run each:

| | reset on | reset off |
|---|---|---|
| final score (`score_estimate`) | 250 | 260 |
| stayed localized (xy error never over 0.65 m, no stall of the estimate) | yes | yes |
| xy error mean / max (whole match) | 0.168 / 0.602 m | 0.211 / 0.593 m |
| L1 xy mean / max | 0.167 / 0.602 m | 0.216 / 0.559 m |
| samples with xy error over 0.5 m | 21 of 2241 | 9 of 3010 |
| tier from z wrong | 20 of 2202 | 75 of 2968 |
| checks and resets | 1 check (146 s), residual xy 0.011 m, no reset | none (off) |

The reset did not fire in the final pair (the estimate was 0.011 m from the expected pose at the check), so on and off differ only by the run to run noise. Two earlier pairs with a tuned Lua gave
score 30 (on, no reset fired) and 250 (off): a match differs by 200 points from run to run on its own (the robot stalls on L1 in some of them). The effect of the reset itself is therefore not shown; the unit tests
and the log of the bad reset above are the evidence that it does what it should. It stays `enabled: false` on the real robot.

### 7.4 Correction with the Central Pillar (`loc_fix`, `pillar_pose.cpp`, test `test_pillar_pose`, 9 tests)
On L1 the upright lidar (1.1 m high) sees no rail and no wall of the field. It sees the Central Pillar (28 to 37 points at 3.4 m) and the towers, and the towers are not in the map.
So nothing holds the yaw: Cartographer turns slowly around the pillar (6 deg = 0.35 m at the Transfer Area), also while the robot stands (2 to 3 cm per second).
A restart of the trajectory at the measured pose did not help for long, after 10 s the error was 0.06 to 0.22 m again.

`loc_fix` measures the pose without Cartographer in every scan (circle fit on the pillar + yaw of the gyro) and puts the difference into `map -> cmap`.
Full matches in Gazebo Classic with the opponent, gyro with a constant error of 0.1 deg/s (`gyro_bias_z:=0.00175`), error against the truth on L1:

| | mean | 95 % | max |
|---|---|---|---|
| off, seed 1 | 0.364 | 0.853 | 0.886 m |
| on, seed 1 | 0.020 | 0.067 | 0.140 m |
| on, seed 3 | 0.019 | 0.065 | 0.122 m |
| on, seed 4, bias the other way | 0.019 | 0.076 | 0.110 m |
| on, seed 2, red | 0.020 | 0.074 | 0.186 m |

Costs about 4 % of a core more in br_autonomy_node (200 Hz IMU, on the PC).
Not measured on the robot. The gyro of the sim has no noise and no scale error, the lidar has no skew. The yaw starts from the zone pose, so a robot that stands 1 deg off is 0.06 m off on L1.
A hall with walls in the map should hold Cartographer better than the empty sim (not tested with loc_fix).

## 8. Lidar deskew (`br_deskew`) and a sim lidar like the real driver
Cause (see the lidar stamping finding in 6.7): the E12 driver stamps the whole 0.2 s scan with `now()` after the last packet and has no time per point. `br_deskew`
(`src/br_stack/br_deskew`, README there) takes the time of every point from its azimuth (600 packets, 0.6 deg each, packet order), moves it with the odometry to the
base pose at the scan end (scan end = stamp - `latency`) and publishes the cloud in the base frame with the scan end as stamp. Arg `deskew:=true|false` in
`br_robot.launch.xml` (default false, until it is tried on the robot: the real `latency` and the first packet azimuth are not known) and `br_drive_gz.launch.xml`.
On the robot the localization reads `/cloud_deskew` then (`points_topic`), the driver stays on `/cloud`. Set `deskew_odom_topic` to the odometry the localization gets.

### 8.1 Unit tests (synthetic scans of a room, generated like the driver: packet order, ring offsets, optical offset, per-packet pose)
Walls seen while moving (base pose at the end 1.0 0.5 0.3 rad), distance of every deskewed point to the true wall, max over the 9600 points:

| motion | raw (mount only) | deskewed |
|---|---|---|
| 1.0 m/s forward | 0.191 m | 0.0000 m |
| 1.5 m/s forward | 0.286 m | 0.0000 m |
| 1.5 m/s sideways | 0.260 m | 0.0000 m |
| rotating 1 rad/s | 0.628 m | 0.0000 m |
| rotating 2 rad/s | 0.950 m | 0.0000 m |
| 1.0 m/s and 1 rad/s | 0.658 m | 0.0000 m |
| 1.5 m/s and -1.5 rad/s | 0.861 m | 0.0001 m |

Same result with constant velocity mode, a tilted mount, the other turning direction, empty packets at both ends (30 and 30: under 1 cm; 25 and 40: under 3 cm,
the missing part is split half to each end), and scans with points in a small sector (start azimuth set or learned from a full scan). The node test checks that the output stamp
is the scan end, the frame is the base frame, `fix_stamp:=false` keeps the stamp and `enable:=false` passes the cloud on. Run: `colcon test --packages-select br_deskew`.

### 8.2 CPU (this VM, Release, 9600 points at 5 Hz, odometry at 50 Hz)
Deskew math alone: 1.1 to 1.6 ms per scan = 0.6 to 0.8 % of one core. The whole node (receive 230 kB, deskew, publish, `br_deskew_bench` as the source, 30 s from `/proc`):
3.3 to 3.6 % of one core with `mode: interpolate` or `velocity`, and 2.7 to 3.5 % with `enable:=false` (the cloud only passes through). So about 3 % of it is Fast DDS
moving the 230 kB cloud in and out (the same for any node on the cloud, cpu_bottlenecks.md 8), the deskew adds under 1 %. The real cloud has 32 byte points (307 kB), so expect a little more.

### 8.3 Sim lidar like the driver (`br_gz_cloud_filter`, README of br_gz)
`lidar_driver_like:=true` gives packet order and the stamp scan end + `lidar_delay` (0.01 s), `lidar_skew:=true` moves the points by their capture time with the gz truth odometry.
Check without gz (`br_deskew_bench loop:=true`, filter + deskew, truth motion): wall error after deskew 1 to 3 cm at 1.5 m/s with 1 rad/s and 2 rad/s (the sim skew takes the nearest
gz column, not a new ray), stamp error 0 s; without the skew in the sim cloud the deskew makes it worse (0.9 m), so `deskew:=true` switches the skew on too.

### 8.4 Cartographer in the loop (`br_drive_gz pose_source:=observe autonomy:=false lidar_mode:=3d`, map U_crop40, `odom_source:=wheel`, `drive_model:=mecanum_a`, `br_loc_route.sh` with `LOC_ROUTE=ground`)
Speed as in 6.7 (`vmax_x`, `vmax_y` = 0.7 times, tracker `walk_max_vel` in temporary copies). Ground lap only (about 50 s of driving, 340 to 480 pose samples), pose check csv against the gz truth,
samples from the first truth move to the last. One run per row, so differences under about 0.05 m are noise (6.7).
`ideal` = the old sim lidar (no skew, no delay). `off` = driver like (packet order, skew, stamp + 0.01 s), `deskew:=false`. `on` = same lidar, `deskew:=true`.

| speed | lidar | xy mean (m) | xy max (m) | samples over 0.4 m | yaw max (deg) | z error max (m) | wrong tier |
|---|---|---|---|---|---|---|---|
| 1.0 m/s | ideal | 0.196 | 0.430 | 3 of 477 | 5.4 | 0.11 | 0 |
| 1.0 m/s | driver like, deskew off | 0.195 | 0.499 | 26 of 389 | 6.3 | 0.13 | 0 |
| 1.0 m/s | driver like, deskew on | 0.205 | 0.457 | 53 of 348 | 5.2 | 0.12 | 0 |
| 1.5 m/s | ideal | 0.149 | 0.475 | 34 of 482 | 5.8 | 0.14 | 0 |
| 1.5 m/s | driver like, deskew off | 0.254 | 0.636 | 83 of 338 | 7.2 | 0.16 | 0 |
| 1.5 m/s | driver like, deskew on | 0.205 | 0.532 | 61 of 470 | 5.5 | 0.10 | 0 |

Reading: at 1.0 m/s the skew and the late stamp do not change the error in the sim (0.195 against 0.196 m), the deskew neither (0.205 m): all inside the noise, the error is set by the
map (6.5). At 1.5 m/s the driver like lidar is worse (0.254 against 0.149 m, max 0.64 m) and the deskew brings back part of it (0.205 m, max 0.53 m); one run each, so this is a hint, not a proof.
The upright sim lidar sees few points (6.3), so the skew has little to bend. The real lidar sees the hall, the gain there is not measured. Not done: full route (ramp, L1), repeat runs, the real
robot (set `latency` from the real stamp delay, check the first packet azimuth with a scan, then try `deskew:=true`).

## 9. Behaviour problems found in full matches (A: stall on L1, B: slow before the ramp), partly analysed
Runs: `br_drive_gz` blue, `lidar_mode:=3d`, map U2, `loc_reset` on, one run each (c1..c5 `pose_source:=cartographer`, t1 `truth`). Times are match seconds (sim time minus the 15 s start delay).
Recorded with `ros2 topic echo` on `/br/world`, `/br/irob_stat`, `/br/poses`, `/cmd_vel`, `/odom` (gz truth). Scores before any change: c2 250, c3 290, c4 170, c5 210 (c1 not recorded, t1 not finished).
The only change: `br_autonomy_node` now logs the BT event trace (`BT_EVENT t ...`, task failures, tier changes), it was never printed. Build ok, `br_autonomy` tests 7 of 7 pass (run one by one, in parallel `test_br_fake*` time out on the shared DDS domain).
No fix for A or B is made yet.

### 9.1 B: slow before and at the ramp (cause found, not fixed)
EnterL1 is already one path (314 points, 8 waypoints), sent at 0.27 s, the tracker answers `running` after 32 ms, traj maker about 1 ms. Planning, handshake and yaw alignment are not the delay.
Truth speed of c3 on that path (reached L1 at 30.7 s, the path is 14.5 m, about 15 s at 1 m/s): 0.5..4.0 s at 0.1..0.2 m/s, 13.5..19.7 s at 0.10 m/s on the north leg just before the first corner (y 2.6..3.3),
21.5..23.4 s at 0.10 m/s before the west to south turn at the ramp foot (x 3.9..3.5, y 3.2). About 12 s of the lost 16 s. `/cmd_vel_tracker` was exactly 0.100 m/s there (`walk_min_vel`).
Cause (two parts, both in the speed cap of the E12 tracker `irob_lookaheadFeedforward`: cap = vmax * exp(-sum of heading changes over the next 15 points), at least 0.1):
1. `br_traj` `interpolate()` gives every segment both end points, so each waypoint appears twice. The zero length step has `atan2(0,0) = 0`, so the tracker sees a heading jump of the full heading angle (90 deg north gives 1.6 rad twice). Checked by hand with the same formula on the real path: cap 0.1 along the whole window before every waypoint.
2. The tracker does not wrap the heading difference: west (+pi) to south (-pi/2) is counted as 4.71 rad instead of 1.57, cap 0.1 for the 0.75 m before that corner. This is E12 code (small fix: wrap `a - b` to -pi..pi).
Proposal: (1) drop the duplicated joint point in `br_traj` (parameter, default on, unit test that no two neighbours are equal), (2) a local patch of the tracker for the wrap (`docs/patches`). Expected saving about 10 s on the first path, same on every long path. Not built or measured yet.

### 9.2 A: score 170 and 210 instead of 250 (cause found with evidence, not fixed; the score 30 stall itself was not seen in 6 runs)
c4 and c5 (and t1 with truth pose) show "motion failed, re-planning" right after arriving on L1 (BT_EVENT 36.4 s c4, 37.3 s c5, 43.0 s t1) and again later, c4 ends with `FAIL: NavigateToPoi(L1_own_S)` at 163.7 s.
c5: `done` at 31.2 s with the estimate at (3.21, -1.26) while the truth is (3.30, -0.95), error 0.32 m (ramp top lag of the localization, c4 0.47 m). The next 4 point path (31.7 s) is sent, `/cmd_vel` is (-0.115, -0.087) and wz 0.6, but the truth does not move or turn from 31.4 to 37.5 s
(odom twist 0.00..0.01 m/s, yaw -0.28 to -0.24). Then `stuck` (2 * est + 3 s) cancels, the re-planned path moves it. So the robot is held by a collision of the sim (west edge of the box at the end of the ramp rail, `ramp_rails` in the world, x 2.96..3.0, ends at y -0.78; the box stands at x 3.30, yaw -0.28 rad, its west edge crosses x 3.0 at y -0.8) while the tracker, using the estimate, pushes west. Not proven (no contact log); it fits position, the direction of the command and the zero twist.
In c2 and c3 the robot also stands still 4 s at the same place, but there the BT is waiting (no command), so no failure. The t1 failure with truth pose says the stall is not only the localization: the goal (3.1, -1.3) is 0.1 m from the rail line for a 0.7 m box, so the approach itself is tight.
Open: confirm the contact with gz (`gz topic -e -t /world/abu_2027/dynamic_pose/info` plus contact sensor, or drop the rail collision for one run), check whether the transfer approach pose needs to be further from x 3.0, and whether a stall for the whole match (score 30) comes from repeated pinned replans (tracker end = estimate, so the replan starts in the same corner).

### 9.3 Left
Run: one match with the br_traj dedupe and the tracker wrap patch (B), one with the rail end removed from the world (A). Before / after score not available.

## 10. Diamond Hall, 200 Hz IMU and the hall map

### 10.1 The hall (`env:=diamond_hall`, `br_gz/config/hall_diamond.yaml`, `br_gz_hall_gen`)
The field world is not changed. `env:=diamond_hall` adds one static model of the Zeer Rangsit Diamond Hall (55 x 40 m, ceiling 7 m, truss and 30 lights at 6.2 m, stage 12 x 6 x 1 m on the -x short side,
1.1 m barriers 2 m outside the field wall, two judge tables, 20 standing people as 1.7 m cylinders in two rows behind the barriers, no chairs, no columns). All numbers are in the one yaml and are
guesses until we have photos. `field_pos:=centre|near_stage|near_wall|corner` moves the hall round the field (the field stays at the world origin, so spawn poses, the start pose and the maps keep the field frame).
Launch: `env` and `field_pos` on `br_gz`, `br_drive_gz` and `br_map_gz`; the default `pbstream` is `maps/abu2027_sim_3d_U2.pbstream` for `field` and `maps/abu2027_sim_3d_hall_<field_pos>.pbstream` for `diamond_hall`.
The web Launch page has the same two choices and passes the matching map (see `br_web/README.md`).
Static visuals only (no physics for the hall, people do not move). The 3D lidar is unchanged (16 x 600, 5 Hz, max range 30 m): about 9100 of the 9600 points per scan hit something in the hall (the field alone: a few hundred),
so Cartographer has about 20 times more points per scan than before.

### 10.2 IMU rate: 50 Hz before, 200 Hz now
Measured with `ros2 topic hz` (wall clock, 25 s, 3D lidar run, real time factor about 0.975 from the cloud: 4.88 Hz of 5) and in sim time from the Cartographer log (`imu rate`):

| step | `/odom` | `/imu` (to Cartographer) | `/imu_gz` (gz sensor) |
|---|---|---|---|
| before (sensor `update_rate` 100, odometry 50) | 49 Hz | 48.8 Hz | not measured, 100 set |
| sensor 200, odometry publisher 200 | 122 Hz | 122 Hz | 194 Hz |
| sensor 200, second odometry 250 Hz, `br_gz_imu` resamples to 200 Hz (now) | 48.8 Hz | 195.1 Hz = 200 Hz in sim time | 195 Hz |
| Cartographer log, mapping and localization runs | | `imu rate: 200.00 Hz`, 5.00e-03 s +/- 3e-16 s | |

Why it was 50 Hz: `/imu` is made by `br_gz_imu` from `/odom` (the gz sensor shows spikes at the z / pitch teleports of `br_gz_terrain`), and the gz OdometryPublisher was set to 50 Hz. The bridge and the
real time factor were not the cause (the factor costs 2 to 3 %). The sensor `update_rate` is now 200 as asked, but it only feeds `/imu_gz`. A publisher setting of 200 Hz gives 125 Hz, because the plugin checks its period
once per physics step (0.004 s). So there is a second publisher at 250 Hz (one per step, `/odom_fast`, only for the IMU) and `br_gz_imu` writes one message at every multiple of 5 ms with linear interpolation. `/odom`, `/odom_wheel`
and the TF stay 50 Hz, so nothing else changed.
Lua: `imu_sampling_ratio` is 1.0 in `br_map_3d_sim.lua` and `br_localize_3d_sim.lua` (all of the IMU, was 50 Hz). The real robot Lua `br_localize_3d.lua` uses 0.5 of 200 Hz = 100 Hz. The sim now gives Cartographer
twice the real IMU rate in integration; the observe localization (`pose_source:=observe`) uses the IMU only for gravity (constant velocity extrapolator), so the value does not change the result much. It was not changed (no tuning);
set 0.5 in the sim Lua files if the sim should cost the same as the robot.

### 10.3 Map `maps/abu2027_sim_3d_hall_centre.pbstream`
`br_map_gz.launch.xml env:=diamond_hall field_pos:=centre` with the same route script (`br_map_route.sh`, 0.5 m/s, wheel odometry, `br_map_3d_sim.lua`, `br_mem_cap.sh 2800M`), about 11 minutes, all paths done.
File 29.6 MB (U2 8.9 MB): the hall fills most of the beams.

### 10.4 Localization checks on the hall map, and why the first one was bad
`pose_source:=observe`, `br_loc_route.sh` full route, 1.0 m/s, `drive_model:=mecanum_a`, wheel odometry, old Lua, 200 Hz IMU, one run each, regions from the truth floor height as in 6.3.
Csv in `~/br_stack/results/sim_runs/`: `pose_hall_centre_observe_1p0.csv` (hall as in 10.1, map `abu2027_sim_3d_hall_centre.pbstream`) and `pose_hall_centre_noceil_observe_1p0.csv` (ceiling 25 m, no truss, map `abu2027_sim_3d_hall_centre_noceil.pbstream`).

| map | ground xy mean / max (m) | ramp xy mean / max (m) | L1 xy mean / max (m) | z error max ground / ramp / L1 (m) |
|---|---|---|---|---|
| U2 (7.1, two runs) | 0.115 / 0.459 and 0.083 / 0.457 | 0.177 / 0.272 and 0.237 / 0.374 | 0.206 / 0.357 and 0.159 / 0.403 | 0.101 / 0.136 / 0.123 and 0.166 / 0.314 / 0.237 |
| hall, centre (7 m ceiling, truss) | 1.126 / 1.865 | 1.110 / 1.135 | 1.488 / 1.930 | 0.170 / 0.169 / 0.266 |
| hall, centre, no ceiling in reach, no truss | 0.096 / 0.231 | 0.077 / 0.100 | 0.143 / 0.289 | 0.356 / 0.316 / 0.222 |

Cause: the map of the hall with the ceiling is itself collapsed, the localization is not the problem. Extent of the map trajectory nodes (cmap frame, read from the pbstream with a throw-away tool, route about 8.7 x 9.7 m):

| map | nodes | x extent (m) | y extent (m) |
|---|---|---|---|
| U2 | 1335 | 8.65 | 9.53 |
| hall centre, 7 m ceiling, truss | 645 | 2.95 | 1.74 |
| hall, 7 m ceiling, no truss | 619 | 2.27 | 1.97 |
| hall, ceiling 25 m (not hit by the lidar), no truss | 1283 | 8.66 | 9.69 |

So a map made in the hall with the 7 m ceiling in reach of the upper beams (up to 40 degrees) squeezes the whole route into 2 to 3 m: the 3D scan matching follows the flat ceiling (most of the 9100 points, no xy constraint) and ignores the wheel odometry.
The truss grid is not the cause (still collapsed without it), a frame or offset error of the hall is not (the field is at the origin, the good map has the right size), and the 200 Hz IMU is not (the same IMU gives the good no-ceiling map, and `gz_localize` on U2 passes).
Not done: why the ceiling wins in the scan matcher (a Lua weight, a z band or a limit of the elevation for the 3D points would be the places to look), and the same hall with a real, lower and cluttered ceiling. For the hall tests, the options are to cut the points above some elevation in `br_gz_cloud_filter`
or to make the map with `ceiling` far out. `maps/abu2027_sim_3d_hall_centre.pbstream` (7 m ceiling) is the collapsed map and should not be used for results until that is solved; the web page picks it by name, so replace it with the no-ceiling map only after the yaml ceiling is set the same way.

Three runs on the no-ceiling hall map (same settings; csv `pose_hall_centre_noceil_observe_1p0.csv`, `..._run2.csv`, `..._run3.csv`), xy mean / max (m):

| run | ground | ramp | L1 |
|---|---|---|---|
| 1 | 0.096 / 0.231 | 0.077 / 0.100 | 0.143 / 0.289 |
| 2 | 0.145 / 0.278 | 0.162 / 0.189 | 0.148 / 0.248 |
| 3 | 0.129 / 0.276 | 0.117 / 0.152 | 0.120 / 0.244 |
| mean of 3 | 0.123 / 0.262 | 0.119 / 0.147 | 0.137 / 0.260 |
| U2 (7.1, 2 runs) | 0.115 and 0.083 / 0.459 and 0.457 | 0.177 and 0.237 / 0.272 and 0.374 | 0.206 and 0.159 / 0.357 and 0.403 |


## 11. Fix for the slow crawl before the ramp (section 9.1 B), smoothing that keeps cell centres

### 11.1 What was changed (code and unit tests done, sim matches not run yet)
- A `br_traj`: `interpolate(..., dedupe = true)` drops a point whose x, y equals the one before, so every joint waypoint is on the path once (first point and last point with its yaw unchanged). Node parameter `dedupe`, default true. Path of N waypoints has N-2 points less. gtest `TrajDedupe.*`, parity tests with the python node now pass `dedupe=false`.
- B local patch of the E12 tracker (`irob_maneuv3r`, angle cost): `fabs(remainder(a - b, 2 pi))`. Only the local copy was edited, nothing committed. Diff: `docs/patches/irob_tracker_angle_wrap.patch`, item 6 in `docs/notes_for_e12.md`. `irob_maneuv3r` rebuilt.
- C smoothing guard, in `br_traj` (`grid_check.hpp/.cpp`, no ROS): the node subscribes to the planner's `grid/ground`, `grid/L1`, `grid/L2` (transient local, the planner publishes when somebody listens) and `guardSmoothed()` keeps a smoothed point only if, in a tier grid where the raw point is free, it is in a free cell and its distance to the nearest blocked cell centre is at least min(raw distance, footprint radius). Footprint radius (0.40 m) is read from `br_core/config/grid_params.yaml` (`clear_radius` -1). Other points use the raw path, 10 samples (`grid_taper`) blend back so there is no step. No grid received: no smoothing. First and last point are fixed. Chosen over passing the grid to the planner because the smoothing happens in `br_traj`, so the check is next to it and needs no new topic. 12 gtests `GridCheck.*`, 2 node tests.
- Window: measured on a 6 waypoint cell centre path (20 points/m). `w_ma` 30, `w_cc` 3: sideways move on straights 0 (under 0.1 mm beyond 0.6 m from a corner), corner passes 0.046 m from the waypoint (max 0.032 m off the polyline). The old 300 gave 0.139 m and 0.018 m sideways on straights, 100 gave 0.081 m. Test `TrajSmooth.SmallWindowKeepsStraightRuns`.
- Default stays smooth off. To switch on: env `BR_TRAJ_SMOOTH=true` (launch arg `traj_smooth`, `traj_w_ma` default 30 in `br_robot` and `br_fake`).
- Tests: `br_traj` 35 of 35, `br_autonomy` 61 of 61 (run one package at a time), `check_style.sh` has no FAIL.
- Note: smoothing does not lower the tracker angle cost for a 90 degree corner much, the sum of heading changes in the 15 point window stays about the same, so the gain from C is expected to be small. D will show it.

### 11.2 Matches (D), one run each, no tuning
Same command as section 9 (`br_drive_gz`, blue, 3d lidar, map U2, `loc_reset`, `pose_source:=cartographer`, gui false, `br_mem_cap.sh 2800M`), script `results/path_fix_runs/run.sh`, raw logs in `results/path_fix_runs/` (`ab.*`, `abc.*`). Times are match seconds. Truth speed comes from the `pose_check` csv (truth xy every 0.1 s, speed over 0.5 s windows).
The `ros2 topic echo` recorders of run ab died at start (started before the daemon), only the score was recorded there, so the speed of both runs is taken from the pose csv, not from `/cmd_vel_tracker`.

| | before (section 9, c3) | A+B (`ab`) | A+B+C (`abc`, smooth on, w_ma 30) |
|---|---|---|---|
| Truth on L1 (z over 1.05) | 30.7 s for 14.5 m | 22.8 s | 23.7 s |
| Time at about 0.1 m/s before L1 | about 12 s (of 16 s lost) | 0.0 s (no window under 0.13 m/s) | 0.0 s |
| Tier change to L1 in the BT | about 31 s | 26.3 s | never (see below) |
| Score | 250 / 290 / 170 / 210 | 210 | 30 |
| Localization mean / max xy (pose_check, whole run) | not listed in 9 | 0.301 / 0.591 m | 0.145 / 0.550 m |
| Closest truth to the ramp rail end (x 3.0, y -0.78) | not measured | not measured | stopped at x 3.08, y -1.11 and stayed there |

Result B: the crawl is gone, the path to L1 is 7 to 8 s faster and no stretch of slow speed is left. In run `ab` the first goal then ended as before (`Goal reached`, tier L1 at 26.3 s), the later `motion failed, re-planning to transfer` at 110 s, `FAIL: NavigateToPoi(transfer)` at 116 s and score 210 are the same kind of loss as in section 9.2.
Run `abc` (smoothing on, 206 of 307 points of the first path kept on the raw path by the grid check): the robot drove up the ramp, but the tracker never printed `Goal reached` for the EnterL1 path. The truth stopped at x 3.08, y -1.11 (estimate x 3.15, y -1.29), next to the end of the ramp rail, as in 9.2. The BT never changed the tier to L1, so every later route failed with "start pose has no traversable cell on tier ground" (30 points). This is the score 30 stall that was not seen in 6 runs of section 9. One run each is not enough to say that smoothing causes it: the path end is the same point as without smoothing, and the arrival was earlier and from a slightly different angle. Not repeated (usage budget).
So: A and B are an improvement and stay on. C stays off by default (the test did not say otherwise). Open: why the tier change needs the tracker `done` while the robot is held at the rail (9.2), and a repeat of C.

## 12. Real robot bag lift1: mapping and localization tuning (lidar + IMU, no odometry)
Data: `~/br_stack/bags_real/2026-11-21_lift1` (343 s, /cloud 5 Hz, /imu ~196 Hz, no /odom, no /tf; room about
20 x 15 m, flat ceiling about 3 m). Full logs: `~/br_stack/bags_real/README.md`, `tuning/results.md`, `tuning/results_round2.md`.
- Mapping: the seniors' Lua gives a clean map (11 submaps, straight walls, closed loop, 146-156 MB); ours without
  odometry drifts (61 submaps, two parallel tracks, z -3.5..7 m). Same result on Humble (new PC) as on Jazzy.
- Metrics from /tracked_pose (25 Hz): z range (robot is on a flat floor, so z should stay constant), steps > 0.5 m,
  along/cross-track parts of the jumps, revisit distance. Localization test without data reuse: frozen map from the
  first half of the bag, localize the second half from the first-half end pose.
- Jumps of 0.5-1 m remain in every setting, always at the same two turning spots, mostly along the track: scan
  matching slides along long walls when nothing constrains the motion (no odometry). Raising min_score (0.48 -> 0.80)
  only hides the corrections (z range grows), so min_score stays 0.48.
- One-change trials: use_imu_based true (z drifts to 8.8 m) and translation_weight 20 (a 9.4 m jump) are worse;
  online correlative matching shows fewer jumps only because it falls behind (30 % fewer poses, 2x CPU);
  rotation_weight 50 -> 10 is a small gain (jumps 1, 1, 2 in 3 runs vs 1, 2, 3 for the base; z range the same, 0.4-0.7 m),
  kept in `br_autonomy/lua/br_localize_3d_senior.lua`, provisional.
- z range 0.4-0.7 m on a flat floor: the tier decision must not trust Cartographer z alone on the real robot.
- 2 cores (taskset): keeps up (pose lag about 0 s), CPU mean 25 %, peak 141 % of one core.
- Start pose error: 0.3 m / 10 deg and 0.6 m / 20 deg converge back (final error 0.18 / 0.12 m); 1.0 m / 30 deg ends
  0.7 m off. Place the robot within about 0.5 m / 20 deg of the start pose.
- IMU: seniors use all 200 Hz; `br_localize_3d.lua` now uses imu_sampling_ratio 1.0 (the 0.5 trial gave no output,
  not analysed).
- Conclusion: tuning alone gives little; odometry (wheel /odom, better dead wheels, see docs/odometry_experiment.md)
  is the real fix. Next bag from the robot should include /odom and /tf.
