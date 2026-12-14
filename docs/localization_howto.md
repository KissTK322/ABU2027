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
The sim is therefore too good on this point; a stamp delay of 0.1 s and a motion skew should be added to the sim cloud before the real Lua weights are trusted.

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
