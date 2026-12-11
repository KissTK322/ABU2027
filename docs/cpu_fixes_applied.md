# CPU fixes applied (local, uncommitted)

Source: `docs/cpu_bottlenecks.md` (item numbers below refer to its table). Nothing was committed, staged or
checked out; all edits are working-tree changes in `ws/src/*`.

Patch files (delta only, made with `diff -u` against file snapshots taken just before editing, so earlier workers'
uncommitted edits are NOT in them; the earlier state is in `baseline_*.patch`):

| file | content |
|------|---------|
| `docs/patches/baseline_<repo>.patch` | `git diff` of each repo before this work |
| `docs/patches/cpu_fixes_iRob_bot_ros2.patch` | items 0, 3, 6, 10 for IRB |
| `docs/patches/cpu_fixes_wlr722z_ros2.patch` | items 7, 10 and the new `params/wlr722z_localize.lua` (1, 2, 4) |
| `docs/patches/cpu_fixes_robotclub_playground2026.patch` | item 10 (default Release only) |

Apply order if rebuilding a tree from scratch: baseline first, then the cpu_fixes patch (`patch -p1` from `ws/src`).

## Applied

### (0) Busy-poll TCP threads (`irob_interface/src/iRob_interface_eth.cpp`, `..._wireless.cpp`)
- ETH: `irob_tcpHandlerTask` loop now starts with `poll(fd, POLLIN, timeout)`. Timeout = time to the next 100 Hz
  setpoint slot in `RUN` (1..10 ms, from the same ROS clock/`tControlTick` the code already used), 10 ms in all
  other states. The receive path is unchanged. Two guards stop `poll` from becoming a new spin: `POLLERR/POLLHUP`
  (not connected, returns immediately) -> `usleep(timeout)`; 1-3 bytes pending (`POLLIN` stays set, but code needs
  >= 4) -> `usleep(1 ms)`. The `INIT` state `connect()` retry hammering is therefore reduced to <= ~100/s per motor
  (it was unbounded).
- Wireless: `irob_tcp_callback` spun with `goto lWait` on `FIONREAD`; now `poll(..., 10 ms)`, with the same
  partial-data/error back-off, plus `usleep(1 ms)` on persistent `read()` errors (it re-ran `read` in a tight loop).
- `iRob_interface.cpp` (serial) has no thread: it is driven by a wall timer (`break` on short `FIONREAD`), so no change.
- Expected effect: ~100% of one core per motor thread -> a few % (wakeups at <= 100-1000/s). ETH: 4 motors = up to 4 cores freed.
- Behaviour change: send slot jitter up to ~1 ms (poll rounding); config/connect state transitions that used to run
  at CPU speed now advance once per wake-up (<= 10 ms), so configuration at start-up takes a bit longer
  (packets are still sent as soon as `bCanProcessRead` data arrives, since poll wakes on data).
- Untested on hardware. Compiled only.

### (3) `irob_controller/src/iRob_controller.cpp`
- `TransformBroadcaster` is created once in the constructor (only if `publish_tf`), no longer per feedback callback
  (`make_unique<...>(*this)`, was `(this)`; both overloads exist, the reference form is the Jazzy-preferred one).
- Odometry dt: fixed `LOOP_TIME_SEC` (20 ms) replaced by measured `std::chrono::steady_clock` delta between feedback
  callbacks. First message uses 20 ms; a gap > 250 ms is treated as dt = 0 (no integration across a stall).
  I used the steady clock rather than message stamps because not every interface variant fills `header.stamp`.
- Also: `cur_x_pos`/`cur_y_pos` were uninitialised (`float a, b, c = 0` only initialised the last); now 0.
- BEHAVIOUR CHANGE: with the 100 Hz ETH interface odometry was integrated 2x too fast (dt 20 ms at 100 Hz); it is now
  correct, so odom distance/yaw will be half of what it was in that setup. Wheel-geometry / gear-ratio / CPR
  tuning or odom-vs-map comparisons made against the old behaviour need re-checking. With the 50 Hz wireless/serial
  interfaces the result is unchanged on average.
- Not done: removing the empty 50 Hz `irob_controller_runner` timer (trivial cost; left to keep diff minimal).

### (6) `irob_trajectory_server`
- `prevX/prevY/prevYaw` are updated when a pose is appended (previously `prevX/prevY` never, `prevYaw` every tick);
  first valid pose is always appended; yaw delta is `fabs(wrapped)`; the path is capped at 2000 poses
  (oldest 500 dropped when exceeded). Members now initialised.
- `params/irob_traj_server_param.yaml`: duplicate `distance_update_threshold` key -> second is `angle_update_threshold`.
- BEHAVIOUR CHANGES: (a) the effective distance threshold was 0.174533 m (YAML last-key-wins) and is now 0.1 m;
  (b) the angle threshold (10 deg) was effectively never used and is now active, so turning in place adds poses;
  (c) `/irob_trajectory` now holds at most the last 1500-2000 poses; consumers that expect the whole run's path
  see truncation. Raise `MAX_PATH_POSES` if needed. QoS depth change (transient_local) NOT done.

### (7) `wlr722z_ros2/src/wlr_ros2.cpp` (only the read-error back-off)
- On `read()` < 0: error log throttled to 1 per 2 s, and `usleep(10 ms)` unless `errno == EINTR`. Previously
  `goto lWait` spun at 100% of a core logging errors forever if `/dev/rs485` disappeared.
- Deliberately NOT done (cannot be verified without the sensor, risk of breaking the parser/timing): larger read
  buffer + `VMIN=160/VTIME=1` (changes read blocking semantics; with `VMIN>0` a short stream could stall the loop and
  the sync state machine assumes 128 B buffers), the trig tables / `float`, the 16-byte cloud + unique_ptr publish,
  removing unused `iterPCL`, and re-opening the port on `EIO/ENODEV`. These remain in the original doc as TODO.
- Behaviour change: if the port is permanently gone the node now idles with a log line every 2 s instead of
  spinning; it still does not recover (no re-open).

### (10) CMake (`wlr722z_ros2`, `irob_{interface,controller,maneuv3r,trajectory_server,trajectory_maker}`, `robotclub_playground2026`)
- Removed `set(CMAKE_BUILD_TYPE "Release")`, `set(CMAKE_CXX_FLAGS "-std=c++17")`,
  `set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -Wextra -Wpedantic -g")`. Now: default Release only if neither
  `CMAKE_BUILD_TYPE` nor a multi-config generator is set (cache `FORCE`, so `-DCMAKE_BUILD_TYPE=Debug/RelWithDebInfo` wins);
  `CMAKE_CXX_STANDARD 17`; warnings via `add_compile_options(-Wall -Wextra -Wpedantic)` (not touching
  `CMAKE_CXX_FLAGS`, so `-DCMAKE_CXX_FLAGS=-mcpu=native` from the command line works). CMake's own Release flags are
  `-O3 -DNDEBUG` (verified in `flags.make`), i.e. `-DNDEBUG` is now on and `-g` is gone.
- `robotclub_playground2026/CMakeLists.txt` was already flag-free from an earlier change; only the
  default-Release block was added. `irob_msgs`/`irob_launcher` had no such lines.
- Behaviour change: `assert()`/Eigen/PCL asserts disappear in Release builds; a build with no type used to be
  Release anyway, so only builds that asked for Debug on the command line differ (they now really are Debug).

### (1)(2)(4) Cartographer: NEW `wlr722z_ros2/params/wlr722z_localize.lua`
Placed in `params/` (not `config/`) because that is the directory `carto_mapping.launch.py` passes as
`-configuration_directory` and that CMake installs; it `include`s `wlr722z_mapping.lua` (unchanged) and overrides:
- `num_background_threads` 2 -> 3; local `ceres_scan_matcher` `max_num_iterations` 500 -> 20, `num_threads` 4 -> 1;
  `max_range` 30 -> 20; `submaps.num_range_data` 30 -> 60.
- `pure_localization_trimmer.max_submaps_to_keep = 3`; `POSE_GRAPH.optimize_every_n_nodes` 10 -> 20;
  pose-graph Ceres `num_threads` (default 7!) -> 2, `max_num_iterations` 100 -> 30, `log_solver_summary = false`;
  constraint builder `sampling_ratio` 0.4 -> 0.1, `max_constraint_distance` 15 (default) -> 6, `linear_xy_search_window`
  5 -> 2.5, `angular_search_window` 15 deg (default) -> 10 deg, 3D ceres matcher iterations 50 -> 20,
  `global_constraint_search_after_n_seconds` 3 -> 20, `log_matches = false`.
- Publishers: `trajectory_publish_period_sec` 0.04 -> 0.5, `submap_publish_period_sec` 0.3 -> 1.0,
  `pose_publish_period_sec` 0.02 -> 0.04, `publish_tracked_pose` left true (flip to false if /tracked_pose is unused).
- `use_imu_based = true` KEPT. Reason: this E12 fork's `TRAJECTORY_BUILDER_3D.initial_poses` (the "initial position via
  LUA" commit) is read only in `ImuBasedPoseExtrapolator::InitializeWithImu`
  (`cartographer/mapping/internal/imu_based_pose_extrapolator.cc`); the constant-velocity extrapolator ignores it, so
  turning it off would silently lose the configured start pose. CPU reduction is instead taken by shrinking
  `imu_based.pose_queue_duration` 5 s -> 2 s (fewer poses/IMU samples in the per-scan Ceres problem).
- Also not applied: `voxel_filter_size` 0.2, `low_resolution` 0.3, `imu_sampling_ratio` 0.5 (matching quality
  untested; try after measuring).
- Syntax is plain Lua following upstream `backpack_3d_localization.lua` conventions, but cartographer is not installed
  here so the file was NOT loaded by cartographer. Note: there is currently no launch file selecting it; use
  `-configuration_basename wlr722z_localize.lua` (carto_mapping.launch.py has that launch argument `configuration_basename`)
  plus `-load_state_filename <map>.pbstream` (a localization launch must be written; not done).
- Expect: lower peak CPU, fewer/slower loop closures. Retune `min_score` (inherited 0.55) if relocalisation becomes rare.

## Suggested (NOT applied) diffs for `params/wlr722z_mapping.lua` (mapping, existing file untouched)
```lua
-MAP_BUILDER.num_background_threads = 2
+MAP_BUILDER.num_background_threads = 3        -- OPi5: 4-6
-TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 4
+TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 1
-TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 500
+TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20
-TRAJECTORY_BUILDER_3D.max_range = 30.0
+TRAJECTORY_BUILDER_3D.max_range = 20.0
-POSE_GRAPH.optimize_every_n_nodes = 10
+POSE_GRAPH.optimize_every_n_nodes = 30
-POSE_GRAPH.constraint_builder.sampling_ratio = 0.4
+POSE_GRAPH.constraint_builder.sampling_ratio = 0.15
+POSE_GRAPH.constraint_builder.max_constraint_distance = 8.0
-POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 100
+POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 30
+POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2     -- default is 7
-POSE_GRAPH.global_constraint_search_after_n_seconds = 3
+POSE_GRAPH.global_constraint_search_after_n_seconds = 10
-POSE_GRAPH.optimization_problem.log_solver_summary = true
+POSE_GRAPH.optimization_problem.log_solver_summary = false
-- options:
-  trajectory_publish_period_sec = 40e-3,   -> 0.5   (2.0 on the robot)
-  submap_publish_period_sec = 0.3,         -> 1.0
-  pose_publish_period_sec = 2e-2,          -> 0.04
-- optional after measuring: submaps.num_range_data 30 -> 60, submaps.low_resolution 0.2 -> 0.3,
   pose_extrapolator.imu_based.pose_queue_duration 5 -> 2
```
Warning: mapping quality (the file comments say the back end is already poorly tuned) can change with the iteration cap
and sampling ratio: remap-compare before adopting.

## Build verification
Built here with `colcon build ... --build-base /tmp/br_build/build_cpu --install-base /tmp/br_build/install_cpu`
(nothing created in `ws/`): `irob_msgs, irob_trajectory_server, wlr722z_ros2 (PCL present), irob_controller,
irob_interface, irob_launcher, irob_maneuv3r, irob_trajectory_maker, robotclub_playground2026` all finished.
Only warnings are pre-existing ones (format/sign-compare/stringop-overread in untouched lines). Not buildable
here: none of the above; `cartographer_*` packages were not built (not touched; the lua is review-only).
No unit/hardware tests exist for these paths; nothing was run on the robot.

## Untested on hardware / needs measuring on the robot
poll timing of the ETH/wireless interface (config sequence, reconnect after cable unplug), odom scale change,
serial-error back-off (unplug the F042 USB while running), trajectory server threshold behaviour, localization lua
(load with cartographer_ros, watch `top -H` and the "queue has N items" log).
