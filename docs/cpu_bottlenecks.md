# CPU bottleneck review (static) - WLR-722Z + Cartographer 3D + iRob nav on ARM SBC

Target: Orange Pi 5 Pro / Raspberry Pi 4 class board.
Method: static read of the repos under `ws/src`; nothing was built or run, so all percentages are
**estimates for ranking only**. Verify with the profiling recipe in section 4 before and after each change.

Paths are relative to `ws/src/`. Abbreviations:
`W3D` = `wlr722z_ros2/params/wlr722z_mapping.lua` (the only 3D config; the real-robot config),
`RCP` = `robotclub_playground2026`, `IRB` = `iRob_bot_ros2`.

Important context
- The real-robot path is: `wlr_node` (driver, 5 Hz x 9600-pt cloud + ~200 Hz IMU) -> `cartographer_node`
  (3D trajectory builder, `W3D`) -> TF map->base_link -> `iRob_maneuv3r_tracker` (20 Hz) and `nav_behavior` (BT).
- The `RCP/R1/params_r1/*.lua` and `RCP/R2/params_r2/*.lua` files are **2D sim** configs
  (`use_trajectory_builder_2d`, 2 laser scans). They are not what runs with the WLR-722Z. There is **no
  3D localization .lua** for the real robot: `wlr722z.launch.py` only has the mapping config, so pure-localization
  is either unconfigured or reuses mapping settings (see #2).
- `cartographer_e12` vs upstream: one fork commit (`3f5953a`, "initial position via LUA") touches only
  `local_trajectory_builder_options_3d.cc`, `imu_based_pose_extrapolator.cc` and `trajectory_builder_3d.lua`.
  It adds no CPU cost (it also removes the Ceres>=2.1 `Manifold` code path in favour of the older
  `LocalParameterization`, which only matters for build compatibility). Defaults in `configuration_files/*.lua`
  are otherwise upstream. The fork builds Release/-O3 by default (`cartographer_e12/cmake/functions.cmake:100-107`).

---------------------------------------------------------------------------------------------------

## 1. Ranked findings

Rank = estimated steady-state CPU impact on a 4-core Cortex-A72 (Pi 4); on RK3588S (A76) everything is roughly 2-3x cheaper.
"Est." is the share of the whole robot stack that the item could plausibly account for.

| # | Where | Problem | Est. impact |
|---|-------|---------|-------------|
| 0 | `IRB/irob_interface/src/iRob_interface_eth.cpp:495-980` | One `while(1)` busy-poll thread per motor (no sleep/poll/blocking read) | **very high: 100% of one core per motor (4 motors = 4 cores)** if the ETH interface is used |
| 1 | `W3D:33,60,56,98,68,37-38,78,102` | Cartographer 3D backend + scan-matcher settings | very high (bursty 100-200% of 2 cores) |
| 2 | `W3D:25,22,23` + frozen map | cartographer_ros publishes O(all nodes) every 40 ms | high in localization |
| 3 | `IRB/irob_controller/src/iRob_controller.cpp:215` | `TransformBroadcaster` (a /tf publisher) constructed on every feedback callback | high (publisher create/destroy at 50-100 Hz + DDS discovery) |
| 4 | `W3D:49-54` | `pose_extrapolator.use_imu_based = true` (Ceres solve over 5 s of IMU per scan) | medium-high |
| 5 | `wlr722z_ros2/launch/carto_mapping.launch.py:25,61-67` | occupancy-grid node at 0.01 m resolution on a 3D run | medium (maybe wasted) |
| 6 | `IRB/irob_trajectory_server/src/iRob_trajectory_server.cpp:159-196` | `prevX/prevY` never updated: path grows and is re-published whole every 200 ms | medium, grows unbounded |
| 7 | `wlr722z_ros2/src/wlr_ros2.cpp:507,513-519,936-955,958,965` | small serial reads, no backoff on error, per-point double trig, 32-byte points | medium (~5-10% of a core) |
| 8 | DDS transport / QoS | 307 kB cloud at 5 Hz + 200 Hz IMU through Fast DDS, SHM may be off | low-medium |
| 9 | `RCP/src/nav_behavior/nav_behavior.cpp:137-143` | 10 ms wall timer ticking a one-node BT | low (<0.5%) |
| 10 | `IRB/.../iRob_controller.cpp:169-174,274` and 20 Hz tracker marker publishing | empty 50 Hz timer, 2 Marker publishes per tick | low |
| 11 | `RCP/scripts/*.py` | 20 Hz python timers that block 50 ms in `select` | low (utility scripts) |
| 12 | build flags | `set(CMAKE_CXX_FLAGS "-std=c++17")`, `-g`, no arch tuning | low-medium, build hygiene |

### 1. Cartographer 3D backend and local scan matcher (`wlr722z_mapping.lua`)

Findings (line numbers in `W3D`):
- `:33` `MAP_BUILDER.num_background_threads = 2`. The comment says it is intentionally low. Constraint building and
  pose-graph optimisation both run on this pool; with the settings below the work queue backs up and Cartographer
  logs "queue has N items" while CPU is pinned.
- `:60` local `ceres_scan_matcher.ceres_solver_options.max_num_iterations = 500` (upstream default 12,
  `cartographer_e12/configuration_files/trajectory_builder_3d.lua:58`). Normally it converges early, but on any hard
  scan (rotation, featureless wall) it burns up to 40x more iterations inside the sensor callback, which is the
  latency-critical path. `:56` `num_threads = 4` on a tiny problem (~1-3 k points) costs more in thread
  fan-out than it saves and competes with the 2 background threads on a 4-core Pi.
- `:98` `POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 100` (default 50). The
  `num_threads` for this solver is **not overridden** and defaults to **7**
  (`cartographer_e12/configuration_files/pose_graph.lua:83`), which oversubscribes a 4-core board and fights the
  local matcher. `:68` `optimize_every_n_nodes = 10` (default 90) means a full-graph optimisation roughly every 10
  accepted nodes (every ~2 s while moving at 5 Hz, motion filter permitting); cost grows with the whole graph.
- `:37-38` `submaps.num_range_data = 30` (default 160) and `low_resolution = 0.2` (default 0.45). More,
  smaller submaps means a new `FastCorrelativeScanMatcher3D` precomputation grid per ~6 s plus more
  node-vs-submap constraint candidates; the finer low-res grid makes every branch-and-bound level larger.
- `:78` `constraint_builder.sampling_ratio = 0.4` (default 0.3), `max_constraint_distance` left at default 15 m
  (`:79` commented out), `:102` `global_constraint_search_after_n_seconds = 3` (default 10) which re-triggers
  global (whole-submap) searches 3x as often. `:86` `linear_xy_search_window = 5.0` is the default, but each
  3D branch-and-bound search is the most expensive single operation in Cartographer.
- `:108` `log_solver_summary = true` prints a multi-line Ceres report per optimisation (stdout cost + log spam).
  The mapping file also leaves `log_matches = false` (good).
- The localization 2D files set `POSE_GRAPH.optimize_every_n_nodes = 1` (`RCP/R1/params_r1/R1_localize_sim.lua:8`):
  if the same idea is copied for the 3D robot, it runs a global optimisation for every node. Do not do that.
- Front-end inputs are not reduced: `voxel_filter_size` (0.15) and the adaptive filters keep their defaults and
  `:40` `max_range = 30` is larger than `high_resolution_max_range = 20`, so the 20-30 m points go into the
  low-res grid and into every `AddRangeData` only to be down-weighted.

Fix (apply to `W3D`, mapping and a new localization file):
```lua
MAP_BUILDER.num_background_threads = 3            -- 4-core Pi: leave one core for ROS/driver. OPi5: 4-6
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20   -- was 500
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.ceres_solver_options.num_threads = 1           -- was 4
TRAJECTORY_BUILDER_3D.max_range = 20.0            -- was 30; matches submaps.high_resolution_max_range
TRAJECTORY_BUILDER_3D.voxel_filter_size = 0.2     -- 16-line / 9600 pts/scan does not need 0.15
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 60 -- was 30 (default 160); fewer precompute grids
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 0.3 -- was 0.2

POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2          -- default 7!
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 30  -- was 100
POSE_GRAPH.optimize_every_n_nodes = 30            -- mapping; was 10
POSE_GRAPH.constraint_builder.sampling_ratio = 0.15           -- was 0.4
POSE_GRAPH.constraint_builder.max_constraint_distance = 8.0   -- uncomment, default 15
POSE_GRAPH.global_constraint_search_after_n_seconds = 10      -- was 3
POSE_GRAPH.optimization_problem.log_solver_summary = false    -- was true
```
For localization with a frozen map (new file `wlr722z_localize.lua`, included after `wlr722z_mapping.lua`):
```lua
include "wlr722z_mapping.lua"
TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }  -- bounds backend work
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.constraint_builder.sampling_ratio = 0.1
POSE_GRAPH.constraint_builder.max_constraint_distance = 6.0
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 2.5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.angular_search_window = math.rad(10.)
POSE_GRAPH.global_constraint_search_after_n_seconds = 20
```
Expect the largest single reduction in peak CPU; retune `min_score` after, since fewer samples = fewer loop closures.
If localization quality allows, also lower `TRAJECTORY_BUILDER_3D.motion_filter` frequency: currently
`:62-64` (0.1 m / 5 deg / 5 s) already prunes well; keep it.

### 2. cartographer_ros publishers scale with graph size (`W3D:22-25`)

- `:25` `trajectory_publish_period_sec = 40e-3` (25 Hz). cartographer_ros rebuilds and publishes the
  `trajectory_node_list` MarkerArray for **every node of every trajectory** each period. With
  `-load_frozen_state=true` (`RCP/launch/carto_localization.launch.py`) the whole saved map's nodes are included,
  so the cost is O(map size) at 25 Hz even though nothing changes.
- `:22` `submap_publish_period_sec = 0.3` walks all submaps and builds a `SubmapList` (poses only, but
  O(submaps)) at 3.3 Hz; `:23` `pose_publish_period_sec = 2e-2` (50 Hz) does a TF lookup + `tracked_pose` publish +
  `tf` broadcast every 20 ms (`publish_tracked_pose = true` adds a second publisher at the same rate).
Fix:
```lua
trajectory_publish_period_sec = 0.5,   -- nobody needs the node markers faster; set 2.0 on robot
submap_publish_period_sec     = 1.0,
pose_publish_period_sec       = 0.04,  -- 25 Hz is plenty for a 20 Hz tracker
publish_tracked_pose          = false, -- unless something subscribes to /tracked_pose
```
or at runtime remove the markers from the robot entirely and visualise from a laptop.

### 3. `TransformBroadcaster` created per callback (`iRob_controller.cpp:215`)

`irob_motorfeedback_callback` executes `br = std::make_unique<tf2_ros::TransformBroadcaster>(this);` on **every**
motor feedback message (`irob_interface_eth` publishes it at 100 Hz: `iRob_interface_eth.cpp:28,269-346`;
the wireless/serial variants at 50 Hz), **even when `publish_tf: false`** (`irob_controller.yaml`). The constructor
creates a new `/tf` publisher (heap allocation, RMW endpoint creation, and DDS discovery announcements to every
participant) and destroys the previous one: tens of microseconds to milliseconds each and a continuous stream of
discovery traffic. Also `nav_msgs::msg::Odometry robotOdom` is built per call (fine).
Fix: create it once in the constructor, guard by `pub_tf`:
```cpp
// in constructor, after declaring publish_tf
if (pub_tf) br = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
// in callback: delete the make_unique line; keep `if (pub_tf) br->sendTransform(transform);`
```
Related (correctness, same file `:33-34,233`): odometry is integrated with `LOOP_TIME_SEC` = 20 ms but the callback
rate is the feedback rate (100 Hz with the ETH interface), so odom would run 2x fast (100 Hz vs the assumed 50 Hz) unless dt is taken from the
message stamp. Use `dt = stamp - prev_stamp`. The empty 50 Hz timer `irob_controller_runner` (`:169-174,274-277`)
should be deleted.

### 4. IMU-based pose extrapolator (`W3D:49-54`)

`use_imu_based = true` swaps in `ImuBasedPoseExtrapolator`. For every scan it calls
`ExtrapolatePosesWithGravity(hit_times)` (`cartographer_e12/cartographer/mapping/internal/3d/local_trajectory_builder_3d.cc:203`,
`imu_based_pose_extrapolator.cc:124-330`), which builds and solves a Ceres problem over every queued pose
(`pose_queue_duration = 5 s` -> ~25 nodes at 5 Hz) and re-integrates the IMU deque (5 s x 200 Hz = ~1000 samples)
several times (`IntegrateImu` x3 per node pair), plus per-hit interpolation for ~9600 hits (`hit_times` has one
entry per point because the driver provides no per-point time). That is per-scan overhead of several ms on a
Pi 4.
Fix (pick one):
- cheapest: `TRAJECTORY_BUILDER_3D.pose_extrapolator.use_imu_based = false` (constant velocity extrapolator; IMU still
  used for gravity alignment). Only worthwhile if scan-to-scan prediction is good enough for the robot speed.
- keep IMU-based but shrink it: `pose_extrapolator.imu_based.pose_queue_duration = 1.0`,
  `imu_based.solver_options.max_num_iterations = 5`, and `imu_sampling_ratio = 0.5` in `options` (`W3D:29`)
  to integrate 100 Hz instead of 200 Hz.

### 5. Occupancy grid node on a 3D run (`wlr722z_ros2/launch/carto_mapping.launch.py:25,61-67,91`)

`resolution` default is **0.01** (`:25`; the RCP launch files use 0.05) and `cartographer_occupancy_grid_node`
queries every submap each `publish_period_sec` (1 s). 3D Cartographer does not natively produce a 2D occupancy
texture, so this node either does wasted `submap_query` calls with large 3D responses or, if it does rasterise, does
so at 25x the cell count of 5 cm. Either way it is not needed for localization.
Fix: delete `cartographer_occupancy_grid_node` from the robot launch (or `condition=IfCondition(LaunchConfiguration('grid'))`
default false). If `/map` is needed by Nav2, pre-generate a 2D map offline (e.g. `pbstream` -> `cartographer_pbstream_to_ros_map`
or a slice) and serve it with `nav2_map_server`; or at minimum use `-resolution 0.05 -publish_period_sec 5.0`.

### 6. Trajectory server republishes an ever-growing path (`iRob_trajectory_server.cpp:159-196`)

`prevX`, `prevY` (`:73`) are uninitialised and **never assigned**; only `prevYaw` is (`:169`). After the robot is
more than `distance_update_threshold` from (0,0)-or-garbage the condition `diffDist > dist_update_threshold` is true
on **every** 200 ms tick, so `pathMsg.poses` gets one pose per tick and the **entire** path is re-published
(`:195-196`): O(N) copy+serialise per tick, O(N^2) total, unbounded memory. Also `diffOrient` is signed (no `fabs`),
and `irob_traj_server_param.yaml` has the key `distance_update_threshold` twice (the second should be
`angle_update_threshold`), so the angle threshold silently stays at its default.
Fix:
```cpp
// after pushing the pose
prevX = poseFeedback.transform.translation.x;
prevY = poseFeedback.transform.translation.y;
prevYaw = fYaw;                         // move this out of the unconditional section
diffOrient = std::fabs(std::atan2(std::sin(fYaw-prevYaw), std::cos(fYaw-prevYaw)));
// cap length
if (pathMsg.poses.size() > 2000) pathMsg.poses.erase(pathMsg.poses.begin(), pathMsg.poses.begin()+500);
```
Also change the yaml duplicate to `angle_update_threshold`. Publish with a reliable QoS depth 1 /
`transient_local` rather than depth 10.

### 7. WLR-722Z driver (`wlr722z_ros2/src/wlr_ros2.cpp`)

- `:505` `memset(u8SerialRxBuffer, 0, 128)` per read: negligible (128 B). Not a real cost, can stay.
- `:507-519` `read(fd, buf, 128)` with `VMIN=0, VTIME=10` (`:327-328`) returns as soon as *any* byte is
  available, so over the F042 USB-CDC bridge (3 Mbaud, ~250 kB/s, 3000 PCL pkt/s + ~200 IMU pkt/s, 80 B each) it
  does thousands of short reads/s (usually 1 USB packet = <=64 B), each a syscall + wakeup + the header-search state
  machine. Estimated 3-8% of a core on Pi 4. Fix: raise the buffer to 4096, set `tty.c_cc[VMIN] = 160; tty.c_cc[VTIME] = 1;`
  (return at 160 B or after a 100 ms inter-byte gap), and loop over multiple whole packets per read in the parser
  (the parser already supports data spanning reads).
- `:513-519` on `ret < 0` it does `goto lWait` with **no sleep or exit**: if `/dev/rs485` disappears (USB reset,
  brown-out) the thread spins at 100% of a core logging errors. Fix: `usleep(10000)` on `EINTR/EAGAIN`, and `break`/
  re-open on `EIO/ENODEV`.
- `:936-955` per-point math in `double` with 4 trig calls per point (48 000 pts/s -> ~200 k trig/s, ~2-4% of a
  core). `cos/sin(f64VerticalAngle[ring])` are constants: precompute 16-entry tables, use `float`/`sincosf`.
  Also `:934` `PointCloud2Iterator iterPCL(msgCloud,"x")` is constructed per packet and never used: delete it.
  `:951` `accumuCloud.points.push_back` without `reserve`: add `accumuCloud.points.reserve(9600)` in the constructor.
- `:958-965` `pcl::toROSMsg` rebuilds field descriptors with string allocations and copies; then `publish(msgCloud)`
  by const reference copies again. The point type is 32 B (`PCL_ADD_POINT4D` + intensity + `uint16 ring`, padded),
  so each scan is 307 kB (1.5 MB/s). Cartographer 3D (use_intensities=false, W3D) needs only XYZ. Fix: fill a
  `sensor_msgs::msg::PointCloud2` directly with 12- or 16-byte points (fields x,y,z[,intensity]), `reserve`, and
  publish as `std::unique_ptr<PointCloud2>` (`pubCloudScan->publish(std::move(msg))`), which enables zero-copy with
  intra-process/loaned messages and cuts bytes 2-2.5x. Keep `ring` only if you add a consumer that needs it.
- `RCLCPP_DEBUG` is called ~10x per packet (`:523,531,555,...`); each call does a logger-level lookup. Wrap in a
  compile-time macro or remove from the hot path (<1% but free to fix). The `std::ostringstream` hex dump
  (`:645-656`) is built **even when debug logging is off** on the unknown-type error path.

### 8. DDS / QoS

- Driver publishes with `SensorDataQoS` (best-effort, depth 5; `wlr_ros2.cpp:396-405`), which is correct. Make sure
  Cartographer is not asked for reliable/large depth (cartographer_ros uses sensor QoS for its inputs).
- A 307 kB message exceeds the 64 kB UDP datagram and is fragmented unless shared memory is used. Ensure Fast DDS SHM
  works (same user, `/dev/shm` accessible, no mismatched containers), or switch to `rmw_cyclonedds_cpp` with
  `<SharedMemory><Enable>true`/iceoryx, or `export RMW_FASTRTPS_USE_QOS_FROM_XML`/UDP-localhost-only if SHM is off.
  Set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (or `ROS_LOCALHOST_ONLY=1`) on the robot to avoid discovery storms
  with laptops on the same Wi-Fi (this multiplies the cost of finding #3).
- Cartographer's `/scan_matched_points2`, `/trajectory_node_list`, `/landmark_poses_list`, `/constraint_list`,
  `/submap_list` are published even with no subscriber; subscriber-less topics are cheap for serialisation only if
  the RMW skips it (Fast DDS does not for loaned/local, so some cost remains).

### 9. Behavior tree timer (`nav_behavior.cpp:137-143`)

`create_wall_timer(10 ms, nav_treeTick)` ticks a one-node tree (`behavior/nav_behavior.xml`) at 100 Hz and the
`StatefulActionNode::onRunning` (`:59-86`) only compares strings. 100 timer wakeups/s costs well under 0.5% of a
core; the timer is cancelled after success/failure (`:194,200`). Still: `RCLCPP_INFO ... %d` with `size_t` (`:47-51`)
is undefined behaviour, and `onRunning` returns RUNNING forever while `sIrobStatMsg` is the stale status of a
previous goal (not reset in `onStart`), which is a logic hazard rather than a CPU one.
Fix: `std::chrono::milliseconds(50)`; use `BT::SyncActionNode`/event-driven tick (tick only when `irob_stat` arrives)
if more BT nodes are added later.

### 10. iRob nodes (low)

- `iRob_maneuv3r_tracker.cpp:43,232` 20 Hz timer: per tick one `lookupTransform` (`:297`, `TimePointZero`, no blocking),
  an O(remaining-path) loop in `irob_calculateRemainDistanceToGoal` (`:~521-540`) and `irob_lookaheadFeedforward`, two
  Marker publishes with fresh stamps (`:384,411`) and a `cmd_vel` publish even when idle (`:723`). Total is small.
  Improvements: publish markers only if `get_subscription_count()>0` (or at 5 Hz), publish `cmd_vel` only when
  state changes in idle (watchdog at 5 Hz), cache cumulative path length once in the path callback instead of
  re-summing each tick.
- Each of `maneuv3r`, `maneuv3r_tracker`, `trajectory_server` owns a `tf2_ros::TransformListener` which spins its own
  thread and deserialises **all** `/tf` (Cartographer 25-50 Hz plus robot_state_publisher). Three listeners means 3x
  deserialisation; cheap individually (<1-2% each) but easy to cut by running the three in one process (component
  container) so they share one `tf2_ros::Buffer`.
- **`iRob_interface_eth.cpp:495-980` busy loop (finding 0).** `irob_tcpHandlerTask` runs `while(1)` with
  `ioctl(FIONREAD)` (`:497`), a non-blocking-style read only if >=4 bytes, a state `switch` (`:560`) and, in
  `eIROB_STATE_RUN` (`:915-919`), two `this->get_clock()->now()` calls per spin to gate the 100 Hz send. There is no
  `usleep`, `poll`, `select`, `SO_RCVTIMEO` or condition wait anywhere (grep for sleep/poll finds none), so **every
  motor thread spins at ~100% of a core** (one thread per motor, spawned at `:286`; `irob_eth.yaml` lists 4 motors).
  On a 4-core Pi 4 this alone saturates the CPU and starves Cartographer. The same pattern (re-connect `connect()` in
  `eIROB_STATE_INIT`, `:565`) hammers the network when a motor is unplugged.
  Fix: block with a timeout and wake on a timer, e.g.
```cpp
struct pollfd pfd{ i32iRobSocketFd, POLLIN, 0 };
const int period_ms = 10;                       // 100 Hz loop_rate
poll(&pfd, 1, period_ms);                       // sleeps until data or next send slot
if (pfd.revents & POLLIN) { /* read as today */ }
// RUN state: use std::chrono::steady_clock::now() (no rclcpp::Clock lookup), send when due
```
  or replace the thread with a `rclcpp` timer plus an `epoll`-driven reader. (If `irob_interface` serial/wireless
  variants are used instead of ETH, check their read loops for the same pattern: `iRob_interface.cpp`,
  `iRob_interface_wireless.cpp`; not reviewed in depth here.)

### 11. Python (`RCP/scripts/`, `IRB/irob_trajectory_maker`)

- `iRob_trajec_generator.py:46` and `carto_start_trajec.py:32`: 20 Hz timers whose callback calls `getKey()` which
  sets the terminal raw, `select()`s for 50 ms, and restores it: the executor is blocked ~100% of the time
  (low CPU, but 40 tty syscalls/s and callbacks are delayed up to 50 ms). Use a reader thread or `select(...,0)` in
  a 10 Hz timer. These are operator tools, not part of the runtime graph; do not start them on the robot.
- `irob_trajectory_maker.py:75` 4 Hz status timer publishes 1 string per tick: fine. `CCMA(w_ma=300,w_cc=3)` smoothing is
  recomputed only when poses change: fine. Editor/panel tools should run on the laptop, not the SBC.
- `pose_interpolatePoints` creates 51 `PoseStamped` per segment with `get_clock().now()` per pose
  (`iRob_trajec_generator.py:100-118`): O(segments*50) python objects on each added pose; use a single stamp and
  numpy. Only on user clicks.

### 12. Build flags

All `CMakeLists.txt` do `set(CMAKE_BUILD_TYPE "Release")`, `set(CMAKE_CXX_FLAGS "-std=c++17")` and
`set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -Wextra -Wpedantic -g")`
(e.g. `wlr722z_ros2/CMakeLists.txt:4-6`, `RCP/CMakeLists.txt:4-6`, `IRB/*/CMakeLists.txt:4-6`).
Consequences: (a) `-O3` is present but **`-DNDEBUG` is not** (Release flags are replaced), so `assert()` and
Eigen/PCL assertions stay on; PCL/Eigen heavy code (`wlr722z_ros2`) is slower. (b) `-g` bloats binaries.
(c) the line overrides anything passed on the colcon command line. (d) Cartographer itself (`cartographer_e12`) is
not affected: it adds `-O3 -DNDEBUG` when `CMAKE_BUILD_TYPE=Release` (`cmake/functions.cmake:104-105`), so make sure
it is built with an explicit Release and that `cartographer_ros`, `ceres`, and `abseil` are not a Debug/None build
(distro `ros-jazzy-cartographer*` packages are Release; a source `cartographer_ros` built with no build type is **not**).
Fix: remove the three `set(CMAKE_...)` lines and build with command-line flags (section 4), or replace with
```cmake
if(NOT CMAKE_BUILD_TYPE) set(CMAKE_BUILD_TYPE Release) endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
```

---------------------------------------------------------------------------------------------------

## 2. Quick-win checklist (order of effort vs payoff)

0. Add `poll()` or sleep to the per-motor loop in `iRob_interface_eth.cpp` (finding 0). Biggest single win if ETH is used.
1. Fix `iRob_controller.cpp:215` (create the broadcaster once). 5 minutes.
2. Fix `iRob_trajectory_server.cpp` prevX/prevY. 5 minutes.
3. `W3D`: ceres iterations 500->20, threads 4->1, optimization `num_threads` 7->2, `optimize_every_n_nodes`, `sampling_ratio`,
   `max_constraint_distance`, `log_solver_summary=false`. Config only.
4. `W3D`: `trajectory_publish_period_sec` 0.04 -> 0.5; `pose_publish_period_sec` 0.04; `submap_publish_period_sec` 1.0.
5. Remove the occupancy-grid node from the robot launch (`wlr722z/launch/carto_mapping.launch.py`).
6. Decide `use_imu_based` (finding 4) after measuring.
7. `wlr_ros2.cpp`: serial `VMIN/VTIME` + sleep on read error + precomputed trig + 16-byte XYZ(I) cloud + `unique_ptr` publish.
8. Fresh build with `-DCMAKE_BUILD_TYPE=Release` and arch flags (section 4); ROS discovery range limited to localhost.

---------------------------------------------------------------------------------------------------

## 3. Cartographer-specific tuning notes for 16-line / 5 Hz input

- 9600 pts/scan at 5 Hz is a light front end: per-scan local SLAM should be well under 50 ms even on a Pi 4 once
  `max_num_iterations` and `use_imu_based` are fixed. Anything beyond 200 ms per scan means the backend is starving the
  front end (threads), not that the front end is inherently slow.
- `num_accumulated_range_data = 1` (`W3D:36`) is correct; do not increase (it delays pose output).
- `rangefinder_sampling_ratio` / `imu_sampling_ratio` (`W3D:26,29`) can be 0.5 to halve IMU load if gravity estimate
  stays stable; leave `rangefinder_sampling_ratio = 1.0`.
- Keep the loaded `.pbstream` small: `pure_localization_trimmer.max_submaps_to_keep = 3` bounds backend cost during
  localization; the 2D sim file already uses it (`R1_localize_sim.lua:6`).
- Total thread budget on a 4-core board: driver (1 thread, ~10%), cartographer front-end (1), background pool (2-3),
  ceres inner threads (1-2), ROS executors. Keep `background + ceres_pose_graph` threads <= 4 total.

---------------------------------------------------------------------------------------------------

## 4. Profiling recipe on the board

Set up (once):
```bash
sudo apt install -y linux-perf htop sysstat      # `linux-tools-$(uname -r)` on Ubuntu
sudo sysctl kernel.perf_event_paranoid=-1 ; sudo sysctl kernel.kptr_restrict=0
sudo cpufreq-set -g performance 2>/dev/null || echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # remove laptop traffic from the measurement
```
Build with optimisation and symbols (frame pointers make `perf` call graphs usable):
```bash
cd ws
# generic aarch64; Pi 4: -mcpu=cortex-a72 ; Orange Pi 5 / RK3588S: -mcpu=cortex-a76.cortex-a55 (or -mcpu=native)
colcon build --symlink-install --cmake-args \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_CXX_FLAGS_RELWITHDEBINFO="-O3 -DNDEBUG -g -fno-omit-frame-pointer -mcpu=native" \
  -DCMAKE_C_FLAGS_RELWITHDEBINFO="-O3 -DNDEBUG -g -fno-omit-frame-pointer -mcpu=native"
# for the production build use  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-mcpu=native"
```
(Remove the `set(CMAKE_BUILD_TYPE ...)`/`CMAKE_CXX_FLAGS` lines first or they will override the command line.)

Baseline per-process / per-thread CPU:
```bash
top -H -d 2 -o %CPU                       # per-thread; look at cartographer_node (named worker threads), wlr_node
pidstat -t -u -p $(pgrep -d, -f 'cartographer_node|wlr_node|iRob|nav_behavior') 2
ps -L -o pid,tid,pcpu,comm -p $(pgrep cartographer_node) --sort=-pcpu | head -20
mpstat -P ALL 2                           # one core pegged = single-thread bottleneck; all cores 90% = oversubscription
```
Topic rates and bandwidth:
```bash
ros2 topic hz  /cloud            # expect ~5 Hz
ros2 topic hz  /imu              # expect ~200 Hz
ros2 topic bw  /cloud            # 307 kB/msg now; ~115 kB with XYZ-only
ros2 topic hz  /trajectory_node_list /submap_list /tracked_pose /tf
ros2 topic bw  /trajectory_node_list /irob_trajectory   # growth over time = finding 2 / 6
ros2 topic delay /cloud          # stamp lag (driver stamps host time at publish)
```
Hunt for discovery storms (finding 3):
```bash
ros2 topic info /tf -v | grep -c "Node name"      # should be stable; rising count = publisher churn
ros2 daemon stop; ros2 node list | wc -l
```
Cartographer internals:
```bash
# run cartographer_node with extra ROS args:
--ros-args --log-level cartographer_node:=info   # glog lines; look for "queue has N items", "Optimization ..." durations
# Built-in metrics: start the node with  -collect_metrics=true  and  -metrics_port 9100
curl -s localhost:9100/metrics | grep -E 'local_slam|constraint|pose_graph|work_queue|num_submaps'
# useful series: mapping_2d/3d_local_trajectory_builder_latency, mapping_constraints_constraint_builder_*_scores,
#                mapping_internal_pose_graph_work_queue_delay, mapping_internal_pose_graph_*_duration
```
perf (CPU hotspots):
```bash
sudo perf top -p $(pgrep cartographer_node) -g --call-graph fp          # live
sudo perf record -F 199 -g --call-graph dwarf,16384 -p $(pgrep cartographer_node) -- sleep 30
sudo perf report --no-children --sort symbol | head -60
# Expect (before fixes): ceres::*, FastCorrelativeScanMatcher3D / PrecomputationGrid3D, HybridGrid, ImuBasedPoseExtrapolator::ExtrapolatePosesWithGravity
sudo perf record -F 199 -g -p $(pgrep wlr_node) -- sleep 20 ; sudo perf report --no-children   # expect read()/tty, sincos, toROSMsg
sudo perf stat -e task-clock,context-switches,cpu-migrations,cache-misses -p $(pgrep wlr_node) -- sleep 20
sudo strace -c -f -p $(pgrep wlr_node) -- sleep 10      # count read() calls/s: thousands/s confirms finding 7
sudo perf trace -s -p $(pgrep iRob_controller) -- sleep 10   # many sendmsg/socket syscalls = finding 3
```
ROS-level timing for the control chain:
```bash
ros2 run tf2_ros tf2_monitor map base_link          # TF delay/rate from Cartographer
ros2 topic echo --once /rosout | head              # verify no log spam; also: journalctl -u r1_base -f | pv -l >/dev/null
```
A/B method: change **one** item, run the same 120 s recorded bag (`ros2 bag record /cloud /imu`, replay with
`ros2 bag play --clock -l` and `use_sim_time:=true`), compare `pidstat` average %CPU of `cartographer_node` threads,
the `local_trajectory_builder_latency` metric and the number of `queue has N items` warnings. Record
`vcgencmd measure_temp` / `cat /sys/class/thermal/thermal_zone*/temp` and the throttle flags
(`vcgencmd get_throttled` on Pi) so thermal limits do not masquerade as CPU cost.

Pass/fail targets (4x A72 @ 1.5-1.8 GHz): whole stack steady-state <= 150-200% total (of 400%),
`local_trajectory_builder_latency` p99 < 100 ms (at 5 Hz input), `work_queue_delay` not growing, `ros2 topic hz /tf` steady,
no single thread at 100% for more than a few seconds.

---------------------------------------------------------------------------------------------------

## 5. Items checked and found OK (no action)

- `memset` in the driver loop (128 B) and the CRC32 loop (80 B/pkt, table driven, `static const` table): negligible.
- BT tick count and structure; no `spin_some`/`spin_until` inside any timer callback anywhere (all nodes use plain `rclcpp::spin`).
  `nav_behavior` calls `rclcpp::spin` from `nav_setup()` after creating its timer: unusual but fine.
- `lookupTransform` in tracker/server uses `TimePointZero` with a 1 ns timeout: non-blocking; one lookup per tick (20 Hz / 5 Hz).
- No Python node runs at > 20 Hz in the runtime path; the heavy Python (trajectory maker/generator) is operator tooling.
- Sim 2D Lua configs (`R1_*`, `R2_*`): `max_num_iterations = 1000` (R2 localize), `use_online_correlative_scan_matching = true` (R2)
  and `optimize_every_n_nodes = 1` (R1 localize) are expensive but irrelevant to the 3D robot; if the 2D path is later
  used on the SBC, change them to 50 / false / 10.
