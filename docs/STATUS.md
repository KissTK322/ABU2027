# BR stack status

Last update: 2026-12-11.
"Verified" means a build, test or command run on the development PC (x86, Ubuntu 24.04, ROS 2 Jazzy).
Nothing has been run on the real robot yet.

## 1. Where things are

| What | Path |
|---|---|
| Our packages | `ws/src/br_stack/*` |
| E12 clones (with local, uncommitted patches) | `ws/src/{iRob_bot_ros2, robotclub_playground2026, wlr722z_ros2, cartographer_e12, ...}` |
| Patches for the E12 repos | `ws/docs/patches/` |
| Build / install | `~/br_stack/build`, `~/br_stack/install` (script: `br_launcher/build_all.sh`) |
| Cartographer (E12 fork) for Jazzy | `~/br_stack/carto_ws` (script: `br_autonomy/scripts/build_cartographer_jazzy.sh`) |
| Desktop launcher | `~/Desktop/br-robot.desktop` -> `br_launcher/br_launcher.sh` |

Environment order: `/opt/ros/jazzy/setup.bash`, then `~/br_stack/carto_ws/env_carto.sh`, then
`~/br_stack/install/setup.bash`.

## 2. Packages

| Package | What it does | State |
|---|---|---|
| br_core | Field model, 0.25 m grid per tier, A* waypoints on cell centres, world state, rules, score, planner | verified |
| br_bt | Behavior tree (BT.CPP v4), actions in the style of E12 `nav_behavior` | verified |
| br_autonomy | ROS node: BT + grid + nav handshake with the iRob tracker + Cartographer client + Transfer Area lidar check + Sky top vote | verified with fake hardware |
| br_traj | C++ trajectory maker, same topics as E12 `irob_trajectory_maker` (default `traj_impl:=br`) | verified |
| br_sim | Headless match simulator (planner engine and BT engine) | verified |
| br_fake_hw | Fake tracker, mechanism and start panel | verified |
| br_web | C++ web server and pages (Ready, Status, Launch, Drive, Match, Simulation) | verified, some buttons not clicked |
| br_vision | OpenCV: Sky top colour, Transfer Area blocks, ArUco | verified on synthetic images |
| br_gz | Gazebo Harmonic sim: E12 field mesh, BR box, lidar 2d/3d, camera, blocks | verified headless |
| br_interfaces | Messages, services, action | verified |
| br_launcher | Desktop menu, build script | headless modes verified |

## 3. Last full check (2026-12-11, `~/br_stack`)

- Clean build of 14 packages (ours plus irob_msgs, irob_trajectory_maker, irob_maneuv3r, robotclub_playground2026):
  0 compiler warnings.
- `colcon test`: 371 tests, 0 errors, 0 failures, 1 skipped (after the Gazebo smoke test fix: 3 runs in a row passed).
- `docs/check_style.sh`: OK (8 long string lines left as warnings).
- No Python files in `br_stack`.
- Cartographer fork 945c824 + our Ceres 2.2 patch builds on Jazzy without sudo; `cartographer_node` loads
  `br_localize_3d.lua`.

## 4. E12 upstream (checked 2026-12-11)

- `iRob_bot_ros2` 7dda1ab: the tracker now sends `running` instead of `starting`. Our handshake, the fake tracker and
  the patched `nav_behavior` accept both.
- `iRob_bot_ros2` 7dda1ab: `irob_trajectory_maker_panel.cpp` uses members that are not in the header, so the package
  does not build. Fix: `patches/irob_trajectory_maker_panel_header.patch`.
- `cartographer_e12` 945c824: `initial_robot_pose.transform.Rotation(...)` has no effect (static factory, result is
  dropped), so the Lua initial pose is still passed unchanged. The file also needs `patches/cartographer_e12_ceres22.patch`
  for Ceres 2.2.
- `cartographer_ros` needs `patches/cartographer_ros_jazzy.patch` (duplicate gflags abort).

## 5. Decisions

| Topic | Decision | Doc |
|---|---|---|
| Rulebook | ABU Robocon 2027 V1.1 + Appendix V1.1 | rulebook_summary.md, appendix_findings.md |
| Strategy | lookahead depth 3, beam 8 | strategy_eval.md |
| Trajectory maker | `br` (same path as `irob`, less CPU, no patch needed); `irob` still selectable | trajectory_choice.md |
| Robot size | 0.60 x 0.60 m placeholder (user, 2026-12-21: `robot_radius` 0.30, `footprint_width` 0.60, margin 0.05; the biggest legal start size is 0.70; grid model works up to radius 0.40) | footprint.md |
| Tier limit | The BR plays ground and L1 only for now (it cannot climb to L2): `planner.max_tier: L1` in `br_core/config/planner.yaml` is the default and the one source (planner, BT, br_sim, br_autonomy). No climb, no L2 towers, no Mustika (needs L2). Back to the full game: `max_tier: L2` in `planner.yaml`, or `max_tier:=L2` on `br_fake.launch.xml` / `br_robot.launch.xml` (also `BR_MAX_TIER=L2` for the br_gz launch files), `br_sim --max-tier L2`, or the Max tier switch on the Launch page (`max_tier` in `br_web/config/web.yaml`). L1-only results: strategy_eval.md section 12 (lookahead D=3 stays) | strategy_eval.md |
| Lidar mounting | Upright (team decision, the tilted mount is not continued). Sim: with wheel odometry the pose stays on L1 (0.2 to 0.3 m xy, full match score 250), the ground / ramp xy error is 0.13 to 0.27 m, limited by the sim map (not by the tuning). Needs the real robot: the real hall has a ceiling and walls (the sim has none, upright on L1 sees 59 points per scan), the sim terrain z is set by a node (no wheel physics), `mecanum_a` is a limiter and not wheel physics, the real scan is stamped late and skewed (sim is not) | localization_howto.md section 6 |
| Style | E12 style, short simple comments | style_guide.md |

## 6. Needs the real robot or the user

- Real BR size, base_link (lidar) height (now 0.3 m in the fake hardware, 0.70 m in Gazebo), camera mount.
- Camera height: a complete tower top is 0.9 m above its floor. The camera must be higher than that to see the
  Sky top (mast up to 1.2 m during play), or the Sky side colour must tell the top colour (rule question Q6).
- A 3D map (pbstream) of the field made with the WLR-722Z. The E12 sim map is 2D.
- Real action times (place, pick, climb) and TR delivery speed: the strategy results depend on them.
- CPU on the Orange Pi 5 Pro with the full stack; the CPU patches in the E12 repos are not tested on hardware.
- Odometry scale changed by the iRob_controller patch (measured dt): re-check the tuning.
- Lidar mounting height / upright check on the real robot: real ceiling and wall returns on L1, real odometry slip and scan skew (sim limits in localization_howto.md 6.3 to 6.8); the sim map U should be remade (it is 0.1 to 0.25 m warped, junk submaps).
- Rule questions Q1-Q6 for the organisers: rule_questions.md.

## 7. Not done yet

- Gazebo: platforms, ramp and stairs are visual only (the robot drives through them); pick/place of blocks
  (`br_gz_mech`); Cartographer + br_autonomy inside Gazebo in one launch.
- Web: 3D replay page; Start/Retry/Freeze buttons and the phone layout were not clicked through.
- Launcher: zenity dialogs and the RViz/Gazebo windows were not opened during tests.
- Before we play L2 (`max_tier: L2`): fix the Mustika wait time in `ActionModel::mustikaFetch` (`br_core/src/action_model.cpp`).
  It always counts the full 25 s and does not take off the time the TR is already fetching (planner says 31.9 s, real is
  about 9.8 s). It can pick the wrong next task. This is why the L2 golden went 605 -> 560 with the 0.60 m robot.
  Fix it together with new planner tuning: the fix alone made the mean L2 score lower in most cases. L1 is not affected.

## Update 2026-12-21
- Real robot: Orange Pi 4 Pro (Allwinner A733, NPU 3 TOPS Vivante, use the Vivante/ACUITY SDK, not RKNN), Ubuntu 22.04
  / ROS 2 Humble. Robot size 600 x 600 x 900 mm (grid robot_radius 0.30, footprint_width 0.60).
- First real data: bag `~/br_stack/bags_real/2026-11-21_lift1` (lidar + IMU, no odometry). The seniors' mapping Lua
  makes a clean map, ours without odometry drifts (`~/br_stack/bags_real/README.md`).
- Sim wheel odometry used before was truth based (too good). New sources: mecanum (from wheel commands), dead wheel,
  fused, none; Lua ours / seniors'. Experiment in `docs/odometry_experiment.md`, results `~/br_stack/results/odom_exp/`.
- Upstream iRob_bot_ros2 fixed the panel header (9acedc6) and the ETH CPU use with epoll (5c6d505): drop our local
  patches for these two files when pulling.
- Plan: move the project to a new PC (WSL2, Ubuntu 22.04, Humble, Gazebo Classic like the seniors).
- Vision plan (later, after agreeing the detection format with the teammate who trains YOLO): keep the colour checker
  (B: widen the ROI by the pose error and take the largest colour blob) as the fallback, and add YOLO on the A733 NPU
  (C: box finder, compare YOLOv8n and YOLO26n; Radxa A733 docs report about 79 fps for v8n and 29 fps for 26s at
  640 px, inference only) with our colour step for the top/bottom colour; both feed one result format
  (proposed vision_msgs/Detection2DArray on /br/vision/detections), one merge step and the existing vote. Then D: lidar
  counts the tower layers.
