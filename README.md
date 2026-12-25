# BR stack (ABU Robocon 2027 Builder Robot)

ROS 2 Jazzy packages for the autonomous Builder Robot (BR) of ABU Robocon 2027
("The Pursuit of Mustika Nusantara"). C++, BehaviorTree.CPP v4, Cartographer 3D localization.

The robot runs on the Robot Club KMITL (E12) platform. This repo holds only our packages; the E12 packages are
used from their own repositories (see below).

## Packages (`src/`)

| Package | What it does |
|---|---|
| br_core | Field model, 0.25 m grid per tier, A* waypoints on cell centres, world state, rules, score, planner |
| br_bt | Behavior tree nodes and `trees/br_main.xml` |
| br_autonomy | Main ROS node (BT, grid, tracker handshake, Cartographer client, Transfer Area lidar check) |
| br_traj | Trajectory maker, same topics as E12 `irob_trajectory_maker` |
| br_sim | Headless match simulator for strategy tests |
| br_opponent | The other team in the Gazebo match, plays by itself without sensors |
| br_fake_hw | Fake tracker, mechanism and start panel for tests without the robot |
| br_web | Web app (C++ server + pages) |
| br_vision | Camera: Sky top colour, Transfer Area blocks, ArUco (OpenCV) |
| br_gz | Gazebo Harmonic simulation of the field and the BR |
| br_interfaces | Messages, services, action |
| br_launcher | Desktop menu and build script (bash) |

## Needed repositories

Clone next to `src/` in the same colcon workspace:

- https://github.com/E12-CO/iRob_bot_ros2 (irob_msgs, irob_maneuv3r tracker, irob_trajectory_maker)
- https://github.com/E12-CO/robotclub_playground2026 (field mesh used by br_gz, nav_behavior example)
- https://github.com/E12-CO/wlr722z_ros2 (WLR-722Z lidar driver)
- https://github.com/E12-CO/cartographer_e12 (Cartographer fork with initial pose)

Patches for those repos (Jazzy build fixes, CPU fixes) are in `docs/patches/`. See `docs/STATUS.md` for which
are needed.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src <paths of the E12 packages> --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test && colcon test-result --verbose
```

Cartographer for Jazzy without sudo: `src/br_autonomy/scripts/build_cartographer_jazzy.sh`
(details in `docs/cartographer_build.md`). Full rebuild script: `src/br_launcher/build_all.sh`.

## Docs

Start with `docs/STATUS.md` (what is done, what is verified, what needs the real robot).
Design: `docs/design.md`, `docs/design_web.md`, `docs/design_vision.md`. Rules: `docs/rulebook_summary.md`,
`docs/rule_questions.md`. Strategy: `docs/strategy_eval.md`. Style: `docs/style_guide.md`.

## Licence

Each package states its licence in `package.xml`: Apache-2.0, except `br_gz` (GPL-3.0-only, because it includes
the field mesh from robotclub_playground2026).
