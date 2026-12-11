# Python removal plan (br_stack)

User rule: no Python in our own code (br_stack packages, our launch files, tests, tools). Third-party E12 Python
(`iRob_bot_ros2/irob_trajectory_maker/src/irob_trajectory_maker.py`, `robotclub_playground2026/scripts/*.py`)
stays untouched upstream; our stack must not need it at run time or test time.

Inventory taken 2026-12-08 (`find src/br_stack -name '*.py' -o -name setup.cfg`, 12 files, 1362 lines):

| File | Lines | What it does | Replacement | Task |
|---|---|---|---|---|
| `br_fake_hw/setup.py`, `setup.cfg`, `resource/`, `br_fake_hw/__init__.py` | 31 | ament_python packaging | ament_cmake `CMakeLists.txt` | W1 |
| `br_fake_hw/br_fake_hw/fake_irob_tracker.py` | 178 | fake iRob_maneuv3r_tracker: `path`/`irob_cmd` -> `irob_stat`, TF `map->base_link` | `br_fake_hw/src/fake_irob_tracker.cpp` (+ `team`/`zone` params so the launch needs no arithmetic) | W1 |
| `br_fake_hw/br_fake_hw/fake_mechanism.py` | 203 | `Mechanism` action server, durations, `set_tier` call | `br_fake_hw/src/fake_mechanism.cpp` | W1 |
| `br_fake_hw/br_fake_hw/fake_start_panel.py` | 68 | one `StartCmd` after a delay, freeze toggle | `br_fake_hw/src/fake_start_panel.cpp` | W1 |
| `br_fake_hw/test/test_fake_tracker.py` | 184 | T11 pytest | `br_fake_hw/test/test_fake_hw.cpp` (gtest, in-process executor) | W1 |
| (dependency) `irob_trajectory_maker.py` used by `br_fake.launch.py` and the integration test | - | `poses` -> `path` interpolation | new package `br_traj` (C++ port of the patched node incl. smooth/CCMA-equivalent, yaw unwrap, frame_id, points_per_meter) | W1 |
| `br_autonomy/launch/br_localization.launch.py` | - | cartographer localization | `br_localization.launch.xml` | T14a |
| `br_autonomy/launch/br_fake.launch.py` | 83 | fake stack bringup, zone arithmetic | `br_fake.launch.xml` (`traj_impl:=br|irob`, default br; zone pose computed in the fake nodes) | W2 |
| `br_autonomy/launch/br_robot.launch.py` | 64 | robot bringup | `br_robot.launch.xml` (uses `br_traj`) | W2 |
| `br_autonomy/test/test_br_fake.py` | 283 | T10/T16 launch_testing integration test | `br_autonomy/test/test_br_fake.cpp`: gtest that starts the XML launch as a child process group (`ros2 launch ...`), observes with an in-process test node, kills the group at the end. Same assertions, CPU check from `/proc` | W2 |
| `br_core/test/test_field_yaml.py` | 239 | T2 data checks of `field_2027.yaml`/`grid_params.yaml` | `br_core/test/test_field_yaml.cpp` (yaml-cpp, same checks) | W2 |
| `br_sim/scripts/plot_runs.py` | 29 | optional printing/plotting of br_sim JSON | deleted; `br_sim --quiet` already prints the summary, charts move to the web Simulation page (W-web) | W2 |

CMake: drop `ament_cmake_pytest`, `launch_testing_ament_cmake` and `ament_cmake_python` from all br packages;
`package.xml` loses `python3-*`, `rclpy`, `launch_testing*` and `ament_cmake_pytest` dependencies.

Acceptance (checked in the final verification): `find src/br_stack -name '*.py'` prints nothing,
`grep -rl 'irob_trajectory_maker' src/br_stack` only finds README/doc mentions, full `colcon test` passes.

## Why br_traj replaces irob_trajectory_maker (lead decision with the user, 2026-12-08)

Our grid/A* planner in br_autonomy publishes cell-centre waypoints on `poses`; a trajectory maker turns them into
the dense `path` for `iRob_maneuv3r_tracker`, as the user wanted. `br_traj` is a C++ drop-in of E12's
`irob_trajectory_maker` (same topics `poses` -> `path` + preview topics, same params `smooth`, `ccma_w_ma`,
`ccma_w_cc`, `points_per_meter`, `frame_id`, yaw unwrap, accepts >= 2 poses), but with `smooth` default **false**:
- upstream smoothing (CCMA, window 300 points) pulls short grid paths off the cell centres the planner checked
  for clearance, so a smoothed path can cut corners next to obstacles;
- `ccma` is a pip-only package (not in rosdep, not on the robot image);
- the user's no-Python rule for our stack;
- the `smooth:=false`, `points_per_meter`, `frame_id`, yaw-unwrap params exist only in OUR local, uncommitted patch
  to E12's file (`docs/patches/iRob_bot_ros2.patch`); upstream E12 does not have them, so relying on E12's node would
  rely on an unpublished patch.

Launch files select the implementation with `traj_impl:=br|irob` (default `br`). `irob` runs E12's Python node with
`smooth:=false` and needs the local patch applied; we never edit or push E12's repo beyond that existing patch.
A gtest in br_traj checks the same behaviour as the patched `interpolate()` (per-segment point count, waypoints kept
exactly, yaw bounds for the wrap case).

## Update 2026-12-10: both trajectory makers stay selectable

`traj_impl:=br|irob` in `br_fake.launch.xml` and `br_robot.launch.xml`; the default is chosen from a measured
comparison (`docs/trajectory_choice.md`). E12's node is Python, but it is their code; our packages stay Python-free.
- Upstream E12 `irob_trajectory_maker` always smooths with CCMA (window 300 points). On short grid paths this pulls
  the path off the cell centres the planner checked for clearance (corners get cut).
- Our local patch adds the `smooth` param (we run `smooth:=false`), `points_per_meter`, `frame_id`, yaw unwrap and a
  lazy `ccma` import. Without the patch the paths bend off cell centres. Ready-to-send patch for E12:
  `docs/patches/irob_trajectory_maker_for_e12.patch` (only the trajectory maker; the full local diff is
  `docs/patches/iRob_bot_ros2.patch`). A personal fork of iRob_bot_ros2 (if the user wants one) would carry it.
- The pip module `ccma` is NOT installed on this PC (checked: `import ccma` fails); `smooth:=false` never imports it.
  numpy and transforms3d are installed.
- The integration test runs for both `traj_impl` values; the irob case is skipped with a reason if E12's node or its
  Python deps are missing.
