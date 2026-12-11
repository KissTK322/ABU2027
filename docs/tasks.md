# BR autonomy: task breakdown

Companion to `docs/design.md` (section references are written "D3.2" and so on). Each task is sized for one implementer session: a clear file set, inputs, and a test that can be run headlessly on x86 with ROS 2 Jazzy (`source /opt/ros/jazzy/setup.bash`).

Conventions for all tasks:
- Workspace root: `ws/`. New packages go under `ws/src/br_stack/`. Build with `colcon build --packages-up-to <pkg> --cmake-args -DCMAKE_BUILD_TYPE=Release`. Do **not** hard-set `CMAKE_CXX_FLAGS` or `CMAKE_BUILD_TYPE` in CMakeLists (CPU doc section 12). Use `set(CMAKE_CXX_STANDARD 17)`.
- `br_core` and `br_bt` must not include any `rclcpp` header. `br_core` may depend only on yaml-cpp (`yaml_cpp_vendor`) and gtest.
- BehaviorTree.CPP **v4** only (`find_package(behaviortree_cpp)`, headers `behaviortree_cpp/...`).
- Frame: `map` == field frame (D0 F9, D5.2). Field data is written for Blue, and Red is mirrored.
- Every task ends with its acceptance command passing and no new compiler warnings (`-Wall -Wextra`).
- Do not edit files outside a task's "Files" list without noting it in the PR description.

## Dependency graph and parallel waves

```
Wave 1 (all independent):  T1  T2  T3  T6  T12  T13  T14a  T11
Wave 2:                    T4 (T2,T3)   T5 (T4*)   T7 (T6, T5-interface)   T15 (T1)
Wave 3:                    T8 (T5,T7)   T9 (T1-free; T6,T8-interface)
Wave 4:                    T10 (T8,T9)  T16 (T1,T9,T11,T13,T15)
Wave 5:                    T17 (T10)    T18 (hardware; T14a,T16)   T19 (T4, T14b)
* T5 can start in Wave 1 against the header contract in D3.2/D3.4 plus a hand-written grid fixture. It must rebase onto T4 before merging.
```
Interface contracts that make the waves possible are frozen in design.md: field YAML schema (D3.1), grid YAML (D3.3), C++ types (D4.1, D7.1), `IRobotBackend` (T9 below), and messages (D6.1). Changing a contract requires a design.md update first.

---------------------------------------------------------------------------------------------------

## T1. `br_interfaces` package (msgs, srv, action)
- Size: S. Depends: none.
- Files: `ws/src/br_stack/br_interfaces/{package.xml,CMakeLists.txt,msg/SpotState.msg,msg/WorldState.msg,msg/TransferAreaState.msg,msg/StartCmd.msg,srv/PlanPath.srv,srv/SetWorldFact.srv,action/Mechanism.action}`.
- Input: D6.1 (copy the definitions verbatim).
- Acceptance: `colcon build --packages-select br_interfaces` succeeds. `ros2 interface show br_interfaces/action/Mechanism` prints the goal, result and feedback. `ros2 interface show br_interfaces/msg/WorldState` lists `spots` as `SpotState[]`.

## T2. Field spec YAML (data entry)
- Size: M. Depends: none.
- Files: `ws/src/br_stack/br_core/config/field_2027.yaml`, `ws/src/br_stack/br_core/config/grid_params.yaml`, `ws/src/br_stack/br_core/config/README_field.md` (schema reference, < 80 lines), `ws/src/br_stack/br_core/test/test_field_yaml.py` (pytest).
- Input: `docs/rulebook_summary.md` sections 1-5 (tables), schema in D3.1, grid params from D3.2 (`resolution 0.25`, `robot_radius 0.35`, `safety_margin 0.05`, per-tier origins).
- Work: fill in all tiers, areas, obstacles (pillars, L2 block on L1, L1 divider segments, ground divider segments with openings, the ramp/stairs block on the ground), POIs (2 start zones, L1 retry, transfer, 2 own L1 spots, 2 opponent L1 spots with `accessible: false`, 2 L1 shared, 4 L2, central pillar, Mustika pillar) and connectors (ramp_up drive waypoints, stairs_up, climb_L2/descend_L2 generators). Every entry has `src` and `verified` (true only for `[R]` items with no position component). Approach poses: use the D3.1 placeholders, with a comment `# mechanism-dependent`.
- Acceptance: `python3 -m pytest ws/src/br_stack/br_core/test/test_field_yaml.py` checks that (a) the YAML parses; (b) all POI ids are unique and every connector refers to existing tiers; (c) each spot centre matches RS section 5 within 1 mm; (d) each POI lies inside its tier region; (e) mirroring x -> -x of the Blue Transfer Area gives x in [-4, -3]. Print a list of unverified items.

## T3. `br_core` skeleton, types, FieldSpec loader with mirroring
- Size: M. Depends: none (codes against the D3.1 schema; uses the T2 file when merged, a minimal fixture YAML before that).
- Files: `br_core/{package.xml,CMakeLists.txt}`, `include/br_core/types.hpp`, `include/br_core/field_spec.hpp`, `src/field_spec.cpp`, `include/br_core/geometry.hpp` (point-in-rect/circle/segment-distance, footprint-in-union), `src/geometry.cpp`, `test/test_field_spec.cpp`, `test/fixtures/field_min.yaml`.
- Spec: `FieldSpec FieldSpec::load(const std::string& path, Team team)` applies mirroring for Red `(x, y, yaw) -> (-x, y, pi - yaw)` to all coordinates, including rect min/max swap. API: `tier(Tier)`, `areasFor(Tier)`, `obstaclesFor(Tier)`, `poi(id)`, `pois(Tier)`, `connectors()`, `sha1()`. Use `yaml-cpp`. Throw `std::runtime_error` with the key path on a schema error.
- Acceptance: `colcon test --packages-select br_core --ctest-args -R field` passes, covering: mirroring of rects, circles, poses and yaw; a missing key throws a message containing the key; `sha1()` is stable.

## T4. Grid builder, grid YAML I/O, `br_grid_tool`
- Size: M. Depends: T3.
- Files: `include/br_core/grid.hpp`, `src/grid.cpp`, `src/grid_yaml.cpp`, `tools/br_grid_tool.cpp`, `test/test_grid.cpp`.
- Spec: D3.2 (classification order, chars `x # T S R C P .`, 0.25 m, per-tier origins, footprint circle), D3.3 (YAML format, `rows` encoding with row 0 = lowest y), dynamic layer API `setSpotBlocked(spot_id, bool)` that inflates by the robot radius. Climb stations are generated from the `L2_edge` generator: L1 poses at `station_offset` outside each L2 edge, every `station_spacing`, facing in, keeping only stations whose cell is free. CLI: `br_grid_tool --field <yaml> --params <yaml> --team blue|red --tier ground|L1|L2 --out <grid.yaml> [--pgm <file.pgm>] [--ascii]` (the PGM comes with a Nav2 map YAML next to it).
- Acceptance (gtests): grid sizes are 44x44 / 28x24 / 12x12; `centre(i,j)` formula; the cells of the own L1 spot `L1_own_S` are `'S'`; the L1 cell centred at (2.125, 0.125) is free for Blue and the cell centred at (-2.125, 0.125) is free for Red; the L1 cell containing (-1.0, 0.125) (opponent half, non-shared) is `'x'` for Blue; cells within `0.135 + 0.40` of the central pillar on L2 are not traversable; L1 cell centres at x = 1.625 and 1.875 (y = 0.125) are `'#'` (too close to the L2 wall), the one at 2.625 is `'x'` (too close to the L1 edge), and the one at 2.375 is free; a YAML round trip is identical; `setSpotBlocked` changes the expected cell count. CLI smoke: `br_grid_tool ... --ascii` prints 24 rows for L1.

## T5. A*, PathBuilder, MultiTierRouter, PoiTimeTable, time model
- Size: L (split into T5a/T5b if needed: a = A* + PathBuilder; b = router + time table). Depends: T4 (or the fixture grid, see the waves).
- Files: `include/br_core/path_planner.hpp`, `src/astar.cpp`, `src/path_builder.cpp`, `src/router.cpp`, `include/br_core/time_model.hpp`, `src/time_model.cpp`, `config/time_model.yaml`, `test/test_path.cpp`.
- Spec: D3.4 points 1-7 exactly: 8-connected with no corner cutting, octile heuristic, turn penalty, start-cell fallback within 0.5 m, collinear pruning, current pose prepended and exact approach pose appended, unwrapped yaw equal to the goal yaw, `path_mode` param, trapezoid time estimate, Dijkstra over POI and connector nodes, `kind: drive` connectors merged into one leg. The `time_model.yaml` defaults are in D8.4.
- Acceptance (gtests): on an empty 10x10 fixture A* is optimal (length check); no path through `'#'`/`'x'`; every interior waypoint is an exact cell centre (`fmod((x-ox)/res - 0.5, 1) == 0` within 1e-9) except the first and last; there are no 3 collinear consecutive waypoints; yaw is continuous (|delta| <= pi) for goal yaw = pi with start yaw = -3.1; the route from `start_B` (ground) to `transfer` (L1) on the T2 field is one drive leg that includes the ramp waypoints; the route from `transfer` to an L2 spot contains a `climb_up` mech leg; a 2 m straight time estimate matches the formula; `PoiTimeTable` is symmetric within 5% for drive-only pairs; it builds in < 5 ms (assert in a test, Release).

## T6. WorldState, rules, scoring
- Size: M. Depends: none (types from D4.1; if T3 is not merged yet, create `types.hpp` per D4.1 and let T3 reconcile).
- Files: `include/br_core/world_state.hpp`, `src/world_state.cpp`, `include/br_core/rules.hpp`, `src/rules.cpp`, `include/br_core/scoring.hpp`, `src/scoring.cpp`, `test/test_scoring.cpp`, `test/test_rules.cpp`.
- Spec: D4.1-D4.3. `makeInitialWorld(const FieldSpec&, Team)` is optional; if FieldSpec is unavailable, provide `makeInitialWorld(std::vector<Spot>, Team)`. Rule flags A1/A2/A3 go in a `RuleOptions` struct (defaults per D11).
- Acceptance (gtests): an L1 complete own tower = 70, L2 = 140; an Earth on the wrong layer is rejected; a Sky with opponent colour up gives 0 to us and 40 to them; the transfer points (5 each) are counted; the mandate needs 2 complete towers with >= 1 shared and stays latched once met; `checkLegal` rejects: a 3rd carried block, a block while holding the Mustika, Sky on L2 when `br.tier == L1`, a Place on an `accessible=false` spot, and GetMustika before the mandate; Mustika 250 only if enshrined and the mandate is met.

## T7. ActionModel and TaskPlanner
- Size: L. Depends: T6; T5 interface (`PoiTimeTable::time(a,b)`). It can stub the table with a matrix fixture until T5 is merged.
- Files: `include/br_core/action_model.hpp`, `src/action_model.cpp`, `include/br_core/task_planner.hpp`, `src/task_planner.cpp`, `config/planner.yaml`, `test/test_planner.cpp`.
- Spec: D7.1 (candidates, durations, assumed success/failure), D7.2 (DFS depth D, beam B, feasibility margin, value formula, leaf heuristic terms and weights, tie-break, `Decision.why`). The strategies `greedy`, `lookahead`, `script` (list of Actions from YAML) and `script+greedy` are selectable by `PlannerParams.strategy`. Deterministic: no RNG.
- Acceptance (gtests with hand-made worlds): (1) Ground at t = 0 -> EnterL1. (2) On L1 carrying E,E with an empty own spot 1.6 m away -> Place on that spot. (3) Tower at height 2 on `L1_own_S`, carrying S -> Place there (finish the tower), not on a fresh spot. (4) Mandate met, nothing carried, 70 s left -> GetMustika. (5) 4 s left while carrying -> Park. (6) Every returned action passes `checkLegal`. (7) Timing: `decide()` < 2 ms for D = 3, B = 8 (Release build).

## T8. `br_sim` headless simulator (planner engine) and Monte Carlo CLI
- Size: L. Depends: T5, T6, T7.
- Files: `ws/src/br_stack/br_sim/{package.xml,CMakeLists.txt}`, `src/sim_world.{hpp,cpp}`, `src/tr_model.{hpp,cpp}`, `src/opponent_model.{hpp,cpp}`, `src/br_sim_main.cpp`, `scenarios/{tr_follow_no_opp.yaml,tr_follow_opp_medium.yaml,tr_script_slow.yaml}`, `scripts/plot_runs.py` (optional), `test/test_sim.cpp`.
- Spec: D8.1 (ground truth, noise lognormal per action type, failure draws and RS 3.6 consequences, TR `script` and `follow_br` models, opponent Sky consumption, shared-spot occupation and Sky flipping, observation model), D8.3 (CLI flags, JSON summary, timeline CSV, `--sweep`). Every BR action is checked with `checkLegal` against the ground truth, and violations are counted.
- Acceptance: `br_sim --scenario scenarios/tr_follow_no_opp.yaml --strategy lookahead --runs 2000 --seed 1 --out /tmp/a.json` finishes in < 10 s on x86 and the JSON has `violations == 0`. The same seed gives byte-identical JSON. With zero noise and `follow_br`, P(mandate) > 0.9 and the mean score > 300 (sanity, retune if the time model changes). gtest: a 1-run deterministic timeline matches the stored golden CSV.

## T9. `br_bt` node library and BT XML (ROS-free), BT-in-loop sim engine
- Size: L. Depends: T6, T7 (interfaces); T5 for NavigateToPoi planning. It integrates with T8's `SimWorld` for the BT engine. It may land in two PRs: (a) nodes + XML + load test with a mock backend; (b) `SimBackend` + `--engine bt` in br_sim.
- Files: `ws/src/br_stack/br_bt/{package.xml,CMakeLists.txt}`, `include/br_bt/backend.hpp`, `include/br_bt/context.hpp`, `include/br_bt/nodes/*.hpp`, `src/nodes/*.cpp`, `src/register_nodes.cpp`, `trees/br_main.xml`, `test/test_tree_load.cpp`, `test/mock_backend.hpp`; then `br_sim/src/sim_backend.{hpp,cpp}` and an `--engine bt` switch in `br_sim_main.cpp`.
- Backend contract (freeze it in `backend.hpp`):
  ```cpp
  enum class OpStatus { Idle, Running, Succeeded, Failed };
  struct StartInfo { bool pressed; Team team; uint8_t zone; bool is_retry; uint64_t seq; };
  struct MechGoal { uint8_t op, n_earth, n_sky, layer; Tier tier; double timeout_s; };
  struct MechResult { bool success; std::vector<BlockType> carry_after; std::string detail; };
  struct TransferObs { uint8_t n_earth, n_sky; bool mustika; double stamp; bool valid; };
  class IRobotBackend {
   public:
    virtual ~IRobotBackend() = default;
    virtual double now() = 0;                                   // s, monotonic (virtual in sim)
    virtual Pose2 pose() = 0; virtual double poseZ() = 0; virtual bool localizationOk() = 0;
    virtual void startPath(const std::vector<Pose2>& wps, double est_time_s) = 0;
    virtual OpStatus motionStatus() = 0; virtual void stopMotion() = 0;
    virtual void startMech(const MechGoal&) = 0; virtual OpStatus mechStatus() = 0;
    virtual MechResult mechResult() = 0; virtual void cancelMech() = 0;
    virtual StartInfo startInfo() = 0; virtual bool frozen() = 0;
    virtual TransferObs transferObs() = 0;
    virtual void reinitLocalization(const Pose2& p, double z) = 0; virtual OpStatus reinitStatus() = 0;
    virtual void onTierActivated(Tier, const Grid&) {}          // viz hook
  };
  ```
- Spec: the node table in D7.3 and the XML in D7.4 (v4 only; custom `HoldUntilBuzzer`; climb op passed as a literal subtree port). `registerBrNodes(factory, backend, ctx)`. Nodes never block. `onHalted` stops motion and cancels the mechanism.
- Acceptance: (1) gtest `test_tree_load`: `factory.createTreeFromFile(trees/br_main.xml)` succeeds with all nodes registered, and an unknown node in the XML fails (negative test). (2) gtest with the mock backend: freeze true -> the running NavigateToPoi receives `stopMotion()` within 1 tick; after unfreeze the tree resumes and calls `SelectNextTask` again. (3) `br_sim --engine bt --runs 3 --seed 1` gives violations == 0, and with zero noise the action sequence equals `--engine planner` for seeds 1-3 (consistency test in CTest). (4) The endgame test: at t = 175 the tree runs ReleaseAndRetreat and then HoldUntilBuzzer.

## T10. `br_autonomy` ROS node (RosBackend, TierGridManager, publishers)
- Size: L. Depends: T1, T9 (and transitively T4-T7).
- Files: `ws/src/br_stack/br_autonomy/{package.xml,CMakeLists.txt}`, `src/br_autonomy_node.cpp`, `src/ros_backend.{hpp,cpp}`, `src/tier_grid_manager.{hpp,cpp}`, `src/localization_client.{hpp,cpp}`, `params/br_autonomy.yaml`, `launch/br_fake.launch.py`, `launch/br_robot.launch.py` (robot bringup; the cartographer part uses T14 outputs and can be a stub until then).
- Spec: D6.2 (topics, namespace `/br`, QoS: `poses` reliable depth 1; `world` transient_local depth 1; grids transient_local and only built into messages if `get_subscription_count() > 0`), D6.3 (navigation handshake state machine incl. ignoring self-caused `canceled`, resend once, stuck timeout), D6.4 (start, freeze, retry), D5.3 Option S (`/start_trajectory` with `relative_to_trajectory_id = 0`, `finish_trajectory` on retry, using `cartographer_ros_msgs` service types), D5.4 tier detection from TF z (`base_link_height` param), D3.5 TierGridManager, D7.4 ticking (50 ms timer plus event ticks), `PlanPath` and `SetWorldFact` services (the latter refused when `match_mode: true`). Single-threaded executor.
- Acceptance: `launch_testing` test `test_br_fake.py` (uses T11 fakes and the real `irob_trajectory_maker` with T13 `smooth:false`): within 60 s of sim time the BR reaches the Transfer Area, `/br/world` shows `br_tier == 1`, at least one `PLACE` succeeds and `spots[L1_own_S].height >= 1`. All `/br/poses` messages have frame `map`, >= 2 poses, the first pose within 0.05 m of the TF pose, and the interior poses on cell centres. A stale `done` injected before a new goal does not complete it. `ros2 service call /br/plan_path ...` returns `ok`. CPU: `pidstat -p $(pgrep -f br_autonomy_node) 5 1` < 3% on x86.

## T11. `br_fake_hw` fake tracker, fake mechanism, fake start panel
- Size: M. Depends: T1 (for the action and StartCmd types; it can start from the D6.1 text).
- Files: `ws/src/br_stack/br_fake_hw/{package.xml,setup.py,setup.cfg,resource/br_fake_hw}`, `br_fake_hw/fake_irob_tracker.py`, `br_fake_hw/fake_mechanism.py`, `br_fake_hw/fake_start_panel.py`, `test/test_fake_tracker.py`.
- Spec: `fake_irob_tracker` mirrors `iRob_maneuv3r_tracker` I/O: it subscribes `path` and `irob_cmd`, publishes `irob_stat` (`starting` on idle -> run, `done`, `canceled` on stop or an empty path), and broadcasts TF `map -> base_link` moving along the path at a param speed (default 1.0 m/s) and z = the tier height plus `base_link_height` (z of each path pose is ignored; it takes the tier from a param or service `set_tier` that `fake_mechanism` calls after a climb). Rate 20 Hz. `fake_mechanism`: a `Mechanism` action server with durations from params (D8.4), success probability param (default 1.0), and `carry_after` bookkeeping. `fake_start_panel`: publishes one `StartCmd` after a delay param, and a `freeze` toggle service for tests.
- Acceptance: `colcon test --packages-select br_fake_hw` passes: a pytest with `rclpy` publishes a 3-pose path and receives `starting` then `done`, with the TF at the last pose within 0.02 m; a stop mid-way gives `canceled`; the mechanism action returns success after the configured duration (use_sim_time false, durations scaled by a `time_scale` param for fast tests).

## T12. Migrate `robotclub_playground2026` nav_behavior to BehaviorTree.CPP v4
- Size: S. Depends: none.
- Files: `ws/src/robotclub_playground2026/{CMakeLists.txt,package.xml,include/nav_behavior/nav_behavior.hpp,src/nav_behavior/nav_behavior.cpp}`.
- Work: `find_package(behaviortree_cpp REQUIRED)` and the dep `behaviortree_cpp`; includes `behaviortree_cpp/bt_factory.h`; `BT::NodeConfig`; `tickRoot()` -> `tickOnce()`; fix the include guard (`HAV_BEHAVIOR_HPP` typo); timer 10 ms -> 50 ms; `%zu` for size_t; reset `sIrobStatMsg` in `onStart` and require `starting` before accepting `done` (D6.3 lite); add the missing `<depend>` entries to `package.xml` (rclcpp, nav_msgs, geometry_msgs, irob_msgs, behaviortree_cpp, ament_index_cpp). Make `cartographer_ros`, `irob_interface`, `irob_controller` and `irob_maneuv3r` `find_package` calls `QUIET`/optional, because they are not needed to build `nav_behavior` and `cartographer_ros` is not installed (D0 F8). Remove the hard-coded `CMAKE_CXX_FLAGS` lines (CPU section 12).
- Acceptance: `colcon build --packages-up-to robotclub_playground2026` succeeds on Jazzy with only `irob_msgs` built from source. `ros2 run robotclub_playground2026 nav_behavior` starts and loads `behavior/nav_behavior.xml` (with `fake_irob_tracker` from T11 if available, it reaches "Finished Navigation").

## T13. `irob_trajectory_maker` parameters (smoothing off, yaw safety)
- Size: S. Depends: none.
- Files: `ws/src/iRob_bot_ros2/irob_trajectory_maker/src/irob_trajectory_maker.py`, `.../package.xml` (exec_depend `python3-numpy`, `python3-transforms3d`; note that `ccma` is pip-only and import it lazily).
- Work: ROS params `smooth` (bool, default true for backward compatibility), `ccma_w_ma` (default 300), `ccma_w_cc` (3), `points_per_meter` (20), `frame_id` ('map'). With `smooth:false`, publish the linear interpolation on `path` (and preview). Before `linspace`, unwrap the yaw of the next waypoint relative to the current one (`np.unwrap` on the yaw list). Fix `self.get_logge` -> `self.get_logger`. Import `ccma` only when `smooth` is true, so the node runs without ccma installed.
- Acceptance: a new pytest `test/test_interpolation.py` imports the interpolation function (refactor it into a pure function `interpolate(poses_xyyaw, ppm, smooth, w_ma, w_cc)`): for waypoints [(0,0,3.1), (1,0,-3.1)] all output yaws stay within [3.1, 3.1 + 0.1]; with `smooth:false` every input waypoint appears exactly in the output; the output count is `round(d * ppm) + 2` per segment. The node launches without `ccma` installed when `smooth:=false`.

## T14a. Cartographer 3D localization config and the build of `cartographer_ros` against the fork
- Size: M. Depends: none.
- Files: `ws/src/br_stack/br_autonomy/lua/br_localize_3d.lua`, `ws/src/br_stack/br_autonomy/lua/br_start_blue_A.lua` (example of Option L), `ws/src/br_stack/br_autonomy/launch/br_localization.launch.py`, `ws/docs/localization_howto.md` (mapping procedure covering all tiers, write_state, initial pose options; at most 1 page), and a `ws/src/.repos` or `ws/README` note naming the `cartographer_ros` source revision to clone (do not vendor it).
- Spec: D5.1-D5.3; CPU doc sections 1, 2, 4 for values; `publish_frame_projected_to_2d=false`; no occupancy grid node; `-start_trajectory_with_default_topics=false` and `-load_frozen_state=true`. The Option L example must state in a comment that it requires `pose_extrapolator.use_imu_based = true` and must not be combined with `use_initial_pose=true`.
- Acceptance: `cartographer_ros` builds from source against `cartographer_e12` on Jazzy (`colcon build --packages-up-to cartographer_ros`). The launch file starts `cartographer_node` with a pbstream argument (any existing 3D pbstream; if none is available, check the Lua with `cartographer_ros`'s `-configuration_basename` dry start or the `cartographer_print_configuration` tool if built). Hardware validation is in T18.

## T14b. Field <-> map calibration tool and per-tier map slices
- Size: M. Depends: T4 (grid PGM export), T14a.
- Files: `ws/src/br_stack/br_autonomy/scripts/map_slices.sh` (cartographer_assets_writer pipeline with `vertical_range_filter` per tier + `write_probability_grid`), `ws/src/br_stack/br_autonomy/config/assets_writer_tier_slices.lua`, `ws/src/br_stack/br_autonomy/scripts/fit_field_transform.py` (fits a 2D rigid transform from >= 3 surveyed point pairs, prints `field_T_map` and residuals).
- Acceptance: on any 3D pbstream the script produces 3 PNGs (ground / L1 / L2 bands). The pytest for `fit_field_transform.py` recovers a known (dx, dy, dyaw) from synthetic noisy pairs within 1 cm / 0.2 deg.

## T15. Transfer Area perception (crop box)
- Size: M. Depends: T1.
- Files: `ws/src/br_stack/br_autonomy/src/transfer_perception.{hpp,cpp}` (rclcpp component), `test/test_transfer_perception.cpp`, a CMake target addition.
- Spec: subscribe to `/cloud` (SensorDataQoS) and TF `map <- cloud frame` at the cloud stamp. Points in the Transfer Area box (from the field spec, team-mirrored; z from tier z + 0.02 to + 0.75) are binned into a 5 cm x/y occupancy grid, connected components are found, and each component is classified by its footprint and height (Earth about 0.35 m, Sky about 0.20 m, Mustika a sphere about 0.21 m sitting higher when held by TR; thresholds are params). Publish `TransferAreaState` at <= 5 Hz. No PCL; a single pass over the points; preallocated buffers.
- Acceptance: a gtest with synthetic PointCloud2 data (1 Earth cube, 1 Sky cube, plus noise points outside the box) gives n_earth = 1, n_sky = 1. The processing time for 9600 points is < 1 ms on x86 (asserted, Release).

## T16. ROS integration test suite and the fake launch
- Size: M. Depends: T1, T9, T10, T11, T13 (T15 optional).
- Files: `ws/src/br_stack/br_autonomy/test/test_br_fake.py` (launch_testing), `ws/src/br_stack/br_autonomy/launch/br_fake.launch.py` (if not completed in T10), CMake `add_launch_test`.
- Spec: D10 "ROS integration" row. Add scenarios: a freeze for 2 s mid-path (the robot stops and resumes), a retry (StartCmd `is_retry` with zone L1_retry; the world keeps its spots), and the endgame (the match clock is shortened by the param `t_end: 40` to keep the test short).
- Acceptance: `colcon test --packages-select br_autonomy && colcon test-result --verbose` passes in under 3 minutes wall time on x86.

## T17. Strategy evaluation study (simulation)
- Size: M. Depends: T8 (T9 for confirmation runs).
- Files: `ws/docs/strategy_eval.md` (results), `ws/src/br_stack/br_sim/scenarios/*` (added scenarios), `ws/src/br_stack/br_core/config/planner.yaml` (tuned weights).
- Work: compare `script` vs `greedy` vs `lookahead D=2/3`; ramp vs stairs; L1-only vs L1+L2 vs Mustika-first-after-mandate; sensitivity to place durations (+/-50%), TR delivery speed, opponent strength, and rule options A1-A3. Tune the planner weights with `--sweep` (2000 runs per point).
- Acceptance: a report with tables (mean, p10, p90 score, P(mandate), P(mustika)) per configuration, the recommended strategy and weights committed, and `br_sim` regression baseline numbers updated in `br_sim/test`.

## T18. On-robot CPU and localization validation (hardware team plus one implementer)
- Size: M. Depends: T14a, T10 (and the CPU doc fixes applied in their own tasks).
- Files: `ws/docs/hw_validation.md`.
- Work: the CPU doc section 4 recipe on the OPi 5 Pro with the full stack; record `pidstat` per process and per thread, Cartographer latency metrics, `tf2_monitor map base_link`; drive or carry over all tiers; record the z traces at the ramp and during an L1 -> L2 climb; time the re-init (Option S) at the start zones and the L1 retry zone.
- Acceptance: the document contains the measured numbers versus the D9 budget, the decision on 3D vs 2D-per-tier (D5.5), and the measured tier z values (`base_link_height`).

## T19. Field survey and spec update (when the Appendix or a practice field is available)
- Size: S-M. Depends: T2, T4, T14b.
- Files: `ws/src/br_stack/br_core/config/field_2027.yaml` (values and `verified: true` flags), `ws/docs/field_survey.md`.
- Work: compare every `verified: false` entry (D11 table) with the Appendix and with the map slices (overlay the `br_grid_tool --pgm` output on the T14b PNGs), then update.
- Acceptance: the T2 pytest still passes, the overlay images are attached in the document, and the remaining unverified items are listed.

---------------------------------------------------------------------------------------------------

## Summary table

| ID | Title | Size | Depends | Wave |
|---|---|---|---|---|
| T1 | br_interfaces | S | - | 1 |
| T2 | field_2027.yaml data entry | M | - | 1 |
| T3 | br_core skeleton + FieldSpec | M | - | 1 |
| T4 | GridBuilder + grid YAML + br_grid_tool | M | T3 | 2 |
| T5 | A*, PathBuilder, router, time model | L | T4 (fixture ok) | 2 |
| T6 | WorldState, rules, scoring | M | - | 1 |
| T7 | ActionModel + TaskPlanner | L | T6, T5-if | 2 |
| T8 | br_sim (planner engine) | L | T5, T6, T7 | 3 |
| T9 | br_bt nodes + XML + BT sim engine | L | T6, T7, (T5, T8) | 3 |
| T10 | br_autonomy ROS node | L | T1, T9 | 4 |
| T11 | br_fake_hw | M | T1 | 1 |
| T12 | RCP nav_behavior -> BT v4 | S | - | 1 |
| T13 | trajectory maker params / yaw unwrap | S | - | 1 |
| T14a | 3D localization config + cartographer_ros build | M | - | 1 |
| T14b | map slices + field transform fit | M | T4, T14a | 5 |
| T15 | Transfer Area perception | M | T1 | 2 |
| T16 | ROS integration tests | M | T1, T9, T10, T11, T13 | 4 |
| T17 | strategy evaluation study | M | T8 | 5 |
| T18 | on-robot CPU and localization validation | M | T14a, T10 | 5 |
| T19 | field survey and spec update | S-M | T2, T4, T14b | 5 |
