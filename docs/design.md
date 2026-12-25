# Builder Robot (BR) autonomy design: ABU Robocon 2027

Status: design only (no repo source edited). Author: tech lead. Date: 2026-12-06.
Inputs: `docs/rulebook_summary.md` (RS), `docs/research_notes.md` (RN), `docs/cpu_bottlenecks.md` (CPU),
code in `src/robotclub_playground2026` (RCP), `src/iRob_bot_ros2` (IRB), `src/cartographer_e12`, `src/wlr722z_ros2`.
Task breakdown: `docs/tasks.md`.

---------------------------------------------------------------------------------------------------

## 0. Findings from the existing code that shape the design

| # | Finding | Consequence |
|---|---------|-------------|
| F1 | Only **BehaviorTree.CPP 4.9.0** is installed (`ros-jazzy-behaviortree-cpp`, headers in `/opt/ros/jazzy/include/behaviortree_cpp/`). There is no `behaviortree_cpp_v3` for Jazzy. `RCP/CMakeLists.txt` does `find_package(behaviortree_cpp_v3)` and `include/nav_behavior/nav_behavior.hpp` includes `behaviortree_cpp_v3/...`, so **RCP does not build on Jazzy**. The XML already says `BTCPP_format="4"`. | **v4 migration is required** (task T12). New code targets v4 only. v4 differences that matter: headers `behaviortree_cpp/bt_factory.h`; `BT::NodeConfig` (the alias `NodeConfiguration` still exists, `tree_node.h:137`); `tree.tickRoot()` is replaced by `tree.tickOnce()` / `tickWhileRunning()`; `KeepRunningUntilFailure`, `Switch2..6`, script preconditions (`_skipIf`, `_while`), and `registerNodeType<T>(id, extra_ctor_args...)` for dependency injection. CMake: `find_package(behaviortree_cpp REQUIRED)`, target dep `behaviortree_cpp`. |
| F2 | iRob path pipeline: planner publishes `nav_msgs/Path` on **`poses`** -> `irob_trajectory_maker.py` (linear interpolation 20 pts/m, then **CCMA(w_ma=300, w_cc=3)** smoothing) publishes **`path`** -> `iRob_maneuv3r_tracker` (holonomic pure pursuit, 20 Hz, pose from TF `map -> robot_frame_id`) publishes `cmd_vel` and status strings on `irob_stat` (`starting`, `done`, `failed`, `canceled`); command topic `irob_cmd` (`stop`). `irob_trajectory_server` is only a pose logger (`/irob_trajectory`), not part of the command path. | We keep this pipeline and publish waypoint lists on `poses`. Three defects must be handled (see F3-F5). |
| F3 | `poses_callback` rejects < 2 poses (and has a typo `self.get_logge`), so a 1-cell move needs the current pose prepended. Frame id is hard-coded `'map'`. Yaw is linearly interpolated with `np.linspace` **without angle wrapping**, so `3.1 -> -3.1` rotates the long way. | Path builder always prepends the current pose, uses frame `map`, and emits an **unwrapped (continuous) yaw sequence**. |
| F4 | CCMA with `w_ma=300` on a 20 pt/m path is a moving average over ~15 m. On our short (0.5-4 m) grid paths it pulls the path far off the cell centres and corner-cuts into walls. `ccma` is not installed on this machine. | Task T13 makes smoothing configurable (`ccma_w_ma`, `ccma_w_cc`, `points_per_meter`, `smooth: false`) in the trajectory maker. BR runs with `smooth: false` (pass-through interpolation), so the robot really passes through cell centres. |
| F5 | Tracker status has no goal id. It publishes `starting` only on the idle -> run transition, `done` at the goal, `canceled` on `stop` or on an empty path. The old `NavAction` never resets `sIrobStatMsg`, so a stale `done` finishes the next goal instantly. | The ROS backend runs a small handshake (section 6.3): `stop` (if busy), then publish, then require `starting` before accepting `done`, plus a timeout. |
| F6 | The real robot uses **Cartographer 3D** (`wlr722z_ros2/params/wlr722z_mapping.lua`, one point cloud plus IMU, `published_frame = base_link`). The 2D Lua files in RCP are Gazebo-sim only. There is no 3D localization Lua yet. `base_link` coincides with `laser_frame` in `wlr722z.urdf`, so `base_link` z is the lidar mounting height above the floor. | Localization stays 3D. A single 3D map covers all tiers, and the tier comes from z (section 5). |
| F7 | `cartographer_e12` adds Lua `TRAJECTORY_BUILDER_3D.initial_poses = {{time, transform={translation={x,y,z}, rotation={roll,pitch,yaw}}}}` (`local_trajectory_builder_options_3d.cc:65-74`). It is consumed **only by `ImuBasedPoseExtrapolator::InitializeWithImu`** (`imu_based_pose_extrapolator.cc:59-72`). `PoseExtrapolatorInterface::CreateWithImuData` ignores it when `pose_extrapolator.use_imu_based = false`. Only `initial_poses[0]` is used, and `time` is ignored. It sets the pose of the **local** trajectory frame. | See section 5.3. If CPU work turns `use_imu_based` off (CPU finding 4), the Lua initial pose **silently stops working**. Use the `start_trajectory` service as the primary re-init path. |
| F8 | `cartographer_ros` is not installed (an apt candidate `ros-jazzy-cartographer-ros 2.0.9003` exists, but it pulls upstream `libcartographer`, not the fork). | Build `cartographer_ros` from source against `cartographer_e12` (T14). BR code depends only on `cartographer_ros_msgs` (service types), not on `cartographer_ros`. |
| F9 | The existing sim pbstream and CSV paths use a `map` frame whose origin is about the Red start zone. Example: `abu_red_start_to_l1.csv` ends at (1.56, 3.60), which is field (-3.44, -1.40), the Red Transfer Area. `carto_start_trajec.py` uses (10, 0) for the Blue start. That gives **field ~= map - (5.0, 5.0)** (Gazebo spawn at field (+/-5, -5)). This is **unverified** and is a sim artefact only. | The new stack defines `map` = **field frame** of RS section 0 (origin at the field centre, +x Blue, +y Mustika end). The real-robot map is built with the initial pose given in the field frame (section 5.2), so that `map == field`. Any residual offset goes in `field_T_map` (param, default identity). |
| F10 | Gazebo classic (used by RCP launch files) does not exist on Jazzy. | The simulator is headless and custom (section 8). It needs no Gazebo. |

---------------------------------------------------------------------------------------------------

## 1. Scope and goals

BR (fully automatic, RS 3.4) must:
1. leave the start zone, enter L1 (ramp or stairs) and reach the Transfer Area;
2. repeatedly pick blocks that TR (manual, no comms allowed, RS 3.4) has left in the Transfer Area, at most 2 carried;
3. build towers Earth, Earth, Sky (own colour up) on L1 and L2 Building Spots;
4. meet the Sanctuary Mandate (2 Complete Towers, at least 1 in a shared area), then take the Mustika at the Transfer Area and enshrine it on the Central Pillar (L2 centre) for 250 points;
5. release everything and stand clear of towers at the buzzer (nothing scores while touched).

Non-goals for v1: opponent tracking, tower verification by vision, and flipping opponent Sky blocks. The interfaces allow these later.

Design principles:
- One ROS-free C++ core (`br_core`) holds the geometry, grid, A*, world model, rules, scoring, time model and planner. The robot and the headless simulator run the **same code**.
- The BT holds the mission logic (BT.CPP v4). The BT nodes talk to an abstract `IRobotBackend`, with a ROS implementation on the robot and a virtual-clock implementation in the simulator. This lets the exact XML tree run headlessly.
- The runtime is single-threaded (one executor thread ticks the BT and handles callbacks), so no locks are needed. Planning work happens only at decision points.

---------------------------------------------------------------------------------------------------

## 2. Package layout (new packages under `ws/src/br_stack/`)

```
ws/src/br_stack/
  br_interfaces/          ament_cmake, rosidl: msgs/srv/action (section 6.1)
  br_core/                ament_cmake, pure C++17 library, deps: yaml-cpp only (+ gtest)
    include/br_core/
      types.hpp            Team, Tier, BlockType, Pose2, CellIdx
      field_spec.hpp       FieldSpec loader + team mirroring
      grid.hpp             Grid, CellClass, GridBuilder, grid YAML I/O
      path_planner.hpp     A*, PathBuilder (cell-centre paths), MultiTierRouter, PoiTimeTable
      world_state.hpp      WorldState, Spot, TransferArea, MustikaState
      rules.hpp            legality checks (carry limit, sequence, area, L2-sky rule)
      scoring.hpp          ScoreBreakdown scoreFor(world, team), mandateMet()
      action_model.hpp     Action, ActionModel (duration + assumed outcome)
      task_planner.hpp     TaskPlanner (greedy + depth-limited look-ahead)
    src/*.cpp
    config/field_2027.yaml        field geometry spec (source of truth, section 3.1)
    config/grid_params.yaml       resolution, robot radius, inflation per tier
    config/time_model.yaml        speeds, action durations (estimates)
    config/planner.yaml           planner weights
    tools/br_grid_tool.cpp        CLI: generate grid YAML / PGM / ASCII for a team+tier
    test/*.cpp                    gtests
  br_bt/                  ament_cmake, C++ library of BT.CPP v4 nodes; deps: br_core, behaviortree_cpp (NO rclcpp)
    include/br_bt/backend.hpp     IRobotBackend interface
    include/br_bt/nodes/*.hpp
    src/register_nodes.cpp        void registerBrNodes(BT::BehaviorTreeFactory&, std::shared_ptr<IRobotBackend>, std::shared_ptr<BrContext>)
    trees/br_main.xml             the mission tree (section 7)
    test/                         XML-loads test, BT-in-loop test with SimBackend
  br_sim/                 ament_cmake (plain C++ executable; deps br_core, br_bt)
    src/sim_world.cpp             ground-truth match model (blocks, TR, opponent, noise)
    src/sim_backend.cpp           IRobotBackend on a virtual clock
    src/br_sim_main.cpp           CLI: Monte Carlo, strategies, reports
    scenarios/*.yaml              TR/opponent/noise scenarios
    scripts/plot_runs.py          optional matplotlib report (laptop only)
  br_autonomy/            ament_cmake, ROS 2 node(s); deps: rclcpp, rclcpp_action, br_core, br_bt, br_interfaces,
                          nav_msgs, geometry_msgs, sensor_msgs, tf2_ros, irob_msgs, cartographer_ros_msgs, std_msgs
    src/br_autonomy_node.cpp      owns BT, world, planner, TierGridManager, RosBackend
    src/ros_backend.cpp           iRob path handshake, mechanism action client, localization client, start/freeze
    src/transfer_perception.cpp   (component) crop-box occupancy of the Transfer Area from /cloud
    launch/br_robot.launch.py     robot bringup (lidar, cartographer 3D localization, iRob tracker, trajectory maker, br)
    launch/br_fake.launch.py      headless ROS integration (fake tracker/mechanism, no lidar)
    params/br_autonomy.yaml
    lua/br_localize_3d.lua        3D pure localization (CPU-tuned, from CPU section 1)
    lua/br_start_*.lua            optional fork initial-pose variants (section 5.3)
  br_fake_hw/             ament_python: fake_irob_tracker.py, fake_mechanism.py, fake_start_panel.py
```

Why a separate tree: RCP is a learning playground with Gazebo-classic assumptions. BR autonomy should build without Gazebo or `cartographer_ros`. RCP's `nav_behavior` is still migrated to v4 (T12) so the workspace builds, but it is superseded by `br_autonomy`.

Dependency rules: `br_core` must never include ROS headers. `br_bt` must not include rclcpp. Only `br_autonomy` touches ROS. This keeps the simulator and unit tests fast and free of ROS.

---------------------------------------------------------------------------------------------------

## 3. Field model, grid and waypoints (requirement 1)

### 3.1 Field spec YAML (`br_core/config/field_2027.yaml`): the single source of geometry

Coordinates are in the field frame (RS section 0), metres, written **for Blue**. Red is generated by mirroring `(x, y, yaw) -> (-x, y, pi - yaw)`. Every entry carries `src` (R / F / G, as in RS) and `verified` (false until checked against the Appendix or a field survey).

```yaml
field_spec:
  version: 1
  frame_id: map                # == field frame
  mirror_for_red: x            # x -> -x, yaw -> pi - yaw
  tiers:
    ground: {z: 0.0, region: {type: rect, min: [-5.5, -5.5], max: [5.5, 5.5]}, src: R, verified: true}
    L1:     {z: 0.6, region: {type: union, parts: [
                {type: rect, min: [-3.0, -3.0], max: [3.0, 3.0]},          # L1 platform
                {type: rect, min: [3.0, -1.8], max: [4.0, -0.8]}]},          # Blue Transfer Area (also at z 0.6)
             src: G, verified: false}
    L2:     {z: 0.9, region: {type: rect, min: [-1.5, -1.5], max: [1.5, 1.5]}, src: G, verified: false}
  # Area legality for BR of the team this file is written for (Blue); polygons where the robot's
  # vertical projection may be. Shared areas are listed separately so the planner knows they are contested.
  areas:
    own_L1:        {tier: L1, type: rect, min: [0.0, -3.0], max: [3.0, 3.0], src: G, verified: false}
    transfer:      {tier: L1, type: rect, min: [3.0, -1.8], max: [4.0, -0.8], src: G, verified: false}
    L1_shared_S:   {tier: L1, type: rect, min: [-0.5, -2.97], max: [0.5, -2.22], shared: true, src: G, verified: false}
    L1_shared_N:   {tier: L1, type: rect, min: [-0.5, 2.22], max: [0.5, 2.97], shared: true, src: G, verified: false}
    L2_all:        {tier: L2, type: rect, min: [-1.5, -1.5], max: [1.5, 1.5], shared: true, src: G, verified: false}
    own_ground:    {tier: ground, type: rect, min: [0.0, -5.5], max: [5.5, 5.5], src: G, verified: false}
  obstacles:                     # static; heights let the builder decide per tier
    - {id: central_pillar, tier: L2, type: circle, c: [0.0, 0.0], r: 0.135, h: 0.8, src: R+G}
    - {id: mustika_pillar, tier: ground, type: circle, c: [0.0, 4.25], r: 0.135, h: 0.5, src: R+G, verified: false}
    - {id: L2_block, tier: L1, type: rect, min: [-1.5, -1.5], max: [1.5, 1.5], h: 0.3, note: "L2 side wall seen from L1"}
    - {id: divider_L1_S, tier: L1, type: segment, a: [0.0, -2.22], b: [0.0, -1.5], w: 0.03, src: G, verified: false}
    - {id: divider_L1_N, tier: L1, type: segment, a: [0.0, 1.5], b: [0.0, 2.22], w: 0.03, src: G, verified: false}
    - {id: ramp_stairs_block, tier: ground, type: rect, min: [3.0, -2.7], max: [4.0, 2.7], note: "not drivable on ground grid; reached via connectors"}
    # ... ground divider segments, storage blocks (TR side), L1 edge drop-offs are implicit (outside tier region)
  pois:                          # named poses; 'approach' = where BR base stands to act on the POI
    - {id: start_A, type: start_zone, tier: ground, pose: [4.35, -5.15, 1.5708], src: G, verified: false}
    - {id: start_B, type: start_zone, tier: ground, pose: [5.15, -5.15, 1.5708], src: G, verified: false}
    - {id: L1_retry, type: retry_zone, tier: L1, pose: [1.85, 2.62, -1.5708], src: G, verified: false}
    - {id: transfer, type: transfer_area, tier: L1, pose: [3.5, -1.3, 0.0],
       approach: [[3.10, -1.3, 0.0]], src: G, verified: false}        # BR on L1 edge facing +x into the area
    - {id: L1_own_S, type: building_spot, tier: L1, pose: [2.72, -2.72, 0], shared: false,
       approach: [[2.72, -2.17, -1.5708], [2.17, -2.72, 3.1416]], src: G, verified: false}
    - {id: L1_own_N, type: building_spot, tier: L1, pose: [2.72, 2.72, 0], shared: false,
       approach: [[2.72, 2.17, 1.5708], [2.17, 2.72, 3.1416]], src: G, verified: false}
    - {id: L1_sh_S, type: building_spot, tier: L1, pose: [0.0, -2.72, 0], shared: true,
       approach: [[0.55, -2.72, 3.1416]], src: G, verified: false}     # BR stays on own half, reaches over
    - {id: L1_sh_N, type: building_spot, tier: L1, pose: [0.0, 2.72, 0], shared: true,
       approach: [[0.55, 2.72, 3.1416]], src: G, verified: false}
    - {id: L2_NE, type: building_spot, tier: L2, pose: [1.25, 1.25, 0], shared: true,
       approach: [[0.80, 0.80, 0.7854]], place_from: [L2], earth_from: [L1, L2], src: G, verified: false}
    # L2_NW, L2_SW, L2_SE likewise (all shared). The opponent's L1 exclusive spots are listed with
    # accessible: false so the world model can track them for tie-breaks, but the planner never targets them.
    - {id: central_pillar, type: pillar, tier: L2, pose: [0.0, 0.0, 0], approach: [[0.55, 0.0, 3.1416]]}
  connectors:                    # inter-tier edges; waypoints are traversed by the tracker (drive) or by a mechanism action
    - {id: ramp_up, kind: drive, from: ground, to: L1,
       waypoints: [[4.75, 3.20, -1.5708], [3.5, 3.20, -1.5708], [3.5, -1.10, -1.5708]], src: G, verified: false}
    - {id: stairs_up, kind: mech, action: climb_stairs, from: ground, to: L1,
       from_pose: [3.5, -3.10, 1.5708], to_pose: [3.5, -1.50, 1.5708], cost_s: 8.0}
    - {id: climb_L2, kind: mech, action: climb_up, from: L1, to: L2, generator: L2_edge,   # generated stations:
       station_offset: 0.45, station_spacing: 0.5, cost_s: 6.0}                             # L1 pose 0.45 m outside each L2 edge, facing in
    - {id: descend_L2, kind: mech, action: climb_down, from: L2, to: L1, generator: L2_edge, station_offset: 0.45, cost_s: 4.0}
```

Approach poses, `station_offset` and the costs are **mechanism-dependent placeholders**. The mechanical team owns them.

### 3.2 Grid generation (`GridBuilder`)

The tiers are gridded **independently**, each with its own origin aligned to that tier's region corner, so tier features land on cell centres:

| Tier | Region (Blue) | Default res | Size | Origin (lower-left corner) |
|---|---|---|---|---|
| ground | x,y in [-5.5, 5.5] | 0.25 m | 44 x 44 | (-5.5, -5.5) |
| L1 (+Transfer) | x in [-3, 4], y in [-3, 3] | 0.25 m | 28 x 24 | (-3.0, -3.0) |
| L2 | [-1.5, 1.5]^2 | 0.25 m | 12 x 12 | (-1.5, -1.5) |

Why 0.25 m: the Blue L1 strip between the L2 wall (x = 1.5) and the L1 edge (x = 3.0) is 1.5 m wide. With a 0.35 m inscribed robot radius plus a 0.05 m margin (0.40 m clearance), 0.25 m cells give 2 usable lanes (centres 2.125 and 2.375) and 0.5 m cells give 1 (2.25). The finer grid also places approach cells closer to the spots, and on L2 it leaves usable centres up to |x|,|y| = 0.875. Grid sizes stay tiny (< 2000 cells), so A* takes < 0.2 ms. If the real footprint is larger than 0.35 m inscribed, the L1 strip is close to impassable and this is a mechanical design constraint worth flagging early.

Cell centre: `x = ox + (i + 0.5) * res`, `y = oy + (j + 0.5) * res`. Cell id `= j * nx + i`. Row 0 is the lowest y.

Classification for each cell centre `c`, in this order (first match wins):
1. `'x'` Forbidden: `c` is not in the tier region, or the robot footprint (circle of radius `robot_radius + safety_margin`) centred at `c` is not fully inside the union of the allowed areas for this team and tier. This encodes the area rules (RS 3.6 forced retry, vertical projection) and the L1 edge drop-offs.
2. `'#'` Static obstacle: the footprint intersects a static obstacle of this tier (pillar, divider segment, the L2 block when on L1, the ramp/stairs block when on ground).
3. Feature tags, which stay traversable unless dynamically blocked: `'T'` Transfer Area, `'S'` inside a Building Spot square (dynamically blocked when height > 0), `'R'` retry zone, `'C'` climb station, `'P'` approach pose cell.
4. `'.'` Free.

Dynamic layer (from the world state, rebuilt in O(#spots) when the world changes): a Building Spot square with height > 0 becomes `'#'`, inflated by the robot radius. Optionally a perceived opponent robot becomes a temporary `'#'` (later).

Footprint: v1 uses a circle with the inscribed radius plus margin (params `robot_radius: 0.30` since 2026-12-21, was 0.35; `safety_margin: 0.05`). The tracker is holonomic, so the BR keeps its yaw axis-aligned in transit. If the 700 x 700 footprint proves too tight, switch to an oriented-rectangle check at 4 yaw values (the interface does not change).

### 3.3 Generated grid YAML (`grid_<team>_<tier>.yaml`, also kept in memory)

```yaml
grid:
  version: 1
  team: blue
  tier: L1
  z: 0.6
  frame_id: map
  resolution: 0.25
  origin: [-3.0, -3.0]          # lower-left corner of cell (0,0)
  size: [28, 24]                # nx, ny
  robot_radius: 0.30
  safety_margin: 0.05
  field_spec_sha1: "<sha1 of field_2027.yaml>"   # staleness check
  encoding: rows                # one string per row, row 0 = lowest y; chars per section 3.2
  rows:
    - "xxxxxxxxxxxxxxxxxxxxxxxxxxxx"
    - "xxxxxxxxxxxxxx..SS..xxxxxxxx"
    # ...
  pois:                         # POIs of this tier with snapped cells
    - {id: L1_own_S, type: building_spot, pose: [2.72, -2.72, 0.0], cell: [22, 1],
       approach: [{pose: [2.72, -2.17, -1.5708], cell: [22, 3]}]}
  connectors:
    - {id: climb_L2_E0, kind: mech, action: climb_up, from_cell: [19, 10], from_pose: [1.95, -0.25, 3.1416],
       to_tier: L2, to_pose: [1.20, -0.25, 3.1416], cost_s: 6.0}
```

Waypoints are the centres of the cells on the path (section 3.4). They are not stored, because they derive from `rows`. `br_grid_tool --team blue --tier L1 --out grid.yaml --pgm grid.pgm --ascii` writes the YAML, a PGM image (with a matching Nav2-style map YAML `{image, resolution, origin:[ox,oy,0], negate:0, occupied_thresh:0.65, free_thresh:0.25}` for RViz overlay; RN section 1) and an ASCII dump for review.

### 3.4 Paths for the iRob pipeline (`PathBuilder`, `MultiTierRouter`)

1. **A\*** on the tier grid, 8-connected. Diagonal moves are allowed only if both orthogonal neighbours are traversable (no corner cutting). Costs are 1 and sqrt(2), the heuristic is octile distance, and a small turn penalty (0.1 per 45 deg) prefers straight runs. Start cell = cell of the current pose. If that cell is blocked (for example because of localization noise), use the nearest traversable cell within 0.5 m.
2. **Cell-centre waypoints**: take the centres of the cells on the path and **drop collinear interior centres**. The robot still passes through them, because the trajectory maker interpolates straight lines between the kept centres. Param `path_mode: cell_centres` (default) or `string_pulled` (line-of-sight pruning, i.e. Theta*-like, RN section 1). The second option leaves the cell centres and exists only for speed experiments.
3. Prepend the **current pose** (which satisfies the >= 2 poses rule, F3) and append the exact **final approach pose** (POIs are not always at cell centres).
4. **Yaw**: holonomic. The transit yaw equals the goal yaw from the first waypoint on, so the tracker rotates while translating. The yaw sequence is **unwrapped** (each yaw shifted by multiples of 2*pi to within pi of the previous one, F3).
5. **Multi-tier**: `MultiTierRouter` builds a graph whose nodes are the POIs plus the connector endpoints of all tiers. Edge costs come from A* time estimates on each tier grid, and connector edges use `cost_s`. Dijkstra over this small graph returns legs: `[Drive(tier, waypoints), Mech(action), Drive(...), ...]`. A `drive` connector (the ramp) is concatenated into the same Path as the adjacent ground and L1 legs, because the tracker is 2D. A `mech` connector ends the Path.
6. **Time estimate** (used by the planner and the sim): for each straight segment of length d, `t = d / v + v / a` if `d > v^2 / a`, else `2 * sqrt(d / a)`. Add `turn_s` per corner > 30 deg and the tracker's goal-settle time. Per-tier `v_max` comes from `time_model.yaml`. Validate this against the real tracker (`walk_max_vel`, `walk_max_accel`, `brake_max_decel`).
7. **PoiTimeTable**: at start-up and on every grid change, run one Dijkstra from each POI and approach node (about 30 nodes) to fill a time matrix. The planner reads it in O(1).

### 3.5 Automatic grids on upper tiers

`TierGridManager` (in `br_autonomy`, using `br_core`) holds the grids for the BR's team:
- At start-up it builds the ground and L1 grids (< 1 ms each) and caches the L2 grid.
- When the **tier changes**, it (re)builds the grid of the new tier from the field spec and the current world state (dynamic obstacles), makes it the active planning grid, refreshes `PoiTimeTable`, and publishes it once as `nav_msgs/OccupancyGrid` on `/br/grid/<tier>` (transient_local, published only when subscribed). The tier changes when a drive connector (ramp) or a climb action succeeds, or on a start or retry press (section 5.4; z is only a sanity check there). The BT node `ActivateTierGrid` triggers this, so the requirement "grid and waypoints are generated automatically once the robot reaches the upper level" holds, and stale grids never mix with the new tier.
- When the world changes (a tower is built), only the dynamic layer of the affected tier is updated.

---------------------------------------------------------------------------------------------------

## 4. World-state model (requirement 2)

### 4.1 Data (C++, `br_core/world_state.hpp`)

```cpp
enum class Team : uint8_t { Red, Blue };
enum class Tier : uint8_t { Ground = 0, L1 = 1, L2 = 2 };
enum class BlockType : uint8_t { None = 0, Earth = 1, Sky = 2 };
enum class MustikaState : uint8_t { OnPillar, AtTransfer, CarriedByBR, Enshrined, Invalid };

struct LayerBlock { BlockType type = BlockType::None; Team team = Team::Blue; };   // Earth: placer; Sky: colour up
struct Spot {
  std::string id; Tier tier; bool shared; bool accessible;   // accessible=false for opponent-exclusive spots
  Pose2 centre;
  std::array<LayerBlock, 3> layer{}; uint8_t height = 0;     // 0..3
  bool contested = false;            // opponent activity seen/assumed (shared spots)
  uint8_t failed_attempts = 0;       // planner back-off
};
struct TransferArea { uint8_t earth = 0, sky = 0; double last_obs_t = -1; bool from_perception = false; };
struct BrState {
  Tier tier = Tier::Ground; Pose2 pose{}; bool entered_L1_once = false;
  std::array<BlockType, 2> carry{}; uint8_t n_carry = 0; bool mustika = false;
};
struct WorldState {
  Team team = Team::Blue;
  double t = 0;                 // seconds since match start (start switch), keeps running across retries
  double t_end = 180.0;
  BrState br;
  std::vector<Spot> spots;      // 10: 4 L1 exclusive (2 own, 2 opp), 2 L1 shared, 4 L2 shared
  TransferArea transfer;
  int tr_delivered = 0;         // transfer points already earned (5 each); assumed or counted
  int earth_left_storage = 20;  // own storage (TR side), assumed
  int sky_left_shared = 12;     // decremented by own picks + opponent estimate
  bool mandate_met = false;     // latched (RS 3.3.4)
  MustikaState mustika = MustikaState::OnPillar;
  uint32_t version = 0;         // ++ on every mutation (BT conditions re-check cheaply)
};
```

### 4.2 Update sources
1. **Assumed outcomes** (v1 default): when a BT action succeeds, `ActionModel::applyAssumedSuccess` mutates the world. Examples: `PlaceOnSpot(spot)` pushes the carried block to the layer at `height` and increments it; `Pick` moves blocks from `transfer` into `carry`. A failure applies `applyAssumedFailure` (for example, a dropped Earth block becomes invalid and the spot is unchanged, RS 3.6).
2. **Mechanism feedback**: the result of the mechanism action reports what is actually held (gripper sensors), so `carry` is overwritten from the result.
3. **Perception** (minimal v1, more later): `TransferAreaState` from the lidar crop box sets `transfer.earth/sky` (block size distinguishes 350 mm Earth from 200 mm Sky). Later, tower heights on spots and opponent presence on shared spots will use the same `observe*()` merge functions, which apply a confidence and a timestamp, with the newest data winning.
4. **Retry**: the world is kept, `t` keeps running, and the BR pose is re-initialised from the start-zone selector (section 6.4).

### 4.3 Rules and scoring (pure functions, unit-tested against RS section 3)
- `scoreFor(world, team)`: transfer 5 x delivered; Earth layer 0 / 1 = 10 / 20 on L1 and 20 / 40 on L2; Sky top with own colour up = 40 on L1 and 80 on L2; Mustika enshrined = 250 (only if `mandate_met` and the BR is not touching it). Returns a `ScoreBreakdown`.
- `mandateMet(world, team)`: at least 2 spots with own complete towers (E, E, S) and at least one of them shared. **Ambiguity A1**: does a tower with an opponent's Earth layer count? The default is "own Earth on both layers". This is configurable.
- `checkLegal(world, action)`: carry <= 2; no block while holding the Mustika; layer order E, E, S; Sky on L2 requires `br.tier == L2` (RS 3.3.6); spot accessible (own or shared); Mustika pickup only when `mandate_met`; area legality of the approach pose. The simulator calls this on every action and fails a test on any violation.
- **Max tier (decision 2026-12-11)**: `RuleOptions::max_tier` (L1 default, L2 = everything). With L1, `checkLegal` also rejects `ClimbUp`, `Place` on an L2 spot, `GetMustika` and `Enshrine` (the Mustika goes on the Central Pillar on L2, the BR must be there; L2 towers need the BR on L2). The setting is `planner.max_tier` in `planner.yaml`, section 12 of `strategy_eval.md` has the numbers.

---------------------------------------------------------------------------------------------------

## 5. Localization across tiers (Cartographer, WLR-722Z, OPi 5 Pro)

### 5.1 Recommendation: one 3D map that covers all tiers (primary)
Cartographer 3D (already the real-robot setup, F6) estimates full 6-DoF poses, so z separates the tiers naturally and no map switching is needed:
- **Mapping session**: drive (or carry the lidar head at BR sensor height) over the ground route, the ramp and stairs, the whole own L1 half plus the Transfer Area, and all of L2 (climb or hand-carry). Close the loops between tiers: the 3D lidar sees the boundary, the pillars and the L1/L2 walls from every tier. Save with `write_state`.
- **Localization**: new `br_localize_3d.lua` = mapping Lua plus the CPU-tuned localization block from CPU section 1 (`pure_localization_trimmer.max_submaps_to_keep = 3`, `optimize_every_n_nodes = 20`, `sampling_ratio = 0.1`, `max_constraint_distance = 6`, smaller 3D search windows, `log_solver_summary = false`, `trajectory_publish_period_sec = 0.5`, `submap_publish_period_sec = 1.0`). Set `publish_frame_projected_to_2d = false` because z is needed. Do not run `cartographer_occupancy_grid_node` on the robot (CPU finding 5).
- **Upper-tier validity**: the map contains the upper tiers, so scan matching keeps working there. Riskier moments are the L1 -> L2 climb (pitch transients, partial occlusion) and the ramp. Mitigations: the IMU (3D builder) handles pitch; during `ClimbTier` the BT ignores pose-jump alarms; afterwards `ConfirmTier` looks at z (within +/- 0.12 m of the tier height plus `base_link_height`, the lidar mount height, because `base_link == laser_frame`) and in the default events mode only warns (5.4).

### 5.2 Map frame == field frame
Build the map with the trajectory's initial pose set to the surveyed start pose in field coordinates (for example `start_B` = (5.15, -5.15, z = base_link_height, yaw = +pi/2)). Use the fork Lua `initial_poses` during mapping (requires `use_imu_based = true`, which mapping already has). Then the pbstream's `map` frame equals the field frame. Afterwards, validate with the slice check in section 5.5 and put any residual offset in `field_T_map` (param, published by `br_autonomy` as static TF `field -> map` only if non-identity; planning uses the `map` frame).

### 5.3 Initial pose at start and at retries (two options; pick ONE per trajectory, never both)
- **Option S (service, recommended)**: launch `cartographer_node` with `-load_state_filename <map>.pbstream -load_frozen_state=true -start_trajectory_with_default_topics=false`. When the start switch fires, `br_autonomy` calls `/start_trajectory` with `configuration_basename = br_localize_3d.lua`, `use_initial_pose = true`, `initial_pose = <zone pose in map frame with z>`, `relative_to_trajectory_id = 0` (the frozen map trajectory). This works with any extrapolator, the pose is chosen at runtime (Start A/B, L1 Retry Zone, Red/Blue), and it is the same code path for retries: `finish_trajectory(current)` then `start_trajectory(new pose)` (the logic of the existing `carto_start_trajec.py`, automated).
- **Option L (fork Lua)**: one Lua per start pose (`br_start_blue_B.lua` etc.) containing `TRAJECTORY_BUILDER_3D.initial_poses = {{time = -1, transform = {translation = {x, y, z}, rotation = {0, 0, yaw}}}}` (rotation is roll, pitch, yaw in radians, `rigid_transform.cc:61-65`), with `start_trajectory` called with `use_initial_pose = false` and that basename. Constraints: it needs `pose_extrapolator.use_imu_based = true` (otherwise ignored, F7). It sets the *local* frame, so it is only correct when no `initial_trajectory_pose` is also given (otherwise the offset is applied twice). Use it only if Option S shows a slow convergence that the IMU-based extrapolator fixes.

Both options need the robot placed on the zone within about 5 cm and 5 deg. A jig or zone markings on the robot help. The BT waits for `LocalizationOk` (pose published, z consistent, no jump > 0.3 m in 1 s) before moving, with a 3 s timeout, then proceeds with a warning.

### 5.4 Tier detection
**Rule (2026-12-11, `tier_source: events`, default).** The tier is a state owned by the autonomy (`world.br.tier`, `BrContext::setTier`). It changes only by an event the BT knows: a successful drive connector (the end of a route leg with `end_tier` different from its start tier: ramp or stairs, up or down), a successful climb mechanism action (L1 <-> L2), a start or retry press (zone tier: start zones ground, L1 retry zone L1), or the operator (`set_world_fact` with `tier: ground|L1|L2`, refused in `match_mode`). The grid follows the state: every change makes the grid of the new tier the active one (`ActivateTierGrid` only repeats this for the state tier and ignores a different port value). z is a sanity check only. `tier_z = z(map -> base_link) - base_link_height` is compared with the floor z of the tier state. During a drive to another tier (ramp) every z between the two floors is right. If it is off by more than `tier_suspect_margin_m` (0.3 m) for more than `tier_suspect_window_s` (3 s in a row), a throttled warning is logged and `/br/world.localization_suspect` is set. The tier does not change and the BT does not stall (`ConfirmTier` accepts the event result after a short z look of at most `tier_confirm_wait_s` and only warns, `LocalizationOk` only checks the TF). A tier event restarts the z window, so the z transient of a ramp or climb is no alarm. Reason: the Cartographer z drifted by 0.2-0.4 m on the ramp, L1 and L2 in the Gazebo test, which made the old rule wrong 91 % of the time.

**Old rule (`tier_source: z`, for comparison).** `tier_z` is classified Ground if < 0.3, L1 if 0.3..0.75, L2 if > 0.75, hysteresis 0.05 m with a 0.5 s debounce. Only `ActivateTierGrid` changes the tier, `ConfirmTier` (tolerance `tier_z_tol`) and `LocalizationOk` fail when z disagrees, and a disagreement that lasts more than 2 s raises `localization_degraded`, which makes the BT stop and run `InitLocalization` with the believed tier height and the last good xy.

### 5.5 Fallback if 3D localization is too heavy for the OPi 5 Pro (decide after T18 profiling)
- **2D per-tier maps**: `pointcloud_to_laserscan` (z band relative to `base_link`, for example 0.05..0.45 m) feeding Cartographer 2D. The ground and upper tiers see different structures, so each tier gets its own pbstream (`ground`, `L1`, `L2`), built with the same band. Run **three `cartographer_node` processes** (namespaces `/br/loc_ground`, `/br/loc_l1`, `/br/loc_l2`), each loading its frozen pbstream with no active trajectory. An idle node costs memory only. On a tier change the manager finishes the trajectory in the old node and starts one in the new node with the known handover pose (the top of the ramp, or the climb station plus the climb displacement). TF conflicts are avoided by setting `publish_to_tf = false` in all three nodes (verify the option name in the cartographer_ros build used); `br_autonomy` republishes `map -> base_link` from the active node's `tracked_pose`. Expected switch gap: < 0.5 s (to measure).
- **2D map slices for validation (either option)**: run `cartographer_assets_writer` with a `vertical_range_filter` (min_z/max_z per tier band) followed by `write_probability_grid`, which gives per-tier PNG slices from the 3D pbstream. Overlay `br_grid_tool --pgm` output on these slices to check the field spec coordinates (T16).

---------------------------------------------------------------------------------------------------

## 6. ROS 2 interfaces

### 6.1 `br_interfaces`

```
# msg/SpotState.msg
string id
uint8 tier                    # 0 ground, 1 L1, 2 L2
bool shared
uint8 height                  # 0..3
uint8[3] layer_type           # 0 none, 1 earth, 2 sky
uint8[3] layer_team           # 0 red, 1 blue
bool contested

# msg/WorldState.msg          (published on /br/world, on change + 1 Hz, depth 1, transient_local)
builtin_interfaces/Time stamp
float32 match_time            # s since start
uint8 team
uint8 br_tier
geometry_msgs/Pose2D br_pose
uint8[] carry                 # block types
bool carrying_mustika
SpotState[] spots
uint8 transfer_earth
uint8 transfer_sky
bool mandate_met
uint8 mustika_state
int32 score_estimate
string current_task           # e.g. "PLACE L1_own_S layer1"
string decision_why           # reason of the last planner decision (Decision::why)

# msg/TransferAreaState.msg   (perception -> /br/transfer_area, 5 Hz)
builtin_interfaces/Time stamp
uint8 n_earth
uint8 n_sky
bool mustika_present
float32 confidence

# msg/StartCmd.msg            (/br/start, from the GPIO start-switch node)
uint8 team                    # from a selector switch (or param)
uint8 zone                    # 0 start_A, 1 start_B, 2 L1_retry
bool is_retry

# action/Mechanism.action     (served by the hardware mechanism driver; fake in br_fake_hw)
uint8 OP_PICK=0
uint8 OP_PLACE=1
uint8 OP_CLIMB_UP=2
uint8 OP_CLIMB_DOWN=3
uint8 OP_CLIMB_STAIRS=4
uint8 OP_GRAB_MUSTIKA=5
uint8 OP_ENSHRINE=6
uint8 OP_RELEASE_ALL=7
uint8 OP_STOW=8
uint8 op
uint8 n_earth
uint8 n_sky
uint8 layer                   # target layer 0..2 for PLACE
uint8 tier                    # tier of the spot (height reference)
float32 timeout_s
---
bool success
uint8[] carry_after           # what the gripper sensors say is held
string detail
---
float32 progress
string phase

# srv/PlanPath.srv            (debug/tools; also used by launch tests)
string goal_poi
geometry_msgs/Pose2D goal_pose  # used if goal_poi empty
uint8 goal_tier
---
bool ok
nav_msgs/Path path
float32 est_time_s
string detail

# srv/SetWorldFact.srv        (test harness only; disabled when param match_mode=true)
string fact_yaml              # e.g. "spot: {id: L1_sh_S, height: 1, layer_type: [1,0,0]}"
---
bool ok
string detail
```

### 6.2 Nodes and topics (namespace `/br`)

| Node | Subscribes | Publishes | Clients / servers |
|---|---|---|---|
| `br_autonomy_node` (C++) | `irob_stat` (IrobCmdMsg), `start` (StartCmd), `freeze` (std_msgs/Bool), `transfer_area` (TransferAreaState), TF `map -> base_link` | `poses` (nav_msgs/Path), `irob_cmd` (IrobCmdMsg), `world` (WorldState), `grid/<tier>` (OccupancyGrid, latched, only if subscribed), `planned_path` (Path, viz) | action client `mechanism`; clients `/start_trajectory`, `/finish_trajectory`, `/get_trajectory_states` (`cartographer_ros_msgs`); servers `plan_path`, `set_world_fact` |
| `irob_trajectory_maker` (existing, T13 params) | `poses` | `path` | |
| `iRob_maneuv3r_tracker` (existing) | `path`, `irob_cmd`, TF | `cmd_vel`, `irob_stat` | |
| `transfer_perception` (C++ component, can share the process) | `/cloud` (SensorDataQoS) | `transfer_area` | |
| `cartographer_node` (3D, from source) | `/cloud`, `/imu` | TF `map -> base_link`, `tracked_pose` | services above |
| `br_mech_driver` (hardware team) | | | action server `mechanism` |
| start/freeze GPIO node (hardware team) | | `start`, `freeze` | |

### 6.3 iRob navigation handshake (`RosBackend::startPath` / `motionStatus`)
```
state Idle --startPath(wps)--> if tracker_busy: publish irob_cmd "stop"; expect "canceled" (ignore it) -> SendPath
SendPath: publish Path(header.frame_id="map", poses=wps) on 'poses'; t_sent = now -> WaitStarting
WaitStarting: on "starting" -> Running; on "canceled" (empty path) -> Failed; after 1.0 s -> resend once, then Failed
Running: on "done" -> Succeeded; on "failed" (TF) -> Failed; on "canceled" not caused by us -> Failed;
         if now - t_sent > 2 * est_time + 3 s -> publish stop, Failed (stuck)
stopMotion(): publish "stop", state -> Idle (a "canceled" that follows is ignored)
```
Note: the trajectory maker runs CCMA and interpolation before publishing `path`. With `smooth: false` this takes well under 50 ms on ARM.

### 6.4 Start, freeze, retry
- Before the start: the BT waits in `WaitForStart`. The team and zone come from `StartCmd` (selector switches), with params `team` and `default_zone` as fallback. Pressing the start switch sets `t0` (the match clock) if not set yet.
- Freeze (`/br/freeze` true): the root `ReactiveSequence` condition `NotFrozen` fails, so the running action is halted (`onHalted` sends `irob_cmd stop` and cancels the mechanism goal). The mechanism driver must also freeze its actuators directly from the same signal (hardware requirement, RS 11.4). On resume the tree re-enters and re-plans from the current pose.
- Retry: the referee acknowledges, the team places the robot and presses start with `is_retry = true` and the zone (Start or L1 Retry, the latter only if `entered_L1_once`). The BT halts, re-initialises localization at the zone pose, keeps the world (carry comes from gripper sensors via `Mechanism OP_STOW` result), and continues.

---------------------------------------------------------------------------------------------------

## 7. Decision making and the behaviour tree (requirement 3)

### 7.1 Macro actions (`br_core/action_model.hpp`)
```cpp
enum class ActionType : uint8_t { EnterL1, GoPick, Place, ClimbUp, ClimbDown, GetMustika, Enshrine, Wait, Park };
struct Action {
  ActionType type; std::string poi;   // target POI / spot id
  uint8_t n_earth = 0, n_sky = 0;     // GoPick composition
  double wait_s = 0;                  // Wait
};
class ActionModel {                   // shared by planner, sim (ground truth uses its own noisy version) and BT
 public:
  ActionModel(const TimeModel&, const PoiTimeTable&);
  double expectedDuration(const WorldState&, const Action&) const;   // travel (table) + handling
  WorldState applyAssumedSuccess(WorldState, const Action&) const;   // advances world.t too
  WorldState applyAssumedFailure(WorldState, const Action&) const;
  std::vector<Action> candidates(const WorldState&) const;           // legal next actions (rules.hpp)
};
```
Candidate generation (all filtered by `checkLegal`):
- `EnterL1` if the tier is ground (ramp or stairs as configured).
- `GoPick(e, s)` for each composition with `e + s <= 2 - n_carry` that is available or expected. On the real robot availability is unknown until perceived: if the Transfer Area is empty, `GoPick` includes the expected wait from `tr_model.expected_next_delivery(t)` (the planner assumes the human TR driver follows the agreed delivery script; it is a planning prior, not a message).
- `Place(spot)` for each accessible spot whose next layer matches a carried block (E for layers 0 and 1, S for layer 2), with Sky on L2 only if the tier is L2 or a climb is included.
- `ClimbUp` / `ClimbDown` (at the nearest station).
- `GetMustika` if `mandate_met`, the BR carries nothing, and the Mustika is not yet enshrined.
- `Enshrine` if holding the Mustika.
- `Park` (release everything and move clear of towers) when the endgame begins.

### 7.2 Planner: rate-greedy with depth-limited look-ahead (`TaskPlanner::decide`)
- Depth-first search over candidate sequences up to depth `D = 3` (param), with a beam of `B = 8` (the children at each level are kept by the depth-1 heuristic ratio). The branching factor is about 10, so there are at most about 10 x 8 x 8 = 640 leaves. Each node applies `applyAssumedSuccess` with table lookups only, which takes **< 1 ms**. The planner runs only at decision points (every 5 to 15 s).
- A sequence is feasible only if every step ends before `t_end - endgame_margin` (default 6 s, enough to release and back away).
- Sequence value:
  `V = [score(s_leaf) - score(s_now) + H(s_leaf)] / (t_leaf - t_now + eps)`, multiplied by `p_success(seq)` (product of the per-action success probabilities from `time_model.yaml`). The planner executes the **first action** of the best sequence, then re-plans after it completes (receding horizon).
- Leaf heuristic `H(s)` (weights in `planner.yaml`, tuned in simulation):
  - `w_partial * sum(remaining value of started towers that can still be finished before t_end)`: this rewards finishing towers instead of scattering blocks.
  - `w_mandate * 250 * P_mustika(s)` when the mandate is met (or met in the leaf) and the time left exceeds `T_mustika_chain` (TR fetch + handover + climb + enshrine estimate), with `P_mustika` a param; else 0. This is what drives the "2 towers incl. shared first" behaviour, which is not hard-coded.
  - `w_shared_risk * contested`: a penalty for shared spots where the opponent is active or assumed.
  - `- w_carry_end * n_carry` near the end, because held blocks score nothing.
  - With `max_tier` L1 the Mustika, mandate-progress and L2 terms are off (the mandate gives no points by itself) and `shared_tower_last` is not used (it only protects the mandate).
- Tie-break: lower travel time, then non-shared spots (less contention), then a deterministic id order (reproducible sims).
- Output: `Decision{Action action; double value; std::vector<Action> plan; std::string why;}`. `why` is logged and published in `WorldState.decision_why` for debugging (`current_task` holds the action).
- Strategy variants sharing the interface (for the sim to compare): `greedy` (D = 1), `lookahead` (D = 2, 3), `script` (a fixed action list from YAML, the baseline), and `script+greedy` (script first, then greedy).

Why not a full orienteering or TSP solver: the instance is tiny and the information is uncertain (TR deliveries, opponent). Receding-horizon search re-plans with fresh state and stays below 1 ms (RN section 2).

### 7.3 BT nodes (BT.CPP v4, library `br_bt`, ROS-free)

All nodes get `std::shared_ptr<IRobotBackend>` and `std::shared_ptr<BrContext>` (world, planner, grids, params) through `factory.registerNodeType<T>(id, backend, ctx)`. The blackboard holds only small per-task values (strings and ints), so port types remain `std::string`, `int` and `double` and XML literals work without custom converters.

| Node | Kind | Ports | Behaviour |
|---|---|---|---|
| `WaitForStart` | Stateful | out `zone`, out `is_retry` | RUNNING until `backend->startInfo()` has a press. Sets `t0` if unset. |
| `InitLocalization` | Stateful | in `zone` | `reinitLocalization(zonePose)`, then waits for `localizationOk()` (timeout 3 s returns SUCCESS with a warning). |
| `NotFrozen` | Condition | | `!backend->frozen()` |
| `LocalizationOk` | Condition | | pose fresh, no jump, z consistent |
| `IsEndgame` | Condition | in `margin_s` | `t >= t_end - margin_s` |
| `SelectNextTask` | Sync | out `task_type` (ENTER_L1/PICK/PLACE/CLIMB_UP/CLIMB_DOWN/MUSTIKA/ENSHRINE/WAIT/PARK), out `task_poi`, out `n_earth`, out `n_sky`, out `wait_s` | `planner.decide(world)` |
| `NavigateToPoi` | Stateful | in `poi`, in `approach_index` (default -1 = best), in `timeout_s` (optional) | plans a grid path on the active tier (`MultiTierRouter` if the POI is reachable by drive legs only), calls `startPath`, follows the 6.3 handshake. `onHalted` calls `stopMotion`. |
| `SpotStillValid` | Condition | in `spot` | the spot's next layer still matches what the BR carries (re-checked by ReactiveSequence while driving) |
| `TransferHasBlocks` | Condition | in `n_earth`, in `n_sky` | perception or assumed availability |
| `WaitForTransfer` | Stateful | in `n_earth`, in `n_sky`, in `timeout_s` | RUNNING until available. On timeout it returns FAILURE and the planner re-decides. |
| `MechAction` | Stateful | in `op` (PICK/PLACE/CLIMB_UP/...), in `spot` / `n_earth` / `n_sky` / `layer` | sends the Mechanism goal and waits for the result. On success applies `applyAssumedSuccess`, overwrites `carry` from `carry_after`, and bumps `world.version`. |
| `ActivateTierGrid` | Sync | in `tier` | the TierGridManager builds/activates the grid (section 3.5) and updates `world.br.tier`. |
| `ConfirmTier` | Stateful | in `tier`, in `timeout_s` | waits until z agrees (section 5.4). |
| `CommitFailure` | Sync | in `task_poi` | `applyAssumedFailure` and `spot.failed_attempts++` (the planner backs off after 2). |
| `ReleaseAndRetreat` | Stateful | | `OP_RELEASE_ALL` into a legal area (on a spot or the Transfer Area), then drives 0.4 m away from the nearest tower. |
| `HoldUntilBuzzer` | Stateful | | `stopMotion()` once, then RUNNING forever (v4 has no built-in AlwaysRunning). |

### 7.4 BT XML sketch (`br_bt/trees/br_main.xml`)

```xml
<root BTCPP_format="4" main_tree_to_execute="BR_Main">

  <BehaviorTree ID="BR_Main">
    <KeepRunningUntilFailure>            <!-- outer loop: survives retries -->
      <Sequence>
        <WaitForStart zone="{zone}" is_retry="{is_retry}"/>
        <InitLocalization zone="{zone}"/>
        <ReactiveSequence name="match_guard">
          <NotFrozen/>                   <!-- freeze halts everything below; on resume we re-plan -->
          <Fallback>
            <Sequence>
              <IsEndgame margin_s="6"/>
              <ReleaseAndRetreat/>
              <HoldUntilBuzzer/>         <!-- custom: RUNNING forever, motors stopped -->
            </Sequence>
            <SubTree ID="WorkLoop" _autoremap="true"/>
          </Fallback>
        </ReactiveSequence>
      </Sequence>
    </KeepRunningUntilFailure>
  </BehaviorTree>

  <BehaviorTree ID="WorkLoop">
    <KeepRunningUntilFailure>
      <ForceSuccess>                     <!-- a failed task must not end the loop; it is recorded and re-planned -->
        <Sequence>
          <SelectNextTask task_type="{task_type}" task_poi="{task_poi}"
                          n_earth="{n_earth}" n_sky="{n_sky}" wait_s="{wait_s}"/>
          <Switch6 variable="{task_type}"
                   case_1="ENTER_L1" case_2="PICK" case_3="PLACE"
                   case_4="CLIMB_UP" case_5="CLIMB_DOWN" case_6="MUSTIKA">
            <SubTree ID="EnterL1"      _autoremap="true"/>
            <SubTree ID="PickAtTransfer" _autoremap="true"/>
            <SubTree ID="PlaceOnSpot"  _autoremap="true"/>
            <SubTree ID="ChangeTier"   _autoremap="true" climb_op="CLIMB_UP"/>
            <SubTree ID="ChangeTier"   _autoremap="true" climb_op="CLIMB_DOWN"/>
            <SubTree ID="MustikaRun"   _autoremap="true"/>
            <Sleep msec="200"/>        <!-- default: WAIT (planner chose to wait) -->
          </Switch6>
        </Sequence>
      </ForceSuccess>
    </KeepRunningUntilFailure>
  </BehaviorTree>

  <BehaviorTree ID="EnterL1">
    <Sequence>
      <NavigateToPoi poi="transfer"/>             <!-- router: ground grid + ramp connector + L1 grid in ONE Path -->
      <ConfirmTier tier="L1" timeout_s="2"/>
      <ActivateTierGrid tier="L1"/>
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="PickAtTransfer">
    <Fallback>
      <Sequence>
        <NavigateToPoi poi="transfer"/>
        <WaitForTransfer n_earth="{n_earth}" n_sky="{n_sky}" timeout_s="10"/>
        <MechAction op="PICK" n_earth="{n_earth}" n_sky="{n_sky}"/>
      </Sequence>
      <CommitFailure task_poi="transfer"/>
    </Fallback>
  </BehaviorTree>

  <BehaviorTree ID="PlaceOnSpot">
    <Fallback>
      <Sequence>
        <ReactiveSequence>
          <SpotStillValid spot="{task_poi}"/>
          <NavigateToPoi poi="{task_poi}"/>
        </ReactiveSequence>
        <MechAction op="PLACE" spot="{task_poi}"/>  <!-- layer derived from world; includes retreat from tower -->
      </Sequence>
      <CommitFailure task_poi="{task_poi}"/>
    </Fallback>
  </BehaviorTree>

  <BehaviorTree ID="ChangeTier">                   <!-- climb_op = CLIMB_UP | CLIMB_DOWN (literal from caller) -->
    <Sequence>
      <NavigateToPoi poi="climb_station_nearest"/>
      <MechAction op="{climb_op}"/>
      <ConfirmTier tier="auto" timeout_s="2"/>
      <ActivateTierGrid tier="auto"/>             <!-- builds the L2 (or L1) grid now -->
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="MustikaRun">
    <Sequence>
      <NavigateToPoi poi="transfer"/>
      <WaitForTransfer n_earth="0" n_sky="0" timeout_s="20"/>   <!-- waits for mustika_present -->
      <MechAction op="GRAB_MUSTIKA"/>
      <SubTree ID="ChangeTier" _autoremap="true" climb_op="CLIMB_UP"/>
      <NavigateToPoi poi="central_pillar"/>
      <MechAction op="ENSHRINE"/>
    </Sequence>
  </BehaviorTree>
</root>
```
Notes: `Switch6`, `KeepRunningUntilFailure`, `ForceSuccess`, `ReactiveSequence`, `Sleep`, `SubTree` and `_autoremap` are stock v4 nodes or attributes (checked against `/opt/ros/jazzy/lib/libbehaviortree_cpp.so`). v4 has **no** `AlwaysRunning`, so `HoldUntilBuzzer` is a custom node. Attribute values are either a literal or a whole `{key}`; v4 does not do partial substitution like `"CLIMB_{x}"`, so the climb op is passed as a literal subtree port. `climb_station_nearest` and `tier="auto"` are resolved inside the nodes from the world and grid. The acceptance test is that the XML loads with all nodes registered and runs in the sim.

Ticking: `br_autonomy_node` calls `tree.tickOnce()` from a **50 ms** timer (20 Hz, matching the tracker) and also immediately after `irob_stat`, mechanism results or start/freeze callbacks (event-driven, so latency stays well under 50 ms). No Groot2 publisher in match mode. `BT::FileLogger2` to `/tmp/br_<stamp>.btlog` is enabled by param for post-match analysis (cheap).

---------------------------------------------------------------------------------------------------

## 8. Headless simulation (requirement 3)

### 8.1 Model (`br_sim`)
Discrete-event simulation on a virtual clock, deterministic per seed (`std::mt19937_64`), no wall clock and no ROS.
- **Ground truth** `SimWorld`: the true block positions (storage 20 Earth, the shared Sky grid of 12 from RS Fig. 4, the Transfer Area contents, spot stacks), the Mustika, the opponent's effects, and the true BR state.
- **BR execution**: each action's real duration = the `ActionModel` expected duration x lognormal noise (sigma per action type), plus failure draws (pick, place-per-layer, climb, mustika grab or handover), with the outcome rules of RS 3.6 (dropped Earth becomes invalid, dropped Sky causes a forced retry modelled as a time penalty plus relocation to the retry zone, a collapsed tower causes a forced retry with the tower restored).
- **TR model** (manual robot, modelled): a script of deliveries `{t, n_earth, n_sky}` or a policy `follow_br` (the TR delivers what the BR's next tower needs, with cycle times `t_earth_trip`, `t_sky_trip` and a 3-block capacity). This captures "the human driver adapts to the BR". The Mustika fetch starts when the mandate is met + `tr_reaction_s`.
- **Opponent model**: takes Sky blocks at a rate (shrinks `sky_left_shared`), occupies or builds on shared spots with probability p (marks them `contested`, or puts opponent layers there), and optionally flips our Sky tops (lowering our score).
- **Observation model**: what the BR's world state "sees". Default: perfect for the Transfer Area (perception assumed) and blind for spots (only its own actions), so the planner faces the same information limits as on the robot.

### 8.2 Two engines, same decisions
1. `--engine planner` (fast): loops `decide -> execute in SimWorld -> update BR world from observation`. Target throughput: >= 1000 matches/s on a laptop, used for Monte Carlo and weight tuning.
2. `--engine bt`: loads `br_main.xml` through `registerBrNodes(factory, SimBackend, ctx)` and ticks it with the virtual clock advancing 50 ms per tick. `SimBackend` implements `IRobotBackend` against `SimWorld`. This tests the real tree (ports, subtrees, halting, endgame).
A consistency test checks that, for N fixed seeds with zero noise, both engines produce the same action sequence and final score.

### 8.3 CLI and outputs
```
br_sim --field br_core/config/field_2027.yaml --team blue \
       --scenario br_sim/scenarios/tr_follow_opp_medium.yaml \
       --strategy lookahead --depth 3 --planner br_core/config/planner.yaml \
       --engine planner --runs 2000 --seed 1 --out runs/la3.json [--timeline runs/la3_seed1.csv]
```
- The JSON summary contains the mean, std, p10/p50/p90 of the total score, the per-category breakdown, `P(mandate)`, `P(mustika)`, the mean towers per tier, a histogram of idle time, and the rule violations (must be 0).
- The timeline CSV has `t, actor, action, poi, duration, success, score_after`, per run.
- `--sweep planner.weights.w_partial=0:2:0.25,...` runs a grid sweep. `scripts/plot_runs.py` is optional and runs on a laptop.

### 8.4 Default time model (estimates, to be replaced by measurements; `time_model.yaml`)
| Item | Default |
|---|---|
| v_max ground / L1 / L2 | 1.5 / 1.2 / 0.6 m/s; a_max 1.0 m/s^2; turn 0.3 s per corner > 30 deg; settle 0.5 s |
| ramp traverse (3.5 m) | as drive at 0.8 m/s |
| stairs climb (mech) | 8 s |
| pick 1 block / 2 blocks | 2.5 s / 4.0 s |
| place Earth L1 layer 0 / 1; Sky top | 3.0 / 3.5 / 4.0 s (L2: +1 s) |
| climb L1 -> L2 / descend | 6 s / 4 s |
| Mustika: handover wait after TR arrival / enshrine | 3 s / 5 s |
| failure p: pick / place E / place S / climb | 0.03 / 0.05 / 0.08 / 0.05 |
| TR (follow_br): first delivery / Earth trip / Sky trip | 18 s / 14 s / 16 s |

---------------------------------------------------------------------------------------------------

## 9. CPU budget (requirement 4) on the Orange Pi 5 Pro (RK3588S, 4x A76 + 4x A55)

| Component | Design choice | Budget |
|---|---|---|
| `br_autonomy_node` | single-threaded executor; 20 Hz tick plus event ticks; planner < 1 ms at decision points only; grids built on tier change only; viz published only with subscribers; `WorldState` on change + 1 Hz | < 3% of one core |
| `transfer_perception` | runs in the same process (component, intra-process); crop box over 9600 pts at 5 Hz, using index arithmetic with no PCL | < 1% |
| `irob_trajectory_maker` (Python) | event-driven only (one Path per task); `smooth: false` | ~0% idle |
| tracker | unchanged; apply CPU section 10 tweaks (markers only with subscribers) | < 2% |
| Cartographer 3D localization | the CPU doc fixes (sections 1, 2, 4); no occupancy grid node | the dominant cost; measure (T18) |

Rules: no Python in the 20 Hz loop; no busy loops; no per-tick allocation in BT nodes (preallocate path vectors); `RCLCPP_DEBUG` only behind a compile-time flag in hot paths; build `-O3 -DNDEBUG -mcpu=cortex-a76.cortex-a55` (CPU section 12); `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on the robot; pin `cartographer_node` to the A76 cores (`taskset -c 4-7`) and BR/iRob nodes to the A55 cores if profiling shows contention.

---------------------------------------------------------------------------------------------------

## 10. Headless testing strategy

| Level | Tool | What it proves |
|---|---|---|
| Unit (`br_core`) | gtest via `colcon test --packages-select br_core` | field mirroring; grid sizes and cell-centre formula; spots map to the expected cells; forbidden cells (opponent half, L1 edge, L2 block on L1); A* optimality on fixtures; collinear pruning keeps all turning centres; yaw unwrap; time model; scoring examples from RS 3.2 (70 / 140 towers, Sky flip, mandate latch); legality (carry 3 rejected, Sky on L2 from L1 rejected) |
| Planner | gtest fixtures | deterministic choices on hand-made worlds (for example, "carrying E, E at t=30 with an empty own spot near: Place"; "mandate met, 60 s left: Mustika") |
| BT | gtest: `createTreeFromFile(br_main.xml)` with all nodes registered; BT-in-loop with `SimBackend` (3 seeds); freeze/resume halts and resumes; endgame releases | the tree is well-formed and behaves |
| Sim regression | `br_sim --runs 500 --seed 1` in CTest; asserts violations == 0 and the mean score >= the stored baseline - tolerance | strategy changes do not regress |
| ROS integration | `launch_testing` with `br_fake.launch.py`: `fake_irob_tracker` (consumes `path`, moves a TF `map -> base_link` along it at v, emits `starting`/`done`), `fake_mechanism` (action server with fixed durations), `fake_start_panel`; the real `irob_trajectory_maker` with `smooth:false` | Paths on `/br/poses` start at the current pose, pass through cell centres (each interior waypoint has `(x - ox) / res - 0.5` integral), yaw is unwrapped; the handshake survives a stale `done`; the robot reaches L1 and places blocks; `/br/world` updates |
| CPU smoke | `pidstat` on `br_autonomy_node` during the fake launch (x86 proxy), then on the OPi | under budget |

No Gazebo is needed anywhere. Everything runs in CI with `colcon test`.

---------------------------------------------------------------------------------------------------

## 11. Unverified coordinates and assumptions (the Appendix is missing)

Everything tagged G (community repo) or F (figure) in RS is **unverified**. In `field_2027.yaml` these are marked `verified: false`. The ones that change BR behaviour:

| Item | Value used (Blue) | Impact if wrong | How to verify |
|---|---|---|---|
| L1 platform position | x,y in [-3, 3] | the whole L1 grid | Appendix; 3D map slice (5.5) |
| L2 platform position | [-1.5, 1.5]^2, z 0.9 | L2 grid, climb stations | Appendix; map slice |
| Transfer Area | x 3..4, y -1.8..-0.8, z 0.6 | pick pose, L1 grid extent | Appendix; map |
| Ramp / stairs location | x 3..4; ramp y 2.7 -> -0.8; stairs y -2.7..-1.8 | the EnterL1 route | Appendix; map |
| Start/Retry zone centres | (4.35, -5.15), (5.15, -5.15) | the initial pose (localization!) | Appendix; tape measure on the practice field |
| L1 Retry Zone | centre (1.85, 2.62) | the retry initial pose | Appendix |
| L1 exclusive spots | (2.72, +/-2.72), 2 per team | the main build targets | Appendix (count is from the figure only) |
| L1 shared spots / area | (0, +/-2.72); area 1.0 x 0.75 | mandate strategy, reach | Appendix |
| L2 spots | (+/-1.25, +/-1.25) | L2 targets | Appendix |
| Central / Mustika pillar | (0, 0) on L2; (0, 4.25) | enshrine approach | Appendix |
| Center divider openings on L1 | y +/-1.5..+/-2.22 walls | forbidden cells near x = 0 | Appendix |
| Sky grid pitch | 0.2 m (or 0.24) | TR only; sim Sky supply | Appendix |
| map <-> field offset of the sim pbstream | field ~= map - (5, 5) (derived from the CSVs) | only for reusing old sim paths | it is a sim artefact; real maps use section 5.2 |
| Dimension tolerance | +/- 5% (RS 1.1) | 0.15 m at 3 m | survey and update the YAML |

Rule ambiguities that affect strategy (configurable flags in `planner.yaml` / `rules`): **A1** whether a mandate tower may include opponent Earth layers; **A2** whether BR may stack on an opponent Earth block in a shared spot; **A3** whether Earth placement on L2 from L1 (reaching up) is legal, given that only Sky placement on L2 explicitly needs the BR on L2 (RS 3.3.6); **A4** Sky colour orientation: the design assumes the TR hands Sky blocks in a fixed convention (own colour on a marked face) and the mechanism preserves it; **A5** the per-team count of L1 exclusive spots.

---------------------------------------------------------------------------------------------------

## 12. Risks

| Risk | Likelihood / impact | Mitigation |
|---|---|---|
| Field coordinates wrong (no Appendix) | high / high | `verified` flags, a single YAML, map-slice overlay check (T16), survey day before tuning |
| 3D Cartographer CPU or latency too high on OPi | medium / high | CPU doc fixes; profile (T18); 2D per-tier fallback (5.5) |
| Pose loss during the L1 -> L2 climb | medium / high | IMU; ignore jumps during climb; `ConfirmTier`; re-init with the believed tier z |
| `cartographer_ros` build against the fork on Jazzy | medium / medium | early task T14; pin versions |
| CCMA smoothing distorts short paths | high (today) / medium | T13 `smooth:false` |
| Tracker status without goal id | high / medium | handshake (6.3) + timeouts |
| BR cannot know TR deliveries (no comms) | certain / high | Transfer Area perception (crop box) + gripper sensors; the TR driver follows the BR's visible behaviour and the agreed script |
| Mechanism durations unknown | certain / medium | time model in YAML; the sim shows sensitivity; update after the first prototype |
| Approach poses / reach unknown | high / medium | approach poses are data in the YAML; the BT is unchanged when they move |
| Opponent interference on shared spots | medium / medium | `contested` penalty, back-off after failures, prefer exclusive spots unless the mandate needs a shared one |
| Holding something at the buzzer | low / high | endgame margin, `ReleaseAndRetreat`, planner feasibility check |
| Grid too coarse or footprint too tight on L2 | medium / low | the res param; oriented-footprint check as an upgrade |

---------------------------------------------------------------------------------------------------

## 13. Open decisions (owner)
1. Ramp vs stairs for EnterL1 (mechanical; the sim compares them).
2. Whether Earth blocks can be placed on L2 spots from L1 (mechanical + rule A3).
3. Option S vs L for the initial pose (localization; default S).
4. 3D vs 2D-per-tier localization (after T18 profiling).
5. The TR delivery convention (team strategy; it defines the sim scenario and the planner prior).
