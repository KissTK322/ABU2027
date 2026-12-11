# Research notes: ABU Robocon 2027 autonomy (grid, BT, Cartographer)

Only URLs opened or seen in search results are cited. "(opened)" = fetched and read; "(search)" = seen in search results only. Many hits were older or ROS 1 docs, so the notes say so where it matters.

## 1. Grid discretisation, waypoint generation, planners

| Source | Takeaway |
|---|---|
| Nav2 map_server docs, https://docs.ros.org/en/iron/p/nav2_map_server (search) and https://navigation.ros.org/configuration/packages/configuring-map-server.html (search) | A map is a PGM/PNG plus YAML with `image, resolution, origin [x,y,yaw], negate, occupied_thresh, free_thresh, mode`. `origin` is the lower-left pixel's pose. In trinary mode, darkness >= occupied_thresh gives occupied (100), <= free_thresh gives free (0), anything between is unknown (-1). Nav2 saver defaults are 0.25 free and 0.65 occupied. |
| Cartographer ROS API, https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html (opened) | `occupancy_grid_node` builds a `nav_msgs/OccupancyGrid` from submaps. It is slow, with updates every few seconds. `pbstream_map_publisher` makes a static latched `map` from a .pbstream, which is the right tool for a prebuilt map. |
| Cartographer map export, https://google-cartographer-ros.readthedocs.io/en/latest/assets_writer.html (search) and ROS Answers thread https://answers.ros.org/answers/409913/revisions/ (search) | `cartographer_assets_writer` gives better quality than a quick PGM/YAML points processor. In the ROS 1 docs, `map_writer` writes `stem.pgm` and `stem.yaml` from an OccupancyGrid. The usual route is pbstream, then `pbstream_map_publisher`, then `nav2_map_server map_saver_cli`. |
| Theta* paper, https://arxiv.org/pdf/1401.3843 (search) | Theta* is A* with a line-of-sight check on the parent. It gives any-angle paths with no grid zig-zag. |
| Nav2 Theta* planner, https://docs.ros.org/en/iron/p/nav2_theta_star_planner/ and https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/thetastar/configuring_thetastar/ (search) | Reference Lazy Theta*-P implementation on a costmap. `w_euc_cost` and `w_traversal_cost` tune how straight the paths are. |
| Jump Point Search, https://en.wikipedia.org/wiki/Jump_point_search and https://users.cecs.anu.edu.au/~dharabor/pathfinding.html (search) | JPS prunes symmetric nodes on uniform-cost 8-connected grids and keeps A* optimality. It can be up to about 10x faster, but only for uniform costs. |
| Choset and Pignon, boustrophedon decomposition, https://www.ri.cmu.edu/publications/coverage-path-planning-the-boustrophedon-decomposition (search) | Classic complete coverage with back-and-forth sweeps per cell. Coverage planners are for sweeping a whole area, not for visiting block cells. |
| Revisiting Boustrophedon CPP as a GTSP, https://arxiv.org/pdf/1907.09224 (search) | Choosing sweep order and direction is a travelling-salesman-type problem. This is a hint that visiting block cells is TSP, not coverage. |

Recommendation (our robot):
- An 11x11 m field at 0.25 m cells gives 44x44 cells, which is tiny. A* with an 8-neighbour grid on a precomputed cell graph (about 2k nodes) is fast enough. JPS is overkill, and A* per replan costs well under 1 ms.
- Do not use coverage planning. The task is selective visits (block cells), not area sweeping. Boustrophedon is useful only as an optional scan pattern, if we ever need to sweep an area.
- Generate waypoints offline. Rasterise the field and obstacles (tier walls, keep-out zones) into a boolean grid. Inflate by the robot radius. Cell centre = origin + (i+0.5)*res. Store it as YAML or JSON with `cell_id, x, y, free, tier, neighbours`.
- Build a PGM/YAML and a hand-drawn semantic layer. Use `pbstream_map_publisher` and then `map_saver_cli` for the occupancy PGM. Take the known field geometry from the rulebook as a hand-made mask and AND it with the lidar map. The lidar map is noisy at tiers and edges, so the rulebook layer is the source of truth for cell classes.
- For smoothing, run A* on the grid, then do a line-of-sight string-pulling pass (equivalent to Theta*). Optionally pass the result to Nav2 Theta* or a velocity-limited follower. Do not command raw cell-by-cell paths.
- Keep `resolution` and `origin` identical between the grid, the Nav2 YAML and the Cartographer pbstream submaps, or the cell centres will be offset.

## 2. Behavior trees, world state, task selection

| Source | Takeaway |
|---|---|
| BT.CPP "Blackboard and ports", https://www.behaviortree.dev/docs/tutorial-basics/tutorial_02_basic_ports (opened) | Declare ports with a static `providedPorts()` (`InputPort<T>`, `OutputPort<T>`, `BidirectionalPort<T>`). Read in `tick()` with `getInput<T>()`, which returns `Expected<T>`. `"{key}"` binds to a blackboard entry, and port types must match or tree creation throws. `getLockedPortContent()` gives thread-safe read-modify-write. |
| BT.CPP "Reactive and Asynchronous behaviors", https://www.behaviortree.dev/docs/tutorial-basics/tutorial_04_sequence (opened) | A plain Sequence does not re-check earlier children while a child is RUNNING. ReactiveSequence re-ticks the conditions every tick and halts the running action if one fails. Use `StatefulActionNode` (`onStart` / `onRunning` / `onHalted`) for async actions, and never block in `tick()`. |
| BT.CPP "Subtree ports", https://www.behaviortree.dev/docs/tutorial-basics/tutorial_06_subtree_ports (opened) | Each subtree has its own blackboard. Remap explicitly in XML, for example `<SubTree ID="X" target="{move_goal}"/>`. |
| BT.CPP intro, https://www.behaviortree.dev/docs/intro (opened) | BT vs FSM: BTs are hierarchical and reusable, and the layout carries meaning. Transition spaghetti in FSMs is harder to follow. |
| Ghzouli et al., "Behavior Trees in Action", https://arxiv.org/pdf/2010.06256 (search) | A study of open-source robotics projects using BTs. It lists the common node types and shows that BTs are used pragmatically and are extended by each project. |
| Iovino et al., "A Survey of Behavior Trees in Robotics and AI", https://arxiv.org/pdf/2005.05842 (search) | In BTs the transition logic sits in the tree and not inside the states. The survey reports that the FSMs used in prior work scaled poorly and were hard to extend and reuse. It also covers BT + planning. |
| BT.CPP GitHub, https://github.com/BehaviorTree/BehaviorTree.CPP and docs.ros.org API pages (search results only) | Use the repo examples (`t04_reactive_sequence` etc.) for exact code. Note that the cnblogs "v4.9 Complete Guide" in the results is labelled LLM-generated, so do not rely on it. |
| Orienteering survey, https://arxiv.org/html/2512.16865v1 (search) | The orienteering problem (OP) picks a subset of locations to maximise reward under a budget. It is NP-hard, and heuristics dominate. |
| Orienteering aisle-graph greedy methods (GDYME and GDYMC), seen in search via https://escholarship.org/content/qt7nd3m9fm/qt7nd3m9fm.pdf (not opened; unverified) | Greedy methods with approximation guarantees exist for the orienteering variant on an aisle-graph. |

Recommendation:
- Use a BT as the top level. Keep a blackboard `WorldState` (a shared `std::array<uint8_t, N>` or a `shared_ptr<WorldState>` with block present/absent/owned per cell, plus the robot's held-block count, time left and tier heights). Passing a `shared_ptr` through a port avoids copying and keeps one source of truth. Only the BT thread writes to it, or protect it with a mutex.
- Structure: `ReactiveSequence(TimeLeft, Fallback(Done?, Sequence(SelectTarget -> NavigateTo (async, StatefulActionNode) -> Grasp -> SelectPlace -> NavigateTo -> Place -> UpdateWorld)))`. Put preconditions (e-stop, time, localisation OK) under a ReactiveSequence so they halt the running navigation. Put pick and place behaviours in separate subtrees with explicit remapping.
- Replanning when state changes: call `SelectTarget` on every loop iteration, and have `NavigateTo` check `target_still_valid` through a ReactiveSequence condition. If another robot or a referee action removes a block, the condition fails, the node halts, and the loop reselects.
- BT vs FSM: use a small FSM or an explicit enum only for the low-level mechanisms, such as the gripper and lift sequencing. Use the BT for mission-level logic and fallbacks. Both sources say BT reuse and readability are the main gains.
- Block selection (do not build an OP solver at the start):
  1. Score each candidate as `value / (travel_time + handling_time)` using grid A* distances. This is a greedy, rate-based choice.
  2. If there are at most 8 to 10 candidates, run exact DP over subsets (Held-Karp on a TSP-with-profits variant, 2^10 x 10 states, which is trivially fast) with a time budget.
  3. Put the greedy method as the fallback and the DP as an upgrade. Both implement the same `SelectTarget` interface, so tests can compare them.
- Gap: I did not find a paper that treats Robocon-type block stacking as OP. The OP citations above are generic background.

## 3. Cartographer tuning and 3D to 2D lidar

| Source | Takeaway |
|---|---|
| Cartographer tuning guide, https://google-cartographer-ros.readthedocs.io/en/latest/tuning.html (opened) | CPU and latency order for local SLAM: increase `voxel_filter_size` and `submaps.resolution`, reduce `max_range`, reduce `submaps.num_range_data`, and tune the adaptive voxel filter. For global SLAM: lower `optimize_every_n_nodes`, `global_sampling_ratio` and `constraint_builder.sampling_ratio`, raise `min_score`, raise `num_background_threads`, shrink the search windows, and raise `global_constraint_search_after_n_seconds`. For pure localization set `TRAJECTORY_BUILDER.pure_localization = true`, and keep `submaps.resolution` equal to the resolution in the .pbstream. Disable global SLAM while tuning local behaviour (`optimize_every_n_nodes = 0`). The page has no initial-pose guidance. |
| Cartographer Lua configuration reference, https://google-cartographer-ros.readthedocs.io/en/latest/configuration.html (search) | The reference for every option. `num_subdivisions_per_laser_scan` splits one scan into several pieces to unwarp motion. A Raspberry Pi 3B+ + RPLIDAR A1 example uses 1. |
| Cartographer ROS API, https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html (opened) | `start_trajectory` takes an optional initial pose, `finish_trajectory` takes a trajectory_id, and `write_state` saves the state. Initial pose is set per trajectory. This is the route for our known start pose. |
| Pi example, https://medium.com/robotics-weekends/2d-mapping-using-google-cartographer-and-rplidar-with-raspberry-pi-a94ce11e44c5 (search) | A Raspberry Pi setup with a 2D lidar. It gives no CPU figures. |
| Cartographer ROS issue #627, https://github.com/cartographer-project/cartographer_ros/issues/627 (search) | Warns that `num_subdivisions_per_laser_scan` should relate to `num_accumulated_range_data`. |
| pointcloud_to_laserscan, https://docs.ros.org/en/rolling/p/pointcloud_to_laserscan/ and https://wiki.ros.org/pointcloud_to_laserscan (search) | Parameters: `min_height`, `max_height` (z band), `range_min`, `range_max`, `angle_min/max/increment`, `target_frame`, `use_inf`. Defaults differ between versions. The z band is applied in the cloud's frame, so set `target_frame` (for example `base_link`) first. |
| ROS Discourse thread, https://discourse.ros.org/t/cartographer-documentation-maintenance-tuning-tutorials/30771/8 (search) | A community opinion that slam_toolbox is lighter on CPU for planar navigation. It is an opinion, not a benchmark. |

Recommendation:
- Run localisation only: `pure_localization = true` on a prebuilt .pbstream. Keep the same `submaps.resolution`. Also `TRAJECTORY_BUILDER_2D.min_range` and `max_range` should match the field size (about 12 m is enough for 11x11 m). Use `use_odometry = true` if wheel odometry is good.
- Starting values for ARM, one change at a time and measured with `top`: `num_background_threads` = cores - 1 (or 2); `voxel_filter_size` 0.05 to 0.10; `submaps.num_range_data` 45 to 90 (smaller means more frequent submap finalisation, so check this against the tuning page); `optimize_every_n_nodes` 20 to 90 and `global_sampling_ratio` 0.001 to 0.003; `constraint_builder.sampling_ratio` 0.01 to 0.1 (lower for CPU); `max_range` 10 to 12. These are starting points derived from the direction of the tuning guide. The page gives directions, not values, so verify them on the robot.
- 3D to 2D: run `pointcloud_to_laserscan` with `target_frame: base_link`, `min_height`/`max_height` as a band above the floor that sees walls and tier edges but not the robot's own arms or carried blocks, `angle_increment` about 0.5 deg, and `range_max` about 12. Downsample the cloud first if the driver outputs at a high rate. Check that the scan has no `inf` flood from `use_inf`.
- Initial pose: the robot starts at a fixed pose in the start zone. Start the trajectory with `start_trajectory` and an explicit initial pose, or set `initial_trajectory_pose` in the Lua config. Run a quick check that the scan-to-map score is acceptable before starting autonomy, with a fallback to a manual re-initialisation. Verify the exact `initial_trajectory_pose` option name in the Lua reference, which I did not open.
- Separately, I did not find a ROS 2 `cartographer_pbstream_to_ros_map` tool. For ROS 2 use `pbstream_map_publisher` and `nav2_map_saver`, and confirm against the installed package.

## Caveats
- Several Cartographer export sources are ROS 1 (Indigo to Melodic). Verify against the installed ROS 2 distro.
- nav2 docs.nav2.org/specification and configuration URLs I guessed returned 404. Only the URLs listed above were opened or seen.
- Parameter values in section 3 are starting points, not tested numbers.
