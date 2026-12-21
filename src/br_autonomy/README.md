# br_autonomy

Autonomy nodes of the Builder Robot (BR). `br_autonomy_node` ticks the behavior tree of `br_bt` at 20 Hz and talks to the
iRob tracker, the mechanism action server and TF. It also publishes the tier grids and the world state. `transfer_perception_node`
counts the blocks in the Transfer Area from the point cloud. Launch files and Cartographer 3D localization configs are here too.

Build :
```
colcon build --packages-up-to br_autonomy
```
Needs `br_interfaces`, `br_core`, `br_bt` and the iRob packages in the same workspace. Localization mode `cartographer` also needs
`cartographer_ros_msgs` (build `src/cartographer_e12` with the rest of cartographer_ros, see `docs/cartographer_build.md`).
CMake prints `cartographer_ros_msgs found` when it is picked up.

Run :
```
ros2 launch br_autonomy br_robot.launch.xml with_localization:=true pbstream:=/abs/path/map3d.pbstream localization_mode:=cartographer
ros2 launch br_autonomy br_localization.launch.xml pbstream:=/abs/path/map3d.pbstream
```
Headless run on fake hardware (`traj_impl:=br` (default) uses br_traj, `traj_impl:=irob` the E12 trajectory maker with our patch) :
```
ros2 launch br_autonomy br_fake.launch.xml team:=blue zone:=1 time_scale:=4.0
```
`fake_tracker:=false` leaves the fake tracker out (another tracker publishes `irob_stat` and the TF, used by `br_gz br_drive_gz.launch.xml`), `tier_node:=<node>` is the node that holds the `tier` parameter for the fake mechanism (default `fake_irob_tracker`).
Test : `colcon test --packages-select br_autonomy`, `test_br_fake` and `test_br_fake_irob` start the fake launch as a child process (br and irob trajectory maker).
Mapping and initial pose options are in `docs/localization_howto.md`.

## Related ROS topics
### br_autonomy_node (namespace /br)
#### Subscribed topics
- ```irob_stat``` ```irob_msgs::msg::IrobCmdMsg``` tracker status, ```starting``` ```done``` ```failed``` ```canceled```.
- ```start``` ```br_interfaces::msg::StartCmd``` team, zone and retry from the start panel. Reliable, transient_local if ```latched_inputs```.
- ```/br/vision/sky_tops``` ```br_interfaces::msg::SkyTopArray``` from br_vision. Sets the colour facing up on a complete tower (```Spot.top_colour```, ```layer[2].team```) after ```sky_top_votes``` frames agree. Ignored while frozen. No camera, no change.
- ```freeze``` ```std_msgs::msg::Bool``` true stops the robot. Same QoS as ```start```.
- ```transfer_area``` ```br_interfaces::msg::TransferAreaState``` blocks seen in the Transfer Area.
- TF ```map_frame``` to ```base_frame```.
- ```loc_reset.cloud_topic``` (```/cloud```) ```sensor_msgs::msg::PointCloud2```, only when ```loc_reset.enabled```: the number of points of the last scan is the evidence of a good lidar view.
#### Published topics
- ```poses``` ```nav_msgs::msg::Path``` waypoints for the trajectory maker. Reliable, depth 1.
- ```irob_cmd``` ```irob_msgs::msg::IrobCmdMsg``` ```stop``` to the tracker.
- ```world``` ```br_interfaces::msg::WorldState``` on change and every ```world_period_s```. Transient_local.
- ```planned_path``` ```nav_msgs::msg::Path``` last path given to the tracker, only when somebody subscribes.
- ```grid/<tier>``` ```nav_msgs::msg::OccupancyGrid``` one per tier (ground, L1, L2), only built when somebody subscribes. Transient_local.
#### Services and actions
- ```plan_path``` ```br_interfaces::srv::PlanPath``` route for a tier and pose or a POI, first drive leg only.
- ```set_world_fact``` ```br_interfaces::srv::SetWorldFact``` YAML edit of the world (keys spot, transfer, carry, mandate_met, mustika, tier), refused when ```match_mode``` is true.
- ```mechanism``` ```br_interfaces::action::Mechanism``` client.

### transfer_perception_node
#### Subscribed topics
- ```/cloud``` ```sensor_msgs::msg::PointCloud2``` float32 x y z.
#### Published topics
- ```transfer_area``` ```br_interfaces::msg::TransferAreaState``` earth, sky and mustika counts, at most ```max_rate_hz```.

## Parameter .yaml configurations
```params/br_autonomy.yaml```, node ```/br/br_autonomy_node```.
- ```team``` ```blue``` or ```red```.
- ```strategy``` ```""``` uses planner.yaml, or greedy, lookahead, script, script+greedy.
- ```config_dir``` and ```tree_file``` empty means the br_core config and the br_bt main tree.
- ```match_mode``` default ```false```. True refuses ```set_world_fact```.
- ```t_end``` match length in seconds. Default 180.0.
- ```tick_period_s``` tree tick. Default 0.05 (50 ms, do not go lower, CPU).
- ```world_period_s``` ```world``` repeat period. Default 1.0.
- ```map_frame``` ```base_frame``` ```base_link_height``` TF frames and lidar height above the tier surface.
- ```tf_timeout_s``` ```transfer_obs_timeout_s``` ```latched_inputs``` backend input checks.
- ```sky_top_votes``` ```sky_top_min_conf``` frames in the camera colour vote (default 5) and the lowest confidence that counts (0.6).
- ```nav_timeout_factor``` ```nav_timeout_extra_s``` ```nav_replans``` ```mech_timeout_s``` ```init_loc_timeout_s``` ```wait_task_max_s```
  ```retreat_distance_m``` ```retreat_trigger_m``` ```block_min_height``` ```tier_z_tol``` behavior tree limits, defaults come from br_bt.
- ```tier_source``` ```events``` (default) or ```z```. Events: the tier is a state changed by a finished drive connector, a finished climb, a start or retry press, or ```set_world_fact``` with ```tier: ground|L1|L2```. z only sets ```localization_suspect``` in ```world``` when it disagrees for ```tier_suspect_window_s``` by more than ```tier_suspect_margin_m```. ```z``` is the old mode (z decides, ConfirmTier fails on a mismatch).
- ```nav.starting_timeout_s``` ```nav.stuck_factor``` ```nav.stuck_extra_s``` navigation handshake timers.
- ```localization.mode``` ```none``` or ```cartographer```, plus ```configuration_directory``` ```configuration_basename```
  ```start_service``` ```finish_service``` ```timeout_s```.
- ```loc_reset.*``` localization reset at a reference point (default ```enabled: false```, on in the sim through ```br_drive_gz``` arg ```loc_reset```, not tested on the robot). When the BT has driven to
  a POI of ```pois``` (default ```transfer```, the end of the ramp at the Transfer Area; the end of the last path within ```ref_radius_m``` of it, the tier state is the tier of the POI),
  the robot stands (```still_s```, estimate moves less than ```still_move_m```), the last scan has at least ```min_points``` points (not older than ```cloud_age_s```) and the localization is suspect
  (```localization_suspect```) or the estimate is off the expected pose (end of the path) by more than ```xy_m``` / ```z_m``` / ```yaw_rad``` (0 = off, default), the autonomy calls the localization client
  (finish_trajectory, start_trajectory) at the expected pose. Not when the estimate is farther than ```max_xy_m``` (lost, a reset would be blind), not within ```cooldown_s``` of the last reset,
  and one check per arrival (given up ```arrive_wait_s``` after the arrival when the evidence stays weak). Every check is logged (```LOC_RESET_CHECK```), every reset too (```LOC_RESET```).
  Logic in `src/ref_reset.cpp` (no ROS, `test/test_ref_reset.cpp`).

`transfer_perception_node` takes ```team``` ```box``` ```target_frame``` ```max_rate_hz``` ```tier_z``` ```cell``` and the
```earth_*``` ```sky_*``` ```mustika_*``` thresholds, defaults are in `src/transfer_perception.hpp`.

# TODO
- Localization mode `cartographer` is only compile-checked, cartographer_ros is not installed on the dev machine.

## Max tier
The BR plays ground and L1 only by default (`planner.max_tier: L1` in `br_core/config/planner.yaml`, see its README). The node parameter
```max_tier``` (``""`` = planner.yaml, ```L1``` or ```L2```) overrides it; the launch files take `max_tier:=L2` (`br_fake.launch.xml`,
`br_robot.launch.xml`) and read the environment variable `BR_MAX_TIER` when the argument is not given (so `BR_MAX_TIER=L2 ros2 launch br_gz ...`
works too). With `L1` the tree never starts a climb or a Mustika run (`checkLegal` in `SelectNextTask` and `MechAction`), the L2 tier grid is
never activated and `set_world_fact` refuses `tier: L2`. The node logs `max_tier L1` at start; `ros2 param get /br/br_autonomy_node max_tier` shows
the value in use. The web app (`br_web`) has an L1 / L2 switch on the Launch page.
