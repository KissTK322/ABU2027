# br_traj

C++ replacement of the `irob_trajectory_maker` python node (E12 iRob_bot_ros2). It takes the waypoint list from the
behavior tree, interpolates it to a dense path (`points_per_meter`) and publishes it for `iRob_maneuv3r_tracker`.
Drop-in compatible: same topics, same parameter names, same interpolation (`round(dist * ppm) + 2` points per segment,
yaw unwrapped). The differences: `dedupe` (joints once) and the default `smooth: false`, so the waypoints stay exactly
on the cell centres. The math is in `include/br_traj/interpolate.hpp` (no ROS, gtest).

Build :
```
colcon build --packages-up-to br_traj
```
Run :
```
ros2 launch br_traj br_traj.launch.xml
```

## Related ROS topics
### Subscribed topics
- ```poses``` ```nav_msgs::msg::Path``` waypoints, at least two. Reliable, depth 10.
- ```/goal_pose``` ```geometry_msgs::msg::PoseStamped``` single pose from rViz, added to the list, preview only.
### Published topics
- ```path``` ```nav_msgs::msg::Path``` the dense path, published once per ```poses``` message.
- ```interpolated_path``` and ```smooth_path``` ```nav_msgs::msg::Path``` previews for rViz, only published when somebody subscribes.

## Parameter .yaml configurations
- ```smooth``` CCMA style smoothing of x/y. Default ```false``` (the python node defaults to true).
- ```ccma_w_ma``` moving average half width in samples. Default 300.
- ```ccma_w_cc``` curvature correction width in samples. Default 3.
- ```dedupe``` drop the repeated joint point of each segment so a waypoint is on the path once. Default ```true```. The python node keeps the duplicates (a zero step looks like a full turn to the tracker, see `docs/localization_howto.md` 9 and 11).
- ```grid_check``` with ```smooth``` on: the smoothed points are checked against the tier grids (```grid/ground```, ```grid/L1```, ```grid/L2``` from the planner), points that leave free cells or get closer to blocked cells than min(raw clearance, footprint radius) stay on the raw path, ```grid_taper``` (10) samples blend back. No grid received: no smoothing. Default ```true```.
- ```clear_radius``` footprint radius for that check, default -1 = read ```robot_radius + safety_margin``` from ```br_core/config/grid_params.yaml``` (```grid_params_file``` to name another file).
- ```points_per_meter``` default 20 (int or double).
- ```frame_id``` frame of the output path. Default ```map```.

## Smoothing
`pip ccma` is not available here, so `ccmaSmooth()` is an own implementation of the idea (Steinecker and Wuensche 2023):
pascal kernel moving average with the ends padded, then a curvature correction that pushes each point back out
along the normal by the shrinkage the average causes. The first and last point are pinned to the waypoints.
Equality with the pip `ccma` output was NOT checked numerically.

# TODO
- CSV save/open and the rViz panel commands (`irob_panel_to_backend`, `undo`, `clr`, `pub`) of the python node are not ported.

## Choice in our launch files
The launch files of br_autonomy select `traj_impl:=br` (this package) or `traj_impl:=irob` (E12's node); the default
is chosen from the comparison in `docs/trajectory_choice.md`. E12's node needs the local patch (`docs/patches/irob_trajectory_maker_for_e12.patch`):
upstream always smooths with CCMA (window 300) and the path then leaves the cell centres. `smooth:=false` also avoids
the pip-only `ccma` module, which is not installed on the dev PC.
