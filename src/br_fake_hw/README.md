# br_fake_hw

Fake hardware for headless BR autonomy tests, C++ rewrite of the old python package. Three nodes with the same names,
topics, services, action and parameters as before. Everything runs at 20 Hz (tracker) or on request (mechanism, panel).

Build :
```
colcon build --packages-up-to br_fake_hw
```
Run :
```
ros2 launch br_fake_hw br_fake_hw.launch.xml team:=blue zone:=1 time_scale:=10.0
```
Numbers in launch arguments need a decimal point when the parameter is a double (`time_scale:=10.0`, not `10`).

# ```fake_irob_tracker``` node
Same I/O as ```iRob_maneuv3r_tracker```. Moves along the received path at ```speed * time_scale``` and broadcasts TF map -> base_link.
z = ```tier_heights[tier] + base_link_height```, the z of the path poses is ignored.
## Related ROS topics
### Subscribed topics
- ```path``` ```nav_msgs::msg::Path``` the path to follow, starts from the current pose. An empty path gives ```canceled```.
- ```irob_cmd``` ```irob_msgs::msg::IrobCmdMsg``` ```stop``` cancels the motion.
### Published topics
- ```irob_stat``` ```irob_msgs::msg::IrobCmdMsg``` ```starting```, ```done```, ```canceled```.
- ```/tf``` map -> base_link.
## Parameter .yaml configurations
- ```speed```, ```time_scale```, ```rate```, ```start_delay_s``` motion speed (m/s), test speed-up, timer rate, latency between the path and ```starting```.
- ```map_frame```, ```base_frame```, ```tier_heights```, ```base_link_height``` TF frames and heights.
- ```tier``` current tier 0..2. Change it with a parameter set (```fake_mechanism``` does this after a climb). -1 at start means from ```zone```.
- ```initial_pose``` ```[x, y, yaw]``` start pose. Overrides ```team``` / ```zone```.
- ```team``` ```blue``` or ```red``` and ```zone``` 0 start_A, 1 start_B, 2 L1_retry: fill in ```initial_pose```, ```tier``` and ```tier_boxes```
  (red is the mirror image). Empty ```team``` (default) uses ```initial_pose``` as given, default 0 0 0.
- ```tier_boxes``` flat list ```[tier, xmin, ymin, xmax, ymax, ...]```, inside a box the tier becomes ```tier``` (the ramp). Default with a team is the Transfer Area box.

# ```fake_mechanism``` node
```Mechanism``` action server (```mechanism```). Duration from the ```dur_*``` parameters divided by ```time_scale```, carry bookkeeping
in ```carry_after```, a goal ```timeout_s``` shorter than the duration gives ```timeout```. After a climb it sets ```tier``` on the tracker node.
## Parameter .yaml configurations
- ```dur_*``` operation durations in seconds, ```time_scale```, ```success_probability``` (injected failure), ```seed```.
- ```initial_tier```, ```initial_carry```. ```zone``` (0..2) gives the start tier when ```initial_tier``` is -1.
- ```tracker_node``` name of the tracker node, default ```fake_irob_tracker```.

# ```fake_start_panel``` node
Publishes one ```StartCmd``` after ```delay_s``` (reliable, transient local) and the ```freeze``` state (std_msgs/Bool, latched).
## Related ROS topics
### Published topics
- ```start``` ```br_interfaces::msg::StartCmd```
- ```freeze``` ```std_msgs::msg::Bool```
### Services
- ```toggle_freeze``` ```std_srvs::srv::Trigger``` flips ```freeze```, answers ```frozen``` or ```running```.
## Parameter .yaml configurations
- ```delay_s```, ```auto_start```, ```is_retry```.
- ```team``` ```blue``` or ```red``` (the old numbers 0 red, 1 blue still work), ```zone``` 0..2.

## Fake TR (`fake_tr`)
Drops Earth and Sky blocks into the Transfer Area for the Gazebo match modes (`br_gz br_match_gz.launch.xml`, `br_drive_gz.launch.xml`). Not part of `br_fake_hw.launch.xml`.
- Sub: `world` (WorldState, a growing carry list takes blocks out of the Transfer Area)
- Pub: `transfer_area` (TransferAreaState, 5 Hz, what br_autonomy reads)
- Parameters (`params/fake_tr.yaml`): `first_delivery_s` 8.0, `period_s` 12.0, `time_scale`, `earth_per_delivery`, `sky_per_delivery`, `max_stock`, `wait_match`.
