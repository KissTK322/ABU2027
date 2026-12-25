#!/bin/bash
# Localization route of the lidar mounting test (br_drive_gz pose_source:=observe,
# autonomy:=false): starts the Cartographer trajectory at the start_B pose, then the
# E12 tracker drives the ground, the ramp and the L1 floor on the gz truth
# while pose_check writes the csv. Paths go to /br/poses like in br_map_route.sh.
# usage: br_loc_route.sh   (env PATH_TIMEOUT, default 150 s per path,
# LOC_ROUTE ground = only the ground lap, short = about 8 m along the south wall (wiring check), full = ground, ramp and L1, default full;
# LOC_LUA = Lua of the trajectory, must be the one of cartographer_node, default br_localize_3d_sim_obs.lua)
LOG=$(mktemp -d /tmp/br_loc_route_XXXXXX)
PATH_TIMEOUT=${PATH_TIMEOUT:-150}
LOC_ROUTE=${LOC_ROUTE:-full}
LOC_LUA=${LOC_LUA:-br_localize_3d_sim_obs.lua}

say(){ echo "[br_loc_route] $*"; }

# "x,y x,y,yaw ..." to a nav_msgs/Path as YAML, the
# yaw is the heading to the next point when not given
path_yaml(){
	echo "$@" | awk '{
		n = NF
		for(i = 1; i <= n; i++){ split($i, a, ","); x[i] = a[1]; y[i] = a[2]; w[i] = (a[3] == "") ? "" : a[3] }
		printf "{header: {frame_id: map}, poses: ["
		for(i = 1; i <= n; i++){
			if(w[i] == ""){
				j = (i < n) ? i + 1 : i
				k = (i < n) ? i : i - 1
				w[i] = (n > 1) ? atan2(y[j] - y[k], x[j] - x[k]) : 0
			}
			printf "%s{header: {frame_id: map}, pose: {position: {x: %.4f, y: %.4f, z: 0.0}, orientation: {z: %.6f, w: %.6f}}}", (i > 1 ? ", " : ""), x[i], y[i], sin(w[i] / 2), cos(w[i] / 2)
		}
		printf "]}"
	}'
}

# Send one path and wait until the tracker says done
follow(){
	local name=$1 list=$2 yaml
	yaml=$(path_yaml "$list")
	: > "$LOG/stat_$name.txt"
	timeout $((PATH_TIMEOUT + 10)) ros2 topic echo --no-daemon /br/irob_stat > "$LOG/stat_$name.txt" 2>&1 &
	local pid=$!
	sleep 3
	# keep-alive: with the default 0.1 s the path is sometimes lost
	timeout 30 ros2 topic pub --once --keep-alive 2 /br/poses nav_msgs/msg/Path "$yaml" > "$LOG/pub_$name.txt" 2>&1
	local ok=0 near=0 goal=${list##* } p
	goal=(${goal//,/ })
	for i in $(seq 1 "$PATH_TIMEOUT"); do
		sleep 1
		if grep -q "done" "$LOG/stat_$name.txt"; then ok=1; break; fi
		# The done message can be missed, so also stop when the truth odom
		# stays within 0.2 m of the last point for two polls
		if [ $((i % 3)) = 0 ]; then
			p=$(timeout 4 ros2 topic echo --once --no-daemon /odom --field pose.pose.position 2> /dev/null | awk '/^x:/{x=$2} /^y:/{y=$2} END{print x, y}')
			if awk -v p="$p" -v gx="${goal[0]}" -v gy="${goal[1]}" 'BEGIN{split(p, a, " "); exit !(a[1] != "" && (a[1] - gx)^2 + (a[2] - gy)^2 < 0.04)}'; then near=$((near + 1)); else near=0; fi
			if [ "$near" -ge 2 ]; then ok=1; break; fi
		fi
	done
	kill "$pid" 2>/dev/null
	wait "$pid" 2>/dev/null
	if [ "$ok" = 1 ]; then say "path $name done"; else say "path $name: no done after $PATH_TIMEOUT s"; fi
	sleep 1
}

# Wait for the lidar and cartographer
for i in $(seq 1 120); do
	if timeout 5 ros2 topic echo --once --no-daemon /cloud --field header.frame_id > /dev/null 2>&1; then break; fi
done
say "lidar is up"
for i in $(seq 1 60); do
	if timeout 5 ros2 service list 2> /dev/null | grep -q "^/start_trajectory$"; then break; fi
	sleep 1
done

# The sim map starts at the start_B pose, so the pose relative to the map is the identity
timeout 60 ros2 service call /start_trajectory cartographer_ros_msgs/srv/StartTrajectory "{configuration_directory: '$(ros2 pkg prefix br_autonomy)/share/br_autonomy/lua', configuration_basename: '$LOC_LUA', use_initial_pose: true, initial_pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, relative_to_trajectory_id: 0}" > "$LOG/start.txt" 2>&1
say "start_trajectory: $(tail -1 "$LOG/start.txt")"
sleep 8

# Short wiring check: 8 s along the south wall, then stop
if [ "$LOC_ROUTE" = short ]; then
	follow short "5.15,-5.15 4.75,-4.5 -3.0,-4.5"
	sleep 2
	say "LOC_ROUTE_DONE"
	rm -rf "$LOG"
	exit 0
fi

# Ground lap, then the ramp up to the Transfer Area
follow ground "5.15,-5.15 4.75,-4.5 -4.5,-4.5 -4.5,3.5 4.5,3.5 3.5,3.2"
if [ "$LOC_ROUTE" = full ]; then
	follow ramp "3.5,3.2 3.5,-0.9,-1.5708"
	# L1 loop around the L2 block
	follow l1 "3.5,-0.9 3.5,-1.3 2.0,-1.3 2.0,-2.0 -2.0,-2.0 -2.0,2.0 2.0,2.0 2.0,-1.3 3.5,-1.3"
fi
sleep 3
say "LOC_ROUTE_DONE"
rm -rf "$LOG"
