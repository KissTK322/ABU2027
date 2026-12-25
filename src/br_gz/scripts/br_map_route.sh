#!/bin/bash
# Mapping route of br_map_gz.launch.xml: the E12 tracker
# drives the gz robot through the ground, the ramp, L1 and L2
# while cartographer_node maps in 3D. Paths go to /br/poses (br_traj
# -> tracker), the climb is the tier parameter of br_gz_terrain
# (what the fake mechanism writes in a match), TIER_NODE is
# the node in another sim (br_gazebo: /br_gazebo_terrain). At
# the end: finish_trajectory and write_state.
# usage: br_map_route.sh [pbstream]   (default ~/br_stack/maps/abu2027_sim_3d_U2.pbstream)
OUT=${1:-$HOME/br_stack/maps/abu2027_sim_3d_U2.pbstream}
LOG=$(mktemp -d /tmp/br_map_route_XXXXXX)
PATH_TIMEOUT=${PATH_TIMEOUT:-300}
TIER_NODE=${TIER_NODE:-/br/br_gz_terrain}

say(){ echo "[br_map_route] $*"; }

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

set_tier(){
	timeout 20 ros2 param set "$TIER_NODE" tier "$1" > /dev/null 2>&1
	say "tier $1"
	sleep 2
}

# Wait for the robot, the lidar and cartographer
for i in $(seq 1 120); do
	if timeout 5 ros2 topic echo --once --no-daemon /cloud --field header.frame_id > /dev/null 2>&1; then break; fi
done
say "lidar is up"
for i in $(seq 1 60); do
	if timeout 5 ros2 service list 2> /dev/null | grep -q "^/write_state$"; then break; fi
	sleep 1
done
sleep 5

# Both directions and every part twice, so the pose graph gets loop closures.
# Ground lap 1 around the field (east lane x 4.8 back to the start zone B), then
# lap 2 the other way, then up the ramp to the Transfer Area
follow ground_a "5.15,-5.15 4.75,-4.5 -4.5,-4.5 -4.5,3.5 4.5,3.5 4.8,3.0 4.8,-4.5"
follow ground_b "4.8,-4.5 4.8,3.4 -4.5,3.5 -4.5,-4.5 4.75,-4.5 4.8,-3.0 4.8,3.4 3.5,3.2 3.5,-0.9,-1.5708"
# Transfer Area, through the gate, L1 loop around the L2 block clockwise,
# then the other way, then the L2 climb station on the east side (yaw pi, 0.45 m outside the edge)
follow l1_a "3.5,-0.9 3.5,-1.3 2.0,-1.3 2.0,-2.0 -2.0,-2.0 -2.0,2.0 2.0,2.0 2.0,-1.3"
follow l1_b "2.0,-1.3 2.0,2.0 -2.0,2.0 -2.0,-2.0 2.0,-2.0 2.0,-0.5 1.95,0.0,3.1416"
set_tier 2
# L2 loop, back to the edge station (yaw 0, inner station), descend
follow l2 "1.05,0.0 1.0,1.0 -1.0,1.0 -1.0,-1.0 1.0,-1.0 1.05,0.0,0.0"
set_tier 1
# L1 again clockwise, back to the Transfer Area
follow l1_c "1.95,0.0 2.0,-2.0 -2.0,-2.0 -2.0,2.0 2.0,2.0 2.0,-1.3 3.5,-1.3 3.5,-0.9"
# Down the ramp, one more ground lap against the first one, back to the start zone
follow down "3.5,-0.9 3.5,3.2 4.8,3.4 -4.5,3.5 -4.5,-4.5 4.75,-4.5 5.15,-5.15,1.5708"

sleep 3
mkdir -p "$(dirname "$OUT")"
say "finish_trajectory"
timeout 300 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" 2>&1 | tail -2
say "write_state $OUT"
timeout 300 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$OUT', include_unfinished_submaps: true}" 2>&1 | tail -2
if [ -s "$OUT" ]; then say "MAP_DONE $(stat -c %s "$OUT") bytes"; else say "MAP_FAILED no file"; exit 1; fi
rm -rf "$LOG"
