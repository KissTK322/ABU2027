#!/bin/bash
# Headless test of br_gazebo: gzserver + robot + br_gazebo_drive_check
# usage: drive_test.sh drive|spawn|topics|stop|limits|ramp|match|localize|room|sensors <path of br_gazebo_drive_check> [launch arguments]
MODE=${1:-drive}
CHECK=$2
shift 2
LOG=$(mktemp -d /tmp/br_gazebo_${MODE}_XXXXXX)
HERE=$(cd "$(dirname "$0")" && pwd)
FAIL=0
PGIDS=""
# The drive tests need no sensors and no limits
SENSORS=(lidar_mode:=none imu:=false camera:=false drive_model:=ideal)
LAUNCH=br_gazebo.launch.xml
declare -A PIDS

# Stop everything we started, by process group only.
# The check first: it sends a zero command, also on Ctrl+C of this script
stop_all(){
	for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null && wait "$p" 2>/dev/null; done
	for g in $PGIDS; do kill -INT -- -"$g" 2>/dev/null; done
	for g in $PGIDS; do
		for i in $(seq 1 20); do
			kill -0 -- -"$g" 2>/dev/null || break
			sleep 0.5
		done
		kill -KILL -- -"$g" 2>/dev/null
	done
}
trap stop_all EXIT

# run_one <number> <launch arguments> -- <check parameters>
# Every run has its own ROS domain and Gazebo port
run_one(){
	local n=$1 largs=() cargs=()
	shift
	while [ $# -gt 0 ] && [ "$1" != "--" ]; do largs+=("$1"); shift; done
	shift
	while [ $# -gt 0 ]; do cargs+=(-p "$1"); shift; done
	export ROS_DOMAIN_ID=$((60 + n)) ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://localhost:$((11400 + n))
	setsid ros2 launch br_gazebo $LAUNCH gui:=false rviz:=false "${SENSORS[@]}" "${largs[@]}" > "$LOG/launch_$n.log" 2>&1 &
	PGIDS="$PGIDS $!"
	timeout 200 "$CHECK" --ros-args "${cargs[@]}" > "$LOG/check_$n.log" 2>&1 &
	PIDS[$n]=$!
}

# x y z yaw of config/spawn.yaml
spawn_of(){
	awk -v t="$1:" -v z="$2:" '$1 ~ /^(blue|red):$/{team=$1} team == t && $1 == z{gsub(/[{},]/, ""); print $3, $5, $7}' "$HERE/../config/spawn.yaml"
}

case $MODE in
	spawn)
		n=1
		for team in blue red; do
			for zone in A B R; do
				z=0.5
				key=start_$zone
				if [ $zone = R ]; then key=L1_retry; z=1.1; fi
				read -r X Y YAW <<< "$(spawn_of $team $key)"
				run_one $n team:=$team zone:=$zone -- mode:=spawn x:=$X y:=$Y z:=$z yaw:=$YAW
				n=$((n + 1))
			done
		done
		;;
	topics)
		run_one 7 cmd_vel_topic:=/cmd_vel_limited odom_topic:=/odom_truth odom_tf:=false "$@" -- mode:=topics cmd_vel_topic:=/cmd_vel_limited odom_topic:=/odom_truth odom_tf:=false
		;;
	limits)
		SENSORS=(lidar_mode:=none camera:=false)
		CHECK=$(dirname "$CHECK")/br_gazebo_ramp_check
		run_one 12 "$@" -- mode:=limits
		;;
	ramp)
		# Every odometry source over the same route, Red and the climbs
		SENSORS=(lidar_mode:=none camera:=false)
		CHECK=$(dirname "$CHECK")/br_gazebo_ramp_check
		n=20
		for src in wheel ekf mecanum deadwheel fused; do
			run_one $n odom_source:=$src "$@" -- mode:=route odom_check:=/odom_$src
			n=$((n + 1))
		done
		run_one 25 team:=red "$@" -- mode:=route side:=-1.0
		run_one 26 "$@" -- mode:=climbs
		;;
	match)
		# The autonomy plays 90 s with the E12 tracker, Blue and Red
		SENSORS=(t_end:=90.0)
		LAUNCH=br_drive_gazebo.launch.xml
		CHECK=$(dirname "$CHECK")/br_gazebo_match_check
		run_one 30 team:=blue "$@" -- t_end:=90.0
		run_one 31 team:=red "$@" -- t_end:=90.0
		;;
	localize)
		# Cartographer on the frozen map next to the true pose, 8 m on the ground. Skipped without the map
		MAP=${BR_SIM_MAP:-$HOME/br_stack/maps/abu2027_gazebo_3d.pbstream}
		if [ ! -s "$MAP" ]; then echo "SKIP: no map $MAP, make it with br_map_gazebo.launch.xml"; exit 77; fi
		export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://localhost:11432
		setsid ros2 launch br_gazebo br_drive_gazebo.launch.xml gui:=false autonomy:=false pose_source:=observe pbstream:="$MAP" pose_check:=true "$@" > "$LOG/launch_32.log" 2>&1 &
		PGIDS=$!
		LOC_LUA=br_localize_3d_gazebo_obs.lua LOC_ROUTE=short PATH_TIMEOUT=60 timeout 200 bash "$HERE/../../br_gz/scripts/br_loc_route.sh" > "$LOG/route.log" 2>&1
		grep -q "path short done" "$LOG/route.log" || { echo "FAIL: the robot did not finish the path"; FAIL=1; }
		stop_all
		LINE=$(grep -o "POSE_CHECK samples.*" "$LOG/launch_32.log" | tail -1)
		echo "INFO: ${LINE:-no POSE_CHECK}"
		if echo "$LINE" | awk '{exit !($3 > 50 && $5 < 0.15 && $7 < 0.5 && $11 == 0)}'; then
			echo "PASS: pose error mean below 0.15 m, max below 0.5 m, tier right"
		else
			echo "FAIL: pose error"
			FAIL=1
		fi
		;;
	room|sensors)
		SENSORS=()
		CHECK=$(dirname "$CHECK")/br_gazebo_sensor_check
		if [ $MODE = room ]; then
			run_one 10 world:="$HERE/sensor_room.world" camera:=false "$@" -- mode:=room camera:=false
		else
			run_one 11 "$@" -- mode:=all
		fi
		;;
	stop)
		# Ctrl+C in the middle of a drive, then the robot must stand
		run_one 9 "$@" -- mode:=hold
		for i in $(seq 1 60); do grep -q "Subscribed to" "$LOG/launch_9.log" && break; sleep 0.5; done
		sleep 4
		kill -INT "${PIDS[9]}"
		wait "${PIDS[9]}"
		grep "^INFO" "$LOG/check_9.log" || FAIL=1
		timeout 60 "$CHECK" --ros-args -p mode:=still > "$LOG/check_9.log" 2>&1 &
		PIDS[9]=$!
		;;
	*)
		run_one 8 "$@" -- mode:=drive
		;;
esac

for n in $(echo "${!PIDS[@]}" | tr ' ' '\n' | sort -n); do
	wait "${PIDS[$n]}" || FAIL=1
	grep -E '^(PASS|FAIL|INFO|RESULT)' "$LOG/check_$n.log"
	grep -q '^RESULT' "$LOG/check_$n.log" || { echo "FAIL: run $n gave no result"; FAIL=1; }
done
if [ $FAIL -eq 0 ]; then rm -rf "$LOG"; else echo "Logs in $LOG"; fi
exit $FAIL
