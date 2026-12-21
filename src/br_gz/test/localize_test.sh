#!/bin/bash
# Headless test of Cartographer 3D localization in
# the Gazebo sim, gz server only (no autonomy)
# frozen sim map (br_map_gz makes it), the trajectory starts
# at the blue start_B pose through /start_trajectory,
# the E12 tracker drives the robot on the Cartographer pose
# for 20 s, then the pose is compared with the gz truth
# checks: mean error of the last 2 s < 0.15 m, max error < 0.5 m, z error < 0.3 m
# (no tier decided wrong), the robot drove
# Only the ground is tested (lidar upright, default map U2, 20 s along the south wall).
# Not tested: the ramp and L1 (they work with the wheel odometry, but the lap takes
# about 4 minutes and the pose is 0.2 to 0.3 m off the truth there, see
# docs/localization_howto.md, section Simulation), the tilted lidar (not continued)
# Wheel odometry (drive_model mecanum_a, /odom_wheel) is part of the localization
# usage: localize_test.sh [max_err]   (default 0.15 m), BR_SIM_MAP overrides the map file, BR_LIDAR_TILT the lidar tilt in rad (default 0, map U)
# exit 77 (skipped) when the map file is not there
# The sim and cartographer_node run under br_mem_cap.sh (2800M), one gz run at a time
MAX_ERR=${1:-0.15}
MAP=${BR_SIM_MAP:-$HOME/br_stack/maps/abu2027_sim_3d_U2.pbstream}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}
export GZ_PARTITION=${GZ_PARTITION:-br_gz_localize_$$}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LOG=$(mktemp -d /tmp/br_gz_localize_XXXXXX)
FAIL=0
PGID=""

ok(){ echo "PASS: $*"; }
bad(){ echo "FAIL: $*"; FAIL=1; }

stop_all(){
	if [ -n "$PGID" ]; then
		kill -INT -- -"$PGID" 2>/dev/null
		for i in $(seq 1 30); do
			kill -0 -- -"$PGID" 2>/dev/null || break
			sleep 0.5
		done
		kill -TERM -- -"$PGID" 2>/dev/null
		sleep 1
		kill -KILL -- -"$PGID" 2>/dev/null
	fi
}
trap stop_all EXIT

if [ ! -s "$MAP" ]; then
	echo "SKIP: no sim map at $MAP (run the br_map_gz launch first)"
	exit 77
fi

for i in $(seq 1 120); do
	AVAIL=$(free -m | awk '/^Mem:/{print $7}')
	[ "$AVAIL" -gt 2000 ] && break
	echo "Waiting for RAM, available $AVAIL MB"
	sleep 5
done

echo "Starting the sim with Cartographer localization, log in $LOG"
setsid "$(ros2 pkg prefix br_gz)/lib/br_gz/br_mem_cap.sh" 2800M ros2 launch br_gz br_drive_gz.launch.xml gui:=false rviz:=false autonomy:=false lidar_mode:=3d lidar_tilt:="${BR_LIDAR_TILT:-0.0}" pose_source:=cartographer pbstream:="$MAP" pose_check:=true pose_check_csv:="$LOG/pose.csv" > "$LOG/launch.log" 2>&1 &
PGID=$!

# Wait for the lidar and the Cartographer services
UP=0
for i in $(seq 1 90); do
	sleep 2
	if timeout 5 ros2 service list 2> /dev/null | grep -q "^/start_trajectory$" && timeout 5 ros2 topic echo --once --no-daemon /cloud --field header.frame_id > /dev/null 2>&1; then UP=1; break; fi
done
if [ "$UP" = 1 ]; then ok "sim and cartographer_node are up"; else bad "sim or cartographer_node did not come up"; fi

# Trajectory at the start_B pose, the sim map starts there, so the pose
# relative to the map is identity (static map -> cmap does the rest)
timeout 60 ros2 service call /start_trajectory cartographer_ros_msgs/srv/StartTrajectory "{configuration_directory: '$(ros2 pkg prefix br_autonomy)/share/br_autonomy/lua', configuration_basename: 'br_localize_3d_sim.lua', use_initial_pose: true, initial_pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, relative_to_trajectory_id: 0}" > "$LOG/start.txt" 2>&1
if grep -q "code=0\|code: 0\|trajectory_id=" "$LOG/start.txt"; then ok "start_trajectory accepted"; else bad "start_trajectory failed: $(tail -2 "$LOG/start.txt")"; fi
sleep 5

# Path on the ground, along the south wall and up the field, about 20 s at 1 m/s
T0=$(tail -1 "$LOG/pose.csv" 2>/dev/null | cut -d, -f1)
timeout 30 ros2 topic pub --once /br/poses nav_msgs/msg/Path "{header: {frame_id: map}, poses: [
{header: {frame_id: map}, pose: {position: {x: 5.15, y: -5.15}, orientation: {z: 0.7071, w: 0.7071}}},
{header: {frame_id: map}, pose: {position: {x: 4.75, y: -4.5}, orientation: {z: 1.0, w: 0.0}}},
{header: {frame_id: map}, pose: {position: {x: -2.5, y: -4.5}, orientation: {z: 1.0, w: 0.0}}}]}" > "$LOG/pub.txt" 2>&1
T0=${T0:-0}
TEND=$(awk -v t="$T0" 'BEGIN{print t + 20.0}')
for i in $(seq 1 120); do
	sleep 1
	T=$(tail -1 "$LOG/pose.csv" 2>/dev/null | cut -d, -f1)
	[ -n "$T" ] && awk -v a="$T" -v b="$TEND" 'BEGIN{exit !(a >= b)}' && break
done

# Last 2 s of the csv: t,tx,ty,tz,tyaw,ex,ey,ez,eyaw,err_xy,err_yaw,truth_tier,est_tier
STATS=$(awk -F, -v e="$TEND" 'NR > 1 && $1 >= e - 2.0 {s += $10; n++; if($10 > m) m = $10} END{if(n > 0) printf "%.4f %.4f %d", s / n, m, n; else print "0 0 0"}' "$LOG/pose.csv")
read -r MEAN MAXE N <<< "$STATS"
MOVED=$(awk -F, 'NR > 1 {d = sqrt(($2 - 5.15)^2 + ($3 + 5.15)^2); if(d > m) m = d} END{printf "%.2f", m}' "$LOG/pose.csv")
echo "pose error over the last 2 s: mean $MEAN m, max $MAXE m, $N samples; the robot moved $MOVED m from the start"
if [ "${N:-0}" -ge 10 ]; then ok "pose samples at 20 s ($N)"; else bad "no pose samples at 20 s"; fi
if awk -v m="$MEAN" -v l="$MAX_ERR" -v n="${N:-0}" 'BEGIN{exit !(n > 0 && m < l)}'; then ok "mean pose error $MEAN m < $MAX_ERR m"; else bad "mean pose error $MEAN m"; fi
# Whole run from the path start: max xy error, max z error, wrong tiers
read -r ALLMAX ZMAX TWRONG <<< "$(awk -F, -v t0="$T0" 'NR > 1 && $1 >= t0 {if($10 > m) m = $10; z = $8 - $4; if(z < 0) z = -z; if(z > zm) zm = z; if($12 >= 0 && $12 != $13) w++} END{printf "%.4f %.4f %d", m, zm, w}' "$LOG/pose.csv")"
echo "from the path start: max xy error $ALLMAX m, max z error $ZMAX m, wrong tier samples $TWRONG"
if awk -v m="$ALLMAX" 'BEGIN{exit !(m < 0.5)}'; then ok "max pose error $ALLMAX m < 0.5 m"; else bad "max pose error $ALLMAX m"; fi
if awk -v m="$ZMAX" 'BEGIN{exit !(m < 0.3)}'; then ok "max z error $ZMAX m < 0.3 m"; else bad "max z error $ZMAX m"; fi
if [ "${TWRONG:-1}" -eq 0 ]; then ok "no wrong tier"; else bad "$TWRONG wrong tier samples"; fi
if awk -v m="$MOVED" 'BEGIN{exit !(m > 3.0)}'; then ok "the robot drove ($MOVED m)"; else bad "the robot did not drive ($MOVED m)"; fi
if grep -q "process has died" "$LOG/launch.log"; then bad "a process died"; fi

stop_all
sleep 1
if kill -0 -- -"$PGID" 2>/dev/null; then bad "stray processes in group $PGID"; else ok "no stray process"; fi
PGID=""

if [ "$FAIL" -eq 0 ]; then echo "RESULT: PASS"; [ -n "$BR_TEST_KEEP" ] || rm -rf "$LOG"; else echo "RESULT: FAIL, see $LOG"; fi
exit $FAIL
