#!/bin/bash
# Headless smoke test of br_gz: gz server + robot +
# bridge, drive 2 s, check odom, lidar, imu, image
# usage: smoke_test.sh 2d|3d
MODE=${1:-2d}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-55}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LOG=$(mktemp -d /tmp/br_gz_smoke_${MODE}_XXXXXX)
HERE=$(cd "$(dirname "$0")" && pwd)
FAIL=0
PGID=""

ok(){ echo "PASS: $*"; }
bad(){ echo "FAIL: $*"; FAIL=1; }

# Stop everything we started, by process group only
stop_all(){
	if [ -n "$PGID" ]; then
		kill -INT -- -"$PGID" 2>/dev/null
		for i in $(seq 1 20); do
			kill -0 -- -"$PGID" 2>/dev/null || break
			sleep 0.5
		done
		kill -TERM -- -"$PGID" 2>/dev/null
		sleep 1
		kill -KILL -- -"$PGID" 2>/dev/null
	fi
}
trap stop_all EXIT
# Keep the log folder only when something failed
clean_log(){ [ "$FAIL" -eq 0 ] && rm -rf "$LOG"; }

# Wait for one message of a type on a topic, returns 0 if it came
wait_topic(){
	timeout "${3:-60}" ros2 topic echo --once --no-daemon "$1" "$2" > "$LOG/echo_$(echo "$1" | tr '/' '_').txt" 2>&1
}

# x y of the odom message
odom_xy(){
	timeout 20 ros2 topic echo --once --no-daemon --field pose.pose.position /odom nav_msgs/msg/Odometry 2>/dev/null | awk '/^x:/{x=$2} /^y:/{y=$2} END{print x, y}'
}

# The spawn numbers in the launch file must be the ones in config/spawn.yaml
SRC_LAUNCH=$HERE/../launch/br_gz.launch.xml
SRC_SPAWN=$HERE/../config/spawn.yaml
if [ -f "$SRC_LAUNCH" ] && [ -f "$SRC_SPAWN" ]; then
	if grep -q "4.35" "$SRC_LAUNCH" && grep -q "5.15" "$SRC_LAUNCH" && grep -q "x: 4.35" "$SRC_SPAWN" && grep -q "x: 5.15" "$SRC_SPAWN"; then
		ok "spawn numbers of launch and spawn.yaml match"
	else
		bad "spawn numbers of launch and spawn.yaml differ"
	fi
fi

# footprint_width of the launch default =
# grid_params.yaml of br_core (if br_core is around)
CORE=$(ros2 pkg prefix --share br_core 2>/dev/null)
[ -z "$CORE" ] && [ -f "$HERE/../../br_core/config/grid_params.yaml" ] && CORE=$HERE/../../br_core
if [ -n "$CORE" ] && [ -f "$CORE/config/grid_params.yaml" ]; then
	GP=$(awk '/footprint_width:/{print $2; exit}' "$CORE/config/grid_params.yaml")
	LP=$(grep -o 'name="footprint_width" default="[0-9.]*"' "$SRC_LAUNCH" | grep -o '[0-9.]*"$' | tr -d '"')
	if [ "$GP" = "$LP" ]; then ok "footprint_width $GP matches grid_params.yaml"; else bad "footprint_width launch $LP, grid_params $GP"; fi
fi

# RAM check, another build may be running
for i in $(seq 1 120); do
	AVAIL=$(free -m | awk '/^Mem:/{print $7}')
	[ "$AVAIL" -gt 2000 ] && break
	echo "Waiting for RAM, available $AVAIL MB"
	sleep 5
done

echo "Starting br_gz mode $MODE, log in $LOG"
setsid ros2 launch br_gz br_gz.launch.xml lidar_mode:="$MODE" gui:=false rviz:=false > "$LOG/launch.log" 2>&1 &
PGID=$!

# 1. clock and odom
if wait_topic /clock rosgraph_msgs/msg/Clock 90; then ok "/clock arrives"; else bad "/clock missing"; fi
if wait_topic /odom nav_msgs/msg/Odometry 60; then ok "/odom arrives"; else bad "/odom missing (spawn failed?)"; fi
if wait_topic /imu sensor_msgs/msg/Imu 30; then ok "/imu arrives"; else bad "/imu missing"; fi

# 2. drive, wait for the bridge to subscribe, then 2 s forward in x of the body
read -r X0 Y0 <<< "$(odom_xy)"
timeout 20 ros2 topic pub -w 1 --max-wait-time-secs 10 -t 40 -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" > "$LOG/pub.log" 2>&1
sleep 0.5
read -r X1 Y1 <<< "$(odom_xy)"
D=$(awk -v a="$X0" -v b="$Y0" -v c="$X1" -v d="$Y1" 'BEGIN{print sqrt((c-a)^2+(d-b)^2)}')
echo "odom before ($X0, $Y0) after ($X1, $Y1) moved $D m"
if awk -v d="$D" 'BEGIN{exit !(d > 0.3)}'; then ok "robot moved $D m"; else bad "robot moved only $D m"; fi

# 3. sensors
if [ "$MODE" = "2d" ]; then
	if wait_topic /scan sensor_msgs/msg/LaserScan 60; then ok "/scan arrives"; else bad "/scan missing"; fi
else
	if wait_topic /cloud sensor_msgs/msg/PointCloud2 60; then ok "/cloud arrives"; else bad "/cloud missing"; fi
fi
if wait_topic /image_raw sensor_msgs/msg/Image 60; then ok "/image_raw arrives"; else bad "/image_raw missing"; fi
if wait_topic /camera_info sensor_msgs/msg/CameraInfo 30; then ok "/camera_info arrives"; else bad "/camera_info missing"; fi

# 4. the sensors must see the field, not black pixels or all min range
PIX=$(timeout 30 ros2 topic echo --once --no-daemon --field data /image_raw sensor_msgs/msg/Image 2>/dev/null | tr -d "a-zA-Z'(),[]" | tr ' ' '\n' | awk 'NF{n++; s+=$1} END{if(n) print int(s/n); else print 0}')
if [ "${PIX:-0}" -gt 5 ]; then ok "image mean pixel $PIX"; else bad "image is black (mean $PIX), check the render driver"; fi
if [ "$MODE" = "2d" ]; then
	HITS=$(timeout 30 ros2 topic echo --once --no-daemon --field ranges /scan sensor_msgs/msg/LaserScan 2>/dev/null | tr -d "a-z'(),[]" | tr ' ' '\n' | awk 'NF && $1 != "inf" && $1 > 0.11 {n++} END{print n+0}')
	if [ "$HITS" -gt 5 ]; then ok "scan has $HITS hits"; else bad "scan has $HITS hits"; fi
fi

if [ "$FAIL" -eq 0 ]; then echo "RESULT: PASS ($MODE)"; else echo "RESULT: FAIL ($MODE), see $LOG"; fi
clean_log
exit $FAIL
