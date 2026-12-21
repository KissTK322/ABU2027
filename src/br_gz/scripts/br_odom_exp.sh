#!/bin/bash
# One run of the odometry experiment: full route localization check (localization_howto.md 6.7,
# map U2, 1.0 m/s, drive_model mecanum_a, br_loc_route.sh) for one odom_source, one Lua and a run index.
# The pose_check csv goes to ~/br_stack/results/odom_exp/<odom>_<lua>_r<k>.csv
# usage: br_odom_exp.sh <odom_source> <lua> <run>
#   odom_source none | mecanum | deadwheel | fused | truth_wheel (the old gz truth based /odom_wheel)
#   lua         ours | senior (br_localize_3d_senior_sim.lua, made from the seniors' mapping Lua)
#   run         run number k
# env: LOC_ROUTE full (default) | ground | short (about 8 m, wiring check), ODOM_EXP_OUT (output dir),
#      ODOM_EXP_ARGS (more br_drive_gz launch arguments), BR_MAP (pbstream), RUN_TIMEOUT (s, default 1200)
# The sim and cartographer_node run under br_mem_cap.sh (2800M) in their own process group, one gz run at a time
ODOM=${1:-}
LUA=${2:-}
RUN=${3:-}
case "$ODOM" in none|mecanum|deadwheel|fused|truth_wheel) ;; *) echo "usage: br_odom_exp.sh none|mecanum|deadwheel|fused|truth_wheel ours|senior run" >&2; exit 2;; esac
case "$LUA" in ours|senior) ;; *) echo "usage: br_odom_exp.sh none|mecanum|deadwheel|fused|truth_wheel ours|senior run" >&2; exit 2;; esac
[[ "$RUN" =~ ^[0-9]+$ ]] || { echo "usage: br_odom_exp.sh none|mecanum|deadwheel|fused|truth_wheel ours|senior run" >&2; exit 2; }

if ! command -v ros2 > /dev/null 2>&1; then
	source /opt/ros/jazzy/setup.bash
	[ -f "$HOME/br_stack/carto_ws/env_carto.sh" ] && source "$HOME/br_stack/carto_ws/env_carto.sh"
	source "$HOME/br_stack/install/setup.bash"
fi

OUT=${ODOM_EXP_OUT:-$HOME/br_stack/results/odom_exp}
MAP=${BR_MAP:-$HOME/br_stack/maps/abu2027_sim_3d_U2.pbstream}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((90 + $$ % 10))}
export GZ_PARTITION=${GZ_PARTITION:-br_odom_exp_$$}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LOC_ROUTE=${LOC_ROUTE:-full}
LOG=$(mktemp -d /tmp/br_odom_exp_XXXXXX)
NAME=${ODOM}_${LUA}_r${RUN}
PGID=""

say(){ echo "[br_odom_exp] $*"; }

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

[ -s "$MAP" ] || { say "no map at $MAP"; exit 77; }

# Same name rule as loc_lua in br_drive_gz.launch.xml (observe mode)
if [ "$LUA" = senior ]; then
	LOC_LUA=br_localize_3d_senior_sim_obs
	[ "$ODOM" != none ] && LOC_LUA=${LOC_LUA}_odom
else
	LOC_LUA=br_localize_3d_sim_obs
	[ "$ODOM" = none ] && LOC_LUA=${LOC_LUA}_noodom
fi
export LOC_LUA=$LOC_LUA.lua

for i in $(seq 1 120); do
	AVAIL=$(free -m | awk '/^Mem:/{print $7}')
	[ "$AVAIL" -gt 2000 ] && break
	say "waiting for RAM, available $AVAIL MB"
	sleep 5
done

mkdir -p "$OUT/logs"
say "$NAME: odom_source $ODOM, lua $LUA ($LOC_LUA), route $LOC_ROUTE, domain $ROS_DOMAIN_ID, partition $GZ_PARTITION, log $LOG"
setsid "$(ros2 pkg prefix br_gz)/lib/br_gz/br_mem_cap.sh" 2800M ros2 launch br_gz br_drive_gz.launch.xml gui:=false rviz:=false autonomy:=false lidar_mode:=3d pose_source:=observe odom_source:="$ODOM" lua:="$LUA" pbstream:="$MAP" pose_check:=true pose_check_csv:="$LOG/pose.csv" $ODOM_EXP_ARGS > "$LOG/launch.log" 2>&1 &
PGID=$!

timeout "${RUN_TIMEOUT:-1200}" "$(ros2 pkg prefix br_gz)/lib/br_gz/br_loc_route.sh" 2>&1 | tee "$LOG/route.log" | sed 's/^/\t/'
RC=${PIPESTATUS[0]}

stop_all
PGID=""
if grep -q LOC_ROUTE_DONE "$LOG/route.log" && [ -s "$LOG/pose.csv" ]; then
	cp "$LOG/pose.csv" "$OUT/$NAME.csv"
	cp "$LOG/launch.log" "$OUT/logs/$NAME.launch.log"
	cp "$LOG/route.log" "$OUT/logs/$NAME.route.log"
	say "saved $OUT/$NAME.csv ($(($(wc -l < "$OUT/$NAME.csv") - 1)) samples)"
	rm -rf "$LOG"
else
	say "FAILED (route exit $RC), logs kept in $LOG"
	exit 1
fi
