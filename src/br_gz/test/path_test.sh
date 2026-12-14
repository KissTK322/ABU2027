#!/bin/bash
# Headless test of br_drive_gz without the autonomy: the
# E12 tracker follows paths made by br_traj, gz server only
# path B: on L1 (the robot is put there with set_pose), a loop around L2
# path A: on the ground, from the start zone to the ramp and up to the Transfer Area
# prints the max and mean distance of the gz robot pose to the
# polyline of the cell centres, checks that the tracker says done
# usage: path_test.sh [max_err]   (default 0.10 m)
MAX_ERR=${1:-0.10}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-76}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LOG=$(mktemp -d /tmp/br_gz_path_XXXXXX)
FAIL=0
PGID=""
WORLD=abu_2027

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

# x y z yaw (deg) of the model br
br_pose(){
	timeout 5 gz topic -e -t /world/$WORLD/dynamic_pose/info -n 1 2>/dev/null | awk '
		/^pose \{/ {inb=0; blk=1; next}
		blk && /name: "br"/ {inb=1}
		blk && /position \{/ {inpos=1; inor=0}
		blk && /orientation \{/ {inor=1; inpos=0}
		blk && inpos && /x:/ {x=$2}
		blk && inpos && /y:/ {y=$2}
		blk && inpos && /z:/ {z=$2}
		blk && inor && /z:/ {qz=$2}
		blk && inor && /w:/ {qw=$2; if(inb){printf "%.4f %.4f %.4f %.1f\n", x, y, z, 2*atan2(qz, qw)*57.29578; exit}}
	'
}

# Pose stream of the model br, one "x y" line per message
br_stream(){
	timeout "$1" gz topic -e -t /world/$WORLD/dynamic_pose/info 2>/dev/null | awk '
		/^pose \{/ {inb=0; blk=1; next}
		blk && /name: "br"/ {inb=1}
		blk && /position \{/ {inpos=1; inor=0}
		blk && /orientation \{/ {inor=1; inpos=0; if(inb){printf "%.4f %.4f\n", x, y; fflush(); inb=0}}
		blk && inpos && /x:/ {x=$2}
		blk && inpos && /y:/ {y=$2}
	'
}

# set_pose of the model br: x y z yaw(rad)
br_set_pose(){
	local qz qw
	qz=$(awk -v a="$4" 'BEGIN{printf "%.8f", sin(a / 2)}')
	qw=$(awk -v a="$4" 'BEGIN{printf "%.8f", cos(a / 2)}')
	gz service -s /world/$WORLD/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
		--req "name: \"br\" position {x: $1 y: $2 z: $3} orientation {z: $qz w: $qw}" > /dev/null 2>&1
}

# "x y yaw x y yaw ..." in a nav_msgs/Path as YAML
path_yaml(){
	echo "$@" | awk '{
		printf "{header: {frame_id: map}, poses: ["
		for(i = 1; i + 2 <= NF; i += 3){
			printf "%s{header: {frame_id: map}, pose: {position: {x: %.4f, y: %.4f, z: 0.0}, orientation: {z: %.6f, w: %.6f}}}", (i > 1 ? ", " : ""), $i, $(i+1), sin($(i+2) / 2), cos($(i+2) / 2)
		}
		printf "]}"
	}'
}

# Follow one path: name, "x y yaw ..." list, max seconds. Sets MAXD, MEAND, DONE
follow(){
	local name=$1 list=$2 tmax=$3 reached0
	reached0=$(grep -c "Goal reached" "$LOG/launch.log")
	local yaml
	yaml=$(path_yaml "$list")
	: > "$LOG/stat_$name.txt"
	: > "$LOG/trace_$name.txt"
	timeout $((tmax + 10)) ros2 topic echo --no-daemon /br/irob_stat > "$LOG/stat_$name.txt" 2>&1 &
	PID_STAT=$!
	br_stream $((tmax + 5)) > "$LOG/trace_$name.txt" &
	PID_TRACE=$!
	sleep 3
	timeout 30 ros2 topic pub --once /br/poses nav_msgs/msg/Path "$yaml" > "$LOG/pub_$name.txt" 2>&1
	DONE=0
	for i in $(seq 1 "$tmax"); do
		sleep 1
		if [ "$(grep -c "Goal reached" "$LOG/launch.log")" -gt "$reached0" ]; then DONE=1; break; fi
	done
	sleep 1
	kill "$PID_STAT" "$PID_TRACE" 2>/dev/null
	wait "$PID_STAT" "$PID_TRACE" 2>/dev/null
	# distance of each sample to the polyline, from the first motion to the end
	echo "$list" | awk -v tf="$LOG/trace_$name.txt" '
		{
			n = 0
			for(i = 1; i + 2 <= NF; i += 3){ px[n] = $i; py[n] = $(i+1); n++ }
			moved = 0; cnt = 0; mx = 0; sum = 0
			while((getline line < tf) > 0){
				split(line, a, " ")
				x = a[1]; y = a[2]
				if(!moved && sqrt((x - px[0])^2 + (y - py[0])^2) > 0.05) moved = 1
				if(!moved) continue
				best = 1e9
				for(k = 0; k + 1 < n; k++){
					dx = px[k+1] - px[k]; dy = py[k+1] - py[k]
					l2 = dx * dx + dy * dy
					t = (l2 > 0) ? ((x - px[k]) * dx + (y - py[k]) * dy) / l2 : 0
					if(t < 0) t = 0
					if(t > 1) t = 1
					d = sqrt((x - px[k] - t * dx)^2 + (y - py[k] - t * dy)^2)
					if(d < best) best = d
				}
				if(best > mx) mx = best
				sum += best; cnt++
			}
			printf "%.4f %.4f %d\n", mx, (cnt > 0 ? sum / cnt : 0), cnt
		}' > "$LOG/stats_$name.txt"
	read -r MAXD MEAND NS < "$LOG/stats_$name.txt"
}

for i in $(seq 1 120); do
	AVAIL=$(free -m | awk '/^Mem:/{print $7}')
	[ "$AVAIL" -gt 1500 ] && break
	echo "Waiting for RAM, available $AVAIL MB"
	sleep 5
done

echo "Starting br_drive_gz (no autonomy), log in $LOG"
setsid ros2 launch br_gz br_drive_gz.launch.xml gui:=false autonomy:=false ${TRACKER_PARAMS:+tracker_params:=$TRACKER_PARAMS} ${DRIVE_MODEL:+drive_model:=$DRIVE_MODEL} > "$LOG/launch.log" 2>&1 &
PGID=$!

# The robot is spawned a few seconds after the world is up
READY=0
for i in $(seq 1 60); do
	sleep 2
	P=$(br_pose)
	if [ -n "$P" ]; then READY=1; break; fi
done
if [ "$READY" = 1 ]; then ok "robot is in the gz world ($P)"; else bad "robot did not appear"; exit 1; fi
sleep 8

# Path B on L1: loop around the L2 block, start
# with set_pose on the L1 floor (z = 0.6 + 0.5)
br_set_pose 2.0 2.0 1.1 0.0
sleep 3
read -r X Y Z YAW <<< "$(br_pose)"
if awk -v z="$Z" 'BEGIN{exit !(z > 1.09 && z < 1.11)}'; then ok "robot stays on the L1 floor after set_pose (z $Z)"; else bad "robot z $Z after set_pose on L1"; fi
follow B "2.0 2.0 -1.5708 2.0 -2.0 3.1416 -2.0 -2.0 1.5708 -2.0 2.0 0.0 2.0 2.0 0.0" 80
echo "path B (L1 loop): max $MAXD m, mean $MEAND m, $NS samples, tracker done=$DONE"
if [ "$DONE" = 1 ]; then ok "path B: tracker reports done"; else bad "path B: no done from the tracker"; fi
if [ "${NS:-0}" -gt 50 ] && awk -v m="$MAXD" -v l="$MAX_ERR" 'BEGIN{exit !(m < l)}'; then ok "path B: max distance $MAXD < $MAX_ERR m"; else bad "path B: max distance $MAXD >= $MAX_ERR m"; fi

# Path A on the ground, back to the start zone by set_pose, then to the ramp and up
br_set_pose 5.15 -5.15 0.5 1.5708
sleep 3
read -r X Y Z YAW <<< "$(br_pose)"
if awk -v z="$Z" 'BEGIN{exit !(z > 0.49 && z < 0.51)}'; then ok "robot stays on the ground after set_pose (z $Z)"; else bad "robot z $Z after set_pose on the ground"; fi
follow A "5.15 -5.15 1.5708 4.9 -4.9 1.5708 4.9 3.2 1.5708 3.5 3.2 -1.5708 3.5 -1.1 -1.5708" 90
echo "path A (ground, ramp): max $MAXD m, mean $MEAND m, $NS samples, tracker done=$DONE"
if [ "$DONE" = 1 ]; then ok "path A: tracker reports done"; else bad "path A: no done from the tracker"; fi
if [ "${NS:-0}" -gt 50 ] && awk -v m="$MAXD" -v l="$MAX_ERR" 'BEGIN{exit !(m < l)}'; then ok "path A: max distance $MAXD < $MAX_ERR m"; else bad "path A: max distance $MAXD >= $MAX_ERR m"; fi
read -r X Y Z YAW <<< "$(br_pose)"
if awk -v z="$Z" 'BEGIN{exit !(z >= 1.09)}'; then ok "robot is on the L1 floor at the end of the ramp (z $Z)"; else bad "robot z $Z at the end of the ramp"; fi

if grep -q "process has died" "$LOG/launch.log"; then bad "a process died"; fi

stop_all
sleep 1
if kill -0 -- -"$PGID" 2>/dev/null; then bad "stray processes in group $PGID"; else ok "no stray process"; fi
PGID=""

if [ "$FAIL" -eq 0 ]; then echo "RESULT: PASS"; rm -rf "$LOG"; else echo "RESULT: FAIL, see $LOG"; fi
exit $FAIL
