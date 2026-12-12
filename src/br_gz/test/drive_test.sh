#!/bin/bash
# Headless test of br_drive_gz: the autonomy plays a short
# match, the E12 tracker drives the gz robot, gz server only
# plays the whole 90 s (sim time) match, time_scale
# 2 only speeds up the fake mechanism and TR
# checks: the robot moves and reaches the L1 floor (z of the floor
# >= 0.59) through the ramp (z of the floor between 0.1 and 0.5
# seen on the ramp), a block is created by a PLACE, /br/world
# score > 0, the TR blocks appear, no stray process
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LOG=$(mktemp -d /tmp/br_gz_drive_XXXXXX)
FAIL=0
PGID=""
WORLD=abu_2027
BLH=0.5 # base_link_height of the model, the floor is z - BLH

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

# x y z of the model br, empty when not there yet
br_pose(){
	timeout 5 gz topic -e -t /world/$WORLD/dynamic_pose/info -n 1 2>/dev/null | awk '
		/^pose \{/ {inb=0; blk=1; next}
		blk && /name: "br"/ {inb=1}
		blk && /position \{/ {inpos=1}
		blk && inpos && /x:/ {x=$2}
		blk && inpos && /y:/ {y=$2}
		blk && inpos && /z:/ {z=$2}
		blk && /^  orientation/ {inpos=0; if(inb){print x, y, z; exit}}
	'
}

# Pose stream of the model br, one "x y z" line per message
br_stream(){
	timeout "$1" gz topic -e -t /world/$WORLD/dynamic_pose/info 2>/dev/null | awk '
		/^pose \{/ {inb=0; blk=1; inpos=0; inori=0; x=0; y=0; z=0; qx=0; qy=0; qz=0; qw=0; next}
		blk && /name: "br"/ {inb=1}
		blk && /^  position \{/ {inpos=1}
		blk && inpos && /x:/ {x=$2}
		blk && inpos && /y:/ {y=$2}
		blk && inpos && /z:/ {z=$2}
		blk && /^  orientation \{/ {inpos=0; inori=1}
		blk && inori && /x:/ {qx=$2}
		blk && inori && /y:/ {qy=$2}
		blk && inori && /z:/ {qz=$2}
		blk && inori && /w:/ {qw=$2}
		blk && inori && /^  \}/ {
			inori=0
			if(inb){
				yaw = atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
				printf "%.4f %.4f %.4f %.4f\n", x, y, z, yaw; fflush(); inb=0
			}
		}
	'
}

for i in $(seq 1 120); do
	AVAIL=$(free -m | awk '/^Mem:/{print $7}')
	[ "$AVAIL" -gt 1500 ] && break
	echo "Waiting for RAM, available $AVAIL MB"
	sleep 5
done

echo "Starting br_drive_gz, log in $LOG"
setsid ros2 launch br_gz br_drive_gz.launch.xml gui:=false rviz:=false time_scale:=2.0 t_end:=90.0 start_delay:=12.0 > "$LOG/launch.log" 2>&1 &
PGID=$!
br_stream 200 > "$LOG/trace.txt" &
PID_TRACE=$!

MOVED=0
ZMAX=0
X0=""
Y0=""
PLACED=0
SCORE=0
# Whole match: gz start about 20 s, start_delay 12 s, t_end 90 s
for i in $(seq 1 58); do
	sleep 2
	read -r X Y Z <<< "$(br_pose)"
	if [ -n "$X" ]; then
		[ -z "$X0" ] && X0=$X && Y0=$Y
		D=$(awk -v a="$X0" -v b="$Y0" -v c="$X" -v d="$Y" 'BEGIN{print sqrt((c-a)^2+(d-b)^2)}')
		awk -v d="$D" 'BEGIN{exit !(d > 1.0)}' && MOVED=1
		ZMAX=$(awk -v a="$ZMAX" -v b="$Z" 'BEGIN{print (b > a) ? b : a}')
	fi
	PLACED=$(grep -c "Created placed_" "$LOG/launch.log")
	S=$(timeout 5 ros2 topic echo --once --no-daemon --field score_estimate /br/world br_interfaces/msg/WorldState 2>/dev/null | head -1)
	[ -n "$S" ] && SCORE=$S
	FLOOR=$(awk -v z="$ZMAX" -v h="$BLH" 'BEGIN{print z - h}')
	echo "t=$((i * 2)) s model ($X, $Y, $Z) moved=$MOVED floor_max=$FLOOR placed=$PLACED score=$SCORE"

done
kill "$PID_TRACE" 2>/dev/null
wait "$PID_TRACE" 2>/dev/null

# Was the ramp driven: a sample on the ramp (x 3 .. 4, y -0.8 .. 2.7)
# at a floor height between 0.1 and 0.5, following the ramp line
RAMP=$(awk -v h="$BLH" '{ax = ($1 < 0) ? -$1 : $1; f = $3 - h; if(ax >= 3 && ax <= 4 && $2 >= -0.8 && $2 <= 2.7 && f > 0.1 && f < 0.5){ w = 0.6 * (2.7 - $2) / 3.5; d = f - w; if(d < 0) d = -d; if(d < 0.03) n++ }} END{print n + 0}' "$LOG/trace.txt")

# Side clearance to the ramp rails (inner faces at |x|
# 3.0 and 4.0) of the 0.70 m square robot with its yaw,
# samples with the centre well inside the ramp (y
# -0.4 .. 2.3), positive = free, negative = touching
RAIL=$(awk '{ax = ($1 < 0) ? -$1 : $1; if(ax >= 3 && ax <= 4 && $2 >= -0.4 && $2 <= 2.3){ c = cos($4); s = sin($4); if(c < 0) c = -c; if(s < 0) s = -s; h = 0.35 * (c + s); l = ax - h - 3.0; r = 4.0 - ax - h; m = (l < r) ? l : r; if(n == 0 || m < mn) mn = m; n++ }} END{printf "%.3f %d", mn, n}' "$LOG/trace.txt")
RAIL_MIN=${RAIL% *}
RAIL_N=${RAIL#* }
echo "ramp rail clearance min $RAIL_MIN m over $RAIL_N samples"

if [ "$MOVED" = 1 ]; then ok "model br moved more than 1 m"; else bad "model br did not move"; fi
if awk -v f="$FLOOR" 'BEGIN{exit !(f >= 0.59)}'; then ok "model br reached the L1 floor (z max $ZMAX)"; else bad "model br never reached L1 (z max $ZMAX)"; fi
if [ "$RAMP" -ge 5 ]; then ok "the robot drove up the ramp ($RAMP samples on the ramp line)"; else bad "no drive on the ramp ($RAMP samples)"; fi
if [ "$RAIL_N" -ge 5 ] && awk -v c="$RAIL_MIN" 'BEGIN{exit !(c > 0.0)}'; then ok "ramp rails not touched (min clearance $RAIL_MIN m)"; else bad "ramp rail clearance $RAIL_MIN m over $RAIL_N samples"; fi
if [ "$PLACED" -ge 1 ]; then ok "$PLACED block entities created by PLACE"; else bad "no block created by a PLACE"; fi
if [ "${SCORE:-0}" -gt 0 ]; then ok "score $SCORE"; else bad "score is 0"; fi
if grep -q "Created tr_" "$LOG/launch.log"; then ok "fake TR blocks appear in the Transfer Area"; else bad "no TR block in the Transfer Area"; fi
if grep -q "process has died" "$LOG/launch.log"; then bad "a process died"; fi

stop_all
sleep 1
if kill -0 -- -"$PGID" 2>/dev/null; then bad "stray processes in group $PGID"; else ok "no stray process"; fi
PGID=""

if [ "$FAIL" -eq 0 ]; then echo "RESULT: PASS"; rm -rf "$LOG"; else echo "RESULT: FAIL, see $LOG"; fi
exit $FAIL
