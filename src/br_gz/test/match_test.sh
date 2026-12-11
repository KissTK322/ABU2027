#!/bin/bash
# Headless test of br_match_gz: the autonomy plays a short match, gz server only (no GUI, no RViz)
# checks: model br moves and reaches the L1 floor height, a block entity is created by a PLACE,
# /br/world score > 0, no stray process (stopped by process group)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-56}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LOG=$(mktemp -d /tmp/br_gz_match_XXXXXX)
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
		/^pose \{/ {inb=0; x=0; y=0; z=0; blk=1; next}
		blk && /name: "br"/ {inb=1}
		blk && /position \{/ {inpos=1}
		blk && inpos && /x:/ {x=$2}
		blk && inpos && /y:/ {y=$2}
		blk && inpos && /z:/ {z=$2}
		blk && /^  orientation/ {inpos=0; if(inb){print x, y, z; exit}}
	'
}

for i in $(seq 1 120); do
	AVAIL=$(free -m | awk '/^Mem:/{print $7}')
	[ "$AVAIL" -gt 1500 ] && break
	echo "Waiting for RAM, available $AVAIL MB"
	sleep 5
done

echo "Starting br_match_gz, log in $LOG"
setsid ros2 launch br_gz br_match_gz.launch.xml gui:=false rviz:=false time_scale:=2.0 t_end:=60.0 start_delay:=12.0 > "$LOG/launch.log" 2>&1 &
PGID=$!

MOVED=0
ZMAX=0
X0=""
Y0=""
PLACED=0
SCORE=0
for i in $(seq 1 90); do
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
	if [ "$MOVED" = 1 ] && [ "$PLACED" -ge 1 ] && [ "${SCORE:-0}" -gt 0 ] && awk -v f="$FLOOR" 'BEGIN{exit !(f >= 0.59)}'; then break; fi
done

if [ "$MOVED" = 1 ]; then ok "model br moved more than 1 m"; else bad "model br did not move"; fi
if awk -v f="$FLOOR" 'BEGIN{exit !(f >= 0.59)}'; then ok "model br reached the L1 floor (z max $ZMAX)"; else bad "model br never reached L1 (z max $ZMAX)"; fi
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
