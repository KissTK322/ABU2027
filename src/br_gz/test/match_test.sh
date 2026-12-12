#!/bin/bash
# Headless test of br_match_gz: the autonomy plays
# a short match, gz server only (no GUI, no RViz)
# checks: model br moves and reaches the L1 floor
# height, a block entity is created by a PLACE,
# a carried block entity (carry_0_*) rides on the robot top and moves with it,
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

# "bx by bz cx cy cz" of br and the carried block
# carry_0_*, empty when one of them is not in the message
br_carry(){
	timeout 5 gz topic -e -t /world/$WORLD/dynamic_pose/info -n 1 2>/dev/null | awk '
		/^pose \{/ {n=""; blk=1; next}
		blk && /name:/ {n=$2}
		blk && /position \{/ {inpos=1}
		blk && inpos && /x:/ {x=$2}
		blk && inpos && /y:/ {y=$2}
		blk && inpos && /z:/ {z=$2}
		blk && /^  orientation/ {inpos=0
			if(n == "\"br\"") {bx=x; by=y; bz=z; hb=1}
			if(n ~ /^"carry_0_/) {cx=x; cy=y; cz=z; hc=1}}
		END {if(hb && hc) print bx, by, bz, cx, cy, cz}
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
CARRYN=0 # samples with the carried block on the robot top
CXMIN=1e9
CXMAX=-1e9
CYMIN=1e9
CYMAX=-1e9
for i in $(seq 1 90); do
	sleep 2
	read -r X Y Z <<< "$(br_pose)"
	if [ -n "$X" ]; then
		[ -z "$X0" ] && X0=$X && Y0=$Y
		D=$(awk -v a="$X0" -v b="$Y0" -v c="$X" -v d="$Y" 'BEGIN{print sqrt((c-a)^2+(d-b)^2)}')
		awk -v d="$D" 'BEGIN{exit !(d > 1.0)}' && MOVED=1
		ZMAX=$(awk -v a="$ZMAX" -v b="$Z" 'BEGIN{print (b > a) ? b : a}')
	fi
	read -r BX BY BZ CX CY CZ <<< "$(br_carry)"
	if [ -n "$CX" ]; then
		# 0.2 m beside the centre, 0.1 m above the robot
		# origin (0.42 top - 0.5 + 0.005 + half block 0.175)
		if awk -v a="$BX" -v b="$BY" -v c="$CX" -v d="$CY" -v e="$BZ" -v f="$CZ" 'BEGIN{h = sqrt((a-c)^2 + (b-d)^2); dz = f - e; exit !(h > 0.15 && h < 0.25 && dz > 0.05 && dz < 0.15)}'; then
			CARRYN=$((CARRYN + 1))
			read -r CXMIN CXMAX CYMIN CYMAX <<< "$(awk -v x="$CX" -v y="$CY" -v a="$CXMIN" -v b="$CXMAX" -v c="$CYMIN" -v d="$CYMAX" 'BEGIN{print (x<a)?x:a, (x>b)?x:b, (y<c)?y:c, (y>d)?y:d}')"
		fi
	fi
	PLACED=$(grep -c "Created placed_" "$LOG/launch.log")
	S=$(timeout 5 ros2 topic echo --once --no-daemon --field score_estimate /br/world br_interfaces/msg/WorldState 2>/dev/null | head -1)
	[ -n "$S" ] && SCORE=$S
	FLOOR=$(awk -v z="$ZMAX" -v h="$BLH" 'BEGIN{print z - h}')
	CMOVED=$(awk -v a="$CXMIN" -v b="$CXMAX" -v c="$CYMIN" -v d="$CYMAX" -v n="$CARRYN" 'BEGIN{print (n >= 3 && ((b - a) > 0.3 || (d - c) > 0.3)) ? 1 : 0}')
	echo "t=$((i * 2)) s model ($X, $Y, $Z) moved=$MOVED floor_max=$FLOOR placed=$PLACED score=$SCORE carry_samples=$CARRYN carry_moved=$CMOVED"
	if [ "$MOVED" = 1 ] && [ "$PLACED" -ge 1 ] && [ "${SCORE:-0}" -gt 0 ] && [ "$CMOVED" = 1 ] && awk -v f="$FLOOR" 'BEGIN{exit !(f >= 0.59)}'; then break; fi
done

if [ "$MOVED" = 1 ]; then ok "model br moved more than 1 m"; else bad "model br did not move"; fi
if awk -v f="$FLOOR" 'BEGIN{exit !(f >= 0.59)}'; then ok "model br reached the L1 floor (z max $ZMAX)"; else bad "model br never reached L1 (z max $ZMAX)"; fi
if [ "$CMOVED" = 1 ]; then ok "carried block rides on the robot top and moves with it ($CARRYN samples)"; else bad "no carried block moved with the robot ($CARRYN samples)"; fi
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
