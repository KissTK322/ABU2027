#!/usr/bin/env bash
# Rebuild the BR workspace into /home/ired/br_stack/{build,install,log}. Safe to run again.
# Usage: build_all.sh [--with-cartographer]
set -u

BASE="${BR_BASE:-/home/ired/br_stack}"
WS="$BASE/ws"
WITH_CARTO=0

for a in "$@"; do
	case "$a" in
		--with-cartographer) WITH_CARTO=1 ;;
		-h|--help) sed -n '2,3p' "$0"; exit 0 ;;
		*) echo "Unknown option: $a" >&2; exit 2 ;;
	esac
done

[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy not found in /opt/ros/jazzy" >&2; exit 1; }
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
[ -f "$BASE/carto_ws/env_carto.sh" ] && source "$BASE/carto_ws/env_carto.sh"

# only one build at a time
exec 9>"$BASE/.build_all.lock"
flock -n 9 || { echo "Another build_all.sh is running." >&2; exit 1; }

if [ "$WITH_CARTO" = 1 ]; then
	echo "== Cartographer =="
	"$WS/src/br_stack/br_autonomy/scripts/build_cartographer_jazzy.sh" || { echo "Cartographer build failed" >&2; exit 1; }
	[ -f "$BASE/carto_ws/env_carto.sh" ] && source "$BASE/carto_ws/env_carto.sh"
fi

export MAKEFLAGS=-j2
cd "$BASE" || exit 1
mkdir -p build install log

# sample the used RAM while building
PEAK_FILE="$(mktemp)"
echo 0 >"$PEAK_FILE"
(
	while true; do
		used=$(free -m | awk '/^Mem:/{print $3}')
		[ "$used" -gt "$(cat "$PEAK_FILE")" ] && echo "$used" >"$PEAK_FILE"
		sleep 2
	done
) &
SAMPLER=$!
trap 'kill $SAMPLER 2>/dev/null; rm -f "$PEAK_FILE"' EXIT

T0=$(date +%s)
echo "== colcon build (Release, -j2, one worker), log: $BASE/build_all.txt =="
colcon --log-base "$BASE/log" build \
	--base-paths ws/src/br_stack ws/src/iRob_bot_ros2/irob_msgs ws/src/iRob_bot_ros2/irob_trajectory_maker \
		ws/src/iRob_bot_ros2/irob_maneuv3r ws/src/robotclub_playground2026 \
	--build-base "$BASE/build" --install-base "$BASE/install" \
	--cmake-args -DCMAKE_BUILD_TYPE=Release \
	--parallel-workers 1 2>&1 | tee "$BASE/build_all.txt"
RC=${PIPESTATUS[0]}
T1=$(date +%s)

echo "Time: $(( (T1 - T0) / 60 )) min $(( (T1 - T0) % 60 )) s"
echo "Peak RAM used (system, sampled): $(cat "$PEAK_FILE") MB"
echo "Result: $([ "$RC" = 0 ] && echo OK || echo "FAILED ($RC)")"
exit "$RC"
