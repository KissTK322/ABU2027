#!/usr/bin/env bash
# BR robot launcher: zenity menu, one terminal per mode, logs and process groups kept in ~/.local/state/br_stack
# Usage: br_launcher.sh [--dry-run] [--mode <key>] [--list]
# Test helpers: BR_LAUNCHER_NONINTERACTIVE=1 (no dialogs, no terminal window, defaults from BR_* variables)
set -u

HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
BASE="${BR_BASE:-/home/ired/br_stack}"
STATE="${BR_STATE:-$HOME/.local/state/br_stack}"
LOGS="$STATE/logs"
RUN="$STATE/run"
SIMOUT="$STATE/sim"
DOCS="$BASE/ws/docs"
STAMP="$(date +%Y%m%d-%H%M%S)"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

# VirtualBox GPU: GTK4 windows (zenity) come up white, draw them with the CPU.
# Same for RViz (Qt OpenGL). Set BR_GPU=1 on a real PC to skip this.
if [ "${BR_GPU:-0}" != "1" ]; then
	export GSK_RENDERER="${GSK_RENDERER:-cairo}"
	export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
fi

DRY=0
MODE=""
NONINT="${BR_LAUNCHER_NONINTERACTIVE:-0}"
LAST_LOG=""

# key|menu text
MODES=(
	"ui|Open the robot app (browser)"
	"demo|Full demo (fake robot)"
	"web|Web page only"
	"sim|Match simulation (br_sim)"
	"gz|Gazebo sim"
	"match|Play match (Gazebo)"
	"drive|Play match (Gazebo, real drive)"
	"carto_gz|Play match (Gazebo + Cartographer)"
	"map_gz|Map the field (Gazebo)"
	"vision|Camera / vision test"
	"carto|Cartographer check"
	"stop|Stop everything"
	"docs|Open docs folder"
	"logs|Open logs folder"
)

# ---------- small helpers ----------

# true when dialogs can be used
have_gui() { [ "$NONINT" != 1 ] && [ "$DRY" != 1 ] && [ -n "${DISPLAY:-}" ] && command -v zenity >/dev/null; }

# error text to stderr and, when possible, a dialog
err() {
	echo "ERROR: $*" >&2
	have_gui && zenity --error --no-markup --width=480 --title="BR Robot" --text="$*" 2>/dev/null
	return 0
}

info() {
	echo "$*"
	have_gui && zenity --info --no-markup --width=480 --title="BR Robot" --text="$*" 2>/dev/null
	return 0
}

# yes/no question, always yes without dialogs
ask() {
	if have_gui; then zenity --question --no-markup --width=480 --title="BR Robot" --text="$1" 2>/dev/null
	else echo "$1 (yes, no dialog)"; fi
}

title_of() {
	local m
	for m in "${MODES[@]}"; do
		if [ "${m%%|*}" = "$1" ]; then echo "${m#*|}"; return; fi
	done
}

free_ram_mb() { awk '/^MemAvailable:/{printf "%d", $2/1024}' /proc/meminfo; }

# http_port from the web settings (installed copy first)
web_port() {
	local f="$BASE/install/br_web/share/br_web/config/web.yaml" p
	[ -f "$f" ] || f="$BASE/ws/src/br_stack/br_web/config/web.yaml"
	p="$(awk -F: '/^http_port:/{sub(/#.*/,"",$2); gsub(/[ \t]/,"",$2); print $2; exit}' "$f" 2>/dev/null)"
	echo "${p:-8080}"
}

port_free() { ! ss -ltn 2>/dev/null | awk -v p=":$1\$" '$4 ~ p {f=1} END{exit !f}'; }

pgid_file() { echo "$RUN/$1.pgid"; }

# pgid of a running group of this launcher, empty if none
live_pgid() {
	local f p
	f="$(pgid_file "$1")"
	[ -f "$f" ] || return 0
	p="$(tr -dc '0-9' <"$f")"
	if [ -n "$p" ] && pgrep -g "$p" -af 2>/dev/null | grep -q "$RUN/$1.run.sh"; then echo "$p"; fi
	return 0
}

# ---------- checks before a start ----------
# preflight <key>, returns 1 after an error. A dry run only prints the problems.
preflight() {
	local key="$1" bad=0 p ram
	say() { if [ "$DRY" = 1 ]; then echo "[preflight] $*"; else err "$*"; fi; bad=1; }

	[ -f "$BASE/install/setup.bash" ] || say "The workspace is not built: $BASE/install/setup.bash is missing. Run $HERE/build_all.sh first."
	if [ -f "$BASE/build_all.txt" ] && ! grep -q 'Summary:' "$BASE/build_all.txt"; then
		say "The build in $BASE/build_all.txt is not finished yet. Wait for it, then start again."
	fi
	[ -f "$BASE/carto_ws/env_carto.sh" ] || say "Cartographer environment missing: $BASE/carto_ws/env_carto.sh (build_all.sh --with-cartographer)."
	[ -f /opt/ros/jazzy/setup.bash ] || say "ROS 2 Jazzy is not installed in /opt/ros/jazzy."

	case "$key" in docs|logs|stop) return $bad ;; esac

	# br_core must come from our install, not from an old copy in another prefix
	if [ -f "$BASE/install/setup.bash" ] && [ -f "$BASE/carto_ws/env_carto.sh" ]; then
		p="$(bash -c "source /opt/ros/jazzy/setup.bash; source '$BASE/carto_ws/env_carto.sh'; source '$BASE/install/setup.bash'; ros2 pkg prefix br_core" 2>/dev/null)"
		if [ "$p" != "$BASE/install/br_core" ] && [ "$p" != "$BASE/install" ]; then
			if [ "$DRY" = 1 ]; then echo "[preflight] WARNING: br_core resolves to '${p:-nothing}', expected $BASE/install"
			else echo "WARNING: br_core resolves to '${p:-nothing}'" >&2
				have_gui && zenity --warning --no-markup --width=480 --title="BR Robot" --text="br_core resolves to '${p:-nothing}', expected $BASE/install. An old copy may be used." 2>/dev/null; fi
		fi
	fi

	if [ -z "${DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then export DISPLAY=:0; fi
	if [ "$NONINT" != 1 ]; then
		[ -n "${DISPLAY:-}" ] || say "No display found (DISPLAY is empty)."
		command -v gnome-terminal >/dev/null || say "gnome-terminal is not installed."
	fi

	p="$(live_pgid "$key")"
	[ -z "$p" ] || say "Mode '$key' is already running (process group $p). Use 'Stop everything' first."

	case "$key" in
		demo|web)
			p="$(web_port)"
			port_free "$p" || say "Port $p (web app) is already in use. Stop the other program or change http_port in br_web/config/web.yaml."
			;;
	esac
	case "$key" in gz|match|drive) ram_need=1500;; carto_gz|map_gz) ram_need=2000;; *) ram_need=0;; esac
	if [ "$ram_need" -gt 0 ]; then
		ram="$(free_ram_mb)"
		if [ "${ram:-0}" -lt "$ram_need" ]; then
			if [ "$DRY" = 1 ]; then echo "[preflight] only $ram MB RAM free, Gazebo wants $ram_need MB"
			else ask "Only $ram MB RAM is free, Gazebo needs about $ram_need MB. Start anyway?" || bad=1; fi
		fi
	fi
	return $bad
}

# ---------- runner: one script per mode, started in its own terminal ----------
PARTS=()    # "name|command", name - means no prefix
NOPAUSE=0

add_part() { PARTS+=("$1|$2"); }

emit_runner() { # key title log
	local key="$1" title="$2" log="$3" part
	cat <<EOT
#!/usr/bin/env bash
# generated by br_launcher.sh for mode: $key
PG="\$(ps -o pgid= -p \$\$ | tr -d ' ')"
echo "\$PG" > "$(pgid_file "$key")"
printf '\\033]0;%s\\007' "$title"
START=\$(date +%s)
LOG="$log"
export ROS_DOMAIN_ID="$ROS_DOMAIN_ID"
export ROS_AUTOMATIC_DISCOVERY_RANGE="$ROS_AUTOMATIC_DISCOVERY_RANGE"
export GSK_RENDERER="${GSK_RENDERER:-}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-}"
source /opt/ros/jazzy/setup.bash
source "$BASE/carto_ws/env_carto.sh"
source "$BASE/install/setup.bash"
trap 'trap - INT TERM HUP; kill -TERM -- -\$PG 2>/dev/null' INT TERM HUP
run_part() { # name command
	if [ "\$1" = - ]; then ( eval "\$2" ) 2>&1 | tee -a "\$LOG"
	else ( eval "\$2" ) 2>&1 | sed -u "s/^/[\$1] /" | tee -a "\$LOG"; fi
}
echo "== $title, log: \$LOG, ROS_DOMAIN_ID=\$ROS_DOMAIN_ID ==" | tee -a "\$LOG"
EOT
	for part in "${PARTS[@]}"; do
		printf 'run_part %q %q &\n' "${part%%|*}" "${part#*|}"
	done
	cat <<EOT
wait
echo "== $title ended ==" | tee -a "\$LOG"
rm -f -- "${RUN:?}/${key:?}.pgid"
touch "${RUN:?}/${key:?}.done"
EOT
	if [ "$NOPAUSE" != 1 ]; then
		cat <<'EOT'
# a window that ended quickly is most likely an error, keep it open
if [ $(( $(date +%s) - START )) -lt 30 ]; then read -r -p "Press Enter to close" _; fi
EOT
	fi
}

# start_mode <key>, uses PARTS and NOPAUSE
start_mode() {
	local key="$1" title log runner p i
	title="$(title_of "$key")"
	log="$LOGS/$key-$STAMP.log"
	runner="$RUN/$key.run.sh"
	if [ "$DRY" = 1 ]; then
		echo "--- $key: $title"
		echo "log:    $log"
		echo "pgid:   $(pgid_file "$key")"
		echo "env:    ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
		echo "source: /opt/ros/jazzy/setup.bash; $BASE/carto_ws/env_carto.sh; $BASE/install/setup.bash"
		for p in "${PARTS[@]}"; do echo "run:    [${p%%|*}] ${p#*|}"; done
		if [ "$NONINT" = 1 ]; then echo "start:  setsid bash $runner (no window)"
		else echo "start:  gnome-terminal --title='$title' -- setsid -w bash $runner"; fi
		return 0
	fi
	mkdir -p "$LOGS" "$RUN"
	rm -f -- "${RUN:?}/${key:?}.done" "${RUN:?}/${key:?}.pgid"
	emit_runner "$key" "$title" "$log" >"$runner"
	chmod +x "$runner"
	if [ "$NONINT" = 1 ]; then
		nohup setsid bash "$runner" >/dev/null 2>&1 &
	else
		gnome-terminal --title="$title" -- setsid -w bash "$runner" || { err "Could not open gnome-terminal."; return 1; }
	fi
	for i in $(seq 1 50); do [ -f "$(pgid_file "$key")" ] && break; sleep 0.2; done
	if [ -f "$(pgid_file "$key")" ]; then echo "started $key, process group $(cat "$(pgid_file "$key")"), log $log"
	else err "$title did not start, see $RUN."; return 1; fi
	LAST_LOG="$log"
}

# wait until the runner of a mode ended (for modes with a result)
wait_done() { # key [max seconds]
	local i max="${2:-3600}"
	for i in $(seq 1 "$max"); do [ -f "$RUN/$1.done" ] && return 0; sleep 1; done
	return 1
}

show_text() { # file title
	if have_gui; then zenity --text-info --width=760 --height=520 --title="$2" --filename="$1" 2>/dev/null
	else echo "-----"; cat "$1"; echo "-----"; fi
}

# ---------- modes ----------

mode_demo() {
	local port rviz="$HERE/rviz/br_demo.rviz"
	port="$(web_port)"
	add_part fake "ros2 launch br_autonomy br_fake.launch.xml"
	add_part web "ros2 launch br_web br_web.launch.xml"
	add_part rviz "sleep 4; QT_QPA_PLATFORM=xcb rviz2 -d $rviz"
	start_mode demo || return 1
	[ "$DRY" = 1 ] || echo "web app: http://localhost:$port"
}

mode_web() {
	local port opener
	port="$(web_port)"
	add_part web "ros2 launch br_web br_web.launch.xml"
	# wait for the port, then open the page (the test mode does not open a browser)
	opener='for i in $(seq 1 90); do c=$(curl -s -o /dev/null -m 2 -w "%{http_code}" http://localhost:'"$port"'/); if [ "$c" != 000 ]; then echo "port '"$port"' answers, HTTP $c"; '
	if [ "${BR_NO_OPEN:-$NONINT}" = 1 ]; then opener+='exit 0; fi; sleep 1; done; echo "no answer on port '"$port"'"'
	else opener+='xdg-open http://localhost:'"$port"'/ >/dev/null 2>&1; exit 0; fi; sleep 1; done; echo "no answer on port '"$port"'"'; fi
	add_part open "$opener"
	start_mode web
}

# Desktop icon: web app in the browser, server starts in the background (no terminal)
mode_ui() {
	local port
	port="$(web_port)"
	if [ "$DRY" != 1 ] && [ "$(curl -s -o /dev/null -m 2 -w '%{http_code}' "http://localhost:$port/")" != 000 ]; then
		xdg-open "http://localhost:$port/" >/dev/null 2>&1 &
		return 0
	fi
	NONINT=1 BR_NO_OPEN="${BR_NO_OPEN:-0}" mode_web
}

mode_sim() {
	local dir="$BASE/install/br_sim/share/br_sim/scenarios" names scen strat runs out json sum
	[ -d "$dir" ] || dir="$BASE/ws/src/br_stack/br_sim/scenarios"
	[ -d "$dir" ] || { err "No scenarios found in $dir."; return 1; }
	names="$(cd "$dir" && ls ./*.yaml | sed 's|^\./||; s|\.yaml$||')"
	scen="${BR_SCENARIO:-tr_follow_no_opp}"
	echo "$names" | grep -qx "$scen" || scen="$(echo "$names" | head -1)"
	strat="${BR_STRATEGY:-lookahead}"
	runs="${BR_RUNS:-2000}"
	if have_gui; then
		out="$(zenity --forms --title="Match simulation" --text="Pick scenario, strategy and number of runs" \
			--add-combo="Scenario" --combo-values="$(echo "$names" | paste -sd'|')" \
			--add-combo="Strategy" --combo-values="lookahead|greedy|script|script+greedy" \
			--add-entry="Runs (default 2000)" 2>/dev/null)" || return 0
		scen="${out%%|*}"; out="${out#*|}"
		strat="${out%%|*}"; runs="${out#*|}"
		[ -n "$runs" ] || runs=2000
	fi
	case "$runs" in ''|*[!0-9]*) err "Runs must be a number, got '$runs'."; return 1 ;; esac
	[ -f "$dir/$scen.yaml" ] || { err "Scenario file not found: $dir/$scen.yaml"; return 1; }
	case "$strat" in lookahead|greedy|script|script+greedy) ;; *) err "Unknown strategy '$strat'."; return 1 ;; esac
	json="$SIMOUT/$scen-$strat-$STAMP.json"
	[ "$DRY" = 1 ] || mkdir -p "$SIMOUT"
	add_part - "nice -n 10 ros2 run br_sim br_sim --scenario $dir/$scen.yaml --strategy $strat --runs $runs --seed 1 --threads 2 --out $json; echo \"exit code: \$?\""
	NOPAUSE=1
	start_mode sim || return 1
	[ "$DRY" = 1 ] && return 0
	if ! wait_done sim "${BR_WAIT_MAX:-3600}"; then err "br_sim did not finish in time, see $LAST_LOG"; return 1; fi
	sum="$STATE/sim-summary.txt"
	{
		echo "Scenario: $scen   Strategy: $strat   Runs: $runs"
		echo
		grep -v '^==' "$LAST_LOG"
		echo
		if [ -f "$json" ]; then echo "JSON result: $json"; else echo "No JSON was written, see the log: $LAST_LOG"; fi
		echo "Log: $LAST_LOG"
		echo
		echo "More: the web app has a Simulation page (start 'Web page only', then open it in the browser) that runs br_sim jobs and shows results."
	} >"$sum"
	show_text "$sum" "br_sim summary"
}

mode_gz() {
	local lidar="${BR_LIDAR:-2d}" gui="${BR_GUI:-false}" rviz="${BR_RVIZ:-false}" out
	if have_gui; then
		out="$(zenity --forms --title="Gazebo sim" --text="Software rendering is on (virtual GPU)" \
			--add-combo="Lidar mode" --combo-values="2d|3d" \
			--add-combo="Gazebo window (gui)" --combo-values="no|yes" \
			--add-combo="RViz" --combo-values="no|yes" 2>/dev/null)" || return 0
		lidar="${out%%|*}"; out="${out#*|}"
		gui="${out%%|*}"; rviz="${out#*|}"
		if [ "$gui" = yes ]; then gui=true; else gui=false; fi
		if [ "$rviz" = yes ]; then rviz=true; else rviz=false; fi
	fi
	case "$lidar" in 2d|3d) ;; *) err "lidar_mode must be 2d or 3d."; return 1 ;; esac
	add_part - "QT_QPA_PLATFORM=xcb $BASE/install/br_gz/lib/br_gz/br_mem_cap.sh ros2 launch br_gz br_gz.launch.xml lidar_mode:=$lidar gui:=$gui rviz:=$rviz"
	start_mode gz
}

mode_match() {
	add_part - "QT_QPA_PLATFORM=xcb $BASE/install/br_gz/lib/br_gz/br_mem_cap.sh ros2 launch br_gz br_match_gz.launch.xml team:=${BR_TEAM:-blue} gui:=${BR_GUI:-true} rviz:=${BR_RVIZ:-false}"
	start_mode match
}

mode_drive() {
	add_part - "QT_QPA_PLATFORM=xcb $BASE/install/br_gz/lib/br_gz/br_mem_cap.sh ros2 launch br_gz br_drive_gz.launch.xml team:=${BR_TEAM:-blue} zone:=${BR_ZONE:-1} gui:=${BR_GUI:-true} rviz:=${BR_RVIZ:-false} lidar_mode:=${BR_LIDAR:-2d} t_end:=${BR_T_END:-180.0}"
	start_mode drive
}

mode_carto_gz() {
	local map="${BR_PBSTREAM:-$HOME/br_stack/maps/abu2027_sim_3d_U2.pbstream}"
	if [ ! -s "$map" ]; then
		err "No sim map at $map. Run 'Map the field (Gazebo)' first."
		return 1
	fi
	add_part - "QT_QPA_PLATFORM=xcb $BASE/install/br_gz/lib/br_gz/br_mem_cap.sh ros2 launch br_gz br_drive_gz.launch.xml team:=${BR_TEAM:-blue} zone:=${BR_ZONE:-1} gui:=${BR_GUI:-true} rviz:=${BR_RVIZ:-false} lidar_mode:=3d pose_source:=cartographer pose_check:=true pbstream:=$map t_end:=${BR_T_END:-180.0}"
	start_mode carto_gz
}

mode_map_gz() {
	add_part - "QT_QPA_PLATFORM=xcb $BASE/install/br_gz/lib/br_gz/br_mem_cap.sh ros2 launch br_gz br_map_gz.launch.xml gui:=${BR_GUI:-false} rviz:=${BR_RVIZ:-false} pbstream:=${BR_PBSTREAM:-$HOME/br_stack/maps/abu2027_sim_3d_U2.pbstream}"
	start_mode map_gz
}

mode_vision() {
	local synth="" f
	for f in "$BASE/install/br_vision/lib/br_vision/synthetic_image_pub" "$BASE/build/br_vision/synthetic_image_pub"; do
		if [ -x "$f" ]; then synth="$f"; break; fi
	done
	if [ -z "$synth" ]; then
		if [ "$DRY" = 1 ]; then
			synth="$BASE/build/br_vision/synthetic_image_pub"
			echo "[preflight] synthetic_image_pub not found yet, using the expected path"
		else
			err "The synthetic image publisher (br_vision test tool synthetic_image_pub) is not built.
Needed: build br_vision with tests (BUILD_TESTING on), or a real camera that publishes /image_raw and /camera_info, then run: ros2 launch br_vision br_vision.launch.xml"
			return 1
		fi
	fi
	add_part vision "ros2 launch br_vision br_vision.launch.xml"
	add_part synth "$synth"
	add_part check "sleep 5; ros2 topic hz /br/vision/sky_tops"
	start_mode vision
}

mode_carto() {
	local lua="$BASE/ws/src/br_stack/br_autonomy/lua" sum
	[ -f "$lua/br_localize_3d.lua" ] || { err "Missing $lua/br_localize_3d.lua"; return 1; }
	add_part - "timeout -s INT 12 ros2 run cartographer_ros cartographer_node -- -configuration_directory $lua -configuration_basename br_localize_3d.lua -start_trajectory_with_default_topics=false; echo \"exit code: \$?\""
	NOPAUSE=1
	start_mode carto || return 1
	[ "$DRY" = 1 ] && return 0
	wait_done carto 120 || { err "The check did not finish in 120 s, see $LAST_LOG"; return 1; }
	sum="$STATE/carto-summary.txt"
	{ echo "Cartographer config check, last lines of $LAST_LOG"; echo; tail -n 40 "$LAST_LOG"; } >"$sum"
	show_text "$sum" "Cartographer check"
}

# stop only the groups recorded by this launcher
mode_stop() {
	local f key p i n list="" keys=() pids=()
	if [ -d "$RUN" ]; then
		for f in "$RUN"/*.pgid; do
			[ -e "$f" ] || continue
			key="$(basename "$f" .pgid)"
			p="$(live_pgid "$key")"
			if [ -n "$p" ]; then
				keys+=("$key"); pids+=("$p"); list+="$key (process group $p)"$'\n'
			elif [ "$DRY" != 1 ]; then
				rm -f -- "${RUN:?}/${key:?}.pgid"    # stale record
			fi
		done
	fi
	if [ ${#keys[@]} -eq 0 ]; then info "Nothing of this launcher is running."; return 0; fi
	if [ "$DRY" = 1 ]; then
		for i in "${!keys[@]}"; do echo "stop: ${keys[$i]}: kill -INT, then -TERM, then -KILL on group -${pids[$i]}"; done
		return 0
	fi
	ask "Stop these modes?"$'\n\n'"$list" || return 0
	for i in "${!keys[@]}"; do
		p="${pids[$i]}"
		kill -INT -- "-$p" 2>/dev/null
		for n in $(seq 1 100); do pgrep -g "$p" >/dev/null || break; sleep 0.1; done
		if pgrep -g "$p" >/dev/null; then kill -TERM -- "-$p" 2>/dev/null; sleep 3; fi
		if pgrep -g "$p" >/dev/null; then kill -KILL -- "-$p" 2>/dev/null; sleep 1; fi
		if pgrep -g "$p" >/dev/null; then echo "group $p is still alive"
		else echo "stopped ${keys[$i]} (group $p)"; rm -f -- "${RUN:?}/${keys[$i]:?}.pgid"; fi
	done
	info "Stopped:"$'\n'"$list"
}

mode_docs() {
	if [ "$DRY" = 1 ]; then echo "run: xdg-open $DOCS"; else xdg-open "$DOCS" >/dev/null 2>&1 & fi
}

mode_logs() {
	if [ "$DRY" = 1 ]; then echo "run: xdg-open $LOGS"; else mkdir -p "$LOGS"; xdg-open "$LOGS" >/dev/null 2>&1 & fi
}

# ---------- main ----------

while [ $# -gt 0 ]; do
	case "$1" in
		--dry-run) DRY=1 ;;
		--mode) shift; MODE="${1:-}" ;;
		--list) for m in "${MODES[@]}"; do printf '%s\t%s\n' "${m%%|*}" "${m#*|}"; done; exit 0 ;;
		-h|--help) sed -n '2,4p' "$0"; exit 0 ;;
		*) echo "Unknown option: $1" >&2; exit 2 ;;
	esac
	shift
done

if [ -z "${DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then export DISPLAY=:0; fi

if [ -z "$MODE" ]; then
	if [ "$NONINT" = 1 ] || [ "$DRY" = 1 ]; then echo "Give --mode <key> (see --list)." >&2; exit 2; fi
	[ -n "${DISPLAY:-}" ] || { echo "No DISPLAY, cannot show the menu." >&2; exit 1; }
	args=()
	for m in "${MODES[@]}"; do args+=("${m%%|*}" "${m#*|}"); done
	MODE="$(zenity --list --title="BR Robot" --text="What do you want to start?" --width=460 --height=420 \
		--column=Key --column=Mode --hide-column=1 --print-column=1 "${args[@]}" 2>/dev/null)" || exit 0
fi

[ -n "$(title_of "$MODE")" ] || { echo "Unknown mode '$MODE', see --list." >&2; exit 2; }
preflight "$MODE" || { [ "$DRY" = 1 ] || exit 1; }
"mode_$MODE"
