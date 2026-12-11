# br_web: robot web app (design)

Phone/tablet/PC web app for the BR, modelled on the user's `Mobile_Robot_RAI_2026/src/ired_web`
(see its `docs/WEB_GUIDE.md`, `README.md`, `config/web.yaml`, `web/*`). Same look, same JSON API shape, same
"modes in a YAML file" idea, but the server is one C++ process and there is no rosbridge / web_video_server /
foxglove dependency.

## W0. Constraints

- C++17, Boost.Beast (Boost 1.83) for HTTP + WebSocket, nlohmann-json 3.11, yaml-cpp, OpenCV 4.6 (`imencode`, ArUco
  later), cv_bridge, rosbag2_cpp. No Python. Front-end: plain HTML/JS/CSS reused from `ired_web/web` (vendor 3D viewer
  `gl3d.min.js` + `OrbitControls.js` copied as-is into `br_web/web/vendor/`; roslib is NOT used).
- Orange Pi 5 Pro budget: the web process must stay under 5 % of one core with one client on the Match page and
  under 1 % idle. It runs at `nice 10` (set by the process itself with `setpriority`, param `nice: 10`), single
  Beast I/O thread + one rclcpp executor thread. All pushes are rate limited and only sent to clients that
  subscribed to that stream; nothing is serialised when no client listens.
- The web STOP is NOT a safety device: it is a convenience that sends `irob_cmd: stop`, latches `/br/freeze: true`
  and publishes zero `cmd_vel` at 10 Hz while latched. The hardware E-STOP stays the real one (same wording as
  ired_web). It is shown in the top bar on every page.
- Security: PIN from `config/web.yaml` on every `/api/*` call (`X-Pin` header, or `?pin=` for `<img>`/WebSocket URLs);
  5 wrong tries per IP = 30 s lock (same as ired_web `check_pin`). Static files need no PIN. Constant-time compare.
  Bind address param (default `0.0.0.0`). Path traversal rejected (canonical path must stay under `web/`).
- Style: docs/style_guide.md (node prefix `web_`, members `pubX`/`subX`, tabs, guards, README).

## W1. Process and files (`src/br_stack/br_web`)

```
br_web/
	CMakeLists.txt package.xml README.md
	config/web.yaml               PIN, port, bags_dir, log_dir, profiles (modes)
	include/br_web/*.hpp
	src/web_main.cpp              main(): parse config, nice, start ROS thread + HTTP server
	src/web_server.cpp            Beast listener, HTTP sessions, WS sessions, static files, router
	src/web_auth.cpp              PIN check + lockout
	src/web_profiles.cpp          start/stop modes (fork/exec in own process group), logs, requires/conflicts
	src/web_health.cpp            /proc/stat CPU, /proc/meminfo, /sys/class/thermal, loadavg, per-process CPU
	src/web_ros.cpp               rclcpp node "br_web": world, planned path, pose (TF), topic rates, drive, match cmds
	src/web_field.cpp             static tier grids from br_core (FieldSpec + Grid::build), sent once per client
	src/web_sim.cpp               br_sim jobs (child processes at nice 19, one at a time)
	src/web_camera.cpp            MJPEG stream (topic or V4L2), only while a client watches
	src/web_replay_main.cpp       executable br_web_replay BAG OUT.json (rosbag2_cpp), run as a child at nice 19
	web/index.html app.js style.css match.js sim.js replay.html replay.js vendor/
	test/test_*.cpp               gtests
	launch/br_web.launch.xml
```

## W2. HTTP API (JSON, PIN required; shape follows ired_web `manager.py`)

| Method + path | Result |
|---|---|
| `GET /api/config` | `{http_port, profiles:[{name,title,description,hidden}], match_mode, team, ...}` (never the PIN) |
| `GET /api/status[?topics=1]` | `{cpu_percent, temp_c, mem_percent, load, web_cpu_percent, profiles:{name:{state,pid,since}}, estop, topics?:{name:hz}}`; topic rates are measured only while `topics=1` is being polled (subscriptions created on demand, dropped 5 s after the last request) |
| `POST /api/profiles/<n>/start`, `/stop` | `{ok}`; start honours `requires`, stops `conflicts` first |
| `GET /api/profiles/<n>/log?lines=N` | `{log}` tail of `log_dir/<n>.log` |
| `POST /api/stop_all` | stops every running profile (SIGINT to the group, SIGTERM after 5 s, SIGKILL after 10 s) |
| `POST /api/estop {active}` | latch/release web STOP |
| `GET /api/preflight` | Ready checklist: `[{id,title,state:ok|warn|bad,detail,hint}]` (STOP released, robot profile running, TF map->base_link fresh, tier from z plausible, `/br/world` alive, start zone distance < 5 cm / 5 deg, cartographer running, temperature, CPU) |
| `GET /api/world` | last WorldState as JSON (also pushed on WS) |
| `GET /api/field` | static grids: `{tiers:[{tier,z,res,ox,oy,nx,ny,cells:"<row-major chars>"}], pois:[{id,x,y,yaw,tier}], spots:[...]}` built once with br_core for the configured team |
| `POST /api/match/start {team,zone,is_retry}` | publishes one `StartCmd` on `/br/start` |
| `POST /api/match/freeze {active}` | publishes `/br/freeze` (latched) |
| `POST /api/world/fact {fact_yaml}` | calls `/br/set_world_fact`; refused by the web too when `match_mode` is true |
| `GET /api/sim/scenarios` | scenario files of `br_sim/scenarios` + strategy list |
| `POST /api/sim/run {scenario,strategy,runs,seed,engine,sweep?}` | queues a job, `{id}`; runs <= 2000, one job at a time |
| `GET /api/sim/jobs`, `GET /api/sim/result/<id>`, `POST /api/sim/stop` | job list/state, summary JSON (+ timeline CSV of run 1 parsed to JSON) |
| `GET /api/replay/list`, `POST /api/replay/convert {name}`, `GET /api/replay/game?bag=` | as ired_web replay (bags in `bags_dir`, cache JSON) |
| `GET /stream.mjpg?pin=` | MJPEG camera (multipart/x-mixed-replace), 640x360, JPEG q60, <= 10 fps |

Errors: `401 {error: bad_pin|locked}`, `400 {error}`, `404`, `409 {error}` (busy / match mode).

## W3. WebSocket `/ws?pin=...` (replaces rosbridge)

Client -> server: `{"op":"sub","streams":["world","pose","path","status"]}`, `{"op":"unsub",...}`,
`{"op":"drive","vx":..,"vy":..,"wz":..}` (deadman: only while the pad is held, the page repeats it every 100 ms),
`{"op":"drive_stop"}`. Server -> client: `{"t":"world",...}` on change, max 5 Hz; `{"t":"pose","x","y","yaw","z","tier"}`
max 10 Hz; `{"t":"path","poses":[[x,y],...]}` on change; `{"t":"status",...}` 1 Hz.
Back-pressure: one outstanding write per session; if a newer message of the same stream arrives while one is
queued, the queued one is replaced (latest wins). Max 4 WS clients.

Drive: `cmd_vel` (`geometry_msgs/Twist`, topic param) with limits from config (`drive.max_v 0.5`, `max_w 1.5`),
zero sent once when the deadman lapses (300 ms without a drive message) and the publisher goes quiet afterwards.
Refused (409) while `match_mode` is true and a match is running, or while web STOP is latched.

## W4. Pages (front-end adapted from ired_web)

- **Ready**: `/api/preflight` checklist, coloured rows with hints; big "Ready" only if all ok.
- **Status**: CPU/temp/memory/load, web process CPU, topic rates (only while open), running profiles.
- **Launch**: one card per profile of `web.yaml` (start/stop/state/log tail), "Stop all".
- **Drive**: two touch pads (move, turn) and keyboard (W/S, A/D, Q/E), deadman as above.
- **Match**: canvas with the three tier grids side by side (cell classes S, T, R, C, #, x, P, . coloured; spot height and
  layer colours from `/br/world`), robot pose on its tier, planned path / waypoints, carried blocks, Transfer Area
  counts, mandate/mustika state, score estimate, match clock, current task and `decision_why`. Buttons: Start (team,
  zone), Retry (zone L1_retry), Freeze/Unfreeze. In test mode (`match_mode: false`) a small form sends
  `set_world_fact`.
- **Simulation**: pick scenario/strategy/engine/runs/seed (or a one-key sweep), run, progress, result table
  (mean, p10, p50, p90, P(mandate), P(mustika), violations) and a histogram + sweep line chart drawn on canvas.
- **Replay**: list bags, convert, open `replay.html?bag=` (3D field from the vendor viewer, robot path coloured by
  tier, world events on a timeline). Feasible because `br_web_replay` is a separate C++ rosbag2_cpp program; if it slips,
  the page shows "deferred".
- **Camera** (cheap): `<img src="/stream.mjpg?pin=">` plus later ArUco boxes. Map/Test pages: not planned.

## W5. Interfaces touched

- `br_interfaces/msg/WorldState.msg`: add `string decision_why` (last planner decision reason, from `Decision::why`
  in br_bt context). br_autonomy fills it. Existing fields unchanged. (design.md D6.1 gets the same line.)
- No other message changes. Topics used: `/br/world`, `/br/planned_path`, `/br/start`, `/br/freeze`, `/br/irob_cmd`,
  `/br/set_world_fact`, TF `map -> base_link`, `cmd_vel`, camera image topic (param).

## W6. Tests

gtests without a browser: auth lockout, path sanitising, profile start/stop/requires/conflicts with `sleep`
commands, health parsers on fixture files, JSON of the field grids (sizes, chars), an in-process HTTP + WS client
(Beast) against a server on an ephemeral port (status 401/200, WS sub/world push rate limit), sim job with a tiny
run count. A shell smoke test (`test/smoke_web.sh`, run by `add_test`) is allowed for curl checks.
CPU check (manual, documented in README): `pidstat -p $(pgrep br_web_server) 5 3` with the Match page open.

## W7. Open points

- Camera hardware/topic of the BR is unknown: config supports `camera.topic` or `camera.device`.
- Bags: what to record is a profile in `web.yaml` (`ros2 bag record` of `/br/*`, `/tf`, `/tf_static`), same as ired_web.
