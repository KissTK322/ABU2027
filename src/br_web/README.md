# br_web

Phone / tablet / PC web app for the Builder Robot (BR). One C++ process (`br_web_server`) serves the pages, a small
JSON API and a WebSocket on one port; there is no rosbridge. Modelled on `ired_web` of the iRED robot. This is the
pages Ready, Status, Launch, Drive, Match and Simulation, PIN, start/stop of launch profiles, Pi health and the web STOP.
Replay shows a recorded match in 3D.

Open it on any device on the same Wi-Fi: `http://<robot ip>:8080`.

Build :
```
colcon build --packages-up-to br_web
```
Needs Boost (Beast, header only), nlohmann-json and yaml-cpp from apt, plus `irob_msgs` from this workspace.

Run :
```
ros2 launch br_web br_web.launch.xml
ros2 launch br_web br_web.launch.xml br_web_config:=/path/to/web.yaml
ros2 run br_web br_web_server --config /path/to/web.yaml
```
Edit `config/web.yaml` (PIN, port, profiles) and restart the server; with `--symlink-install` no rebuild is needed.

## Pages

- **Ready** : checklist (web STOP released, profiles marked `required_for_ready` running, temperature, CPU).
- **Status** : CPU, temperature, memory, load, CPU of the web server itself, running modes.
- **Launch** : one card per profile of `web.yaml` with Start / Stop / Log, and Stop all.  A Gazebo environment card (Field only / Diamond Hall (ceiling 7 m, map not usable yet) / Diamond Hall (no ceiling) and, for the halls, Centre / Near stage / Near wall / Corner) sets `{sim_env_args}` (`env:=... field_pos:=...`) and `{sim_pbstream}` for the next start of the profiles with `sim_env: true` (`gazebo`, `gazebo3d`, `drive_gz`, `carto_gz`, `map_gz`). The map is `maps/abu2027_sim_3d_U2.pbstream` for the field and `maps/abu2027_sim_3d_hall_<field_pos>.pbstream` for the 7 m hall, `maps/abu2027_sim_3d_hall_noceil_<field_pos>.pbstream` for the no-ceiling hall (only `centre` exists yet, the others show Map not found) (`sim_maps_dir`, `sim_map_field`, `sim_map_hall`, `sim_map_hall_noceil` of `web.yaml`). A profile with `needs_map: true` (`carto_gz`) is not started when that file is missing, the card shows the message (make the map first with Map the field for the same pair). A Max tier switch (L1 only / L1 + L2) sets `{max_tier}` for the next start of the profiles that start the autonomy (`fake`, `robot`, `match_gz`, `drive_gz`, `carto_gz`); the start value is `max_tier` in `web.yaml` (default `L1`), a restart of the server resets it. The Match page shows it.
  The modes `gazebo_classic`, `drive_gazebo`, `carto_gazebo` and `map_gazebo` are the same for Gazebo Classic (`br_gazebo`, ROS 2 Humble).
  The modes of `br_gz` need ROS 2 Jazzy. The two sims have their own maps: `map_prefix: abu2027_gazebo_3d` in the profile.
- **Match** camera box: a topic field (default `/image_raw`) and Show / Hide. While the Match page is open and Show is on, the page loads `http://<host>:<video_port>/stream?topic=...&type=mjpeg&quality=60&width=640&height=360` from web_video_server; otherwise the image `src` is removed so nothing streams. Start the **Camera stream** mode (`video` profile, needs `sudo apt install ros-jazzy-web-video-server`, port `video_port` of `web.yaml`) and a Gazebo mode first, else the box shows "No camera stream". The **Camera view** mode (rqt_image_view window) stays as the fallback.
- **Drive** : two touch pads (move, turn) and keyboard W/S, A/D, Q/E. The page repeats the command every 100 ms while a
  pad or key is held; when it stops for 300 ms the server sends one zero `cmd_vel` and goes quiet. Limits `drive.max_v`
  and `drive.max_w` of `web.yaml`. Refused while the web STOP is latched, or in `match_mode` while a match runs.
- **Match** : canvas with the three tier grids (cell chars S T R C # x P .), spot heights / layer colours / contested
  flag, robot triangle on its tier, planned path, task and `decision_why`, clock, score estimate, carry, Transfer Area
  counts, mandate and mustika. Buttons Start (team, zone), Retry (zone L1_retry), Freeze. With `match_mode: false` a
  small form sends `set_world_fact`. Data is pushed only while the tab is open and redrawn only when it changes.
- **Simulation** : br_sim jobs, see `/api/sim/*` below.
- **Replay** : pick a rosbag2 folder of `bags_dir`, Convert (child process `br_replay_convert` at nice 19, refused while the
  `fake` or `robot` profile runs), Open. 3D view (three.js r128 in `web/vendor/`, MIT) with the three tiers, robot as a
  0.60 m box, path so far, planned path, `/br/poses`, blocks on the spots, score timeline, task list, play / pause,
  1-8x, scrub, Top / Tilt / Follow. Needs `/tf`, `/br/world` in the bag (robot pose falls back to the world pose without tf).
  Nothing is drawn while the tab is hidden. The converted file is `<bags_dir>/<bag>.replay.json` (+ `.gz`).
- **STOP** (top bar, always visible) : see below.

## Profiles

Each profile in `web.yaml` has `title`, `description`, `command`, and optionally `requires` (started first),
`conflicts` (stopped first), `autostart`, `hidden`, `required_for_ready`. `{name}` in a command is replaced by the
top level setting of that name (`{team}`, `{bags_dir}`, `{pbstream}`). A profile starts as `bash -c "<command>"` in its
own process group, output goes to `log_dir/<name>.log`. Stop sends SIGINT to the whole group, SIGTERM after 5 s and
SIGKILL after 10 s. States: `starting`, `running`, `stopping`, `stopped`, `exited` (with exit code).

## API

All calls need the PIN as header `X-Pin` (or `?pin=` for `<img>` and WebSocket URLs), except `/api/ping` and the static files.

| Call | Result |
|---|---|
| `POST /api/config/max_tier` | body `{max_tier: "L1" or "L2"}`, used at the next start of a profile |
| `POST /api/config/sim_env` | body `{env: "field", "diamond_hall" or "diamond_hall_noceil", field_pos: "centre" ...}` (one of them is enough), used at the next start; the answer has the map path and `map_exists` |
| `GET /api/config` | port, profiles, team, match_mode, max_tier, sim_env (env, field_pos, map, map_exists), never the PIN |
| `GET /api/status[?topics=1]` | cpu, temperature, memory, load, web CPU, profile states, estop |
| `POST /api/profiles/<name>/start` `/stop` | `{ok}` |
| `GET /api/profiles/<name>/log?lines=N` | `{log}` |
| `POST /api/stop_all` | stops every profile except `autostart` ones |
| `POST /api/estop {"active":true}` | latch / release the web STOP |
| `GET /api/preflight` | Ready checklist (STOP, profiles, TF fresh, tier from z, /br/world alive, start zone within 5 cm / 5 deg, localization) |
| `GET /api/world` | last WorldState as JSON (404 before the first one) |
| `GET /api/field` | tier grids built with br_core (`cells` = row-major chars, row 0 = lowest y), POIs, spots |
| `POST /api/match/start {team,zone,is_retry}` | one `StartCmd` on `/br/start` (zone `start_A`, `start_B`, `L1_retry`) |
| `POST /api/match/freeze {active}` | `/br/freeze` latched |
| `POST /api/world/fact {fact_yaml}` | calls `/br/set_world_fact`; 409 when `match_mode` is true |
| `GET /api/sim/scenarios`, `POST /api/sim/run`, `GET /api/sim/jobs`, `GET /api/sim/result/<id>`, `POST /api/sim/stop` | br_sim jobs (WB3) |
| `GET /api/replay/bags` | bags of `bags_dir`: size, date, duration, state (`new`, `converting`, `ready`, `error`), `blocked` reason |
| `POST /api/replay/convert {bag}` | starts the conversion (409 while fake/robot runs or another conversion runs) |
| `GET /api/replay/data?bag=` | compact JSON (pose 10 Hz, world on change, paths, task events), gzip when accepted |
| `WS /ws?pin=` | `{"op":"sub","streams":["status","world","pose","path"]}`; `status` 1 Hz, `world` on change at 5 Hz at most, `pose` 10 Hz (TF map to base_link, only while subscribed), `path` on change. `{"op":"drive","vx","vy","wz"}` and `{"op":"drive_stop"}` for the Drive page |

## Web STOP

The STOP button publishes `stop` once on `irob_cmd` (`/br/irob_cmd`), latches `/br/freeze` true (reliable,
transient_local) and sends zero `cmd_vel` at 10 Hz until RELEASE, which publishes freeze false.
It is a convenience on top of the software, NOT a safety device: the hardware E-STOP on the robot is the real one.

## Related ROS topics

### Published topics
- `/br/irob_cmd` (irob_msgs/IrobCmdMsg) : `stop` when the web STOP is pressed
- `/br/freeze` (std_msgs/Bool) : latched, true while the web STOP is on
- `/cmd_vel` (geometry_msgs/Twist) : zero at 10 Hz while the web STOP is on
  and the Drive page commands (clamped, one zero when the dead-man lapses)
- `/br/start` (br_interfaces/StartCmd) : latched, one message per Start / Retry

### Subscribed topics
- `/br/world` (br_interfaces/WorldState) : transient_local
- `/br/planned_path` (nav_msgs/Path)
- `/tf` : map to base_link
- the topics of `topics:` in `web.yaml`, only while the Status page asks for rates

### Services used
- `/br/set_world_fact` (br_interfaces/SetWorldFact)

## Parameter .yaml configurations

ROS parameters of the node `br_web` (set from the launch file or `--ros-args`):
- `irob_cmd_topic` : default `/br/irob_cmd`
- `freeze_topic` : default `/br/freeze`
- `cmd_vel_topic` : default `/cmd_vel`
- `start_topic` `/br/start`, `world_topic` `/br/world`, `path_topic` `/br/planned_path`, `fact_service` `/br/set_world_fact`
- `map_frame_id` `map`, `robot_frame_id` `base_link`, `base_link_height` 0.5 (tier from the TF z), `match_length` 180.0

`config/web.yaml` (not ROS parameters): `pin`, `http_port`, `bind`, `log_dir`, `bags_dir`, `nice` (the server lowers
its own priority with `setpriority`), `match_mode`, `team`, `zone`, `drive` (`max_v`, `max_w`, `deadman_ms`), `topics`,
`core_config_dir` (br_core config for the field grids), `profiles`.

Profiles do not inherit the nice value: `main()` forks a small helper (`web_forkserver`) before the nice change and before
any thread; it starts every profile (fork, setsid, exec) and reports the exit code over a socketpair, so robot nodes run at nice 0.

## Security

Only a PIN protects the app (5 wrong tries from one IP lock it for 30 s) and the connection is plain HTTP, so use it on
a network you trust and change the default PIN. The static pages need no PIN. Profiles run commands from `web.yaml`
as the user of the server.

## Tests

`colcon test --packages-select br_web` : PIN lockout, path traversal, profiles with `sleep` commands, /proc parsers on
fixtures, an in-process HTTP + WebSocket server with a Beast client, web STOP topics, the fork helper (profile at nice 0 while
the server is at nice 10), field JSON against the br_core grids, world / pose push rate, drive dead-man, start / freeze /
fact commands.

CPU check by hand : `pidstat -p $(pgrep br_web_server) 10 1`.

# TODO
- Replay and Camera pages (WB4)
