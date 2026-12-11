# br_web tasks (companion of docs/design_web.md)

Each task = one work session. Build/test outside `ws/` (`/tmp/br_build/build_<task>`), `MAKEFLAGS=-j2`,
`--parallel-workers 1`. Style: docs/style_guide.md, `docs/check_style.sh src/br_stack/br_web` must pass.

| ID | Title | Depends | Wave |
|---|---|---|---|
| WB1 | Server core: package, Beast HTTP/WS, static files, PIN, config, profiles, health, estop, Ready/Status/Launch pages | - | A |
| WB2 | ROS side + Drive + Match page (world/pose/path push, field grids from br_core, start/freeze/retry/fact, `decision_why`) | WB1 | B |
| WB3 | Simulation page (br_sim jobs, results, charts) | WB1 | B |
| WB4 | Camera MJPEG + Replay (`br_web_replay` rosbag2_cpp converter, replay.html) | WB1, WB2 | C |

WB1 (L). Files: `br_web/{CMakeLists.txt,package.xml,README.md,config/web.yaml,launch/br_web.launch.xml}`,
`src/{web_main,web_server,web_auth,web_profiles,web_health}.cpp` + headers, `web/{index.html,app.js,style.css}` adapted
from ired_web (top bar, PIN dialog, STOP, tabs Ready/Status/Launch/Drive/Match/Simulation/Replay with the later ones
as placeholders), `web/vendor/` copied. Spec: design_web W0-W3 except ROS parts (the ROS node exists but only for
estop: irob_cmd stop, freeze latch, zero cmd_vel). Acceptance: gtests (auth lockout, path traversal, profiles with
`sleep 30` commands incl. requires/conflicts/stop_all, health parsers on fixtures, in-process HTTP client: 401
without PIN, 200 with PIN, static index served, WS handshake with PIN); idle CPU of the server < 1 % on x86
(`pidstat` 10 s, reported).

WB2 (L). Files: `src/web_ros.cpp`, `src/web_field.cpp`, `web/match.js`, Drive page in `app.js`, tests;
`br_interfaces/msg/WorldState.msg` + br_autonomy fill of `decision_why` (and design.md D6.1 line).
Acceptance: gtest of the field JSON (3 tiers, sizes = br_core grids, cell chars), WS test: a fake `/br/world`
publisher at 50 Hz gives <= 5 Hz pushes to a subscribed client and none to an unsubscribed one; drive deadman test
(zero after 300 ms, then silence); start/freeze publish tests; fact refused in match mode. Manual: the Match page
with `br_fake.launch.xml` running shows the robot moving (screenshot or page text dump in the report).

WB3 (M). Files: `src/web_sim.cpp`, `web/sim.js`, tests. Acceptance: gtest runs a 3-run job end to end and parses
the summary; a second job while one runs is queued; stop kills the child; the page draws the histogram.

WB4 (M). Files: `src/web_camera.cpp`, `src/web_replay_main.cpp`, `web/replay.{html,js}`, tests. Acceptance:
MJPEG from a synthetic image topic (gtest publishes `sensor_msgs/Image`, client reads 3 JPEG parts), no encoding
when no client; `br_web_replay` converts a bag recorded in the test (rosbag2_cpp writer, a few `/br/world` and TF
messages) to JSON with the expected counts. If the 3D replay page does not fit the session, ship the converter
and a 2D replay on the Match canvas, and write "3D replay deferred" in README.
