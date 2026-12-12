# br_launcher

One-click desktop launcher for the BR robot stack. Plain folder with bash scripts, not a colcon package (`COLCON_IGNORE`).

## Files
- `br_launcher.sh` : zenity menu, starts each mode in its own gnome-terminal window.
- `build_all.sh` : rebuild into `/home/ired/br_stack/{build,install,log}` (Release, `-j2`, one worker). Prints time and peak RAM. `--with-cartographer` first runs `br_autonomy/scripts/build_cartographer_jazzy.sh`.
- `install_desktop.sh` : writes `~/Desktop/br-robot.desktop` and a copy in `~/.local/share/applications`, marks it trusted.
- `rviz/br_demo.rviz` : RViz config of the demo (TF, `/br/poses`, `/br/planned_path`).
- `icons/br_robot.png` : icon, from the Robot Club picture.

## Modes
| key | menu text | what it does |
|---|---|---|
| `demo` | Full demo (fake robot) | `br_fake.launch.xml`, `br_web.launch.xml` and RViz2 with `rviz/br_demo.rviz` |
| `web` | Web page only | `br_web.launch.xml`, waits for the port of `br_web/config/web.yaml`, opens the browser |
| `sim` | Match simulation (br_sim) | form for scenario, strategy and runs (default 2000), summary window, JSON in `~/.local/state/br_stack/sim` |
| `gz` | Gazebo sim | `br_gz.launch.xml` with `lidar_mode`, `gui`, `rviz` (software rendering is the default) |
| `match` | Play match (Gazebo) | `br_match_gz.launch.xml`: autonomy plays a 3 minute match on fake hardware, the Gazebo window shows it |
| `drive` | Play match (Gazebo, real drive) | `br_drive_gz.launch.xml`: autonomy plays a 3 minute match, the E12 tracker drives the Gazebo robot through `cmd_vel` (ground, ramp, L1, L2 by the fake mechanism climb), the Gazebo window shows it. Env: `BR_TEAM`, `BR_ZONE`, `BR_GUI`, `BR_RVIZ`, `BR_LIDAR`, `BR_T_END` |
| `carto_gz` | Play match (Gazebo + Cartographer) | `br_drive_gz.launch.xml` with `pose_source:=cartographer lidar_mode:=3d`: the pose comes from Cartographer 3D on the frozen sim map (`BR_PBSTREAM`, default `~/br_stack/maps/abu2027_sim_3d.pbstream`, run `map_gz` first), the pose error against the Gazebo truth is logged. Env: `BR_TEAM`, `BR_ZONE`, `BR_GUI`, `BR_RVIZ`, `BR_T_END`, `BR_PBSTREAM` |
| `map_gz` | Map the field (Gazebo) | `br_map_gz.launch.xml`: a scripted route over ground, ramp, L1 and L2 (tracker chain only) while Cartographer 3D maps, then `finish_trajectory` and `write_state` to `BR_PBSTREAM`. About 6 minutes, needs 2000 MB RAM free |
| `vision` | Camera / vision test | `br_vision.launch.xml` with the synthetic image publisher and a rate check of `/br/vision/sky_tops` |
| `carto` | Cartographer check | `cartographer_node` with `br_autonomy/lua/br_localize_3d.lua` for 12 s, shows the log tail |
| `stop` | Stop everything | stops only the process groups recorded by this launcher, after a question |
| `docs`, `logs` | Open docs / logs folder | `xdg-open` |

The web app has a Simulation page too (start the web mode and open it in the browser).

## Where things are
- logs: `~/.local/state/br_stack/logs/<mode>-<time>.log`
- process group of a running mode: `~/.local/state/br_stack/run/<mode>.pgid`
- Stop sends INT to the group, then TERM, then KILL. It checks that the group still runs the launcher script of that mode, and never kills by name.

## Command line
```
br_launcher.sh --list                  # keys and names
br_launcher.sh --mode web              # skip the menu
br_launcher.sh --dry-run --mode gz     # print the commands, start nothing
```
Environment: `ROS_DOMAIN_ID` (default 42), `ROS_AUTOMATIC_DISCOVERY_RANGE` (default LOCALHOST).

Test mode without dialogs and windows: `BR_LAUNCHER_NONINTERACTIVE=1` with `BR_SCENARIO`, `BR_STRATEGY`, `BR_RUNS`, `BR_LIDAR`, `BR_GUI`, `BR_RVIZ`.

## Before a start
The launcher checks that `install/setup.bash` exists and the build is finished, that DISPLAY is set, that the web port is free, that the mode is not already running, and that at least 1500 MB RAM is free for Gazebo (a question, you can go on).
