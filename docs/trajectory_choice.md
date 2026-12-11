# Trajectory maker choice: br_traj (C++) or irob_trajectory_maker (E12, Python)

Both nodes take the waypoint list (`nav_msgs/Path` on `poses`) from the grid router and publish the dense path on
`path` for the iRob tracker. Selected with `traj_impl:=br|irob` in `br_fake.launch.xml` and `br_robot.launch.xml`.

## Decision

Default: `traj_impl:=br`.

Chosen because the measurements show that with `smooth` off both nodes publish the same path (same point count, same
yaw steps, every waypoint present, 0 mm off the input), while `br` answers about 3 times faster, needs about 5 times
less CPU, and runs from our own tree without the unpublished local patch to E12's node. Smoothing is off in both launch
files because it moves the path off the cell centres (see below).

## Method

- Inputs: 5 waypoint lists. Four were recorded from `/br/poses` of a fake match (`br_fake.launch.xml`, blue, zone 1,
  `time_scale:=4.0`): start_B -> transfer (7 waypoints incl. the ramp), transfer -> L1_own_S (5), the next two legs
  (5 and 4 waypoints). The fifth is a hand made 0.5 m straight move on two cell centres (3 waypoints). The first and
  last waypoint are poses, the interior ones are cell centres of the 0.25 m lattice (ramp waypoints excepted).
- Each list was published 15 times (after one warm up) on `/br/poses` to one maker running alone, the reply on
  `/br/path` was compared with the input. Same inputs for every variant.
- Latency: `poses` publish call to `path` receive callback, same process, steady clock, includes DDS (median of
  the per path medians, and the worst single sample).
- CPU: utime + stime of the maker process from `/proc/<pid>/stat`, 60 s of a fake match
  (`time_scale:=4.0`, `t_end:=60.0`, `start_delay:=3.0`), nothing else changed.
- End to end: `br_fake.launch.xml` with the fake tracker, fake mechanism and start panel, `t_end:=60.0`, `time_scale:=4.0`.
  An observer injects a stale `done` on `/br/irob_stat` for every path (as the integration test does) and watches
  `/br/world`, `/br/irob_stat` and TF.
- Parameters: `points_per_meter` 20, `ccma_w_ma` 300, `ccma_w_cc` 3 (defaults of both nodes).
- Definitions: "poly dist" = distance of every output point to the input polyline (max, mean over all output points
  of the 5 paths). "cell centre dist" = distance of every interior input waypoint (cell centre) to the output
  polyline, i.e. how far the output cuts a corner. "waypoints present" = an output point within 1 mm of the input
  waypoint.
- Host: the dev PC (VirtualBox VM), ROS 2 Jazzy, `ROS_DOMAIN_ID=71`, localhost discovery only.

## Numbers

| | br, smooth false | br, smooth true | irob, smooth false | irob, smooth true |
|---|---|---|---|---|
| Output points (sum of 5 paths) | 275 | 275 | 275 | not measured |
| Poly dist max / mean | 0 / 0 m | 0.104 / 0.023 m | 0 / 0 m | not measured |
| Cell centre dist max / mean | 0 / 0 m | 0.181 / 0.081 m | 0 / 0 m | not measured |
| Input waypoints present (of 24) | 24 | 10 | 24 | not measured |
| Max yaw step between points | 0.314 rad | 0.314 rad | 0.314 rad | not measured |
| Path length vs input (11.79 m) | 0.0 % | -6.8 % | 0.0 % | not measured |
| Latency median / worst | 1.0 / 5.2 ms | 0.9 / 3.1 ms | 3.2 / 14.1 ms | not measured |
| Maker CPU over 60 s fake match | 0.08 % | 0.08 % | 0.40 % | not measured |
| E2E: PLACE successes (blocks placed) | 4 (2 Place tasks) | 4 (2) | 4 (2) | not measured |
| E2E: stale `done` injected / goals ended early | 7 / 0 | 7 / 0 | 7 / 0 | not measured |
| E2E: failures (any status word besides running, done, canceled) | 0 | 0 | 0 | not measured |
| E2E: score_estimate in `/br/world` | 70 | 70 | 70 | not measured |

Notes:

- `irob, smooth true` was skipped: `python3 -c 'import ccma'` fails here (`ModuleNotFoundError`, the package is pip
  only and `pip` is not installed). E12's node without our patch always smooths with `ccma`, so the unpatched node
  cannot start on this machine at all.
- The per path results of `br, smooth true` vary from 0 m (collinear 0.5 m move) to 0.181 m at a corner. Its
  endpoints stay pinned to the first and last waypoint. `br` smoothing is our own implementation of the CCMA idea and
  has not been compared numerically with the pip package.
- The yaw step is the same for both nodes (yaw is interpolated linearly between the unwrapped waypoint yaws,
  the largest step comes from a turn between two waypoints a few points apart). Smoothing does not touch the yaw.
- The "br, smooth true" end to end run started `br_traj` by hand with `smooth:=true` and the launch with no maker
  (the launch files fix `smooth` to false).
- The end to end numbers do not separate the nodes: the fake tracker walks the waypoints of the path (not every dense
  point), so the match is the same. They show that both are usable in the full chain and that no stale `done` ended
  a goal early (robot never more than 0.3 m from the previous path end when a new path was issued).
- The end to end results come from one 60 s run per variant. The path and CPU numbers are from one session; the
  latency spread (worst sample) depends on machine load.

## What the other choice needs

`irob` (E12's `irob_trajectory_maker.py`):

- Our local patch, `ws/docs/patches/irob_trajectory_maker_for_e12.patch` (not yet published to E12): adds the `smooth`
  parameter (default stays true upstream), the yaw unwrap, and imports `ccma` only when smoothing is on. Without it the
  node always smooths with `ccma`, the path leaves the cell centres and the node does not start without `ccma`.
- Python packages `numpy` and `transforms3d` (present here), plus the `irob_msgs` package.
- `smooth:=false` (set in our launch files). Smoothing on needs the pip package `ccma` and then the path leaves the
  cell centres like `br, smooth true`.
- It then gives the same path as `br`, at about 3 times the latency and 5 times the CPU (0.40 % against 0.08 %, a
  Python process, still small).

`br` smoothing on: only if a smooth path is wanted more than staying on the cell centres. It moves the path up to
0.18 m at corners of this field and removes 7 % of the length, and the clearance the grid router planned for would no longer be guaranteed.
