# br_gz: Gazebo Harmonic simulation of the BR (plan)

Runs AFTER the web waves (one heavy build at a time, 6 GB RAM). Basis: E12's Gazebo Classic sim in
`robotclub_playground2026` (`worlds/abu_2027.xml`, `models/abu2027` mesh field, `R1/description_r1/*.xacro` omni
robot with two ray lidars and `gazebo_control`, `launch/abu_sim_localize*.launch.py`: spawn at (-5,-5), Cartographer 2D
localization on `map/abu2027_map.pbstream`, maneuv3r tracker, trajectory maker, RViz). Gazebo Classic / gazebo_ros do
not exist on Jazzy; this PC has Gazebo Harmonic (`gz_sim_vendor`, `ros_gz_sim`, `ros_gz_bridge`).
Rules: C++/SDF/XML/YAML only, XML launch, copy (not edit) E12 assets into `br_gz` with a note of their origin and
licence (GPL-3.0 of robotclub_playground2026 applies to the copied files), style guide applies.

| ID | Title | Acceptance |
|---|---|---|
| GZ1 | `br_gz` package: world SDF (Harmonic) with the copied abu2027 mesh, BR model SDF/xacro (footprint params, placeholder 0.7 x 0.7 m until the real size is known), `gpu_lidar` 2D like E12's sim (3D WLR-722Z variant noted as later), omni/mecanum drive via gz-sim `VelocityControl` or `MecanumDrive` system + `OdometryPublisher`, `ros_gz_bridge` YAML (clock, cmd_vel, odom, tf, scan, imu) | headless smoke test (`gz sim -s -r`, `add_test` shell or gtest): bridge topics publish, the robot moves > 0.5 m under 1 s of `cmd_vel` |
| GZ2 | Bringup: `br_gz_sim.launch.xml` = world + robot + bridge + Cartographer 2D localization (if built; else odom-only TF `map->odom` static) + iRob_maneuv3r_tracker + br_traj + br_autonomy + RViz (`rviz:=false` headless) | headless: a `/br/poses` goal makes the robot reach the Transfer Area in the sim |
| GZ3 | Blocks: Earth/Sky block and Transfer Area models, a gz-side fake mechanism (spawn/delete entities through `ros_gz` `create`/`remove` services, or attach by pose) so br_autonomy plays a mock match in 3D | headless mock match: at least one PLACE shows a block model on the spot |

Known limits to document: no GPU on this PC (gpu_lidar needs ogre2 headless rendering, may fail without EGL; fall
back to a CPU ray sensor or the `--headless-rendering` flag), Cartographer is not built here (see STATUS), tiers (ramp,
L1, L2 climbs) in physics are not modelled by E12's 2D sim.

## Update 2026-12-08 (lead, user request): lidar modes

- Gazebo Harmonic on Jazzy only (no Docker, no Humble, no Gazebo Classic).
- Launch argument `lidar_mode:=2d|3d`:
  - `2d` (fast dev mode, like E12's sim: their R1/R2 xacros have 2 LaserScan ray sensors and a 2D Cartographer Lua;
    E12's repo has no PointCloud2 in its sim): `gpu_lidar` LaserScan, Cartographer 2D Lua (copied/adapted from
    `R1/params_r1/R1_localize_sim.lua`).
  - `3d` (confirming mode): WLR-722Z-like 16-beam `gpu_lidar` -> PointCloud2 via `ros_gz_bridge` (+ IMU), reduced
    horizontal samples and rate to fit the 6 GB PC; Cartographer uses our `br_autonomy/lua/br_localize_3d.lua`.
- GZ1 acceptance adds: both modes publish (`/scan` LaserScan or `/cloud` PointCloud2 at the expected rate); measured
  RAM (RSS of `gz sim` server) and CPU (`pidstat`) for each mode written in `br_gz/README.md`.
- Heavy builds/sims sequential. Report "ran" only for things that ran; compile-only is reported as compile-only.
- Cartographer itself is still not built on this PC (see STATUS), so localization in the sim can only be verified
  after the deps/fork issue is solved; until then the sim launch uses a static `map->odom` + gz odometry.
