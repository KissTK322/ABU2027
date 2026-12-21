# Gazebo: real drive (phase B) and Cartographer in the loop (phase C)

Phase A (done first) moves the Gazebo robot to the fake tracker pose, so Gazebo is only a viewer.
Phase B makes the E12 tracker drive the Gazebo robot. Phase C puts Cartographer in the loop, so the whole chain
runs in sim: lidar -> Cartographer -> pose -> tier grid -> A* -> trajectory maker -> tracker -> cmd_vel.

## Phase B: E12 tracker drives the robot

Chain (same as the real robot):
`br_autonomy` -> `/br/poses` -> `br_traj` -> `path` -> `iRob_maneuv3r_tracker` (E12, sim params like
`robotclub_playground2026/R1/params_r1/irob_maneuv3r_sim_r1.yaml`) -> `cmd_vel` -> Gazebo VelocityControl ->
odometry -> TF.

Pose source in phase B: Gazebo ground truth (`map -> odom` static identity, `odom -> base_link` from the gz
OdometryPublisher). Phase C swaps this for Cartographer.

Tiers and ramp: a holonomic VelocityControl body does not climb (it sets the velocity, z stays). Wheel physics
on a 10 deg ramp is heavy and not what we want to test. So:
- `br_gz_terrain` (C++, small): reads the robot pose from gz, computes the floor z and pitch from the field model
  (`field_2027.yaml`: ground 0, ramp linear from 0 to 0.6 over its length, L1 0.6, L2 0.9) and sets z/pitch with
  set_pose each tick. x, y, yaw stay from the physics (cmd_vel).
- Climb L1 <-> L2 and pick/place stay mechanism actions (fake mechanism); climb ends with a set_pose to the
  station on the new tier (same as phase A).
- Collisions: tier walls as static boxes so the robot cannot drive through the L1/L2 side walls; the ramp and the
  Transfer Area opening are free.

Checks: the robot follows a path within 0.10 m of the cell-centre polyline on the ground and on L1; the tracker
reports done; one full fake match runs with score > 0; CPU of the whole sim on this VM is measured.

## Phase C: Cartographer in the loop

1. Mapping run: a scripted route (paths through ground, ramp, L1 and L2 via the climb station) driven by the
   tracker, with the 3D lidar mode (16 beams) and the gz IMU. Cartographer 3D mapping Lua (the
   `wlr722z_ros2/params` mapping file adapted to sim topics). `write_state` -> `~/br_stack/maps/abu2027_sim_3d.pbstream`.
   IMU note: with `br_gz_terrain` setting z/pitch, the gz IMU sees the pitch on the ramp but no real vertical
   acceleration from the climb. If Cartographer rejects it, smooth the set_pose z over time or record the IMU from
   the pose derivative; say which one was used.
2. Localization: `br_localize_3d.lua` on the frozen sim map, initial pose from the start zone through
   `/start_trajectory` (br_autonomy localization client, mode `cartographer`).
3. Full match with Cartographer pose instead of ground truth. Compare the pose with gz ground truth: report mean
   and max xy error, yaw error, and the tier detection from z (must never pick the wrong tier).
4. Measure CPU of cartographer_node on this VM in the 3D mode; note that the target is the Orange Pi 5 Pro.

Fallback if 3D is too heavy or unstable: per-tier 2D maps (2D lidar mode, like the E12 sim) and switching maps
on tier change. Keep both modes as launch args.

## Launch and buttons

- `br_gz/launch/br_drive_gz.launch.xml` (phase B) and `br_match_gz.launch.xml` arg `pose_source:=truth|cartographer`.
- Web profiles and launcher modes: "Play match (Gazebo, real drive)" and "Map the field (Gazebo)".

## Placeholder robot values (user approved, real ones unknown)

0.60 m square footprint (was 0.70 m until 2026-12-21), base_link 0.50 m, camera 1.15 m pitched 30 deg, 1.0 m/s, 1.0 m/s^2.
