# Notes for the E12 repos (to share with the seniors)

Found while building our BR stack on ROS 2 Jazzy (Ubuntu 24.04). Patch files are in `docs/patches/`. None of this
was pushed to the E12 repos.

## iRob_bot_ros2

1. **Panel header not committed (7dda1ab).** `irob_trajectory_maker_panel.cpp` uses `qLabelIrobStatus_`,
   `subIrobStatus`, `pubIrobEmergency`, `irobEmergencyMsg`, `vIrobStatusCallbackHandler`, `vButtonEmergencyStop`,
   but the header does not declare them, so `irob_trajectory_maker` does not build.
   Fix: `irob_trajectory_maker_panel_header.patch` (6 declarations).
2. **Tracker status word changed** from `starting` to `running` (7dda1ab). Anything waiting for `starting` must
   accept `running` too (our handshake and `nav_behavior` patch accept both).
3. **Trajectory maker smoothing.** The CCMA smoothing (window 300) pulls short grid paths off the cell centres and
   yaw is interpolated without wrap. `irob_trajectory_maker_for_e12.patch` adds a `smooth` parameter, yaw unwrap and
   a lazy `ccma` import (the node starts without ccma when `smooth:=false`).
4. **Tracker lookahead in the sim.** With `lookahead_distance` 0.6 (R1 sim params) the robot cuts corners of
   cell-centre paths by about 0.24 m. 0.15 kept it within 0.07 m in our Gazebo tests.
5. **CPU fixes** (`cpu_fixes_iRob_bot_ros2.patch`, not tested on hardware): busy loops in the ETH and wireless
   interface threads replaced by `poll()`, one TransformBroadcaster instead of one per callback, odometry with the
   measured dt (the fixed 20 ms made odometry about 2x on the 100 Hz ETH interface), trajectory server prevX/prevY
   update and duplicate yaml key, CMake build flags.
6. **Tracker angle cost has no wrap (`irob_maneuv3r`, `iRob_maneuv3r_tracker.cpp` about line 446).** The speed cap sums
   `abs(atan2(a) - atan2(b))` of the headings of neighbouring path steps. Across +-pi (heading west) the difference is
   up to 2 pi instead of the small turn, e.g. west to south counts 4.71 rad and not 1.57 rad, the cap falls to
   `walk_min_vel` (0.1 m/s) for the 15 points before such a turn. Fix: `fabs(remainder(a - b, 2.0 * M_PI))`, patch
   `irob_tracker_angle_wrap.patch` (local copy only, nothing committed). A path with a repeated point (zero step,
   `atan2(0, 0) = 0`) has the same effect, our `br_traj` now drops those (`dedupe`). With CCMA smoothing on (your
   trajectory maker default) the repeated points do not show, but the missing wrap still does when the heading is
   near +-pi.
7. **Tracker can stop just before the goal and wait for ever (`iRob_maneuv3r_tracker.cpp`, `irob_goalPoseApproacher`).**
   When it brakes (`bGoalLocked`) and comes within `walk_goal_tolerance` of a point that is not the last one,
   `f32FinalCmdVel` is set to 0. In the next loop the time to stop is 0, so the brake branch is not used, and the other
   branch does nothing because the goal is locked: the speed stays 0 and no `done` is sent. Seen once in most of our
   sim matches. Idea (not tested, not changed by us): set the 0 only at the last point. Our side: `nav.stall_s` plans
   again after 2.5 s.

## cartographer_e12

1. **Does not build with Ceres 2.2 (Jazzy).** Commit 3f5953a removed the `CERES_VERSION >= 2.1` Manifold branches in
   `imu_based_pose_extrapolator.cc`. `cartographer_e12_ceres22.patch` restores them (based on 945c824, the initial pose
   code is unchanged).
2. **945c824: `initial_robot_pose.transform.Rotation(FromTwoVectors(...));` has no effect.** `Rigid3::Rotation` is a
   static factory (rigid_transform.h:129-135); the result is dropped, so the Lua pose is passed unchanged. To use the
   IMU roll/pitch, assign a new transform (and keep the yaw from Lua).
3. `cartographer_ros` (ros2 branch) on Jazzy: `offline_node.cpp` in the library defines the same gflags as
   `node_main.cpp`, `cartographer_node` aborts at start ("flag 'collect_metrics' was defined more than once").
   `cartographer_ros_jazzy.patch` fixes the CMake.

## wlr722z_ros2

- Real vertical fan from the driver: -0.267 deg (CH1) to +40.244 deg (CH16). Mounted upright, all beams go up; on L1
  (lidar about 1.1 m above the ground) they pass over the 1.0 m outer wall and the 0.9 m L2 top. Worth deciding the
  mounting angle with this in mind.
- CPU: serial read back-off on errors (`cpu_fixes_wlr722z_ros2.patch`); other ideas (VMIN/VTIME, trig tables) left
  as TODO because they could break packet sync.

## robotclub_playground2026

- `nav_behavior` uses BehaviorTree.CPP v3 headers; only v4 exists on Jazzy. `robotclub_playground2026.patch` moves it
  to v4 and adds a start/done handshake so a stale `done` does not finish the next goal.
- The sim is Gazebo Classic (Humble). On Jazzy/Gazebo Harmonic, `velocity-control` + `odometry-publisher` systems do
  what `gazebo_ros_planar_move` did (used in our br_gz).
