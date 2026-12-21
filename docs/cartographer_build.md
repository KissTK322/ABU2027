# Cartographer build notes (T14a)

## Jazzy build without sudo
Status: BUILT and RUN on this machine (Ubuntu 24.04, ROS 2 Jazzy, x86, 6 GB RAM). Location: `~/br_stack/carto_ws`
(`src build install log sysroot env_carto.sh fork_commit.txt`). The fork clone `src/cartographer_e12` is never modified; the build
uses a copy of it.

### Reproduce
```
$WS/src/br_stack/br_autonomy/scripts/build_cartographer_jazzy.sh [TARGET_DIR]     # default ~/br_stack/carto_ws
source /opt/ros/jazzy/setup.bash; source ~/br_stack/carto_ws/env_carto.sh
```
The script is idempotent. It downloads the three dev packages, fixes the sysroot, copies the fork (re-copies it when the clone's
commit changes), clones cartographer_ros, applies every `docs/patches/cartographer_e12_*.patch` and `cartographer_ros_*.patch`
to the copies, then builds with `nice -n 10`, `MAKEFLAGS=-j1`, `--parallel-workers 1`, `-DBUILD_TESTING=OFF -DBUILD_GRPC=OFF`
and finally `br_autonomy` (`--packages-up-to`) against the built `cartographer_ros_msgs`. It waits while less than 800 MB RAM is
available. `SKIP_OVERLAY=1` skips the `br_autonomy` step.

### Revisions
- Fork `src/cartographer_e12`: built from commit `945c824` ("Now passing through the IMU initial rotation"); the id used is
  written to `fork_commit.txt`. An earlier full build used `3f5953a`.
- cartographer_ros: https://github.com/ros2/cartographer_ros, branch `ros2`, commit `743345256b43a7fd95765d40c7332b6f31ab66bb`
  (2.0.9003, the revision of Jazzy's `ros-jazzy-cartographer-ros` 2.0.9003; there is no `jazzy` branch).

### Fetched packages (public Ubuntu 24.04, `apt-get download`, `dpkg -x` into `sysroot`, no root)
| package | version | why |
|---|---|---|
| libabsl-dev | 20220623.1-3.1ubuntu3.2 | headers, cmake and pc files; matches installed `libabsl20220623t64` |
| liblua5.4-dev | 5.4.6-3build2 | `lua.h`; matches installed `liblua5.4-0` |
| libcairo2-dev | 1.18.0-3build1 | `cairo.h`, `cairo.pc`; matches installed `libcairo2` |

`libgmock-dev` is not needed with `-DBUILD_TESTING=OFF`. Nothing was built from upstream source for dependencies.

### Sysroot workarounds
1. `prefix=/usr` in `sysroot/usr/lib/x86_64-linux-gnu/pkgconfig/*.pc` is rewritten to the sysroot; the `Requires.private:` line of
   `cairo*.pc` is removed (private dev requirements are not needed for dynamic linking).
2. Dangling `lib*.so` links of the dev packages are re-pointed to the installed runtime libraries in `/usr/lib/x86_64-linux-gnu`;
   `libabsl_*.so.20220623.0.0` links are added because `abslTargets.cmake` checks for that file name.
3. `env_carto.sh` exports `CMAKE_PREFIX_PATH`, `PKG_CONFIG_PATH`, `LD_LIBRARY_PATH`, `LIBRARY_PATH` and `CPATH` (sysroot include,
   `lua5.4`, multiarch `lua5.4`: `luaconf.h` includes the multiarch header, and the installed `cartographer` headers need absl and
   lua on the include path when `cartographer_ros` is compiled), and sources the workspace `install/setup.bash`.

### Patches (kept in `docs/patches`, applied to the copies only)
- `cartographer_e12_ceres22.patch` (`cartographer/mapping/internal/imu_based_pose_extrapolator.cc`): Jazzy has Ceres 2.2.0, which has
  no `QuaternionParameterization`. The fork had removed the `#if CERES_VERSION >= 2.1` `QuaternionManifold` branches; the patch
  restores them (34 added lines). With it the file compiles. Suggest the same change in the fork.
- `cartographer_ros_jazzy.patch` (`cartographer_ros/CMakeLists.txt`): `offline_node.cpp` was in `libcartographer_ros` and defines the same
  gflags as `node_main.cpp`; with gflags 2.2.2 `cartographer_node` aborts at start ("flag 'collect_metrics' was defined more than
  once"). The file is now compiled into `cartographer_offline_node` only (adds rosbag2, urdf, tf2_eigen link libraries).

### Verified on this machine (2026-12-11)
- Full build, fork `3f5953a` with its patch: `Summary: 4 packages finished [16min 0s]` (cartographer 10m39s, cartographer_ros_msgs 54 s,
  cartographer_ros 3m40s, cartographer_rviz 48 s), `/usr/bin/time -v`: wall 16:00.9, max RSS 2.04 GB, no swaps. Overlay:
  `Summary: 7 packages finished [2min 53s]`; CMake prints `br_autonomy: cartographer_ros_msgs found, localization mode 'cartographer'
  enabled`, and `br_autonomy_node` links `install/cartographer_ros_msgs/lib/libcartographer_ros_msgs__*.so`. No mismatch found.
- Rebuild after the fork moved to `945c824` (new copy + regenerated patch): `Summary: 4 packages finished [24.7s]`,
  `imu_based_pose_extrapolator.cc.o` recompiled, max RSS 0.89 GB; overlay 2.5 s.
- `cartographer_node -configuration_directory $WS/src/br_stack/br_autonomy/lua -configuration_basename br_localize_3d.lua
  -start_trajectory_with_default_topics=false` parses the Lua (`configuration_file_resolver.cc:41] Found ... br_localize_3d.lua` and the
  fork defaults) and stays up until stopped. Services `/start_trajectory /finish_trajectory /get_trajectory_states /trajectory_query
  /write_state` appear. `ros2 service call /start_trajectory ... br_localize_3d.lua, use_initial_pose: false` returns `code=0,
  message='Success.', trajectory_id=0`, log `map_builder_bridge.cpp:136] Added trajectory with ID '0'.`
- 3D Lua with the 2D pbstream: see below (abort). 2D Lua with the 2D pbstream: see below (loads, stays up).
- Not done: tracking on real 3D data (no 3D pbstream and no sensor data exist yet); `colcon test` was not repeated after the move.

### Finding about commit 945c824 (no change made)
In `imu_based_pose_extrapolator.cc` the line `initial_robot_pose.transform.Rotation(FromTwoVectors(...));` has no effect:
`transform::Rigid3::Rotation` is a static factory that returns a new transform (`cartographer/transform/rigid_transform.h`, lines
129-135), so the result is discarded and the Lua initial pose is still passed on unchanged. The fork was not edited.

## Humble build (Ubuntu 22.04, WSL2)
Status: BUILT on Ubuntu 22.04.5 (WSL2), ROS 2 Humble, i7-9750H, 8 CPU and 10 GB RAM given to WSL. Location: `~/br_stack/carto_ws`.
The Jazzy script and sysroot above are not used here: 22.04 has every dev package in apt (Ceres 2.0.0, abseil 20210324,
Lua 5.2/5.3, Cairo), so the normal rosdep + colcon flow works.

### Reproduce
```
source /opt/ros/humble/setup.bash
cd ~/br_stack/carto_ws
rosdep install --from-paths src --ignore-src -r -y     # adds python3-sphinx, liblua5.2-dev
git -C src/cartographer_ros apply ~/br_stack/ABU2027/docs/patches/cartographer_ros_humble.patch
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
`--ignore-src` keeps rosdep from installing the apt `cartographer`; the fork in `src/cartographer_e12` is used.

### Revisions
- Fork `src/cartographer_e12`: branch `ros2`, commit `945c824` (not modified).
- cartographer_ros: https://github.com/ros2/cartographer_ros, branch `ros2`, commit `743345256b43a7fd95765d40c7332b6f31ab66bb`
  (2.0.9003, same as the Jazzy build; there is no `humble` branch). It compiles on Humble as is.

### Patch (`docs/patches/cartographer_ros_humble.patch`, `cartographer_ros/CMakeLists.txt` only)
1. Same as `cartographer_ros_jazzy.patch`: `offline_node.cpp` moves out of `libcartographer_ros` into `cartographer_offline_node`.
   Without it `cartographer_node` aborts at start: "flag 'collect_metrics' was defined more than once".
2. Humble only: `cartographer_offline_node` also needs `PRE_JAZZY_SERIALIZED_BAG_MSG_FIELD_NAME`. Upstream sets it only on the
   library and `cartographer_rosbag_validate`; after step 1 the offline node fails with
   "'SerializedBagMessage' has no member named 'recv_timestamp'" (Humble rosbag2 uses `time_stamp`).
   The `ceres22` patch is not needed on 22.04 (Ceres 2.0).

### Verified (2026-12-22)
- Full build: `Summary: 4 packages finished [6min 46s]` (cartographer 4m14s, cartographer_ros_msgs 43 s, cartographer_ros 1m44s,
  cartographer_rviz 48 s), max RSS 2.3 GB, default parallel workers, no warnings in stderr.
- `cartographer_node --help` and `cartographer_offline_node --help` print the flags, no duplicate flag error.
  `cartographer_node` with `backpack_2d.lua` stays up until stopped.

## pbstream notes
- `robotclub_playground2026/map/abu2027_map.pbstream` is 2D: 4 trajectories (1409/239/200/270 nodes), 100 `submap_2d`, 0 `submap_3d`
  (`cartographer_pbstream info`). Loading it with `br_localize_3d.lua`: node aborts right after `Loading saved state`:
  `terminate called after throwing an instance of 'std::out_of_range'  what(): map::at` (rechecked 2026-12-11, core dumped) (3D pose graph given 2D submaps).
  So localization with `br_localize_3d.lua` requires a pbstream mapped with `use_trajectory_builder_3d=true` (3D submaps with
  hybrid grids), as in `localization_howto.md` section 1. There is no 3D pbstream in the workspace.
- 2D path (documented only, not added to the package): `cartographer_node -configuration_directory
  $WS/src/robotclub_playground2026/R1/params_r1 -configuration_basename R1_localize_sim.lua -load_state_filename <abu2027_map.pbstream>
  -load_frozen_state=true -start_trajectory_with_default_topics=false` loads the map; `/start_trajectory` with that Lua,
  `use_initial_pose=true`, `relative_to_trajectory_id: 0` returns code 0, trajectory_id 4. That path gives a planar pose only (tier z is lost),
  so it is not used for the 3D tiers.
