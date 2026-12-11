#!/usr/bin/env bash
# Build Cartographer (fork) + cartographer_ros on ROS 2 Jazzy without sudo.
# Usage: build_cartographer_jazzy.sh [TARGET_DIR]     (default: ~/br_stack/carto_ws)
# Optional env: FORK_SRC (fork checkout, never modified), PATCH_DIR, BR_SRC (br_stack/iRob_bot_ros2 parent),
#               WITH_OVERLAY=1 (also build br_autonomy in TARGET/overlay_check as a check). Safe to run again.
set -euo pipefail

TARGET="${1:-$HOME/br_stack/carto_ws}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WSROOT="$(cd "$HERE/../../../.." && pwd)"           # scripts -> br_autonomy -> br_stack -> src -> ws
FORK_SRC="${FORK_SRC:-$WSROOT/src/cartographer_e12}"
PATCH_DIR="${PATCH_DIR:-$WSROOT/docs/patches}"
BR_SRC="${BR_SRC:-$WSROOT/src}"
ROS_REV=743345256b43a7fd95765d40c7332b6f31ab66bb    # ros2/cartographer_ros, branch ros2
LIBDIR=usr/lib/x86_64-linux-gnu

SYS="$TARGET/sysroot"
mkdir -p "$TARGET"/{src,build,install,log} "$SYS/debs"
cd "$TARGET"

# Wait while less than 800 MB RAM is available.
wait_ram() { while [ "$(free -m | awk '/^Mem:/{print $7}')" -lt 800 ]; do echo "low RAM, waiting"; sleep 30; done; }

# 1. Dev packages (download only, unpack into the sysroot, no root)
if [ ! -f "$SYS/.done" ]; then
  ( cd "$SYS/debs" && apt-get download libabsl-dev liblua5.4-dev libcairo2-dev )
  for d in "$SYS"/debs/*.deb; do dpkg -x "$d" "$SYS"; done
  # pkg-config files: point prefix at the sysroot; cairo needs no private dev requirements
  sed -i "s|^prefix=/usr|prefix=$SYS/usr|" "$SYS/$LIBDIR"/pkgconfig/*.pc
  sed -i '/^Requires.private:/d' "$SYS/$LIBDIR"/pkgconfig/cairo*.pc
  # dev symlinks that point to runtime libs in /usr: make them absolute
  for l in "$SYS/$LIBDIR"/*.so; do
    [ -L "$l" ] && [ ! -e "$l" ] || continue
    t="$(readlink "$l")"
    [ -e "/$LIBDIR/$t" ] && ln -sfn "/$LIBDIR/$t" "$l"
  done
  # abslTargets.cmake checks the fully versioned file name
  for l in "$SYS/$LIBDIR"/libabsl_*.so; do
    real="$(readlink -f "$l")"; v="$l.20220623.0.0"
    [ -e "$v" ] || { [ -e "$real" ] && ln -sfn "$real" "$v"; }
  done
  touch "$SYS/.done"
fi

# 2. Environment file
cat > "$TARGET/env_carto.sh" <<ENV
# Source after /opt/ros/jazzy/setup.bash
export CARTO_WS="$TARGET"
export CMAKE_PREFIX_PATH="$SYS/usr:\${CMAKE_PREFIX_PATH:-}"
export PKG_CONFIG_PATH="$SYS/$LIBDIR/pkgconfig:\${PKG_CONFIG_PATH:-}"
export LD_LIBRARY_PATH="$SYS/$LIBDIR:\${LD_LIBRARY_PATH:-}"
export LIBRARY_PATH="$SYS/$LIBDIR:\${LIBRARY_PATH:-}"
export CPATH="$SYS/usr/include:$SYS/usr/include/lua5.4:$SYS/usr/include/x86_64-linux-gnu/lua5.4:$SYS/usr/include/x86_64-linux-gnu:\${CPATH:-}"
if [ -f "$TARGET/install/setup.bash" ]; then . "$TARGET/install/setup.bash"; fi
ENV

# 3. Sources: copy of the fork and cartographer_ros, then patches (copies only)
FORK_REV="$(git -C "$FORK_SRC" rev-parse --short HEAD)"
if [ -d "$TARGET/src/cartographer" ] && [ "$(git -C "$TARGET/src/cartographer" rev-parse --short HEAD)" != "$FORK_REV" ]; then
  echo "fork changed, refreshing the copy"; rm -rf "$TARGET/src/cartographer"
fi
[ -d "$TARGET/src/cartographer" ] || cp -a "$FORK_SRC" "$TARGET/src/cartographer"
echo "$FORK_REV" > "$TARGET/fork_commit.txt"
if [ ! -d "$TARGET/src/cartographer_ros" ]; then
  git clone --branch ros2 https://github.com/ros2/cartographer_ros "$TARGET/src/cartographer_ros"
  git -C "$TARGET/src/cartographer_ros" checkout -q "$ROS_REV"
fi
apply() {  # apply <repo> <patch>; skip if already applied
  if git -C "$1" apply --reverse --check "$2" 2>/dev/null; then echo "already applied: $(basename "$2")"
  else git -C "$1" apply "$2"; echo "applied: $(basename "$2")"; fi
}
for p in "$PATCH_DIR"/cartographer_e12_*.patch; do apply "$TARGET/src/cartographer" "$p"; done
for p in "$PATCH_DIR"/cartographer_ros_*.patch; do apply "$TARGET/src/cartographer_ros" "$p"; done
echo "fork commit built: $FORK_REV"

# 4. Build (one job, low priority)
set +u; . /opt/ros/jazzy/setup.bash; . "$TARGET/env_carto.sh"; set -u
export MAKEFLAGS=-j1
wait_ram
nice -n 10 /usr/bin/time -v colcon --log-base "$TARGET/log" build \
  --base-paths "$TARGET/src/cartographer" "$TARGET/src/cartographer_ros" \
  --build-base "$TARGET/build" --install-base "$TARGET/install" --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_GRPC=OFF -DBUILD_TESTING=OFF \
               "-DCMAKE_PREFIX_PATH=$SYS/usr;/opt/ros/jazzy"

# 5. Optional check: our localization client against the built messages.
# Off by default. It goes to its own folder, so old copies of our packages
# never sit next to cartographer (they would shadow ~/br_stack/install).
if [ -n "${WITH_OVERLAY:-}" ]; then
  set +u; . "$TARGET/install/setup.bash"; set -u
  wait_ram
  nice -n 10 colcon --log-base "$TARGET/overlay_check/log" build \
    --base-paths "$BR_SRC/br_stack" "$BR_SRC/iRob_bot_ros2/irob_msgs" \
    --build-base "$TARGET/overlay_check/build" --install-base "$TARGET/overlay_check/install" --parallel-workers 1 \
    --packages-up-to br_autonomy --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
fi
echo "done. Use: source /opt/ros/jazzy/setup.bash; source $TARGET/env_carto.sh"
