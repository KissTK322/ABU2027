#!/usr/bin/env bash
# Write the BR Robot desktop icon (Desktop and application menu). Safe to run again.
set -u

HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
LAUNCHER="${BR_LAUNCHER:-/home/ired/br_stack/ws/src/br_stack/br_launcher/br_launcher.sh}"
ICON_PNG="$HERE/icons/br_robot.png"
SRC_JPG="/home/ired/br_stack/ws/src/iRob_bot_ros2/irob_trajectory_maker/icons/classes/RobotClub.jpeg"
DESKTOP_DIR="${BR_DESKTOP_DIR:-$HOME/Desktop}"
APP_DIR="$HOME/.local/share/applications"
NAME="br-robot.desktop"

[ -x "$LAUNCHER" ] || chmod +x "$LAUNCHER"

# icon: keep the png that is there, else make it with ImageMagick, else a standard icon name
mkdir -p "$HERE/icons"
if [ ! -f "$ICON_PNG" ]; then
	CONVERT=""
	command -v magick >/dev/null && CONVERT="magick"
	command -v convert >/dev/null && CONVERT="convert"
	if [ -n "$CONVERT" ] && [ -f "$SRC_JPG" ]; then
		$CONVERT "$SRC_JPG" -resize 256x256 "$ICON_PNG" && echo "icon made: $ICON_PNG"
	fi
fi
if [ -f "$ICON_PNG" ]; then ICON="$ICON_PNG"; else ICON="applications-engineering"; echo "no png icon, using the standard icon name $ICON"; fi

mkdir -p "$DESKTOP_DIR" "$APP_DIR"
cat >"$DESKTOP_DIR/$NAME" <<EOT
[Desktop Entry]
Type=Application
Version=1.0
Name=BR Robot
Comment=Open the BR robot app (start demo, Gazebo, simulation from the web page)
Exec=$LAUNCHER --mode ui
Icon=$ICON
Terminal=false
Categories=Development;Science;
Actions=menu;stop;

[Desktop Action menu]
Name=Mode menu
Exec=$LAUNCHER

[Desktop Action stop]
Name=Stop everything
Exec=$LAUNCHER --mode stop
EOT
chmod +x "$DESKTOP_DIR/$NAME"
cp "$DESKTOP_DIR/$NAME" "$APP_DIR/$NAME"
chmod +x "$APP_DIR/$NAME"

# let the desktop trust the file (no "untrusted launcher" prompt)
if command -v gio >/dev/null; then
	gio set "$DESKTOP_DIR/$NAME" metadata::trusted true 2>/dev/null || echo "gio could not mark the file trusted"
fi
command -v update-desktop-database >/dev/null && update-desktop-database "$APP_DIR" 2>/dev/null

echo "desktop file: $DESKTOP_DIR/$NAME"
echo "menu copy:    $APP_DIR/$NAME"
