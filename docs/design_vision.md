# br_vision design (M4)

Camera side of the BR. C++ only, OpenCV 4.6 (`cv::aruco` is installed here), ROS 2 Jazzy.
Same package layout and style as the other br packages (see `style_guide.md`).

## Why we need it

1. **Sky colour on tower tops.** A Sky block scores for the colour that faces up (rulebook 8.3). The mandate check
   and tie-break rule 2 (more own-colour Sky tops) need it. Today the world model assumes the colour we placed and
   cannot see a flip by the other team. Lidar cannot see colour. This is the main job of the camera.
2. **Transfer Area check.** Count Earth / Sky blocks the TR dropped, as a second opinion next to the lidar
   `transfer_perception` (lidar sees shape, camera sees colour, so we know Earth vs Sky better).
3. **ArUco** for bench tests and calibration checks (same as the mobile robot project). Not used in the match.
4. Frames for the web Camera page (MJPEG is done in `br_web`, we only publish a small image).

## Package

```
br_vision/
  include/br_vision/   colour_detector.hpp  sky_top_checker.hpp  aruco_detector.hpp  camera_model.hpp
  src/                 colour_detector.cpp  sky_top_checker.cpp  aruco_detector.cpp  camera_model.cpp
                       br_vision_node.cpp   (node class BrVisionNode, main)
  params/              br_vision.yaml  camera_c270_1280x720.yaml (copy of the mobile robot calibration)
  launch/              br_vision.launch.xml
  test/                test_colour_detector.cpp  test_sky_top_checker.cpp  test_aruco.cpp  test_camera_model.cpp
                       synthetic image helpers (draw boxes, tags, noise, blur, light change with OpenCV)
  README.md
```

The detectors are plain C++ classes with no ROS, so the tests run on synthetic images and the same code runs on
the robot and in the sim.

## Interfaces

- In: `image_raw` (`sensor_msgs/Image`, SensorDataQoS), `camera_info`, TF `map -> camera_link`,
  `/br/world` (to know where towers are).
- Out:
  - `/br/vision/sky_tops` (new msg `br_interfaces/SkyTopArray`: spot_id, colour {unknown, red, blue},
    confidence, stamp). Only for spots inside the camera view (projected with the camera model).
  - `/br/vision/transfer` (`br_interfaces/TransferAreaState`, same msg as the lidar one, `source` field added
    or a separate topic) with n_earth, n_sky and colours.
  - `/br/vision/debug_image` small (320x180) annotated image, only when someone subscribes.
  - `/br/vision/aruco` only in `mode: aruco`.
- br_autonomy uses `sky_tops` to update `Spot.top_colour` (new field) with a simple vote over the last N frames,
  never from one frame. If no data, the world keeps the assumed colour (today's behaviour).

## How detection works (keep it simple)

- **Project, then look.** For each tower spot in view, project the expected top face (cube top at known height
  from the field YAML and the tower height in the world) into the image with the camera model. Check colour only
  inside that polygon. No search over the whole image. This is cheap and robust.
- **Colour.** HSV thresholds for red (two hue ranges) and blue, from the field colour table (Sec. 14 RGB values) as
  defaults, tunable in yaml. Decide by the ratio of red/blue pixels in the polygon with a minimum pixel count and
  a margin, else `unknown`.
- **Transfer Area.** Project the Transfer Area box, find blobs by colour, size from the known distance tells
  350 mm Earth from 200 mm Sky.
- **ArUco.** `cv::aruco::detectMarkers` with DICT_ARUCO_ORIGINAL (as in the mobile robot), pose with the calibration.

## CPU budget (Orange Pi 5 Pro)

- Camera 640x360 at 10 fps for detection (720p only for calibration). Process only ROI polygons.
- `cv::setNumThreads(1)`, no per-frame allocation (reuse Mats), skip frames when the robot is still busy and the
  last result is fresh. Target < 5 % of one core at 10 fps. Measure with the same method as the other packages.
- No processing when nothing subscribes and the BR does not need it (on demand from br_autonomy: only near the
  Transfer Area or near towers).

## Sim

- In `br_gz` a camera sensor with the same intrinsics (from the yaml) and mount pose (`camera_mount` in yaml:
  xyz, rpy on `base_link`) publishes `image_raw` and `camera_info` through `ros_gz_bridge`.
- If Gazebo rendering does not work on this machine, a CPU fallback node `br_fake_camera` draws the field floor
  colours, blocks and tower tops from the sim world state with OpenCV and the same camera model, so the vision
  pipeline is testable end to end. State in the docs which one was used.
- RViz: show `debug_image` and a frustum marker (`camera_fov` lines) from the camera model. The web Match page
  draws the same frustum as a cone on the field.

## Tests (acceptance)

- Synthetic red and blue tops at several distances, angles, light levels and blur: colour correct >= 95 %,
  never the wrong colour with confidence > 0.6 (unknown is allowed).
- A half-hidden top (occlusion 50 %) gives unknown or the correct colour.
- Projection test: a known 3D point projects to the expected pixel within 1 px.
- ArUco: a rendered tag is found and its pose is within 1 cm / 1 deg.
- Timing: one frame with 4 towers + transfer area < 3 ms on x86 Release.
- Node test: feed images, see `sky_tops` messages.

## Open points

- The real BR camera model and mount are unknown. Defaults: the C270 calibration from the mobile robot project,
  mount 0.4 m high, 30 deg down. Must be replaced with the real values.
- Real block colours under venue light: thresholds need a check with real blocks.
