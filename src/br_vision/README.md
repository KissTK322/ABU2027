# br_vision

Camera node of the BR. It reads the colour facing up on the Sky block of each tower, counts the Earth and Sky blocks
in the Transfer Area, and can find ArUco tags for bench tests. C++17, OpenCV 4.6 (`cv::aruco`), cv_bridge and
image_transport. The detectors (`camera_model`, `colour_detector`, `sky_top_checker`, `aruco_detector`) are plain C++
without ROS, the tests draw fake images with OpenCV. Design is in `docs/design_vision.md`.

How it looks: the tower spots come from `/br/world` and the field file of br_core. For each spot with a Sky block on
top, the top face is projected into the image with the camera model and the colour is read only inside that polygon
(HSV, red has two hue ranges). Not enough pixels or red and blue mixed gives `unknown`. The Transfer Area box is
projected the same way, colour blobs are found there, and the size of a blob at its distance says 350 mm Earth or
200 mm Sky. The camera pose is the TF `map -> camera_link`, or (no TF) the robot pose from `/br/world` plus the
mount in the yaml. A top face is only seen from above, so the camera must be higher than the top of the tower.

`SkyTopChecker::check` accepts camera images and known tower top poses; it returns no entry when a tower is outside
the view and `unknown`, red, or blue with confidence from 0 to 1 when it is visible. The polygon mask prevents red or
blue elsewhere in the image (for example a spectator shirt) from affecting the result. `checkHeld` accepts an image
ROI for the held block, splits it into left and right face halves, and reports the upward colour and whether a red or
blue team should rotate the block. The caller must align `left_half_is_up` to the current gripper pose. The existing
ROS message only carries tower spot IDs, colour, and confidence; the node publishes tower results on that message.
The node can also publish a configured held-block ROI in the same `SkyTopArray` using the ID `held_sky_block`.
Its `colour` is the colour currently facing up; compare this with the team's colour to decide whether to rotate.
Configure `held_sky_roi` and `held_sky_left_half_is_up` only after measuring the gripper view on the real camera.

Build :
```
colcon build --packages-up-to br_vision
```
Run :
```
ros2 launch br_vision br_vision.launch.xml image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info
```

## Related ROS topics
### Subscribed topics
- ```image_raw``` ```sensor_msgs::msg::Image``` camera image, SensorDataQoS, raw transport. 640x360 at 30 fps (goal), 720p costs 4 times more.
- ```camera_info``` ```sensor_msgs::msg::CameraInfo``` first message replaces the yaml calibration (scaled to the image size).
- ```/br/world``` ```br_interfaces::msg::WorldState``` tower heights and robot pose. Reliable, transient_local.
- ```/br/vision/enable``` ```std_msgs::msg::Bool``` from br_autonomy. false: the image subscription is closed, no CPU for images. On until the first message.
- TF ```map -> camera_link``` (ROS camera frame, x forward).
### Published topics
- ```/br/vision/sky_tops``` ```br_interfaces::msg::SkyTopArray``` colour (unknown, red, blue) and confidence of each tower top in the view. One message per processed frame.
- ```/br/vision/transfer``` ```br_interfaces::msg::TransferAreaState``` blocks counted by colour blobs. Only when the box is in the view and somebody subscribes.
- ```/br/vision/debug_image``` ```sensor_msgs::msg::Image``` 320x180 with the polygons, a box around every red or blue area, frames per second and time of one frame, only when somebody subscribes. The boxes know only the colour, a painted floor gets one too.
- ```/br/vision/camera_fov``` ```visualization_msgs::msg::Marker``` view lines for rViz.
- ```/br/vision/aruco``` ```geometry_msgs::msg::PoseArray``` and ```/br/vision/aruco_ids``` ```std_msgs::msg::Int32MultiArray``` only in ```mode: aruco```, poses in the optical frame.

The node does nothing when nobody subscribes (set ```always_on``` to change that) and skips frames faster than ```max_fps```.

## Parameter .yaml configurations
- ```mode``` ```sky``` or ```aruco```. ```always_on``` ```use_enable``` ```max_fps``` work control. ```use_enable: false``` ignores ```/br/vision/enable```.
- ```board_slowdown``` sim only: the node waits as if the board was this many times slower than the PC. 1.0 is off, keep it on the robot.
- ```map_frame_id``` ```camera_frame_id``` ```optical_frame_id``` ```use_tf``` ```field_file``` frames and data. ```use_tf: false``` forces the world pose and mount.
- ```mount_xyz``` ```mount_rpy``` camera on base_link. A guess, check on the robot. The default is 0.65 m above base_link (1.15 m above the floor, 0.25 m behind the middle of the robot, 20 deg down, placeholder), higher than a complete tower (0.9 m above the tier).
- ```camera_*``` calibration of the C270 at 1280x720 (`params/camera_c270_1280x720.yaml`), scaled in code to the real image size.
- ```red_h_max``` ```red_h_min2``` ```blue_h_min``` ```blue_h_max``` ```s_min``` ```v_min``` HSV thresholds. ```min_pixels``` ```min_frac``` ```other_ratio``` ```shrink``` decision rule.
- ```min_top_clearance``` required camera height above a tower top.
- ```search_m``` ```search_z``` the block is searched this far around its map position, because the robot pose is not exact. The picture must
  fit to a Sky block: one colour on top, another one around it, both colours on the sides (```half_sides```, placeholder). No fit: unknown.
- ```held_sky_roi``` image pixels ```[x, y, width, height]``` for the held block; zero width/height disables it.
  ```held_sky_left_half_is_up``` maps the ROI's left half to the upward face for the current gripper pose.
- ```min_blob_px``` Transfer Area blob size. ```aruco_marker_length``` black square side in m. ```debug_width``` ```debug_height``` ```fov_depth```.

## Tests
`colcon test --packages-select br_vision`. Synthetic images: red and blue tops in perspective, 4 distances, 3 angles,
5 light settings, blur and noise (colour correct and never a confident wrong colour), half hidden tops, projection
against the camera matrix, a rendered ArUco tag (pose within 1 cm and 1 deg), the Transfer Area count, the frame time
(asserted only in Release) and a node test with images in and `sky_tops` out. `test/synthetic_image_pub.cpp` is a
fake camera at 10 fps for measuring the CPU of the node.

# TODO
- Real block colours under venue light, thresholds are only checked on synthetic images. Tune HSV ranges and minimum pixel/fraction thresholds from camera samples; real white balance has not been measured.
- Camera calibration and mount are placeholders. The camera must be above the tower top (about 0.9 m above the L1 floor); with a 0.9 m tall robot this needs a raised camera mount. The camera has not been calibrated on the real robot.
- A tower hidden behind another tower is not detected. br_autonomy votes over several frames to cover this.
- Gazebo camera and `br_fake_camera` (design_vision.md, Sim) are not done.
- Lens distortion of the C270 calibration is large at the image edge, keep the towers near the middle.
