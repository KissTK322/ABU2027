# br_deskew

Lidar deskew for the E12 WLR-722Z driver (`wlr722z_ros2`, `wlr_ros2.cpp`). The driver sends one PointCloud2 per
scan (x, y, z, intensity, ring, 9600 points, 600 packets of 16 rings, 5 Hz) with no time per point and stamps
the whole scan with `now()` after the last packet. At 1 m/s the scan is bent by 0.2 m and the stamp is late.

`br_deskew` gives every point a time from its azimuth, moves it with the odometry to the pose of the base at the
scan end and publishes the cloud in the base frame with the stamp of the scan end.

How the time of a point is found: the driver pushes the points packet by packet, the azimuth grows with the packet
(0.6 deg per packet, 600 packets are one turn). The node takes the azimuth of every point (`atan2(y, -x)` minus the
horizontal offset of its ring) and unwraps it forward along the cloud. Time comes from the part of the turn between the point and
the last packet (= scan end = header stamp - `latency`); packets without a point at the ends are split half to each end. When
the first packet azimuth is known (`start_azimuth`, or learned from a scan that covers a turn) the azimuth alone gives the time,
so a scan with points in a small sector works too. The
motion between the point time and the scan end comes from the odometry (`mode: interpolate`, poses between the
samples, or `mode: velocity`, constant twist at the scan end). The motion is planar (x, y, yaw of the odometry).
Time slots are 0.33 ms, the math is in `include/br_deskew/deskew_core.hpp`, no ROS there.

Build :
```
colcon build --packages-select br_deskew --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Run :
```
ros2 launch br_deskew br_deskew.launch.xml cloud_topic:=cloud odom_topic:=odom
```
`br_robot.launch.xml` and `br_drive_gz.launch.xml` start it with `deskew:=true` (default false). Then the
localization reads `/cloud_deskew`.

Test : `colcon test --packages-select br_deskew` (walls of a synthetic room seen while moving at 1.0 / 1.5 m/s and
rotating, the error after deskew must be under 1 cm; the node test checks stamp and frame).
Load : `br_deskew_bench` (in the build folder) publishes a 9600 point scan at 5 Hz and odometry at 50 Hz.

## Related ROS topics

### Subscribed topics
- `cloud_topic` (`sensor_msgs/PointCloud2`) : scan of the driver, x y z float32, `ring` is used when it is there
- `odom_topic` (`nav_msgs/Odometry`) : wheel odometry or EKF, pose x y yaw and the twist in the base frame

### Published topics
- `out_topic` (`sensor_msgs/PointCloud2`) : same fields, points in `base_frame_id` at the scan end, stamp = scan end

## Parameter .yaml configurations

- `cloud_topic`, `odom_topic`, `out_topic`, `base_frame_id` : names (the lidar to base transform is read from tf once)
- `enable` : false passes the cloud on as it is
- `deskew` : false keeps the points where they are (frame and stamp change only)
- `fix_stamp` : false keeps the stamp of the driver
- `mode` : `interpolate` or `velocity`
- `scan_period` 0.2 s, `packets_per_scan` 600
- `start_azimuth` : azimuth of the first packet of a scan in rad (`atan2(y, -x)` in the lidar frame), 1000 = learn it from
  scans that cover a full turn (used when a scan has points in a small sector only, the sim lidar has many of them)
- `latency` : scan end = stamp - latency, the time from the last packet to the stamp, measure on the robot (0.01 is a guess)
- `odom_window` : seconds of odometry kept, `max_odom_extrapolation` : how far the last twist may be used

Without odometry (or with too few points for an azimuth) the cloud is still moved to the base frame and stamped,
and a warning is logged.

# TODO
- Start azimuth of the driver is not known, so a scan with empty packets at only one end is off by half the gap
  (25 and 40 empty packets: up to 3 cm at 2 rad/s). Check the real scans.
- Roll and pitch motion (ramp) is not used, the odometry is planar.
