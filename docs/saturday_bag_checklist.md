# Saturday test: record bags for the map and the localization

Goal: real data from the WLR-722Z, its IMU and the wheel odometry while the robot drives around and under
the L1 slope. With these bags we make the real map later (offline Cartographer), check the lidar stamp
delay, and try deskew / EKF on real data. Driving the robot is the seniors' job; we only record.

## Before (at home)
- Laptop or the Orange Pi: free disk >= 20 GB (`df -h ~`). A bag is about 1.5 GB per minute
  (9,600 points x 5 Hz plus IMU 200 Hz).
- Same ROS_DOMAIN_ID as the robot, `ros2 topic list` shows the robot topics over the network
  (or record on the Orange Pi itself, better: no Wi-Fi drops).
- Tape measure, phone (photos + video of each run), this checklist.

## Check the topics first (robot on, standing still)
```bash
ros2 topic hz /cloud
```
```bash
ros2 topic hz /imu
```
```bash
ros2 topic hz /odom
```
```bash
ros2 run tf2_ros tf2_echo odom base_link
```
Expected: `/cloud` 5 Hz, `/imu` about 200 Hz, `/odom` (wheel odometry) at the controller rate, a TF
odom -> base_link. Write down the real rates and the topic names if they differ (the IMU calibration
needs the robot still for 5 s after the driver starts).

## Record (one bag per run)
```bash
ros2 bag record -o ~/bags/sat_$(date +%H%M%S) /cloud /imu /odom /tf /tf_static
```
Add `/cmd_vel` and the tracker status topic if they exist (helps to see slip).

## Runs (say the run name into the phone video at the start)
1. **still**: robot still 30 s (IMU bias, lidar noise).
2. **slow loop**: ground lap at about 0.3-0.5 m/s, both directions, pass the same places twice.
3. **under the slope**: drive slowly under the L1 slope and out again, 2-3 times.
4. **turns**: turn in place left and right, slow then fast (deskew test).
5. **fast straight**: 3-5 m straight at the fastest safe speed, back again.
6. **ramp** (only if the seniors drive it): up and down the ramp, yaw on the ramp axis.
Between runs: stop the bag (Ctrl+C), wait for "Closed", start the next one.

## Measure with tape (photos too)
- Lidar optical centre height above the floor, and is it level (phone level app on the lidar top).
- Lidar position from the robot centre (x forward, y left).
- Robot outer size (with bumpers), wheel diameter.
- Motor: rpm, encoder ppr and on which shaft (motor or wheel), gear ratio.
- Start and end position of each run on the floor (tape marks) so we can check the odometry drift.

## After
- Copy the bags home (`~/br_stack/bags_real/2026-12-19/`), with a text file: run name, what was done,
  speeds, anything odd.
- Do not delete the bags from the robot until the copy is checked (`ros2 bag info <bag>`).
