// BR deskew load generator and loop check
// Robot Club KMITL (RB27) BR team
// load (default): 5 Hz scan (9600 points), 50 Hz odometry on bench_cloud, bench_odom
//   run br_deskew with those topics and read its CPU
// loop:=true: gz like raw scan on /cloud_raw, truth odometry on /odom, /odom_wheel,
//   run br_gz_cloud_filter (driver_like, skew) and br_deskew (cloud_topic /cloud),
//   bench prints the wall error of /cloud_deskew

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// tf2 lib
#include <tf2_ros/static_transform_broadcaster.h>

#include "synth_scan.hpp"

static void fillFields(sensor_msgs::msg::PointCloud2 &m, int nfield){
	const char *names[5] = {"x", "y", "z", "intensity", "ring"};
	const uint32_t offs[5] = {0, 4, 8, 12, 16};
	const uint8_t types[5] = {7, 7, 7, 7, 4};
	for(int i = 0; i < nfield; i++){
		sensor_msgs::msg::PointField f;
		f.name = names[i];
		f.offset = offs[i];
		f.datatype = types[i];
		f.count = 1;
		m.fields.push_back(f);
	}
}

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto node = std::make_shared<rclcpp::Node>("br_deskew_bench");
	node->declare_parameter("loop", false);
	node->declare_parameter("vx", 1.0);
	node->declare_parameter("w", 0.5);
	node->declare_parameter("tilt", 0.0);
	const bool bLoop = node->get_parameter("loop").as_bool();
	const double tilt = node->get_parameter("tilt").as_double();
	synth::tMotion mot;
	mot.vx = node->get_parameter("vx").as_double();
	mot.w = node->get_parameter("w").as_double();
	mot.pose_end.x = 1.0;
	mot.pose_end.y = 0.5;
	mot.pose_end.th = 0.3;
	synth::tRoom room;

	tf2_ros::StaticTransformBroadcaster bc(node);
	geometry_msgs::msg::TransformStamped tf;
	tf.header.frame_id = "base_link";
	tf.child_frame_id = bLoop ? "lidar_link" : "laser_cloud";
	tf.transform.translation.z = bLoop ? 0.0 : 0.5;
	tf.transform.rotation.y = std::sin(tilt / 2.0);
	tf.transform.rotation.w = std::cos(tilt / 2.0);
	bc.sendTransform(tf);

	const rclcpp::Time t0 = node->now();
	auto poseAt = [&](const rclcpp::Time &t){
		return mot.at((t - t0).seconds());
	};

	auto pubOdom = node->create_publisher<nav_msgs::msg::Odometry>(bLoop ? "/odom" : "bench_odom", rclcpp::QoS(10).best_effort());
	auto pubWheel = node->create_publisher<nav_msgs::msg::Odometry>("/odom_wheel", rclcpp::QoS(10).best_effort());
	auto tOdom = node->create_wall_timer(std::chrono::milliseconds(10), [&](){
		nav_msgs::msg::Odometry o;
		o.header.stamp = node->now();
		const br::tPose2 p = poseAt(o.header.stamp);
		o.pose.pose.position.x = p.x;
		o.pose.pose.position.y = p.y;
		o.pose.pose.orientation.z = std::sin(p.th / 2.0);
		o.pose.pose.orientation.w = std::cos(p.th / 2.0);
		o.twist.twist.linear.x = mot.vx;
		o.twist.twist.angular.z = mot.w;
		pubOdom->publish(o);
		if(bLoop)
			pubWheel->publish(o);
	});

	sensor_msgs::msg::PointCloud2 m;
	m.height = 1;
	m.is_dense = false;
	rclcpp::TimerBase::SharedPtr tCloud;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
	double worst = 0.0;
	double stampErr = 0.0;
	int cnt = 0;
	rclcpp::Time lastRaw(0, 0, RCL_ROS_TIME);

	if(bLoop){
		m.header.frame_id = "lidar_link";
		fillFields(m, 4);
		m.point_step = 16;
		auto pubRaw = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_raw", rclcpp::SensorDataQoS());
		tCloud = node->create_wall_timer(std::chrono::milliseconds(200), [&, pubRaw](){
			const rclcpp::Time now = node->now();
			if((now - t0).seconds() < 2.0)
				return;
			const std::vector<uint8_t> d = synth::makeGzScan(room, poseAt(now), tilt);
			m.header.stamp = now;
			m.width = 600;
			m.height = 16;
			m.row_step = static_cast<uint32_t>(d.size());
			m.data = d;
			lastRaw = now;
			pubRaw->publish(m);
		});
		sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
			"/cloud_deskew", rclcpp::SensorDataQoS(),
			[&](sensor_msgs::msg::PointCloud2::SharedPtr c){
				synth::tMotion at = mot;
				at.pose_end = poseAt(rclcpp::Time(c->header.stamp));
				const double e = synth::maxWallError(room, at, c->data.data(), c->width, c->point_step);
				// out stamp must be the raw stamp (scan end)
				const double se = std::fabs((rclcpp::Time(c->header.stamp) - lastRaw).seconds());
				worst = std::fmax(worst, e);
				stampErr = std::fmax(stampErr, se);
				cnt++;
				std::printf("scan %d wall error max %.4f m (worst %.4f), stamp %.4f s from the raw stamp, frame %s\n",
					cnt, e, worst, se, c->header.frame_id.c_str());
				std::fflush(stdout);
			}
		);
	}else{
		br::tMount mnt;
		const std::vector<uint8_t> scan = synth::makeScan(room, mot, mnt, synth::tScanCfg());
		m.header.frame_id = "laser_cloud";
		fillFields(m, 5);
		m.width = static_cast<uint32_t>(scan.size() / 24);
		m.point_step = 24;
		m.row_step = static_cast<uint32_t>(scan.size());
		m.data = scan;
		auto pubCloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("bench_cloud", rclcpp::SensorDataQoS());
		tCloud = node->create_wall_timer(std::chrono::milliseconds(200), [&, pubCloud](){
			m.header.stamp = node->now();
			pubCloud->publish(m);
		});
	}
	rclcpp::spin(node);
	rclcpp::shutdown();
}
