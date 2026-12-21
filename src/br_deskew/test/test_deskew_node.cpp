// BR deskew node test, in-process: odometry and scan in, deskewed scan out
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <cmath>
#include <memory>

#include <gtest/gtest.h>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// tf2 lib
#include <tf2_ros/static_transform_broadcaster.h>

#include "br_deskew/br_deskew_node.hpp"
#include "synth_scan.hpp"

using namespace synth;

namespace{

const double kT0 = 1000.0;		// scan end (s)
const double kLatency = 0.02;

sensor_msgs::msg::PointCloud2 cloudMsg(const std::vector<uint8_t> &d, double stamp){
	sensor_msgs::msg::PointCloud2 m;
	m.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
	m.header.frame_id = "laser_cloud";
	m.height = 1;
	m.width = static_cast<uint32_t>(d.size() / 24);
	const char *names[5] = {"x", "y", "z", "intensity", "ring"};
	const uint32_t offs[5] = {0, 4, 8, 12, 16};
	const uint8_t types[5] = {7, 7, 7, 7, 4};
	for(int i = 0; i < 5; i++){
		sensor_msgs::msg::PointField f;
		f.name = names[i];
		f.offset = offs[i];
		f.datatype = types[i];
		f.count = 1;
		m.fields.push_back(f);
	}
	m.is_bigendian = false;
	m.point_step = 24;
	m.row_step = static_cast<uint32_t>(d.size());
	m.is_dense = false;
	m.data = d;
	return m;
}

// Runs a node with the given params, returns the output cloud (or null)
sensor_msgs::msg::PointCloud2::SharedPtr runNode(
	bool enable, bool fix_stamp, const tMotion &mot, const std::vector<uint8_t> &scan, bool with_odom
){
	rclcpp::NodeOptions opt;
	opt.append_parameter_override("enable", enable);
	opt.append_parameter_override("fix_stamp", fix_stamp);
	opt.append_parameter_override("latency", kLatency);
	opt.append_parameter_override("cloud_topic", "t_cloud");
	opt.append_parameter_override("odom_topic", "t_odom");
	opt.append_parameter_override("out_topic", "t_out");
	auto node = std::make_shared<br_rbc_deskew>(opt);
	auto helper = std::make_shared<rclcpp::Node>("deskew_test_helper");

	// base_link <- laser_cloud: yaw 90 deg, 0.1 0 0.3 m
	tf2_ros::StaticTransformBroadcaster bc(helper);
	geometry_msgs::msg::TransformStamped tf;
	tf.header.frame_id = "base_link";
	tf.child_frame_id = "laser_cloud";
	tf.transform.translation.x = 0.1;
	tf.transform.translation.z = 0.3;
	tf.transform.rotation.z = std::sin(M_PI / 4.0);
	tf.transform.rotation.w = std::cos(M_PI / 4.0);
	bc.sendTransform(tf);

	auto pubOdom = helper->create_publisher<nav_msgs::msg::Odometry>("t_odom", rclcpp::QoS(10).best_effort());
	auto pubCloud = helper->create_publisher<sensor_msgs::msg::PointCloud2>("t_cloud", rclcpp::SensorDataQoS());
	sensor_msgs::msg::PointCloud2::SharedPtr got;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		"t_out", rclcpp::SensorDataQoS(),
		[&got](sensor_msgs::msg::PointCloud2::SharedPtr m){ got = m; }
	);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(node);
	ex.add_node(helper);
	auto spin = [&](double sec){
		const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(sec * 1000));
		while(std::chrono::steady_clock::now() < end)
			ex.spin_some(std::chrono::milliseconds(10));
	};
	// discovery
	for(int i = 0; i < 100 && (pubCloud->get_subscription_count() == 0 || pubOdom->get_subscription_count() == 0
		|| sub->get_publisher_count() == 0); i++)
		spin(0.05);
	spin(0.3);

	if(with_odom){
		for(double t = -1.0; t <= 0.0 + 1e-9; t += 0.02){
			nav_msgs::msg::Odometry o;
			o.header.stamp = rclcpp::Time(static_cast<int64_t>((kT0 + t) * 1e9));
			const br::tPose2 p = mot.at(t);
			o.pose.pose.position.x = p.x;
			o.pose.pose.position.y = p.y;
			o.pose.pose.orientation.z = std::sin(p.th / 2.0);
			o.pose.pose.orientation.w = std::cos(p.th / 2.0);
			o.twist.twist.linear.x = mot.vx;
			o.twist.twist.linear.y = mot.vy;
			o.twist.twist.angular.z = mot.w;
			pubOdom->publish(o);
		}
		spin(0.3);
	}
	pubCloud->publish(cloudMsg(scan, kT0 + kLatency));
	for(int i = 0; i < 100 && !got; i++)
		spin(0.05);
	return got;
}

br::tMount mountOf(){
	br::tMount m;
	// Rz(90 deg)
	m.r[0] = 0; m.r[1] = -1; m.r[3] = 1; m.r[4] = 0;
	m.t[0] = 0.1; m.t[2] = 0.3;
	return m;
}

}

TEST(DeskewNode, StampAndWall){
	tRoom room;
	tMotion mot;
	mot.pose_end.x = 1.0;
	mot.pose_end.y = 0.5;
	mot.pose_end.th = 0.3;
	mot.vx = 1.5;
	mot.w = 1.0;
	const std::vector<uint8_t> scan = makeScan(room, mot, mountOf(), tScanCfg());
	auto out = runNode(true, true, mot, scan, true);
	ASSERT_TRUE(out);
	EXPECT_EQ(out->header.frame_id, "base_link");
	EXPECT_NEAR(rclcpp::Time(out->header.stamp).seconds(), kT0, 1e-6);
	ASSERT_EQ(out->width, scan.size() / 24);
	EXPECT_LT(maxWallError(room, mot, out->data.data(), out->width, out->point_step), 0.01);
}

TEST(DeskewNode, StampKeptWhenFixStampOff){
	tRoom room;
	tMotion mot;
	mot.vx = 1.0;
	const std::vector<uint8_t> scan = makeScan(room, mot, mountOf(), tScanCfg());
	auto out = runNode(true, false, mot, scan, true);
	ASSERT_TRUE(out);
	EXPECT_NEAR(rclcpp::Time(out->header.stamp).seconds(), kT0 + kLatency, 1e-6);
}

TEST(DeskewNode, DisabledPassesTheCloudOn){
	tRoom room;
	tMotion mot;
	mot.vx = 1.0;
	const std::vector<uint8_t> scan = makeScan(room, mot, mountOf(), tScanCfg());
	auto out = runNode(false, true, mot, scan, true);
	ASSERT_TRUE(out);
	EXPECT_EQ(out->header.frame_id, "laser_cloud");
	EXPECT_NEAR(rclcpp::Time(out->header.stamp).seconds(), kT0 + kLatency, 1e-6);
	EXPECT_EQ(out->data, scan);
}

TEST(DeskewNode, NoOdometryStillPublishes){
	tRoom room;
	tMotion mot;
	mot.vx = 1.0;
	const std::vector<uint8_t> scan = makeScan(room, mot, mountOf(), tScanCfg());
	auto out = runNode(true, true, mot, scan, false);
	ASSERT_TRUE(out);
	EXPECT_EQ(out->header.frame_id, "base_link");
	EXPECT_NEAR(rclcpp::Time(out->header.stamp).seconds(), kT0, 1e-6);
}

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	::testing::InitGoogleTest(&argc, argv);
	const int r = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return r;
}
