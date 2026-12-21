#ifndef BR_DESKEW_BR_DESKEW_NODE_HPP
#define BR_DESKEW_BR_DESKEW_NODE_HPP

// BR lidar deskew node
// Robot Club KMITL (RB27) BR team

#include <map>
#include <memory>
#include <string>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// tf2 lib
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "br_deskew/deskew_core.hpp"
#include "br_deskew/odom_buffer.hpp"

class br_rbc_deskew : public rclcpp::Node{

	public:

	br_rbc_deskew(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());

	private:

	// Pub
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCloud;

	// Sub
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subCloud;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;

	// tf2
	std::shared_ptr<tf2_ros::Buffer> tfBuffer;
	std::shared_ptr<tf2_ros::TransformListener> tfListener;

	sensor_msgs::msg::PointCloud2 msgCloud;
	br::OdomBuffer odomBuf;
	br::Deskewer deskewer;
	br::tDeskewCfg tCfg;
	std::map<std::string, br::tMount> mountCache;

	/* PARAMETERS */
	std::string sBaseFrameId;
	std::string sMode;
	bool bEnable = true;
	bool bDeskew = true;
	bool bFixStamp = true;
	double f64Latency = 0.0;
	double f64OdomWindow = 1.0;

	uint32_t u32Scans = 0;
	uint32_t u32NoOdom = 0;

	void deskew_cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
	void deskew_odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
	bool deskew_getMount(const std::string &frame, br::tMount &mnt);
};

#endif
