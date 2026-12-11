#ifndef BR_TRAJ_BR_TRAJ_NODE_HPP
#define BR_TRAJ_BR_TRAJ_NODE_HPP

#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

// Nav lib
#include <nav_msgs/msg/path.hpp>

// Geometry lib
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "br_traj/interpolate.hpp"

class BrTrajNode : public rclcpp::Node{

	public:

	BrTrajNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	private:

	// Pub
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubLinearPreview;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubSmoothPreview;

	// Sub
	rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subPoses;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subGoalPose;

	// Waypoints kept from the last poses (or the goal_pose clicks)
	std::vector<br_traj::Waypoint> tWaypoints;
	nav_msgs::msg::Path linearPathMsg;
	nav_msgs::msg::Path smoothPathMsg;

	/* PARAMETERS */
	bool bSmooth;
	int i32WMa;
	int i32WCc;
	double f64PointsPerMeter;
	std::string sFrameId;

	void traj_posesCallback(const nav_msgs::msg::Path::SharedPtr msg);
	void traj_goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
	void traj_interpolatePoints();
	void traj_publishPreview();
	nav_msgs::msg::Path traj_makePath(const std::vector<br_traj::Waypoint>& pts, const rclcpp::Time& stamp);
	br_traj::Waypoint traj_getWaypoint(const geometry_msgs::msg::Pose& pose);
};

#endif // BR_TRAJ_BR_TRAJ_NODE_HPP
