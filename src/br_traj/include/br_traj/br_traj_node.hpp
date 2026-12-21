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
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "br_traj/grid_check.hpp"
#include "br_traj/interpolate.hpp"

class BrTrajNode : public rclcpp::Node{

	public:

	BrTrajNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	// true when at least one tier grid has arrived
	bool hasGrid() const { return bHaveMap[0] || bHaveMap[1] || bHaveMap[2]; }

	private:

	// Pub
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubLinearPreview;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubSmoothPreview;

	// Sub
	rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subPoses;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subGoalPose;
	rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subGrid[3];

	// Tier grids from the planner (ground, L1, L2), empty until they arrive
	br_traj::TierMap tTierMaps[3];
	bool bHaveMap[3] = {false, false, false};

	// Waypoints kept from the last poses (or the goal_pose clicks)
	std::vector<br_traj::Waypoint> tWaypoints;
	nav_msgs::msg::Path linearPathMsg;
	nav_msgs::msg::Path smoothPathMsg;

	/* PARAMETERS */
	bool bSmooth;
	int i32WMa;
	int i32WCc;
	bool bDedupe;
	bool bGridCheck;
	int i32Taper;
	double f64ClearRadius;
	double f64PointsPerMeter;
	std::string sFrameId;

	void traj_posesCallback(const nav_msgs::msg::Path::SharedPtr msg);
	void traj_gridCallback(size_t tier, const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
	void traj_goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
	void traj_interpolatePoints();
	void traj_publishPreview();
	std::vector<br_traj::Waypoint> traj_checkSmooth(const std::vector<br_traj::Waypoint>& raw, const std::vector<br_traj::Waypoint>& smooth);
	nav_msgs::msg::Path traj_makePath(const std::vector<br_traj::Waypoint>& pts, const rclcpp::Time& stamp);
	br_traj::Waypoint traj_getWaypoint(const geometry_msgs::msg::Pose& pose);
};

#endif // BR_TRAJ_BR_TRAJ_NODE_HPP
