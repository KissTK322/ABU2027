// BR trajectory maker node, poses (waypoints) in, interpolated and smoothed path out
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "br_traj/br_traj_node.hpp"

BrTrajNode::BrTrajNode(const rclcpp::NodeOptions& options) : Node("br_traj", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting BR trajectory maker..."
	);

	// off by default so waypoints stay on the cell centres (the E12 node defaults to true)
	declare_parameter("smooth", false);
	get_parameter("smooth", bSmooth);

	declare_parameter("ccma_w_ma", 300);
	get_parameter("ccma_w_ma", i32WMa);

	declare_parameter("ccma_w_cc", 3);
	get_parameter("ccma_w_cc", i32WCc);

	// 20 and 20.0 are both accepted
	rcl_interfaces::msg::ParameterDescriptor descAnyNumber;
	descAnyNumber.dynamic_typing = true;
	declare_parameter("points_per_meter", rclcpp::ParameterValue(20.0), descAnyNumber);
	const rclcpp::Parameter pointsPerMeter = get_parameter("points_per_meter");
	f64PointsPerMeter = (pointsPerMeter.get_type() == rclcpp::PARAMETER_INTEGER) ?
		static_cast<double>(pointsPerMeter.as_int()) : pointsPerMeter.as_double();

	declare_parameter("frame_id", "map");
	get_parameter("frame_id", sFrameId);

	// Pub, the preview paths are for rViz
	pubPath =
		create_publisher<nav_msgs::msg::Path>("path", 10);
	pubLinearPreview =
		create_publisher<nav_msgs::msg::Path>("interpolated_path", 10);
	pubSmoothPreview =
		create_publisher<nav_msgs::msg::Path>("smooth_path", 10);

	// Sub
	subPoses =
		create_subscription<nav_msgs::msg::Path>(
			"poses",
			10,
			std::bind(
				&BrTrajNode::traj_posesCallback,
				this,
				std::placeholders::_1)
		);

	subGoalPose =
		create_subscription<geometry_msgs::msg::PoseStamped>(
			"/goal_pose",
			10,
			std::bind(
				&BrTrajNode::traj_goalPoseCallback,
				this,
				std::placeholders::_1)
		);

	linearPathMsg.header.frame_id = sFrameId;
	smoothPathMsg.header.frame_id = sFrameId;

	RCLCPP_INFO(
		this->get_logger(),
		"BR trajectory maker started!"
	);
}

br_traj::Waypoint BrTrajNode::traj_getWaypoint(const geometry_msgs::msg::Pose& pose){
	const auto& q = pose.orientation;
	br_traj::Waypoint wp;
	wp.x = pose.position.x;
	wp.y = pose.position.y;
	wp.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	return wp;
}

// Poses (waypoints) from the behavior tree, whole list in one go
void BrTrajNode::traj_posesCallback(const nav_msgs::msg::Path::SharedPtr msg){
	RCLCPP_INFO(this->get_logger(), "Received Waypoints");
	if(msg->poses.size() < 2){
		RCLCPP_ERROR(this->get_logger(), "Received waypoint less than two points!");
		return;
	}

	tWaypoints.clear();
	for(const auto& ps : msg->poses)
		tWaypoints.push_back(traj_getWaypoint(ps.pose));

	traj_interpolatePoints();
	// smoothPathMsg is the linear path when smooth is off
	pubPath->publish(smoothPathMsg);
}

// Single pose from rViz, added to the list and shown as preview only
void BrTrajNode::traj_goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
	RCLCPP_INFO(this->get_logger(), "Received Pose");
	tWaypoints.push_back(traj_getWaypoint(msg->pose));
	traj_interpolatePoints();
}

nav_msgs::msg::Path BrTrajNode::traj_makePath(const std::vector<br_traj::Waypoint>& pts, const rclcpp::Time& stamp){
	nav_msgs::msg::Path path;
	path.header.frame_id = sFrameId;
	path.header.stamp = stamp;
	path.poses.resize(pts.size());
	for(size_t i = 0; i < pts.size(); i++){
		path.poses[i].header = path.header;
		path.poses[i].pose.position.x = pts[i].x;
		path.poses[i].pose.position.y = pts[i].y;
		path.poses[i].pose.orientation.z = std::sin(pts[i].yaw / 2.0);
		path.poses[i].pose.orientation.w = std::cos(pts[i].yaw / 2.0);
	}
	return path;
}

void BrTrajNode::traj_interpolatePoints(){
	const rclcpp::Time stamp = this->now();
	linearPathMsg = nav_msgs::msg::Path();
	smoothPathMsg = nav_msgs::msg::Path();
	linearPathMsg.header.frame_id = sFrameId;
	linearPathMsg.header.stamp = stamp;
	smoothPathMsg.header = linearPathMsg.header;

	if(tWaypoints.size() >= 2){
		const auto linear = br_traj::interpolate(tWaypoints, f64PointsPerMeter, false);
		linearPathMsg = traj_makePath(linear, stamp);
		if(bSmooth)
			smoothPathMsg = traj_makePath(
				br_traj::interpolate(tWaypoints, f64PointsPerMeter, true, i32WMa, i32WCc),
				stamp
			);
		else
			smoothPathMsg = linearPathMsg;

		RCLCPP_DEBUG(this->get_logger(), "Interpolated path length: %zu", linearPathMsg.poses.size());
	}
	traj_publishPreview();
}

// Preview topics cost nothing when nobody (rViz) listens
void BrTrajNode::traj_publishPreview(){
	if(pubLinearPreview->get_subscription_count() > 0)
		pubLinearPreview->publish(linearPathMsg);
	if(pubSmoothPreview->get_subscription_count() > 0)
		pubSmoothPreview->publish(smoothPathMsg);
}
