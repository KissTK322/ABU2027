// BR trajectory maker node, poses (waypoints) in, interpolated and smoothed path out
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "br_core/grid.hpp"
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

	// every joint waypoint once (a zero step looks like a turn to the tracker)
	declare_parameter("dedupe", true);
	get_parameter("dedupe", bDedupe);

	// smoothed points are checked against the tier grids (taper: samples blended back)
	declare_parameter("grid_check", true);
	get_parameter("grid_check", bGridCheck);
	declare_parameter("grid_taper", 10);
	get_parameter("grid_taper", i32Taper);

	// clearance radius, -1 = footprint radius from br_core grid_params.yaml
	declare_parameter("clear_radius", -1.0);
	get_parameter("clear_radius", f64ClearRadius);
	declare_parameter("grid_params_file", "");
	std::string sGridParams;
	get_parameter("grid_params_file", sGridParams);
	if(bSmooth && bGridCheck && f64ClearRadius < 0.0){
		f64ClearRadius = 0.40;
		try{
			if(sGridParams.empty())
				sGridParams = ament_index_cpp::get_package_share_directory("br_core") + "/config/grid_params.yaml";
			f64ClearRadius = br::GridParams::load(sGridParams).footprintRadius();
		}catch(const std::exception& e){
			RCLCPP_WARN(this->get_logger(), "grid_params not read (%s), clear_radius 0.40", e.what());
		}
	}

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

	// Tier grids for the smoothing check, the planner publishes them when somebody listens
	if(bSmooth && bGridCheck){
		const char* names[3] = {"grid/ground", "grid/L1", "grid/L2"};
		for(size_t t = 0; t < 3; t++)
			subGrid[t] = create_subscription<nav_msgs::msg::OccupancyGrid>(
				names[t],
				rclcpp::QoS(1).reliable().transient_local(),
				[this, t](const nav_msgs::msg::OccupancyGrid::SharedPtr msg){traj_gridCallback(t, msg);}
			);
	}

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

void BrTrajNode::traj_gridCallback(size_t tier, const nav_msgs::msg::OccupancyGrid::SharedPtr msg){
	br_traj::TierMap m;
	m.ox = msg->info.origin.position.x;
	m.oy = msg->info.origin.position.y;
	m.res = msg->info.resolution;
	m.nx = static_cast<int>(msg->info.width);
	m.ny = static_cast<int>(msg->info.height);
	if(m.res <= 0.0 || msg->data.size() != static_cast<size_t>(m.nx) * static_cast<size_t>(m.ny))
		return;
	m.blocked.resize(msg->data.size());
	for(size_t k = 0; k < msg->data.size(); k++)
		m.blocked[k] = (msg->data[k] != 0) ? 1 : 0;
	tTierMaps[tier] = std::move(m);
	bHaveMap[tier] = true;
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

// Keep the smoothed points only where the tier grids allow it (guardSmoothed)
std::vector<br_traj::Waypoint> BrTrajNode::traj_checkSmooth(const std::vector<br_traj::Waypoint>& raw, const std::vector<br_traj::Waypoint>& smooth){
	std::vector<br_traj::TierMap> maps;
	for(size_t t = 0; t < 3; t++)
		if(bHaveMap[t])
			maps.push_back(tTierMaps[t]);
	if(maps.empty()){
		RCLCPP_WARN(this->get_logger(), "No tier grid received, path is not smoothed");
		return raw;
	}
	int replaced = 0;
	auto out = br_traj::guardSmoothed(raw, smooth, maps, f64ClearRadius, i32Taper, &replaced);
	RCLCPP_INFO(this->get_logger(), "Smoothing: %d of %zu points kept on the raw path", replaced, raw.size());
	return out;
}

void BrTrajNode::traj_interpolatePoints(){
	const rclcpp::Time stamp = this->now();
	linearPathMsg = nav_msgs::msg::Path();
	smoothPathMsg = nav_msgs::msg::Path();
	linearPathMsg.header.frame_id = sFrameId;
	linearPathMsg.header.stamp = stamp;
	smoothPathMsg.header = linearPathMsg.header;

	if(tWaypoints.size() >= 2){
		const auto linear = br_traj::interpolate(tWaypoints, f64PointsPerMeter, false, i32WMa, i32WCc, bDedupe);
		linearPathMsg = traj_makePath(linear, stamp);
		if(bSmooth){
			auto smooth = br_traj::interpolate(tWaypoints, f64PointsPerMeter, true, i32WMa, i32WCc, bDedupe);
			if(bGridCheck)
				smooth = traj_checkSmooth(br_traj::interpolate(tWaypoints, f64PointsPerMeter, false, i32WMa, i32WCc, bDedupe), smooth);
			smoothPathMsg = traj_makePath(smooth, stamp);
		}else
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
