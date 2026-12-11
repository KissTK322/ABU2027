#ifndef BR_FAKE_HW_FAKE_IROB_TRACKER_HPP
#define BR_FAKE_HW_FAKE_IROB_TRACKER_HPP

#include <memory>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

// Nav lib
#include <nav_msgs/msg/path.hpp>

// tf2 lib
#include <tf2_ros/transform_broadcaster.h>

// iRob command message
#include "irob_msgs/msg/irob_cmd_msg.hpp"

class FakeIrobTracker : public rclcpp::Node{

	public:

	FakeIrobTracker(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	private:

	// Pub
	rclcpp::Publisher<irob_msgs::msg::IrobCmdMsg>::SharedPtr pubIrobStat;
	irob_msgs::msg::IrobCmdMsg statMsg;

	// Sub
	rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subPath;
	rclcpp::Subscription<irob_msgs::msg::IrobCmdMsg>::SharedPtr subIrobCmd;

	std::unique_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster;
	rclcpp::TimerBase::SharedPtr timer_;
	OnSetParametersCallbackHandle::SharedPtr paramCallbackHandle;

	typedef struct{
		double x;
		double y;
		double yaw;
	}tFakePose;

	enum tFakeState{
		FAKE_IDLE,
		FAKE_PENDING,
		FAKE_RUN
	};

	tFakeState tState = FAKE_IDLE;
	double f64PendingDue = 0.0;
	std::vector<tFakePose> tWaypoints;
	size_t segIndex = 0;
	double f64SegDist = 0.0; // distance travelled on the current segment
	tFakePose tPose;
	int i32Tier = 0;
	std::vector<double> vTeamBoxes;
	rclcpp::Time lastTime;

	void fake_pubStat(const std::string& sStat);
	void fake_pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
	void fake_cmdCallback(const irob_msgs::msg::IrobCmdMsg::SharedPtr msg);
	rcl_interfaces::msg::SetParametersResult fake_paramCallback(const std::vector<rclcpp::Parameter>& params);
	bool fake_advance(double dist);
	void fake_applyTierBoxes();
	void fake_publishTf(const rclcpp::Time& now);
	void fake_tick();
};

#endif // BR_FAKE_HW_FAKE_IROB_TRACKER_HPP
