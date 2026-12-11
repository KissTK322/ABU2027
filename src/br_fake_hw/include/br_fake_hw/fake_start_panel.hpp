#ifndef BR_FAKE_HW_FAKE_START_PANEL_HPP
#define BR_FAKE_HW_FAKE_START_PANEL_HPP

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

// BR start message
#include "br_interfaces/msg/start_cmd.hpp"

class FakeStartPanel : public rclcpp::Node{

	public:

	FakeStartPanel(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	private:

	// Pub
	rclcpp::Publisher<br_interfaces::msg::StartCmd>::SharedPtr pubStart;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pubFreeze;

	rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srvToggleFreeze;
	rclcpp::TimerBase::SharedPtr timer_;

	bool bFrozen = false;

	void fake_startTimer();
	void fake_sendStart();
	void fake_pubFreeze();
	void fake_toggleFreeze(
		const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
		std::shared_ptr<std_srvs::srv::Trigger::Response> res);
};

#endif // BR_FAKE_HW_FAKE_START_PANEL_HPP
