// Fake start panel, one StartCmd after a delay and a toggle_freeze service
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "br_fake_hw/fake_start_panel.hpp"

FakeStartPanel::FakeStartPanel(const rclcpp::NodeOptions& options) : Node("fake_start_panel", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting fake start panel..."
	);

	declare_parameter("delay_s", 1.0);

	// team is "blue" / "red", a number (0 red, 1 blue) still works
	rcl_interfaces::msg::ParameterDescriptor descTeam;
	descTeam.dynamic_typing = true;
	declare_parameter("team", rclcpp::ParameterValue(std::string("blue")), descTeam);

	declare_parameter("zone", 1); // 0 start_A, 1 start_B, 2 L1_retry
	declare_parameter("is_retry", false);
	declare_parameter("auto_start", true);

	// Late joiners still get the last start and freeze
	rclcpp::QoS qosLatched(1);
	qosLatched.reliable().transient_local();
	pubStart =
		create_publisher<br_interfaces::msg::StartCmd>("start", qosLatched);
	pubFreeze =
		create_publisher<std_msgs::msg::Bool>("freeze", qosLatched);

	srvToggleFreeze =
		create_service<std_srvs::srv::Trigger>(
			"toggle_freeze",
			std::bind(
				&FakeStartPanel::fake_toggleFreeze,
				this,
				std::placeholders::_1,
				std::placeholders::_2)
		);

	fake_pubFreeze();

	bool bAutoStart;
	get_parameter("auto_start", bAutoStart);
	if(bAutoStart)
		fake_startTimer();

	RCLCPP_INFO(
		this->get_logger(),
		"Fake start panel started!"
	);
}

void FakeStartPanel::fake_startTimer(){
	double f64Delay = 1.0;
	get_parameter("delay_s", f64Delay);
	timer_ =
		rclcpp::create_timer(
			this,
			this->get_clock(),
			rclcpp::Duration::from_seconds(std::max(f64Delay, 0.001)),
			std::bind(
				&FakeStartPanel::fake_sendStart,
				this)
		);
}

void FakeStartPanel::fake_sendStart(){
	// one shot
	timer_->cancel();

	const rclcpp::Parameter team = get_parameter("team");
	br_interfaces::msg::StartCmd msg;
	if(team.get_type() == rclcpp::PARAMETER_STRING)
		msg.team = (team.as_string() == "red") ? 0 : 1;
	else if(team.get_type() == rclcpp::PARAMETER_INTEGER)
		msg.team = static_cast<uint8_t>(team.as_int());

	int i32Zone = 1;
	get_parameter("zone", i32Zone);
	msg.zone = static_cast<uint8_t>(i32Zone);
	get_parameter("is_retry", msg.is_retry);

	pubStart->publish(msg);
	RCLCPP_INFO(this->get_logger(), "Start published");
}

void FakeStartPanel::fake_pubFreeze(){
	std_msgs::msg::Bool msg;
	msg.data = bFrozen;
	pubFreeze->publish(msg);
}

void FakeStartPanel::fake_toggleFreeze(
	const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
	std::shared_ptr<std_srvs::srv::Trigger::Response> res){
	bFrozen = !bFrozen;
	fake_pubFreeze();
	res->success = true;
	res->message = bFrozen ? "frozen" : "running";
}
