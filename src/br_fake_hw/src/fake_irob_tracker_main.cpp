// Fake iRob maneuv3r tracker main
// Robot Club KMITL (RB27) BR team

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "br_fake_hw/fake_irob_tracker.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto fakeTracker {std::make_shared<FakeIrobTracker>()};
	rclcpp::spin(fakeTracker);
	rclcpp::shutdown();
}
