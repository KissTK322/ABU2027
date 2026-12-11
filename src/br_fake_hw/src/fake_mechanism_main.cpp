// Fake mechanism main
// Robot Club KMITL (RB27) BR team

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "br_fake_hw/fake_mechanism.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto fakeMech {std::make_shared<FakeMechanism>()};
	rclcpp::spin(fakeMech);
	rclcpp::shutdown();
}
