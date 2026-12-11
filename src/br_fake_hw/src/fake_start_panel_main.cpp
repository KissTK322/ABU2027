// Fake start panel main
// Robot Club KMITL (RB27) BR team

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "br_fake_hw/fake_start_panel.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto fakePanel {std::make_shared<FakeStartPanel>()};
	rclcpp::spin(fakePanel);
	rclcpp::shutdown();
}
