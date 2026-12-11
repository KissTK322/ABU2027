// BR vision main
// Robot Club KMITL (RB27) BR team

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "br_vision/br_vision_node.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto brVision {std::make_shared<BrVisionNode>()};
	rclcpp::spin(brVision);
	rclcpp::shutdown();
}
