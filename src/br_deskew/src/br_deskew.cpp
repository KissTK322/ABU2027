// BR lidar deskew node main
// Robot Club KMITL (RB27) BR team

#include "br_deskew/br_deskew_node.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto brDeskew {std::make_shared<br_rbc_deskew>()};
	rclcpp::spin(brDeskew);
	rclcpp::shutdown();
}
