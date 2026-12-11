// BR trajectory maker main
// Robot Club KMITL (RB27) BR team

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "br_traj/br_traj_node.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto brTraj {std::make_shared<BrTrajNode>()};
	rclcpp::spin(brTraj);
	rclcpp::shutdown();
}
