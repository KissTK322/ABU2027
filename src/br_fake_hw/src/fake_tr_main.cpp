// Fake Throwing Robot main
// Robot Club KMITL (RB27) BR team

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "br_fake_hw/fake_tr.hpp"

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto fakeTr {std::make_shared<FakeTr>()};
	rclcpp::spin(fakeTr);
	rclcpp::shutdown();
}
