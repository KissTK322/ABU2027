#ifndef BR_FAKE_HW_FAKE_TR_HPP
#define BR_FAKE_HW_FAKE_TR_HPP

#include <cstdint>
#include <mutex>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

// BR messages
#include "br_interfaces/msg/transfer_area_state.hpp"
#include "br_interfaces/msg/world_state.hpp"

class FakeTr : public rclcpp::Node{

	public:

	FakeTr(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	private:

	// Pub
	rclcpp::Publisher<br_interfaces::msg::TransferAreaState>::SharedPtr pubTransfer;

	// Sub
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;

	rclcpp::TimerBase::SharedPtr timer_;
	std::mutex stateMutex;

	// Schedule, wall seconds after the match started (match_time > 0 on /br/world)
	double f64FirstS = 8.0;
	double f64PeriodS = 12.0;
	double f64TimeScale = 1.0;
	int i32PerEarth = 1;
	int i32PerSky = 1;
	int i32MaxStock = 6;
	bool bWaitMatch = true;

	bool bMatchStarted = false;
	rclcpp::Time tMatchStart;
	int i32Deliveries = 0;
	int i32Earth = 0;
	int i32Sky = 0;
	int i32LastCarryEarth = 0;
	int i32LastCarrySky = 0;
	bool bCarrySeen = false;

	void fake_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg);
	void fake_tick();
};

#endif // BR_FAKE_HW_FAKE_TR_HPP
