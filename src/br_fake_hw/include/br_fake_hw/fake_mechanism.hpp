#ifndef BR_FAKE_HW_FAKE_MECHANISM_HPP
#define BR_FAKE_HW_FAKE_MECHANISM_HPP

#include <cstdint>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

// BR mechanism action
#include "br_interfaces/action/mechanism.hpp"

class FakeMechanism : public rclcpp::Node{

	public:

	using Mechanism = br_interfaces::action::Mechanism;
	using GoalHandle = rclcpp_action::ServerGoalHandle<Mechanism>;

	FakeMechanism(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
	~FakeMechanism();

	private:

	rclcpp_action::Server<Mechanism>::SharedPtr actionServer;
	std::shared_ptr<rclcpp::AsyncParametersClient> trackerParams;

	// One thread per goal, joined in the destructor
	std::vector<std::thread> workers;
	std::mutex stateMutex;
	std::mt19937 rng;

	int i32Tier = 0;
	std::vector<uint8_t> carry;

	double fake_getDouble(const std::string& name);
	double fake_duration(const Mechanism::Goal& g);
	void fake_setTrackerTier(int tier);
	void fake_syncTierFromTracker();
	bool fake_apply(const Mechanism::Goal& g, std::string& detail);
	rclcpp_action::GoalResponse fake_goalCallback(const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const Mechanism::Goal> goal);
	rclcpp_action::CancelResponse fake_cancelCallback(const std::shared_ptr<GoalHandle> handle);
	void fake_acceptedCallback(const std::shared_ptr<GoalHandle> handle);
	void fake_execute(const std::shared_ptr<GoalHandle> handle);
};

#endif // BR_FAKE_HW_FAKE_MECHANISM_HPP
