// Fake Throwing Robot, drops blocks in the Transfer Area on a schedule
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>

#include "br_fake_hw/fake_tr.hpp"

#define LOOP_TIME_MIL 200 // 200 millisec -> 5Hz, like the camera topic

FakeTr::FakeTr(const rclcpp::NodeOptions& options) : Node("fake_tr", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting fake TR..."
	);

	declare_parameter("first_delivery_s", 8.0);
	get_parameter("first_delivery_s", f64FirstS);

	declare_parameter("period_s", 12.0);
	get_parameter("period_s", f64PeriodS);

	declare_parameter("time_scale", 1.0); // >1 runs faster
	get_parameter("time_scale", f64TimeScale);

	declare_parameter("earth_per_delivery", 1);
	get_parameter("earth_per_delivery", i32PerEarth);

	declare_parameter("sky_per_delivery", 1);
	get_parameter("sky_per_delivery", i32PerSky);

	declare_parameter("max_stock", 6); // blocks in the Transfer Area at the same time
	get_parameter("max_stock", i32MaxStock);

	declare_parameter("wait_match", true); // false: start counting at node start
	get_parameter("wait_match", bWaitMatch);

	f64TimeScale = std::max(f64TimeScale, 1e-6);
	if(!bWaitMatch){
		bMatchStarted = true;
		tMatchStart = this->now();
	}

	// Pub
	pubTransfer =
		create_publisher<br_interfaces::msg::TransferAreaState>(
			"transfer_area",
			rclcpp::SensorDataQoS().keep_last(2)
		);

	// Sub
	subWorld =
		create_subscription<br_interfaces::msg::WorldState>(
			"world",
			rclcpp::QoS(1).reliable().transient_local(),
			std::bind(&FakeTr::fake_worldCallback, this, std::placeholders::_1)
		);

	timer_ = create_wall_timer(
		std::chrono::milliseconds(LOOP_TIME_MIL),
		std::bind(&FakeTr::fake_tick, this)
	);

	RCLCPP_INFO(
		this->get_logger(),
		"Fake TR started!"
	);
}

// The BR took blocks when its carry list grows, they leave the Transfer Area
void FakeTr::fake_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg){
	std::lock_guard<std::mutex> lock(stateMutex);
	int earth = 0;
	int sky = 0;
	for(uint8_t c : msg->carry){
		if(c == 1) earth++;
		if(c == 2) sky++;
	}
	if(bCarrySeen){
		i32Earth = std::max(0, i32Earth - std::max(0, earth - i32LastCarryEarth));
		i32Sky = std::max(0, i32Sky - std::max(0, sky - i32LastCarrySky));
	}
	i32LastCarryEarth = earth;
	i32LastCarrySky = sky;
	bCarrySeen = true;

	if(!bMatchStarted && msg->match_time > 0.0f){
		bMatchStarted = true;
		tMatchStart = this->now();
		RCLCPP_INFO(this->get_logger(), "Match started, first delivery in %.1f s", f64FirstS / f64TimeScale);
	}
}

void FakeTr::fake_tick(){
	std::lock_guard<std::mutex> lock(stateMutex);
	if(bMatchStarted){
		const double f64Due = (f64FirstS + i32Deliveries * f64PeriodS) / f64TimeScale;
		if((this->now() - tMatchStart).seconds() >= f64Due){
			i32Deliveries++;
			const int room = std::max(0, i32MaxStock - i32Earth - i32Sky);
			const int e = std::min(i32PerEarth, room);
			const int s = std::min(i32PerSky, room - e);
			i32Earth += e;
			i32Sky += s;
			RCLCPP_INFO(
				this->get_logger(),
				"Delivery %d: Transfer Area has %d Earth, %d Sky",
				i32Deliveries,
				i32Earth,
				i32Sky
			);
		}
	}
	br_interfaces::msg::TransferAreaState msg;
	msg.stamp = this->now();
	msg.n_earth = static_cast<uint8_t>(i32Earth);
	msg.n_sky = static_cast<uint8_t>(i32Sky);
	msg.mustika_present = false;
	msg.confidence = 1.0f;
	pubTransfer->publish(msg);
}
