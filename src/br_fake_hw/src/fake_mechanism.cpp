// Fake mechanism, Mechanism action server with durations from params (design D8.4)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "br_fake_hw/fake_mechanism.hpp"
#include "br_fake_hw/fake_zone.hpp"

#define BLOCK_EARTH		1
#define BLOCK_SKY		2
#define BLOCK_MUSTIKA	3

#define PARAM_WAIT_SEC	2.0 // wait for the tracker param service answer

// Operation durations in seconds at time_scale 1
static const std::map<std::string, double> mapDurations = {
	{"dur_pick_1", 2.5}, {"dur_pick_2", 4.0},
	{"dur_place_l0", 3.0}, {"dur_place_l1", 3.5}, {"dur_place_sky", 4.0},
	{"dur_place_l2_extra", 1.0},
	{"dur_climb_up", 6.0}, {"dur_climb_down", 4.0}, {"dur_stairs", 8.0},
	{"dur_grab_mustika", 3.0}, {"dur_enshrine", 5.0},
	{"dur_release_all", 1.0}, {"dur_stow", 1.0}
};

FakeMechanism::FakeMechanism(const rclcpp::NodeOptions& options) : Node("fake_mechanism", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting fake mechanism..."
	);

	for(const auto& d : mapDurations)
		declare_parameter(d.first, d.second);

	declare_parameter("time_scale", 1.0); // >1 runs faster
	declare_parameter("success_probability", 1.0);
	declare_parameter("seed", 0);
	declare_parameter("initial_carry", std::vector<int64_t>{0}); // 0 = empty marker, filtered
	declare_parameter("tracker_node", "fake_irob_tracker");

	// zone (0..2) sets the tier of the start zone when initial_tier is -1
	declare_parameter("initial_tier", -1);
	declare_parameter("zone", -1);

	int i32Seed = 0;
	get_parameter("seed", i32Seed);
	rng.seed(static_cast<uint32_t>(i32Seed));

	int i32InitialTier = -1;
	int i32Zone = 1;
	get_parameter("initial_tier", i32InitialTier);
	get_parameter("zone", i32Zone);
	if(i32InitialTier >= 0)
		i32Tier = i32InitialTier;
	else
		i32Tier = (i32Zone >= 0) ? fake_zonePose("blue", i32Zone).tier : 0;

	std::vector<int64_t> initialCarry;
	get_parameter("initial_carry", initialCarry);
	for(int64_t c : initialCarry)
		if(c != 0)
			carry.push_back(static_cast<uint8_t>(c));

	std::string sTrackerNode;
	get_parameter("tracker_node", sTrackerNode);
	trackerParams = std::make_shared<rclcpp::AsyncParametersClient>(this, sTrackerNode);

	actionServer =
		rclcpp_action::create_server<Mechanism>(
			this,
			"mechanism",
			std::bind(
				&FakeMechanism::fake_goalCallback,
				this,
				std::placeholders::_1,
				std::placeholders::_2),
			std::bind(
				&FakeMechanism::fake_cancelCallback,
				this,
				std::placeholders::_1),
			std::bind(
				&FakeMechanism::fake_acceptedCallback,
				this,
				std::placeholders::_1)
		);

	RCLCPP_INFO(
		this->get_logger(),
		"Fake mechanism started!"
	);
}

FakeMechanism::~FakeMechanism(){
	for(auto& w : workers)
		if(w.joinable())
			w.join();
}

double FakeMechanism::fake_getDouble(const std::string& name){
	double value;
	get_parameter(name, value);
	return value;
}

double FakeMechanism::fake_duration(const Mechanism::Goal& g){
	switch(g.op){
		case Mechanism::Goal::OP_PICK:
			return (g.n_earth + g.n_sky <= 1) ? fake_getDouble("dur_pick_1") : fake_getDouble("dur_pick_2");
		case Mechanism::Goal::OP_PLACE:{
			double d;
			if(g.n_sky > 0)
				d = fake_getDouble("dur_place_sky");
			else
				d = (g.layer == 0) ? fake_getDouble("dur_place_l0") : fake_getDouble("dur_place_l1");
			return d + ((g.tier == 2) ? fake_getDouble("dur_place_l2_extra") : 0.0);
		}
		case Mechanism::Goal::OP_CLIMB_UP:
			return fake_getDouble("dur_climb_up");
		case Mechanism::Goal::OP_CLIMB_DOWN:
			return fake_getDouble("dur_climb_down");
		case Mechanism::Goal::OP_CLIMB_STAIRS:
			return fake_getDouble("dur_stairs");
		case Mechanism::Goal::OP_GRAB_MUSTIKA:
			return fake_getDouble("dur_grab_mustika");
		case Mechanism::Goal::OP_ENSHRINE:
			return fake_getDouble("dur_enshrine");
		case Mechanism::Goal::OP_RELEASE_ALL:
			return fake_getDouble("dur_release_all");
		case Mechanism::Goal::OP_STOW:
			return fake_getDouble("dur_stow");
		default:
			return 0.0;
	}
}

// Both tracker calls run on the goal thread, the executor answers them
void FakeMechanism::fake_setTrackerTier(int tier){
	if(!trackerParams->wait_for_service(std::chrono::milliseconds(200))){
		RCLCPP_WARN(this->get_logger(), "Tracker set_parameters service not available");
		return;
	}
	auto fut = trackerParams->set_parameters({rclcpp::Parameter("tier", tier)});
	fut.wait_for(std::chrono::duration<double>(PARAM_WAIT_SEC));
}

// The tracker may change tier by itself (ramp boxes), so start the climb from its tier
void FakeMechanism::fake_syncTierFromTracker(){
	if(!trackerParams->wait_for_service(std::chrono::milliseconds(200)))
		return;
	auto fut = trackerParams->get_parameters({"tier"});
	if(fut.wait_for(std::chrono::duration<double>(PARAM_WAIT_SEC)) != std::future_status::ready)
		return;
	const auto values = fut.get();
	if(!values.empty() && values[0].get_type() == rclcpp::PARAMETER_INTEGER){
		std::lock_guard<std::mutex> lock(stateMutex);
		i32Tier = static_cast<int>(values[0].as_int());
	}
}

// Carry and tier bookkeeping, false with a detail text when the op is not possible
bool FakeMechanism::fake_apply(const Mechanism::Goal& g, std::string& detail){
	if(g.op == Mechanism::Goal::OP_CLIMB_UP || g.op == Mechanism::Goal::OP_CLIMB_DOWN)
		fake_syncTierFromTracker();

	std::lock_guard<std::mutex> lock(stateMutex);
	switch(g.op){
		case Mechanism::Goal::OP_PICK:
			carry.insert(carry.end(), g.n_earth, BLOCK_EARTH);
			carry.insert(carry.end(), g.n_sky, BLOCK_SKY);
			break;
		case Mechanism::Goal::OP_PLACE:{
			const int types[2] = {BLOCK_EARTH, BLOCK_SKY};
			const int counts[2] = {g.n_earth, g.n_sky};
			for(int i = 0; i < 2; i++){
				for(int n = 0; n < counts[i]; n++){
					auto it = std::find(carry.begin(), carry.end(), types[i]);
					if(it == carry.end()){
						detail = "not holding block type " + std::to_string(types[i]);
						return false;
					}
					carry.erase(it);
				}
			}
			break;
		}
		case Mechanism::Goal::OP_CLIMB_UP:
			i32Tier = std::min(2, i32Tier + 1);
			break;
		case Mechanism::Goal::OP_CLIMB_DOWN:
			i32Tier = std::max(0, i32Tier - 1);
			break;
		case Mechanism::Goal::OP_CLIMB_STAIRS:
			i32Tier = 1;
			break;
		case Mechanism::Goal::OP_GRAB_MUSTIKA:
			carry.push_back(BLOCK_MUSTIKA);
			break;
		case Mechanism::Goal::OP_ENSHRINE:{
			auto it = std::find(carry.begin(), carry.end(), BLOCK_MUSTIKA);
			if(it == carry.end()){
				detail = "not holding Mustika";
				return false;
			}
			carry.erase(it);
			break;
		}
		case Mechanism::Goal::OP_RELEASE_ALL:
			carry.clear();
			break;
		case Mechanism::Goal::OP_STOW:
			break;
		default:
			detail = "unknown op " + std::to_string(g.op);
			return false;
	}
	return true;
}

/*
*
* Action server
*
*/

rclcpp_action::GoalResponse FakeMechanism::fake_goalCallback(
	const rclcpp_action::GoalUUID& /*uuid*/,
	std::shared_ptr<const Mechanism::Goal> /*goal*/){
	return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FakeMechanism::fake_cancelCallback(const std::shared_ptr<GoalHandle> /*handle*/){
	return rclcpp_action::CancelResponse::ACCEPT;
}

void FakeMechanism::fake_acceptedCallback(const std::shared_ptr<GoalHandle> handle){
	workers.emplace_back(std::bind(&FakeMechanism::fake_execute, this, handle));
}

void FakeMechanism::fake_execute(const std::shared_ptr<GoalHandle> handle){
	const auto g = handle->get_goal();
	auto result = std::make_shared<Mechanism::Result>();

	const double f64Scale = std::max(fake_getDouble("time_scale"), 1e-6);
	const double dur = fake_duration(*g) / f64Scale;
	const double timeout = g->timeout_s;
	const bool timedOut = timeout > 0.0 && dur > timeout;
	const double run = timedOut ? timeout : dur;

	auto feedback = std::make_shared<Mechanism::Feedback>();
	feedback->phase = "op_" + std::to_string(g->op);
	const rclcpp::Time t0 = this->now();
	while(rclcpp::ok()){
		const double el = (this->now() - t0).seconds();
		if(handle->is_canceling()){
			{
				std::lock_guard<std::mutex> lock(stateMutex);
				result->carry_after = carry;
			}
			result->success = false;
			result->detail = "canceled";
			handle->canceled(result);
			return;
		}
		if(el >= run)
			break;
		feedback->progress = (dur > 0.0) ? static_cast<float>(std::min(1.0, el / dur)) : 1.0f;
		handle->publish_feedback(feedback);
		std::this_thread::sleep_for(std::chrono::duration<double>(std::min(0.05, run - el)));
	}

	std::uniform_real_distribution<double> uniform(0.0, 1.0);
	if(timedOut){
		result->success = false;
		result->detail = "timeout";
	}else if(uniform(rng) >= fake_getDouble("success_probability")){
		result->success = false;
		result->detail = "injected failure";
	}else{
		result->success = fake_apply(*g, result->detail);
		if(result->success && (g->op == Mechanism::Goal::OP_CLIMB_UP ||
			g->op == Mechanism::Goal::OP_CLIMB_DOWN ||
			g->op == Mechanism::Goal::OP_CLIMB_STAIRS)){
			int tier;
			{
				std::lock_guard<std::mutex> lock(stateMutex);
				tier = i32Tier;
			}
			fake_setTrackerTier(tier);
		}
	}
	{
		std::lock_guard<std::mutex> lock(stateMutex);
		result->carry_after = carry;
	}
	if(result->success)
		handle->succeed(result);
	else
		handle->abort(result);
}
