// Fake hardware tests (T11), the three nodes run in-process on one executor thread
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "br_fake_hw/fake_irob_tracker.hpp"
#include "br_fake_hw/fake_mechanism.hpp"
#include "br_fake_hw/fake_start_panel.hpp"
#include "br_fake_hw/fake_tr.hpp"
#include "br_fake_hw/fake_zone.hpp"
#include "br_interfaces/action/mechanism.hpp"
#include "br_interfaces/msg/start_cmd.hpp"
#include "br_interfaces/msg/transfer_area_state.hpp"
#include "br_interfaces/msg/world_state.hpp"

using namespace std::chrono_literals;
using Mechanism = br_interfaces::action::Mechanism;
using Params = std::vector<rclcpp::Parameter>;

static bool waitFor(std::function<bool()> cond, double timeoutSec = 10.0){
	const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeoutSec);
	while(std::chrono::steady_clock::now() < end){
		if(cond())
			return true;
		std::this_thread::sleep_for(10ms);
	}
	return cond();
}

static nav_msgs::msg::Path mkPath(const std::vector<std::pair<double, double>>& pts){
	nav_msgs::msg::Path path;
	path.header.frame_id = "map";
	for(const auto& p : pts){
		geometry_msgs::msg::PoseStamped ps;
		ps.header.frame_id = "map";
		ps.pose.position.x = p.first;
		ps.pose.position.y = p.second;
		ps.pose.orientation.w = 1.0;
		path.poses.push_back(ps);
	}
	return path;
}

struct Rig{
	std::shared_ptr<FakeIrobTracker> tracker;
	std::shared_ptr<FakeMechanism> mechanism;
	std::shared_ptr<FakeStartPanel> panel;
	rclcpp::Node::SharedPtr helper;
	rclcpp::executors::SingleThreadedExecutor exec;
	std::thread spinner;

	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath;
	rclcpp::Publisher<irob_msgs::msg::IrobCmdMsg>::SharedPtr pubCmd;
	rclcpp::Subscription<irob_msgs::msg::IrobCmdMsg>::SharedPtr subStat;
	rclcpp::Subscription<br_interfaces::msg::StartCmd>::SharedPtr subStart;
	rclcpp_action::Client<Mechanism>::SharedPtr actionClient;
	std::unique_ptr<tf2_ros::Buffer> tfBuffer;
	std::unique_ptr<tf2_ros::TransformListener> tfListener;

	std::mutex mutex;
	std::vector<std::string> stats;
	std::vector<br_interfaces::msg::StartCmd> starts;

	Rig(const Params& trk = {}, const Params& mech = {}, const Params& pnl = {}){
		tracker = std::make_shared<FakeIrobTracker>(rclcpp::NodeOptions().parameter_overrides(trk));
		mechanism = std::make_shared<FakeMechanism>(rclcpp::NodeOptions().parameter_overrides(mech));
		panel = std::make_shared<FakeStartPanel>(rclcpp::NodeOptions().parameter_overrides(pnl));
		helper = std::make_shared<rclcpp::Node>("test_helper");

		pubPath = helper->create_publisher<nav_msgs::msg::Path>("path", 10);
		pubCmd = helper->create_publisher<irob_msgs::msg::IrobCmdMsg>("irob_cmd", 10);
		subStat = helper->create_subscription<irob_msgs::msg::IrobCmdMsg>(
			"irob_stat", 10, [this](irob_msgs::msg::IrobCmdMsg::SharedPtr m){
				std::lock_guard<std::mutex> lock(mutex);
				stats.push_back(m->irobcmd);
			});
		subStart = helper->create_subscription<br_interfaces::msg::StartCmd>(
			"start", rclcpp::QoS(1).reliable().transient_local(), [this](br_interfaces::msg::StartCmd::SharedPtr m){
				std::lock_guard<std::mutex> lock(mutex);
				starts.push_back(*m);
			});
		actionClient = rclcpp_action::create_client<Mechanism>(helper, "mechanism");
		tfBuffer = std::make_unique<tf2_ros::Buffer>(helper->get_clock());
		tfListener = std::make_unique<tf2_ros::TransformListener>(*tfBuffer, helper, false);

		exec.add_node(tracker);
		exec.add_node(mechanism);
		exec.add_node(panel);
		exec.add_node(helper);
		spinner = std::thread([this]{exec.spin();});

		// discovery of the path and cmd subscribers, then the first TF
		EXPECT_TRUE(waitFor([this]{return pubPath->get_subscription_count() > 0 && pubCmd->get_subscription_count() > 0;}));
		EXPECT_TRUE(waitFor([this]{return tfBuffer->canTransform("map", "base_link", tf2::TimePointZero);}));
	}

	~Rig(){
		exec.cancel();
		spinner.join();
	}

	geometry_msgs::msg::Vector3 pose(){
		return tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero).transform.translation;
	}

	std::vector<std::string> getStats(){
		std::lock_guard<std::mutex> lock(mutex);
		return stats;
	}

	bool hasStat(const std::string& s){
		for(const auto& x : getStats())
			if(x == s)
				return true;
		return false;
	}

	void stop(){
		irob_msgs::msg::IrobCmdMsg m;
		m.irobcmd = "stop";
		pubCmd->publish(m);
	}

	// Sends a goal and waits for the result, ok = false if anything timed out
	rclcpp_action::ClientGoalHandle<Mechanism>::WrappedResult runGoal(const Mechanism::Goal& goal, bool& ok){
		rclcpp_action::ClientGoalHandle<Mechanism>::WrappedResult res;
		ok = false;
		if(!actionClient->wait_for_action_server(5s))
			return res;
		auto fGoal = actionClient->async_send_goal(goal);
		if(fGoal.wait_for(5s) != std::future_status::ready)
			return res;
		auto fRes = actionClient->async_get_result(fGoal.get());
		if(fRes.wait_for(10s) != std::future_status::ready)
			return res;
		res = fRes.get();
		ok = true;
		return res;
	}
};

static Mechanism::Goal mkGoal(uint8_t op, uint8_t nEarth = 0, uint8_t nSky = 0){
	Mechanism::Goal g;
	g.op = op;
	g.n_earth = nEarth;
	g.n_sky = nSky;
	return g;
}

/*
*
* Tracker
*
*/

TEST(FakeTracker, PathStartingThenDone){
	Rig rig({rclcpp::Parameter("speed", 2.0)});
	rig.pubPath->publish(mkPath({{0.5, 0.0}, {1.0, 0.0}, {1.0, 0.5}}));
	ASSERT_TRUE(waitFor([&rig]{return rig.hasStat("done");}));
	const auto stats = rig.getStats();
	EXPECT_EQ(stats.front(), "running");
	EXPECT_EQ(stats.back(), "done");
	// the TF is published at 20 Hz, let it carry the last pose
	ASSERT_TRUE(waitFor([&rig]{return std::hypot(rig.pose().x - 1.0, rig.pose().y - 0.5) < 0.02;}));
	EXPECT_NEAR(rig.pose().z, 0.5, 1e-6);
}

TEST(FakeTracker, StopMidwayCancels){
	Rig rig({rclcpp::Parameter("speed", 2.0)});
	rig.pubPath->publish(mkPath({{0.0, 0.0}, {5.0, 0.0}}));
	ASSERT_TRUE(waitFor([&rig]{return rig.hasStat("running");}));
	ASSERT_TRUE(waitFor([&rig]{return rig.pose().x > 0.2;}));
	rig.stop();
	ASSERT_TRUE(waitFor([&rig]{return rig.hasStat("canceled");}));
	std::this_thread::sleep_for(300ms);
	EXPECT_FALSE(rig.hasStat("done"));
	EXPECT_LT(rig.pose().x, 4.9);
}

TEST(FakeTracker, EmptyPathCancels){
	Rig rig;
	rig.pubPath->publish(mkPath({}));
	ASSERT_TRUE(waitFor([&rig]{return rig.getStats().size() == 1;}));
	EXPECT_EQ(rig.getStats()[0], "canceled");
}

TEST(FakeTracker, StartDelayHoldsStarting){
	Rig rig({rclcpp::Parameter("start_delay_s", 0.4), rclcpp::Parameter("speed", 5.0)});
	rig.pubPath->publish(mkPath({{0.5, 0.0}}));
	std::this_thread::sleep_for(150ms);
	EXPECT_TRUE(rig.getStats().empty());
	ASSERT_TRUE(waitFor([&rig]{return rig.hasStat("done");}));
	EXPECT_EQ(rig.getStats().front(), "running");
}

TEST(FakeTracker, InitialPoseAndTimeScale){
	Rig rig({rclcpp::Parameter("initial_pose", std::vector<double>{1.0, 2.0, 0.5}), rclcpp::Parameter("time_scale", 10.0)});
	EXPECT_NEAR(rig.pose().x, 1.0, 0.02);
	EXPECT_NEAR(rig.pose().y, 2.0, 0.02);
	const auto t0 = std::chrono::steady_clock::now();
	rig.pubPath->publish(mkPath({{3.0, 2.0}}));
	ASSERT_TRUE(waitFor([&rig]{return rig.hasStat("done");}, 5.0));
	// 2 m at 10 m/s
	EXPECT_LT(std::chrono::steady_clock::now() - t0, 1500ms);
}

TEST(FakeTracker, TeamZoneSetsPoseAndTier){
	Rig blue({rclcpp::Parameter("team", "blue"), rclcpp::Parameter("zone", 2)});
	EXPECT_NEAR(blue.pose().x, 1.85, 0.02);
	EXPECT_NEAR(blue.pose().y, 2.62, 0.02);
	EXPECT_NEAR(blue.pose().z, 1.1, 1e-6);
}

TEST(FakeTracker, RedZoneIsMirrored){
	const tFakeZone z = fake_zonePose("red", 1);
	EXPECT_DOUBLE_EQ(z.x, -5.15);
	EXPECT_NEAR(z.yaw, M_PI / 2.0, 1e-12);
	Rig rig({rclcpp::Parameter("team", "red"), rclcpp::Parameter("zone", 0)});
	EXPECT_NEAR(rig.pose().x, -4.35, 0.02);
	EXPECT_NEAR(rig.pose().y, -5.15, 0.02);
	// red Transfer Area box x -4..-3
	rig.pubPath->publish(mkPath({{-3.5, -1.3}}));
	rig.tracker->set_parameter(rclcpp::Parameter("speed", 20.0));
	ASSERT_TRUE(waitFor([&rig]{return rig.hasStat("done");}));
	ASSERT_TRUE(waitFor([&rig]{return std::fabs(rig.pose().z - 1.1) < 1e-6;}));
}

TEST(FakeTracker, ExplicitInitialPoseOverridesZone){
	Rig rig({rclcpp::Parameter("team", "blue"), rclcpp::Parameter("initial_pose", std::vector<double>{0.5, 0.5, 0.0})});
	EXPECT_NEAR(rig.pose().x, 0.5, 0.02);
}

TEST(FakeTracker, BadTierIsRejected){
	Rig rig;
	auto res = rig.tracker->set_parameter(rclcpp::Parameter("tier", 5));
	EXPECT_FALSE(res.successful);
	res = rig.tracker->set_parameter(rclcpp::Parameter("tier", 2));
	EXPECT_TRUE(res.successful);
	ASSERT_TRUE(waitFor([&rig]{return std::fabs(rig.pose().z - 1.4) < 1e-6;}));
}

/*
*
* Mechanism
*
*/

TEST(FakeMechanism, DurationAndCarry){
	Rig rig({}, {rclcpp::Parameter("time_scale", 50.0)});
	bool ok;
	const auto t0 = std::chrono::steady_clock::now();
	auto res = rig.runGoal(mkGoal(Mechanism::Goal::OP_PICK, 2), ok);
	const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	ASSERT_TRUE(ok);
	EXPECT_TRUE(res.result->success);
	EXPECT_EQ(res.result->carry_after, (std::vector<uint8_t>{1, 1}));
	// dur_pick_2 / time_scale
	EXPECT_GT(dt, 4.0 / 50.0 * 0.8);
	EXPECT_LT(dt, 4.0 / 50.0 + 1.0);

	res = rig.runGoal(mkGoal(Mechanism::Goal::OP_PLACE, 1), ok);
	ASSERT_TRUE(ok);
	EXPECT_EQ(res.result->carry_after, (std::vector<uint8_t>{1}));
}

TEST(FakeMechanism, PlaceWithoutBlockAborts){
	Rig rig({}, {rclcpp::Parameter("time_scale", 100.0)});
	bool ok;
	auto res = rig.runGoal(mkGoal(Mechanism::Goal::OP_PLACE, 0, 1), ok);
	ASSERT_TRUE(ok);
	EXPECT_EQ(res.code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_FALSE(res.result->success);
	EXPECT_EQ(res.result->detail, "not holding block type 2");
}

TEST(FakeMechanism, TimeoutAndInjectedFailure){
	Rig rig({}, {rclcpp::Parameter("time_scale", 1.0)});
	bool ok;
	auto goal = mkGoal(Mechanism::Goal::OP_STOW);
	goal.timeout_s = 0.1f;
	auto res = rig.runGoal(goal, ok);
	ASSERT_TRUE(ok);
	EXPECT_EQ(res.result->detail, "timeout");

	Rig rig2({}, {rclcpp::Parameter("time_scale", 100.0), rclcpp::Parameter("success_probability", 0.0)});
	res = rig2.runGoal(mkGoal(Mechanism::Goal::OP_STOW), ok);
	ASSERT_TRUE(ok);
	EXPECT_EQ(res.result->detail, "injected failure");
}

TEST(FakeMechanism, CancelGoal){
	Rig rig({}, {rclcpp::Parameter("time_scale", 1.0)});
	ASSERT_TRUE(rig.actionClient->wait_for_action_server(5s));
	auto fGoal = rig.actionClient->async_send_goal(mkGoal(Mechanism::Goal::OP_CLIMB_STAIRS));
	ASSERT_EQ(fGoal.wait_for(5s), std::future_status::ready);
	auto handle = fGoal.get();
	auto fCancel = rig.actionClient->async_cancel_goal(handle);
	ASSERT_EQ(fCancel.wait_for(5s), std::future_status::ready);
	auto fRes = rig.actionClient->async_get_result(handle);
	ASSERT_EQ(fRes.wait_for(5s), std::future_status::ready);
	EXPECT_EQ(fRes.get().code, rclcpp_action::ResultCode::CANCELED);
}

TEST(FakeMechanism, ClimbSetsTrackerTier){
	Rig rig({}, {rclcpp::Parameter("time_scale", 100.0)});
	bool ok;
	auto res = rig.runGoal(mkGoal(Mechanism::Goal::OP_CLIMB_STAIRS), ok);
	ASSERT_TRUE(ok);
	EXPECT_TRUE(res.result->success);
	// tier 1: 0.6 + 0.5
	ASSERT_TRUE(waitFor([&rig]{return std::fabs(rig.pose().z - 1.1) < 1e-6;}));

	// climb up starts from the tier the tracker has now
	res = rig.runGoal(mkGoal(Mechanism::Goal::OP_CLIMB_UP), ok);
	ASSERT_TRUE(ok);
	ASSERT_TRUE(waitFor([&rig]{return std::fabs(rig.pose().z - 1.4) < 1e-6;}));
}

/*
*
* Start panel
*
*/

TEST(FakeStartPanel, PublishesOneStartCmd){
	Rig rig({}, {}, {rclcpp::Parameter("delay_s", 0.2)});
	ASSERT_TRUE(waitFor([&rig]{
		std::lock_guard<std::mutex> lock(rig.mutex);
		return !rig.starts.empty();
	}));
	std::this_thread::sleep_for(600ms);
	std::lock_guard<std::mutex> lock(rig.mutex);
	ASSERT_EQ(rig.starts.size(), 1u);
	EXPECT_EQ(rig.starts[0].team, 1);
	EXPECT_EQ(rig.starts[0].zone, 1);
	EXPECT_FALSE(rig.starts[0].is_retry);
}

TEST(FakeStartPanel, RedTeamStringAndZone){
	Rig rig({}, {}, {rclcpp::Parameter("delay_s", 0.1), rclcpp::Parameter("team", "red"), rclcpp::Parameter("zone", 2)});
	ASSERT_TRUE(waitFor([&rig]{
		std::lock_guard<std::mutex> lock(rig.mutex);
		return !rig.starts.empty();
	}));
	std::lock_guard<std::mutex> lock(rig.mutex);
	EXPECT_EQ(rig.starts[0].team, 0);
	EXPECT_EQ(rig.starts[0].zone, 2);
}

TEST(FakeStartPanel, TeamAsNumberStillWorks){
	Rig rig({}, {}, {rclcpp::Parameter("delay_s", 0.1), rclcpp::Parameter("team", 0)});
	ASSERT_TRUE(waitFor([&rig]{
		std::lock_guard<std::mutex> lock(rig.mutex);
		return !rig.starts.empty();
	}));
	std::lock_guard<std::mutex> lock(rig.mutex);
	EXPECT_EQ(rig.starts[0].team, 0);
}

TEST(FakeStartPanel, ToggleFreeze){
	Rig rig({}, {}, {rclcpp::Parameter("auto_start", false)});
	auto client = rig.helper->create_client<std_srvs::srv::Trigger>("toggle_freeze");
	ASSERT_TRUE(client->wait_for_service(5s));
	auto fut = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
	ASSERT_EQ(fut.wait_for(5s), std::future_status::ready);
	EXPECT_EQ(fut.get()->message, "frozen");
	fut = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
	ASSERT_EQ(fut.wait_for(5s), std::future_status::ready);
	EXPECT_EQ(fut.get()->message, "running");
	std::this_thread::sleep_for(300ms);
	std::lock_guard<std::mutex> lock(rig.mutex);
	EXPECT_TRUE(rig.starts.empty());
}

// The fake TR stocks the Transfer Area, a growing carry list takes blocks out
TEST(FakeTr, DeliversAndLosesPicked){
	auto tr = std::make_shared<FakeTr>(rclcpp::NodeOptions().parameter_overrides(Params{
		rclcpp::Parameter("first_delivery_s", 0.2),
		rclcpp::Parameter("period_s", 1000.0),
		rclcpp::Parameter("wait_match", false)
	}));
	auto helper = std::make_shared<rclcpp::Node>("tr_helper");
	std::mutex mutex;
	br_interfaces::msg::TransferAreaState last;
	bool bGot = false;
	auto sub = helper->create_subscription<br_interfaces::msg::TransferAreaState>(
		"transfer_area", rclcpp::SensorDataQoS().keep_last(2), [&](br_interfaces::msg::TransferAreaState::SharedPtr m){
			std::lock_guard<std::mutex> lock(mutex);
			last = *m;
			bGot = true;
		});
	auto pubWorld = helper->create_publisher<br_interfaces::msg::WorldState>("world", rclcpp::QoS(1).reliable().transient_local());
	rclcpp::executors::SingleThreadedExecutor exec;
	exec.add_node(tr);
	exec.add_node(helper);
	std::thread spinner([&]{exec.spin();});

	auto get = [&]{
		std::lock_guard<std::mutex> lock(mutex);
		return last;
	};
	EXPECT_TRUE(waitFor([&]{return bGot && get().n_earth == 1 && get().n_sky == 1;}));

	// empty carry first, then the BR holds one Earth: it left the Transfer Area
	br_interfaces::msg::WorldState w;
	pubWorld->publish(w);
	std::this_thread::sleep_for(300ms);
	w.carry.push_back(1);
	pubWorld->publish(w);
	EXPECT_TRUE(waitFor([&]{return get().n_earth == 0 && get().n_sky == 1;}));

	exec.cancel();
	spinner.join();
}

int main(int argc, char **argv){
	// own DDS domain, other test runs on this machine do not see us
	setenv("ROS_DOMAIN_ID", std::to_string(20 + getpid() % 80).c_str(), 1);
	testing::InitGoogleTest(&argc, argv);
	rclcpp::init(argc, argv);
	int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}
