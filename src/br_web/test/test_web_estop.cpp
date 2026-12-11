// BR web app tests: web STOP publishes irob_cmd stop, freeze and zero cmd_vel
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <mutex>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

// ROS2 RCLCPP
#include "rclcpp/rclcpp.hpp"

// our headers
#include "br_web/web_ros.hpp"

using namespace std::chrono_literals;

class WebEstop : public ::testing::Test{
	protected:
		static void SetUpTestSuite(){
			rclcpp::init(0, nullptr);
		}
		static void TearDownTestSuite(){
			rclcpp::shutdown();
		}
		void SetUp() override{
			rclcpp::NodeOptions opt;
			opt.parameter_overrides({
				rclcpp::Parameter("irob_cmd_topic", "/test_web/irob_cmd"),
				rclcpp::Parameter("freeze_topic", "/test_web/freeze"),
				rclcpp::Parameter("cmd_vel_topic", "/test_web/cmd_vel")
			});
			web = std::make_shared<BrWebNode>(opt);
			probe = std::make_shared<rclcpp::Node>("br_web_probe");
			subCmd = probe->create_subscription<irob_msgs::msg::IrobCmdMsg>("/test_web/irob_cmd", rclcpp::QoS(10).reliable(),
				[this](irob_msgs::msg::IrobCmdMsg::ConstSharedPtr m){
					std::lock_guard<std::mutex> lock(mtx);
					cmds.push_back(m->irobcmd);
				});
			subFreeze = probe->create_subscription<std_msgs::msg::Bool>("/test_web/freeze", rclcpp::QoS(1).reliable().transient_local(),
				[this](std_msgs::msg::Bool::ConstSharedPtr m){
					std::lock_guard<std::mutex> lock(mtx);
					freezes.push_back(m->data);
				});
			subVel = probe->create_subscription<geometry_msgs::msg::Twist>("/test_web/cmd_vel", 10,
				[this](geometry_msgs::msg::Twist::ConstSharedPtr m){
					std::lock_guard<std::mutex> lock(mtx);
					if(m->linear.x == 0.0 && m->linear.y == 0.0 && m->angular.z == 0.0){
						zeros++;
					}else{
						nonZero++;
					}
				});
			exec.add_node(web);
			exec.add_node(probe);
			thread = std::thread([this](){ exec.spin(); });
		}
		void TearDown() override{
			exec.cancel();
			thread.join();
		}
		bool waitFor(std::function<bool()> cond){
			for(int i = 0; i < 200; i++){
				{
					std::lock_guard<std::mutex> lock(mtx);
					if(cond()){
						return true;
					}
				}
				std::this_thread::sleep_for(10ms);
			}
			return false;
		}

		rclcpp::executors::MultiThreadedExecutor exec;
		std::shared_ptr<BrWebNode> web;
		std::shared_ptr<rclcpp::Node> probe;
		rclcpp::Subscription<irob_msgs::msg::IrobCmdMsg>::SharedPtr subCmd;
		rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subFreeze;
		rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subVel;
		std::thread thread;
		std::mutex mtx;
		std::vector<std::string> cmds;
		std::vector<bool> freezes;
		int zeros = 0;
		int nonZero = 0;
};

TEST_F(WebEstop, LatchAndRelease){
	EXPECT_FALSE(web->web_getEstop());
	std::this_thread::sleep_for(300ms);
	{
		std::lock_guard<std::mutex> lock(mtx);
		EXPECT_EQ(zeros, 0);		// quiet while released
		EXPECT_TRUE(cmds.empty());
	}

	web->web_setEstop(true);
	EXPECT_TRUE(web->web_getEstop());
	ASSERT_TRUE(waitFor([this](){ return !cmds.empty() && !freezes.empty(); }));
	{
		std::lock_guard<std::mutex> lock(mtx);
		EXPECT_EQ(cmds.size(), 1u);
		EXPECT_EQ(cmds[0], "stop");
		EXPECT_TRUE(freezes.back());
	}

	// zero cmd_vel at about 10 Hz
	int before;
	{
		std::lock_guard<std::mutex> lock(mtx);
		before = zeros;
	}
	std::this_thread::sleep_for(1000ms);
	int after;
	{
		std::lock_guard<std::mutex> lock(mtx);
		after = zeros;
		EXPECT_EQ(nonZero, 0);
		EXPECT_EQ(cmds.size(), 1u);		// stop is sent once, not repeated
	}
	EXPECT_GE(after - before, 8);
	EXPECT_LE(after - before, 12);

	// a second latch is not a second stop
	web->web_setEstop(true);
	std::this_thread::sleep_for(100ms);

	web->web_setEstop(false);
	EXPECT_FALSE(web->web_getEstop());
	ASSERT_TRUE(waitFor([this](){ return !freezes.empty() && !freezes.back(); }));
	std::this_thread::sleep_for(250ms);		// anything already in flight
	int settled;
	{
		std::lock_guard<std::mutex> lock(mtx);
		settled = zeros;
		EXPECT_EQ(cmds.size(), 1u);
	}
	std::this_thread::sleep_for(500ms);
	std::lock_guard<std::mutex> lock(mtx);
	EXPECT_EQ(zeros, settled);			// stopped publishing
}
