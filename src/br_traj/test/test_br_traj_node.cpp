// BR trajectory maker node test, spins br_traj in-process with a test node
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <thread>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>

#include "br_traj/br_traj_node.hpp"

using namespace std::chrono_literals;

static geometry_msgs::msg::PoseStamped mkPose(double x, double y, double yaw){
	geometry_msgs::msg::PoseStamped ps;
	ps.header.frame_id = "map";
	ps.pose.position.x = x;
	ps.pose.position.y = y;
	ps.pose.orientation.z = std::sin(yaw / 2.0);
	ps.pose.orientation.w = std::cos(yaw / 2.0);
	return ps;
}

struct Rig{
	std::shared_ptr<BrTrajNode> traj;
	rclcpp::Node::SharedPtr helper;
	rclcpp::executors::SingleThreadedExecutor exec;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPoses;
	rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subPath;
	std::vector<nav_msgs::msg::Path> got;

	Rig(const rclcpp::NodeOptions& options){
		traj = std::make_shared<BrTrajNode>(options);
		helper = std::make_shared<rclcpp::Node>("test_helper");
		pubPoses = helper->create_publisher<nav_msgs::msg::Path>("poses", rclcpp::QoS(1).reliable());
		subPath = helper->create_subscription<nav_msgs::msg::Path>(
			"path", 10, [this](nav_msgs::msg::Path::SharedPtr m){got.push_back(*m);});
		exec.add_node(traj);
		exec.add_node(helper);
	}

	bool spinUntil(std::function<bool()> cond, std::chrono::milliseconds timeout = 10s){
		const auto end = std::chrono::steady_clock::now() + timeout;
		while(!cond() && std::chrono::steady_clock::now() < end)
			exec.spin_some(20ms);
		return cond();
	}

	void sendAndWait(const nav_msgs::msg::Path& poses){
		ASSERT_TRUE(spinUntil([this]{return pubPoses->get_subscription_count() > 0;}));
		ASSERT_TRUE(spinUntil([this]{return subPath->get_publisher_count() > 0;}));
		pubPoses->publish(poses);
		ASSERT_TRUE(spinUntil([this]{return !got.empty();}));
	}
};

TEST(TrajNode, PosesToPathInMapFrame){
	Rig rig((rclcpp::NodeOptions()));
	nav_msgs::msg::Path poses;
	poses.header.frame_id = "map";
	poses.poses = {mkPose(0.0, 0.0, 3.1), mkPose(1.0, 0.0, -3.1)};
	rig.sendAndWait(poses);
	ASSERT_EQ(rig.got.size(), 1u);
	const auto& path = rig.got[0];
	EXPECT_EQ(path.header.frame_id, "map");
	EXPECT_EQ(path.poses.size(), 22u);
	EXPECT_DOUBLE_EQ(path.poses.front().pose.position.x, 0.0);
	EXPECT_DOUBLE_EQ(path.poses.back().pose.position.x, 1.0);
	// the short way round: the yaw never passes through 0
	for(const auto& ps : path.poses){
		const double yaw = 2.0 * std::atan2(ps.pose.orientation.z, ps.pose.orientation.w);
		EXPECT_GT(std::fabs(yaw), 3.0);
	}
}

TEST(TrajNode, SmoothOnKeepsLengthAndEnds){
	Rig rig(rclcpp::NodeOptions().append_parameter_override("smooth", true).append_parameter_override("ccma_w_ma", 10));
	nav_msgs::msg::Path poses;
	poses.header.frame_id = "map";
	poses.poses = {mkPose(0.0, 0.0, 0.0), mkPose(1.0, 0.0, 0.0), mkPose(1.0, 1.0, 0.0)};
	rig.sendAndWait(poses);
	const auto& path = rig.got.at(0);
	EXPECT_EQ(path.poses.size(), 22u + 21u);
	EXPECT_DOUBLE_EQ(path.poses.back().pose.position.y, 1.0);
}

TEST(TrajNode, SmoothWithoutGridStaysRaw){
	Rig rig(rclcpp::NodeOptions().append_parameter_override("smooth", true).append_parameter_override("ccma_w_ma", 10));
	nav_msgs::msg::Path poses;
	poses.header.frame_id = "map";
	poses.poses = {mkPose(0.0, 0.0, 0.0), mkPose(1.0, 0.0, 0.0), mkPose(1.0, 1.0, 0.0)};
	rig.sendAndWait(poses);
	const auto& path = rig.got.at(0);
	// no tier grid arrived, so the corner is not rounded: the corner waypoint is on the path
	bool corner = false;
	for(const auto& ps : path.poses)
		if(ps.pose.position.x == 1.0 && ps.pose.position.y == 0.0)
			corner = true;
	EXPECT_TRUE(corner);
}

TEST(TrajNode, SmoothWithGridRoundsCorner){
	Rig rig(rclcpp::NodeOptions().append_parameter_override("smooth", true).append_parameter_override("ccma_w_ma", 10));
	auto pubGrid = rig.helper->create_publisher<nav_msgs::msg::OccupancyGrid>("grid/L1", rclcpp::QoS(1).reliable().transient_local());
	nav_msgs::msg::OccupancyGrid g;
	g.header.frame_id = "map";
	g.info.resolution = 0.25;
	g.info.width = 40;
	g.info.height = 40;
	g.info.origin.position.x = -2.0;
	g.info.origin.position.y = -2.0;
	g.info.origin.orientation.w = 1.0;
	g.data.assign(40 * 40, 0);
	pubGrid->publish(g);
	// the node has the grid when the transient local message arrived
	ASSERT_TRUE(rig.spinUntil([&rig]{return rig.traj->hasGrid();}));
	nav_msgs::msg::Path poses;
	poses.header.frame_id = "map";
	poses.poses = {mkPose(0.0, 0.0, 0.0), mkPose(1.0, 0.0, 0.0), mkPose(1.0, 1.0, 0.0)};
	rig.sendAndWait(poses);
	const auto& path = rig.got.at(0);
	double best = 1e9;
	for(const auto& ps : path.poses)
		best = std::min(best, std::hypot(ps.pose.position.x - 1.0, ps.pose.position.y));
	EXPECT_GT(best, 0.005);
	EXPECT_DOUBLE_EQ(path.poses.back().pose.position.y, 1.0);
}

TEST(TrajNode, SinglePoseIsRejected){
	Rig rig((rclcpp::NodeOptions()));
	nav_msgs::msg::Path poses;
	poses.header.frame_id = "map";
	poses.poses = {mkPose(0.0, 0.0, 0.0)};
	ASSERT_TRUE(rig.spinUntil([&rig]{return rig.pubPoses->get_subscription_count() > 0;}));
	rig.pubPoses->publish(poses);
	rig.spinUntil([&rig]{return !rig.got.empty();}, 500ms);
	EXPECT_TRUE(rig.got.empty());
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
