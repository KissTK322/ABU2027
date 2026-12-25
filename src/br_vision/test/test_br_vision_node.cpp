// BR vision node test, feeds fake images and world, reads sky_tops and the ArUco ids
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

// Humble only has the .h
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <rclcpp/rclcpp.hpp>
#include <opencv2/calib3d.hpp>

#include "br_interfaces/msg/sky_top_array.hpp"
#include "br_interfaces/msg/world_state.hpp"
#include "br_vision/br_vision_node.hpp"
#include "synthetic.hpp"

using namespace std::chrono_literals;

static const double kRobotX = 1.2, kRobotY = -1.5;
static const double kMountZ = 1.3, kMountPitch = 0.2;

struct Rig{
	std::shared_ptr<BrVisionNode> vision;
	rclcpp::Node::SharedPtr helper;
	rclcpp::executors::SingleThreadedExecutor exec;
	rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubImage;
	rclcpp::Publisher<br_interfaces::msg::WorldState>::SharedPtr pubWorld;
	rclcpp::Subscription<br_interfaces::msg::SkyTopArray>::SharedPtr subTops;
	rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subIds;
	std::vector<br_interfaces::msg::SkyTopArray> gotTops;
	std::vector<std_msgs::msg::Int32MultiArray> gotIds;

	Rig(const rclcpp::NodeOptions& options){
		vision = std::make_shared<BrVisionNode>(options);
		helper = std::make_shared<rclcpp::Node>("test_helper");
		pubImage = helper->create_publisher<sensor_msgs::msg::Image>("image_raw", rclcpp::SensorDataQoS());
		rclcpp::QoS qosWorld(1);
		qosWorld.reliable().transient_local();
		pubWorld = helper->create_publisher<br_interfaces::msg::WorldState>("/br/world", qosWorld);
		subTops = helper->create_subscription<br_interfaces::msg::SkyTopArray>(
			"/br/vision/sky_tops", 10,
			[this](br_interfaces::msg::SkyTopArray::SharedPtr m){gotTops.push_back(*m);});
		subIds = helper->create_subscription<std_msgs::msg::Int32MultiArray>(
			"/br/vision/aruco_ids", 10,
			[this](std_msgs::msg::Int32MultiArray::SharedPtr m){gotIds.push_back(*m);});
		exec.add_node(vision);
		exec.add_node(helper);
	}

	bool spinUntil(std::function<bool()> cond, std::chrono::milliseconds timeout = 10s){
		const auto end = std::chrono::steady_clock::now() + timeout;
		while(!cond() && std::chrono::steady_clock::now() < end)
			exec.spin_some(20ms);
		return cond();
	}

	bool connected(){
		return spinUntil([this]{
			return pubImage->get_subscription_count() > 0 && pubWorld->get_subscription_count() > 0 &&
				subTops->get_publisher_count() > 0;
		});
	}

	void sendWorld(){
		br_interfaces::msg::WorldState w;
		w.team = 1; // blue
		w.br_tier = 1;
		w.br_pose.x = kRobotX;
		w.br_pose.y = kRobotY;
		w.br_pose.theta = std::atan2(-2.72 - kRobotY, 2.72 - kRobotX);
		for(const char* id : {"L1_own_S", "L1_own_N"}){
			br_interfaces::msg::SpotState s;
			s.id = id;
			s.tier = 1;
			s.height = 3;
			s.layer_type = {1, 1, 2};
			w.spots.push_back(s);
		}
		pubWorld->publish(w);
		spinUntil([]{return false;}, 300ms);
	}

	void sendImage(const cv::Mat& img){
		cv_bridge::CvImage cvi(std_msgs::msg::Header(), "bgr8", img);
		cvi.header.stamp = helper->now();
		pubImage->publish(*cvi.toImageMsg());
	}
};

static rclcpp::NodeOptions skyOptions(){
	rclcpp::NodeOptions o;
	o.append_parameter_override("use_tf", false);
	o.append_parameter_override("field_file", std::string(BR_CORE_CONFIG_DIR) + "/field_2027.yaml");
	o.append_parameter_override("mount_xyz", std::vector<double>{0.0, 0.0, kMountZ});
	o.append_parameter_override("mount_rpy", std::vector<double>{0.0, kMountPitch, 0.0});
	return o;
}

// The image the robot should see, tower L1_own_S with a Sky of this colour on top
static cv::Mat sceneImage(const cv::Scalar& top){
	const br_vision::CameraModel cam(br_vision::scaleIntrinsics(br_vision::Intrinsics(), 640, 360));
	const double yaw = std::atan2(-2.72 - kRobotY, 2.72 - kRobotX);
	const br_vision::Pose3 base = br_vision::poseFromRpy(kRobotX, kRobotY, 0.6, 0.0, 0.0, yaw);
	const br_vision::Pose3 mount = br_vision::poseFromRpy(0.0, 0.0, kMountZ, 0.0, kMountPitch, 0.0);
	const br_vision::Pose3 pose = br_vision::opticalFromLink(br_vision::poseCompose(base, mount));
	cv::Mat img = synth::makeBackground(640, 360);
	synth::drawBox(img, cam, pose, 2.72, -2.72, 0.6, 1.3, 0.35, synth::kGrey());
	const bool bRed = top == synth::kRed();
	synth::drawBox(img, cam, pose, 2.72, -2.72, 1.3, 1.4, 0.2, bRed ? synth::kBlue() : synth::kRed());
	synth::drawBox(img, cam, pose, 2.72, -2.72, 1.4, 1.5, 0.2, top);
	synth::addNoise(img, 4.0, 5);
	return img;
}

static const br_interfaces::msg::SkyTop* findTop(const br_interfaces::msg::SkyTopArray& a, const std::string& id){
	for(const auto& t : a.tops)
		if(t.spot_id == id) return &t;
	return nullptr;
}

static void feedAndExpect(Rig& rig, const cv::Scalar& top, uint8_t want){
	rig.gotTops.clear();
	const cv::Mat img = sceneImage(top);
	for(int i = 0; i < 6; i++){
		rig.sendImage(img);
		rig.spinUntil([]{return false;}, 130ms);
	}
	ASSERT_TRUE(rig.spinUntil([&rig]{return rig.gotTops.size() >= 3;}));
	for(const auto& a : rig.gotTops){
		EXPECT_EQ(a.header.frame_id, "map");
		const auto* t = findTop(a, "L1_own_S");
		ASSERT_NE(t, nullptr);
		EXPECT_EQ(t->colour, want);
		EXPECT_GT(t->confidence, 0.6f);
		// the other tower is behind the camera, not listed
		EXPECT_EQ(findTop(a, "L1_own_N"), nullptr);
	}
}

TEST(VisionNode, FakeImagesGiveSkyTops){
	Rig rig(skyOptions());
	ASSERT_TRUE(rig.connected());
	rig.sendWorld();
	feedAndExpect(rig, synth::kBlue(), 2);
	feedAndExpect(rig, synth::kRed(), 1);
}

TEST(VisionNode, HeldSkyRoiIsPublishedOnExistingArray){
	rclcpp::NodeOptions options = skyOptions();
	options.append_parameter_override("held_sky_roi", std::vector<int64_t>{20, 20, 80, 40});
	options.append_parameter_override("held_sky_left_half_is_up", true);
	Rig rig(options);
	ASSERT_TRUE(rig.connected());
	rig.sendWorld();
	cv::Mat img = synth::makeBackground(640, 360);
	img(cv::Rect(20, 20, 40, 40)).setTo(synth::kBlue());
	img(cv::Rect(60, 20, 40, 40)).setTo(synth::kRed());
	for(int i = 0; i < 5; i++){
		rig.sendImage(img);
		rig.spinUntil([]{return false;}, 130ms);
	}
	ASSERT_TRUE(rig.spinUntil([&rig]{
		for(const auto& array : rig.gotTops)
			if(findTop(array, "held_sky_block")) return true;
		return false;
	}));
	const auto* held = findTop(rig.gotTops.back(), "held_sky_block");
	ASSERT_NE(held, nullptr);
	EXPECT_EQ(held->colour, 2); // Blue is currently facing upward; red would rotate it.
	EXPECT_GT(held->confidence, 0.6f);
}

TEST(VisionNode, NoWorldNoSkyTops){
	Rig rig(skyOptions());
	ASSERT_TRUE(rig.connected());
	const cv::Mat img = sceneImage(synth::kRed());
	for(int i = 0; i < 4; i++){
		rig.sendImage(img);
		rig.spinUntil([]{return false;}, 130ms);
	}
	EXPECT_TRUE(rig.gotTops.empty());
}

TEST(VisionNode, EnableClosesAndOpensTheCamera){
	Rig rig(skyOptions());
	rclcpp::QoS qos(1);
	qos.reliable().transient_local();
	auto pubEnable = rig.helper->create_publisher<std_msgs::msg::Bool>("/br/vision/enable", qos);
	ASSERT_TRUE(rig.connected());	// on until the first message
	std_msgs::msg::Bool msg;
	pubEnable->publish(msg);
	EXPECT_TRUE(rig.spinUntil([&rig]{return rig.pubImage->get_subscription_count() == 0;}));
	msg.data = true;
	pubEnable->publish(msg);
	EXPECT_TRUE(rig.spinUntil([&rig]{return rig.pubImage->get_subscription_count() > 0;}));
	rig.sendWorld();
	feedAndExpect(rig, synth::kBlue(), 2);
}

TEST(VisionNode, ArucoModeGivesIds){
	rclcpp::NodeOptions o;
	o.append_parameter_override("mode", "aruco");
	for(const char* k : {"camera_k1", "camera_k2", "camera_p1", "camera_p2", "camera_k3"})
		o.append_parameter_override(k, 0.0);
	Rig rig(o);
	ASSERT_TRUE(rig.spinUntil([&rig]{return rig.pubImage->get_subscription_count() > 0 && rig.subIds->get_publisher_count() > 0;}));
	br_vision::Intrinsics in;
	in.k1 = in.k2 = in.p1 = in.p2 = in.k3 = 0.0;
	const br_vision::CameraModel cam(in);
	cv::Mat img = synth::makeBackground(in.width, in.height);
	synth::drawTag(img, cam, 42, 0.10, cv::Vec3d(2.6, 0.4, 0.0), cv::Vec3d(0.05, 0.0, 0.7));
	for(int i = 0; i < 6; i++){
		rig.sendImage(img);
		rig.spinUntil([]{return false;}, 130ms);
	}
	ASSERT_TRUE(rig.spinUntil([&rig]{return !rig.gotIds.empty();}));
	ASSERT_EQ(rig.gotIds.back().data.size(), 1u);
	EXPECT_EQ(rig.gotIds.back().data[0], 42);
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
