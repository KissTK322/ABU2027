// BR vision fake camera for the CPU measure, 640x360 image at 10 fps and a world message
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

// Humble only has the .h
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <rclcpp/rclcpp.hpp>

#include "br_interfaces/msg/world_state.hpp"
#include "br_vision/camera_model.hpp"
#include "synthetic.hpp"

#define LOOP_TIME_MIL 100 // 100 millisec -> 10Hz

// Robot on L1 looks at the own tower and the Transfer Area, camera 1.9 m up
class SyntheticImagePub : public rclcpp::Node{

	public:

	SyntheticImagePub() : Node("synthetic_image_pub"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting synthetic image publisher..."
		);

		const br_vision::CameraModel cam(br_vision::scaleIntrinsics(br_vision::Intrinsics(), 640, 360));
		const double bx = -0.4, by = -1.5, mountZ = 1.9;
		// look at a point between the tower and the Transfer Area
		const double tx = 2.8, ty = -2.0, tz = 1.1;
		const double yaw = std::atan2(ty - by, tx - bx);
		const double pitch = std::atan2(0.6 + mountZ - tz, std::hypot(tx - bx, ty - by));
		br_vision::Pose3 base = br_vision::poseFromRpy(bx, by, 0.6, 0.0, 0.0, yaw);
		br_vision::Pose3 mount = br_vision::poseFromRpy(0.0, 0.0, mountZ, 0.0, pitch, 0.0);
		const br_vision::Pose3 pose = br_vision::opticalFromLink(br_vision::poseCompose(base, mount));

		cv::Mat img = synth::makeBackground(640, 360);
		synth::drawBox(img, cam, pose, 2.72, -2.72, 0.6, 1.3, 0.35, synth::kGrey());
		synth::drawBox(img, cam, pose, 2.72, -2.72, 1.3, 1.5, 0.2, synth::kBlue());
		synth::drawBox(img, cam, pose, 3.3, -1.6, 0.6, 0.95, 0.35, synth::kRed());
		synth::drawBox(img, cam, pose, 3.5, -1.2, 0.6, 0.8, 0.2, synth::kBlue());
		synth::addNoise(img, 4.0, 1);
		frame = img;

		br_interfaces::msg::WorldState w;
		w.team = 1;
		w.br_tier = 1;
		w.br_pose.x = bx;
		w.br_pose.y = by;
		w.br_pose.theta = yaw;
		for(const char* id : {"L1_own_S", "L1_own_N"}){
			br_interfaces::msg::SpotState s;
			s.id = id;
			s.tier = 1;
			s.height = 3;
			s.layer_type = {1, 1, 2};
			w.spots.push_back(s);
		}
		msgWorld = w;

		// Pub
		pubImage =
			create_publisher<sensor_msgs::msg::Image>("image_raw", rclcpp::SensorDataQoS());
		rclcpp::QoS qosWorld(1);
		qosWorld.reliable().transient_local();
		pubWorld =
			create_publisher<br_interfaces::msg::WorldState>("/br/world", qosWorld);
		pubWorld->publish(msgWorld);

		tmrImage =
			create_wall_timer(
				std::chrono::milliseconds(LOOP_TIME_MIL),
				std::bind(&SyntheticImagePub::tick, this)
			);
	}

	private:

	void tick(){
		cv_bridge::CvImage cvi(std_msgs::msg::Header(), "bgr8", frame);
		cvi.header.stamp = now();
		cvi.header.frame_id = "camera_optical_frame";
		pubImage->publish(*cvi.toImageMsg());
	}

	cv::Mat frame;
	br_interfaces::msg::WorldState msgWorld;
	rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubImage;
	rclcpp::Publisher<br_interfaces::msg::WorldState>::SharedPtr pubWorld;
	rclcpp::TimerBase::SharedPtr tmrImage;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto synthPub {std::make_shared<SyntheticImagePub>()};
	rclcpp::spin(synthPub);
	rclcpp::shutdown();
}
