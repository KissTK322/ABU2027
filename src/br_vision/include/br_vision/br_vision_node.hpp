// BR vision node, camera image in, sky top colours and Transfer Area blocks out
// Robot Club KMITL (RB27) BR team
#ifndef BR_VISION_BR_VISION_NODE_HPP
#define BR_VISION_BR_VISION_NODE_HPP

#include <memory>
#include <optional>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

// Image lib
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

// tf2 lib
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// Other messages
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <visualization_msgs/msg/marker.hpp>

// BR messages and libs
#include <br_core/field_spec.hpp>
#include <br_interfaces/msg/sky_top_array.hpp>
#include <br_interfaces/msg/transfer_area_state.hpp>
#include <br_interfaces/msg/world_state.hpp>

#include "br_vision/aruco_detector.hpp"
#include "br_vision/camera_model.hpp"
#include "br_vision/sky_top_checker.hpp"

class BrVisionNode : public rclcpp::Node{

	public:

	BrVisionNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	private:

	// Pub
	rclcpp::Publisher<br_interfaces::msg::SkyTopArray>::SharedPtr pubSkyTops;
	rclcpp::Publisher<br_interfaces::msg::TransferAreaState>::SharedPtr pubTransfer;
	rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pubAruco;
	rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pubArucoIds;
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pubFov;
	image_transport::Publisher pubDebugImage;

	// Sub
	image_transport::Subscriber subImage;
	rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr subCameraInfo;
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subEnable;

	// TF
	std::shared_ptr<tf2_ros::Buffer> tfBuffer;
	std::shared_ptr<tf2_ros::TransformListener> tfListener;

	// Libs
	br_vision::Intrinsics tIntrinsics;
	std::unique_ptr<br_vision::SkyTopChecker> checker;
	std::unique_ptr<br_vision::ArucoDetector> aruco;

	// World data, from /br/world
	std::optional<br::FieldSpec> field;
	std::vector<br_vision::TowerTop> tTops;
	br_vision::TransferBox tTransferBox;
	bool bHaveWorld = false;
	double f64BaseX = 0.0, f64BaseY = 0.0, f64BaseYaw = 0.0, f64BaseZ = 0.0;

	// Buffers kept between frames
	cv::Mat debugSmall;
	std::vector<br_vision::SkyTopResult> tResults;
	std::vector<br_vision::ColourBox> tBoxes;
	rclcpp::Time lastFrameTime;
	double f64Late = 0.0;
	double f64ShownFps = 0.0;
	double f64DetectMs = 0.0;
	bool bCameraOn = true;
	bool bGotCameraInfo = false;
	int i32ImgW = 0, i32ImgH = 0;

	/* PARAMETERS */
	std::string sMode;
	bool bAlwaysOn;
	bool bUseEnable;
	bool bUseTf;
	bool bUseCameraInfo;
	double f64MaxFps;
	double f64BoardSlowdown;
	std::string sMapFrameId;
	std::string sCameraFrameId;
	std::string sOpticalFrameId;
	std::string sFieldFile;
	std::vector<double> vMountXyz;
	std::vector<double> vMountRpy;
	std::vector<int64_t> vHeldSkyRoi;
	bool bHeldSkyLeftIsUp = true;
	double f64ArucoLength;
	int i32DebugWidth;
	int i32DebugHeight;
	double f64FovDepth;

	void vis_imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg);
	void vis_cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
	void vis_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg);
	void vis_enableCallback(const std_msgs::msg::Bool::SharedPtr msg);
	void vis_openCamera();
	void vis_publishOff();
	void vis_loadField(br::Team team);
	void vis_setupCamera(int w, int h);
	bool vis_needed();
	bool vis_getCameraPose(br_vision::Pose3& mapFromCam);
	void vis_skyStep(const cv::Mat& bgr, const std_msgs::msg::Header& header, const br_vision::Pose3& mapFromCam);
	void vis_arucoStep(const cv::Mat& bgr, const std_msgs::msg::Header& header);
	void vis_publishFov(const br_vision::Pose3& mapFromCam, const rclcpp::Time& stamp);
	void vis_publishDebug(
		const cv::Mat& bgr,
		const std_msgs::msg::Header& header,
		const std::vector<br_vision::SkyTopResult>& tops,
		const br_vision::TransferResult* transfer
	);
};

#endif // BR_VISION_BR_VISION_NODE_HPP
