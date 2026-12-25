// BR vision node, camera image in, sky top colours and Transfer Area blocks out
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
// Humble only has the .h
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <opencv2/imgproc.hpp>

#include "br_interfaces/msg/sky_top.hpp"
#include "br_vision/br_vision_node.hpp"

BrVisionNode::BrVisionNode(const rclcpp::NodeOptions& options) : Node("br_vision", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting BR vision..."
	);

	// One thread is enough, the node must stay light
	cv::setNumThreads(1);

	declare_parameter("mode", "sky");
	get_parameter("mode", sMode);

	declare_parameter("always_on", false);
	get_parameter("always_on", bAlwaysOn);

	declare_parameter("use_enable", true);
	get_parameter("use_enable", bUseEnable);

	declare_parameter("max_fps", 30.0);
	get_parameter("max_fps", f64MaxFps);

	// Sim only, waits like a board this many times slower than the PC, 1 is off
	declare_parameter("board_slowdown", 1.0);
	get_parameter("board_slowdown", f64BoardSlowdown);

	declare_parameter("map_frame_id", "map");
	get_parameter("map_frame_id", sMapFrameId);

	declare_parameter("camera_frame_id", "camera_link");
	get_parameter("camera_frame_id", sCameraFrameId);

	declare_parameter("optical_frame_id", "camera_optical_frame");
	get_parameter("optical_frame_id", sOpticalFrameId);

	declare_parameter("use_tf", true);
	get_parameter("use_tf", bUseTf);

	declare_parameter("use_camera_info", true);
	get_parameter("use_camera_info", bUseCameraInfo);

	declare_parameter("field_file", "");
	get_parameter("field_file", sFieldFile);

	// Mount on base_link, this is a guess, check on the robot
	declare_parameter("mount_xyz", std::vector<double>{0.15, 0.0, 0.65});
	get_parameter("mount_xyz", vMountXyz);

	declare_parameter("mount_rpy", std::vector<double>{0.0, 0.5236, 0.0});
	get_parameter("mount_rpy", vMountRpy);
	if(vMountXyz.size() != 3) vMountXyz = {0.15, 0.0, 0.4};
	if(vMountRpy.size() != 3) vMountRpy = {0.0, 0.5236, 0.0};

	// Fixed image ROI for a held block; zero width or height disables it.
	declare_parameter("held_sky_roi", std::vector<int64_t>{0, 0, 0, 0});
	get_parameter("held_sky_roi", vHeldSkyRoi);
	if(vHeldSkyRoi.size() != 4) vHeldSkyRoi = {0, 0, 0, 0};
	declare_parameter("held_sky_left_half_is_up", true);
	get_parameter("held_sky_left_half_is_up", bHeldSkyLeftIsUp);

	// Calibration of the 1280x720 image, scaled in code for the real image size
	declare_parameter("camera_width", tIntrinsics.width);
	get_parameter("camera_width", tIntrinsics.width);

	declare_parameter("camera_height", tIntrinsics.height);
	get_parameter("camera_height", tIntrinsics.height);

	declare_parameter("camera_fx", tIntrinsics.fx);
	get_parameter("camera_fx", tIntrinsics.fx);

	declare_parameter("camera_fy", tIntrinsics.fy);
	get_parameter("camera_fy", tIntrinsics.fy);

	declare_parameter("camera_cx", tIntrinsics.cx);
	get_parameter("camera_cx", tIntrinsics.cx);

	declare_parameter("camera_cy", tIntrinsics.cy);
	get_parameter("camera_cy", tIntrinsics.cy);

	declare_parameter("camera_k1", tIntrinsics.k1);
	get_parameter("camera_k1", tIntrinsics.k1);

	declare_parameter("camera_k2", tIntrinsics.k2);
	get_parameter("camera_k2", tIntrinsics.k2);

	declare_parameter("camera_p1", tIntrinsics.p1);
	get_parameter("camera_p1", tIntrinsics.p1);

	declare_parameter("camera_p2", tIntrinsics.p2);
	get_parameter("camera_p2", tIntrinsics.p2);

	declare_parameter("camera_k3", tIntrinsics.k3);
	get_parameter("camera_k3", tIntrinsics.k3);

	// Colour thresholds
	br_vision::ColourParams tColour;
	declare_parameter("red_h_max", tColour.red_h_max);
	get_parameter("red_h_max", tColour.red_h_max);

	declare_parameter("red_h_min2", tColour.red_h_min2);
	get_parameter("red_h_min2", tColour.red_h_min2);

	declare_parameter("blue_h_min", tColour.blue_h_min);
	get_parameter("blue_h_min", tColour.blue_h_min);

	declare_parameter("blue_h_max", tColour.blue_h_max);
	get_parameter("blue_h_max", tColour.blue_h_max);

	declare_parameter("s_min", tColour.s_min);
	get_parameter("s_min", tColour.s_min);

	declare_parameter("v_min", tColour.v_min);
	get_parameter("v_min", tColour.v_min);

	declare_parameter("min_pixels", tColour.min_pixels);
	get_parameter("min_pixels", tColour.min_pixels);

	declare_parameter("min_frac", tColour.min_frac);
	get_parameter("min_frac", tColour.min_frac);

	declare_parameter("other_ratio", tColour.other_ratio);
	get_parameter("other_ratio", tColour.other_ratio);

	declare_parameter("shrink", tColour.shrink);
	get_parameter("shrink", tColour.shrink);

	br_vision::CheckerParams tChecker;
	declare_parameter("min_blob_px", tChecker.min_blob_px);
	get_parameter("min_blob_px", tChecker.min_blob_px);
	declare_parameter("min_top_clearance", tChecker.min_top_clearance);
	get_parameter("min_top_clearance", tChecker.min_top_clearance);

	// Search for the block around its map position, for the error of the robot pose
	declare_parameter("search_m", 0.25);
	get_parameter("search_m", tChecker.search_m);
	declare_parameter("search_z", tChecker.search_z);
	get_parameter("search_z", tChecker.search_z);
	declare_parameter("half_sides", tChecker.half_sides);
	get_parameter("half_sides", tChecker.half_sides);

	declare_parameter("aruco_marker_length", 0.10);
	get_parameter("aruco_marker_length", f64ArucoLength);

	declare_parameter("debug_width", 320);
	get_parameter("debug_width", i32DebugWidth);

	declare_parameter("debug_height", 180);
	get_parameter("debug_height", i32DebugHeight);

	declare_parameter("fov_depth", 2.0);
	get_parameter("fov_depth", f64FovDepth);

	checker = std::make_unique<br_vision::SkyTopChecker>(
		br_vision::CameraModel(tIntrinsics),
		tColour,
		tChecker
	);
	{
		br_vision::CameraModel cam(tIntrinsics);
		aruco = std::make_unique<br_vision::ArucoDetector>(
			cam.cameraMatrix(),
			(cv::Mat_<double>(1, 5) << tIntrinsics.k1, tIntrinsics.k2, tIntrinsics.p1, tIntrinsics.p2, tIntrinsics.k3),
			f64ArucoLength
		);
	}

	tfBuffer = std::make_shared<tf2_ros::Buffer>(get_clock());
	tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);
	lastFrameTime = rclcpp::Time(0, 0, get_clock()->get_clock_type());

	// Pub
	pubSkyTops =
		create_publisher<br_interfaces::msg::SkyTopArray>("/br/vision/sky_tops", 10);
	pubTransfer =
		create_publisher<br_interfaces::msg::TransferAreaState>("/br/vision/transfer", 10);
	pubAruco =
		create_publisher<geometry_msgs::msg::PoseArray>("/br/vision/aruco", 10);
	pubArucoIds =
		create_publisher<std_msgs::msg::Int32MultiArray>("/br/vision/aruco_ids", 10);
	pubFov =
		create_publisher<visualization_msgs::msg::Marker>("/br/vision/camera_fov", 1);
	pubDebugImage =
		image_transport::create_publisher(this, "/br/vision/debug_image");

	// Sub
	vis_openCamera();

	subCameraInfo =
		create_subscription<sensor_msgs::msg::CameraInfo>(
			"camera_info",
			rclcpp::SensorDataQoS(),
			std::bind(
				&BrVisionNode::vis_cameraInfoCallback,
				this,
				std::placeholders::_1)
		);

	rclcpp::QoS qosWorld(1);
	qosWorld.reliable().transient_local();
	subWorld =
		create_subscription<br_interfaces::msg::WorldState>(
			"/br/world",
			qosWorld,
			std::bind(
				&BrVisionNode::vis_worldCallback,
				this,
				std::placeholders::_1)
		);

	// The autonomy turns the camera on and off. On until the first message
	if(bUseEnable)
		subEnable =
			create_subscription<std_msgs::msg::Bool>(
				"/br/vision/enable",
				qosWorld,
				std::bind(
					&BrVisionNode::vis_enableCallback,
					this,
					std::placeholders::_1)
			);

	RCLCPP_INFO(
		this->get_logger(),
		"BR vision started : mode=%s",
		sMode.c_str()
	);
}

void BrVisionNode::vis_openCamera(){
	subImage =
		image_transport::create_subscription(
			this,
			"image_raw",
			std::bind(
				&BrVisionNode::vis_imageCallback,
				this,
				std::placeholders::_1),
			"raw",
			rmw_qos_profile_sensor_data
		);
}

// Off: no image comes in at all, that saves more than only skipping the work
void BrVisionNode::vis_enableCallback(const std_msgs::msg::Bool::SharedPtr msg){
	if(msg->data == bCameraOn) return;
	bCameraOn = msg->data;
	lastFrameTime = rclcpp::Time(0, 0, get_clock()->get_clock_type());
	f64Late = 0.0;
	f64ShownFps = 0.0;
	if(bCameraOn){
		vis_openCamera();
	}else{
		subImage.shutdown();
		vis_publishOff();
	}
}

void BrVisionNode::vis_loadField(br::Team team){
	if(field && field->team() == team) return;
	try{
		std::string sFile = sFieldFile;
		if(sFile.empty())
			sFile = ament_index_cpp::get_package_share_directory("br_core") + "/config/field_2027.yaml";
		field.emplace(br::FieldSpec::load(sFile, team));
	}catch(const std::exception& e){
		field.reset();
		RCLCPP_ERROR_THROTTLE(
			this->get_logger(),
			*get_clock(),
			10000,
			"Could not load the field file : %s",
			e.what()
		);
		return;
	}

	// Transfer Area box from the spot pose and the area size
	const br::PoiSpec* poiTransfer = field->findPoi("transfer");
	if(poiTransfer){
		const double half = field->constant("transfer_area_size") / 2.0;
		tTransferBox.min_x = poiTransfer->pose.x - half;
		tTransferBox.max_x = poiTransfer->pose.x + half;
		tTransferBox.min_y = poiTransfer->pose.y - half;
		tTransferBox.max_y = poiTransfer->pose.y + half;
		tTransferBox.z = field->tier(br::Tier::L1).z;
		tTransferBox.earth_size = field->constant("earth_block_size");
		tTransferBox.sky_size = field->constant("sky_block_size");
	}
}

void BrVisionNode::vis_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg){
	if(!bCameraOn) vis_publishOff();
	vis_loadField(msg->team == 0 ? br::Team::Red : br::Team::Blue);
	f64BaseX = msg->br_pose.x;
	f64BaseY = msg->br_pose.y;
	f64BaseYaw = msg->br_pose.theta;
	tTops.clear();
	if(!field) return;
	f64BaseZ = field->tier(static_cast<br::Tier>(std::min<int>(msg->br_tier, 2))).z;
	bHaveWorld = true;

	// Only towers with a Sky block on top, the top is at tier z plus the layers
	const double earthSize = field->constant("earth_block_size");
	const double skySize = field->constant("sky_block_size");
	for(const auto& s : msg->spots){
		if(s.height < 1 || s.height > 3) continue;
		if(s.layer_type[static_cast<size_t>(s.height - 1)] != 2) continue;
		const br::PoiSpec* poi = field->findPoi(s.id);
		if(!poi) continue;
		double z = field->tier(static_cast<br::Tier>(std::min<int>(s.tier, 2))).z;
		for(size_t k = 0; k < s.height; k++)
			z += s.layer_type[k] == 2 ? skySize : earthSize;
		br_vision::TowerTop top;
		top.spot_id = s.id;
		top.x = poi->pose.x;
		top.y = poi->pose.y;
		top.z = z;
		top.size = skySize;
		tTops.push_back(top);
	}
}

void BrVisionNode::vis_cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg){
	if(bGotCameraInfo || !bUseCameraInfo) return;
	if(msg->width == 0 || msg->height == 0 || msg->k[0] <= 0.0) return;
	bGotCameraInfo = true;
	tIntrinsics.width = static_cast<int>(msg->width);
	tIntrinsics.height = static_cast<int>(msg->height);
	tIntrinsics.fx = msg->k[0];
	tIntrinsics.cx = msg->k[2];
	tIntrinsics.fy = msg->k[4];
	tIntrinsics.cy = msg->k[5];
	if(msg->d.size() >= 5){
		tIntrinsics.k1 = msg->d[0];
		tIntrinsics.k2 = msg->d[1];
		tIntrinsics.p1 = msg->d[2];
		tIntrinsics.p2 = msg->d[3];
		tIntrinsics.k3 = msg->d[4];
	}else{
		tIntrinsics.k1 = tIntrinsics.k2 = tIntrinsics.p1 = tIntrinsics.p2 = tIntrinsics.k3 = 0.0;
	}
	i32ImgW = 0; // force the model to be made again
	RCLCPP_INFO(
		this->get_logger(),
		"Using camera_info %ux%u",
		msg->width,
		msg->height
	);
}

void BrVisionNode::vis_setupCamera(int w, int h){
	const br_vision::Intrinsics in = br_vision::scaleIntrinsics(tIntrinsics, w, h);
	const br_vision::CameraModel cam(in);
	checker->setCamera(cam);
	aruco->setCamera(
		cam.cameraMatrix(),
		(cv::Mat_<double>(1, 5) << in.k1, in.k2, in.p1, in.p2, in.k3)
	);
	i32ImgW = w;
	i32ImgH = h;
}

// Work only when somebody listens, or when always_on is set
bool BrVisionNode::vis_needed(){
	if(bAlwaysOn) return true;
	return pubSkyTops->get_subscription_count() > 0 ||
		pubTransfer->get_subscription_count() > 0 ||
		pubAruco->get_subscription_count() > 0 ||
		pubArucoIds->get_subscription_count() > 0 ||
		pubFov->get_subscription_count() > 0 ||
		pubDebugImage.getNumSubscribers() > 0;
}

bool BrVisionNode::vis_getCameraPose(br_vision::Pose3& mapFromCam){
	if(bUseTf){
		try{
			const auto tf = tfBuffer->lookupTransform(sMapFrameId, sCameraFrameId, tf2::TimePointZero);
			const auto& q = tf.transform.rotation;
			const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
			br_vision::Pose3 link;
			link.r = {{
				1.0 - 2.0 * (yy + zz), 2.0 * (q.x * q.y - q.z * q.w), 2.0 * (q.x * q.z + q.y * q.w),
				2.0 * (q.x * q.y + q.z * q.w), 1.0 - 2.0 * (xx + zz), 2.0 * (q.y * q.z - q.x * q.w),
				2.0 * (q.x * q.z - q.y * q.w), 2.0 * (q.y * q.z + q.x * q.w), 1.0 - 2.0 * (xx + yy)
			}};
			link.t.x = tf.transform.translation.x;
			link.t.y = tf.transform.translation.y;
			link.t.z = tf.transform.translation.z;
			mapFromCam = br_vision::opticalFromLink(link);
			return true;
		}catch(const tf2::TransformException&){
			// no TF yet, try the robot pose from the world
		}
	}
	if(!bHaveWorld) return false;
	const br_vision::Pose3 base = br_vision::poseFromRpy(f64BaseX, f64BaseY, f64BaseZ, 0.0, 0.0, f64BaseYaw);
	const br_vision::Pose3 mount = br_vision::poseFromRpy(
		vMountXyz[0], vMountXyz[1], vMountXyz[2], vMountRpy[0], vMountRpy[1], vMountRpy[2]
	);
	mapFromCam = br_vision::opticalFromLink(br_vision::poseCompose(base, mount));
	return true;
}

void BrVisionNode::vis_imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg){
	if(!vis_needed()) return;

	// Skip frames that come faster than max_fps. Time of the image, not of the callback
	rclcpp::Time tNow(msg->header.stamp, get_clock()->get_clock_type());
	if(tNow.nanoseconds() == 0) tNow = now();
	const double dt = lastFrameTime.nanoseconds() != 0 ? (tNow - lastFrameTime).seconds() : 0.0;
	if(f64MaxFps > 0.0 && dt > 0.0){
		// A late frame makes the next gap short, that one is not too fast
		if(dt + f64Late < 0.9 / f64MaxFps) return;
		f64Late = std::clamp(dt + f64Late - 1.0 / f64MaxFps, 0.0, 1.0 / f64MaxFps);
	}
	if(dt > 0.0){
		const double fps = 1.0 / dt;
		f64ShownFps = f64ShownFps > 0.0 ? 0.9 * f64ShownFps + 0.1 * fps : fps;
	}
	lastFrameTime = tNow;

	// No copy if the image is already bgr8
	cv_bridge::CvImageConstPtr cvImg;
	try{
		cvImg = cv_bridge::toCvShare(msg, "bgr8");
	}catch(const cv_bridge::Exception& e){
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 5000, "cv_bridge : %s", e.what());
		return;
	}
	const cv::Mat& bgr = cvImg->image;
	if(bgr.cols != i32ImgW || bgr.rows != i32ImgH) vis_setupCamera(bgr.cols, bgr.rows);

	if(sMode == "aruco"){
		vis_arucoStep(bgr, msg->header);
		return;
	}

	br_vision::Pose3 mapFromCam;
	if(!vis_getCameraPose(mapFromCam)){
		RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000, "No camera pose yet (TF or /br/world)");
		return;
	}
	vis_skyStep(bgr, msg->header, mapFromCam);
}

void BrVisionNode::vis_skyStep(const cv::Mat& bgr, const std_msgs::msg::Header& header, const br_vision::Pose3& mapFromCam){
	const auto tStart = std::chrono::steady_clock::now();

	// 1. Project the tops and read the colour
	checker->check(bgr, mapFromCam, tTops, tResults);

	br_interfaces::msg::SkyTopArray msgTops;
	msgTops.header.stamp = header.stamp;
	msgTops.header.frame_id = sMapFrameId;
	for(const auto& r : tResults){
		br_interfaces::msg::SkyTop t;
		t.spot_id = r.spot_id;
		t.colour = static_cast<uint8_t>(r.colour);
		t.confidence = r.confidence;
		msgTops.tops.push_back(t);
	}
	if(vHeldSkyRoi[2] > 0 && vHeldSkyRoi[3] > 0){
		const cv::Rect roi(
			static_cast<int>(vHeldSkyRoi[0]), static_cast<int>(vHeldSkyRoi[1]),
			static_cast<int>(vHeldSkyRoi[2]), static_cast<int>(vHeldSkyRoi[3])
		);
		const br_vision::HeldSkyResult held = checker->checkHeld(bgr, roi, bHeldSkyLeftIsUp);
		if(held.top_for_red != br_vision::Colour::Unknown){
			br_interfaces::msg::SkyTop t;
			t.spot_id = "held_sky_block";
			t.colour = static_cast<uint8_t>(held.top_for_red);
			t.confidence = held.confidence;
			msgTops.tops.push_back(t);
		}
	}
	pubSkyTops->publish(msgTops);

	if(!tTops.empty() && tResults.empty())
		RCLCPP_INFO_THROTTLE(
			this->get_logger(),
			*get_clock(),
			10000,
			"No tower top in the view (camera z = %.2f m)",
			mapFromCam.t.z
		);

	// 2. Transfer Area, only if somebody listens
	br_vision::TransferResult tTransfer;
	const bool bDoTransfer = field && (bAlwaysOn || pubTransfer->get_subscription_count() > 0);
	if(bDoTransfer){
		tTransfer = checker->checkTransfer(bgr, mapFromCam, tTransferBox);
		if(tTransfer.in_view){
			br_interfaces::msg::TransferAreaState msgTransfer;
			msgTransfer.stamp = header.stamp;
			msgTransfer.n_earth = static_cast<uint8_t>(tTransfer.n_earth);
			msgTransfer.n_sky = static_cast<uint8_t>(tTransfer.n_sky);
			msgTransfer.mustika_present = false;
			msgTransfer.confidence = tTransfer.confidence;
			pubTransfer->publish(msgTransfer);
		}
	}

	// 3. Colour boxes, only for the debug image
	const bool bDebug = pubDebugImage.getNumSubscribers() > 0;
	if(bDebug) tBoxes = checker->findBoxes(bgr);

	std::chrono::duration<double, std::milli> tUsed = std::chrono::steady_clock::now() - tStart;
	if(f64BoardSlowdown > 1.0){
		tUsed *= f64BoardSlowdown;
		std::this_thread::sleep_until(tStart + std::chrono::duration_cast<std::chrono::steady_clock::duration>(tUsed));
	}
	f64DetectMs = f64DetectMs > 0.0 ? 0.9 * f64DetectMs + 0.1 * tUsed.count() : tUsed.count();

	if(pubFov->get_subscription_count() > 0) vis_publishFov(mapFromCam, header.stamp);
	if(bDebug)
		vis_publishDebug(bgr, header, tResults, bDoTransfer ? &tTransfer : nullptr);
}

void BrVisionNode::vis_arucoStep(const cv::Mat& bgr, const std_msgs::msg::Header& header){
	const auto markers = aruco->detect(bgr);
	geometry_msgs::msg::PoseArray msgPoses;
	std_msgs::msg::Int32MultiArray msgIds;
	msgPoses.header.stamp = header.stamp;
	msgPoses.header.frame_id = sOpticalFrameId;
	for(const auto& m : markers){
		const cv::Mat& r = m.rot;
		// Rotation matrix to quaternion
		const double tr = r.at<double>(0, 0) + r.at<double>(1, 1) + r.at<double>(2, 2);
		double qw, qx, qy, qz;
		if(tr > 0.0){
			const double s = std::sqrt(tr + 1.0) * 2.0;
			qw = 0.25 * s;
			qx = (r.at<double>(2, 1) - r.at<double>(1, 2)) / s;
			qy = (r.at<double>(0, 2) - r.at<double>(2, 0)) / s;
			qz = (r.at<double>(1, 0) - r.at<double>(0, 1)) / s;
		}else if(r.at<double>(0, 0) > r.at<double>(1, 1) && r.at<double>(0, 0) > r.at<double>(2, 2)){
			const double s = std::sqrt(1.0 + r.at<double>(0, 0) - r.at<double>(1, 1) - r.at<double>(2, 2)) * 2.0;
			qw = (r.at<double>(2, 1) - r.at<double>(1, 2)) / s;
			qx = 0.25 * s;
			qy = (r.at<double>(0, 1) + r.at<double>(1, 0)) / s;
			qz = (r.at<double>(0, 2) + r.at<double>(2, 0)) / s;
		}else if(r.at<double>(1, 1) > r.at<double>(2, 2)){
			const double s = std::sqrt(1.0 + r.at<double>(1, 1) - r.at<double>(0, 0) - r.at<double>(2, 2)) * 2.0;
			qw = (r.at<double>(0, 2) - r.at<double>(2, 0)) / s;
			qx = (r.at<double>(0, 1) + r.at<double>(1, 0)) / s;
			qy = 0.25 * s;
			qz = (r.at<double>(1, 2) + r.at<double>(2, 1)) / s;
		}else{
			const double s = std::sqrt(1.0 + r.at<double>(2, 2) - r.at<double>(0, 0) - r.at<double>(1, 1)) * 2.0;
			qw = (r.at<double>(1, 0) - r.at<double>(0, 1)) / s;
			qx = (r.at<double>(0, 2) + r.at<double>(2, 0)) / s;
			qy = (r.at<double>(1, 2) + r.at<double>(2, 1)) / s;
			qz = 0.25 * s;
		}
		geometry_msgs::msg::Pose p;
		p.position.x = m.tvec[0];
		p.position.y = m.tvec[1];
		p.position.z = m.tvec[2];
		p.orientation.w = qw;
		p.orientation.x = qx;
		p.orientation.y = qy;
		p.orientation.z = qz;
		msgPoses.poses.push_back(p);
		msgIds.data.push_back(m.id);
	}
	pubAruco->publish(msgPoses);
	pubArucoIds->publish(msgIds);
}

void BrVisionNode::vis_publishFov(const br_vision::Pose3& mapFromCam, const rclcpp::Time& stamp){
	visualization_msgs::msg::Marker mk;
	mk.header.stamp = stamp;
	mk.header.frame_id = sMapFrameId;
	mk.ns = "camera_fov";
	mk.id = 0;
	mk.type = visualization_msgs::msg::Marker::LINE_LIST;
	mk.action = visualization_msgs::msg::Marker::ADD;
	mk.scale.x = 0.01;
	mk.color.r = 1.0f;
	mk.color.g = 1.0f;
	mk.color.a = 1.0f;
	mk.pose.orientation.w = 1.0;

	const auto corners = checker->camera().frustum(f64FovDepth);
	std::vector<geometry_msgs::msg::Point> pts;
	for(const auto& c : corners){
		const br_vision::Vec3 p = br_vision::poseApply(mapFromCam, c);
		geometry_msgs::msg::Point gp;
		gp.x = p.x;
		gp.y = p.y;
		gp.z = p.z;
		pts.push_back(gp);
	}
	geometry_msgs::msg::Point origin;
	origin.x = mapFromCam.t.x;
	origin.y = mapFromCam.t.y;
	origin.z = mapFromCam.t.z;
	for(size_t i = 0; i < 4; i++){
		// Ray from the camera, then one side of the rectangle at the far end
		mk.points.push_back(origin);
		mk.points.push_back(pts[i]);
		mk.points.push_back(pts[i]);
		mk.points.push_back(pts[(i + 1) % 4]);
	}
	pubFov->publish(mk);
}

// Black image while the camera is off, so nobody looks at an old one
void BrVisionNode::vis_publishOff(){
	if(pubDebugImage.getNumSubscribers() == 0) return;
	const double textSize = i32DebugWidth / 1280.0;
	debugSmall = cv::Mat::zeros(i32DebugHeight, i32DebugWidth, CV_8UC3);
	cv::putText(
		debugSmall, "CAMERA OFF", cv::Point(i32DebugWidth / 3, i32DebugHeight / 2),
		cv::FONT_HERSHEY_SIMPLEX, 2.2 * textSize, cv::Scalar(160, 160, 160), 2, cv::LINE_AA
	);
	std_msgs::msg::Header header;
	header.stamp = now();
	header.frame_id = sOpticalFrameId;
	pubDebugImage.publish(*cv_bridge::CvImage(header, "bgr8", debugSmall).toImageMsg());
}

void BrVisionNode::vis_publishDebug(
	const cv::Mat& bgr,
	const std_msgs::msg::Header& header,
	const std::vector<br_vision::SkyTopResult>& tops,
	const br_vision::TransferResult* transfer)
{
	// Small image, then draw on it
	cv::resize(bgr, debugSmall, cv::Size(i32DebugWidth, i32DebugHeight), 0.0, 0.0, cv::INTER_AREA);
	const float sx = static_cast<float>(i32DebugWidth) / static_cast<float>(bgr.cols);
	const float sy = static_cast<float>(i32DebugHeight) / static_cast<float>(bgr.rows);
	const double textSize = i32DebugWidth / 1280.0;
	for(const auto& b : tBoxes){
		const bool bRed = b.colour == br_vision::Colour::Red;
		const cv::Scalar col = bRed ? cv::Scalar(0, 255, 255) : cv::Scalar(255, 255, 0);
		const cv::Rect r(cvRound(b.box.x * sx), cvRound(b.box.y * sy), cvRound(b.box.width * sx), cvRound(b.box.height * sy));
		cv::rectangle(debugSmall, r, col, 2);
		const std::string sName = cv::format("%s %.2f", bRed ? "red" : "blue", b.fill);
		cv::putText(debugSmall, sName, cv::Point(r.x + 4, r.y + cvRound(28 * textSize)), cv::FONT_HERSHEY_SIMPLEX, textSize, col, 1, cv::LINE_AA);
		// A held block in front of the camera
		if(b.box.area() * b.fill > 0.6 * bgr.cols * bgr.rows)
			cv::putText(
				debugSmall, "VIEW BLOCKED", cv::Point(i32DebugWidth / 4, i32DebugHeight / 2),
				cv::FONT_HERSHEY_SIMPLEX, 2.2 * textSize, cv::Scalar(255, 255, 255), 2, cv::LINE_AA
			);
	}
	for(const auto& t : tops){
		std::vector<cv::Point> poly;
		for(const auto& p : t.poly) poly.push_back(cv::Point(cvRound(p.x * sx), cvRound(p.y * sy)));
		cv::Scalar col(200, 200, 200);
		if(t.colour == br_vision::Colour::Red) col = cv::Scalar(0, 255, 255);
		if(t.colour == br_vision::Colour::Blue) col = cv::Scalar(255, 255, 0);
		cv::polylines(debugSmall, poly, true, col, 1);
		cv::putText(debugSmall, t.spot_id, poly[0], cv::FONT_HERSHEY_SIMPLEX, 0.3, col, 1);
	}
	if(transfer){
		for(const auto& b : transfer->blocks){
			cv::circle(debugSmall, cv::Point(cvRound(b.centre.x * sx), cvRound(b.centre.y * sy)), 3, cv::Scalar(0, 255, 0), 1);
			cv::putText(
				debugSmall,
				b.sky ? "S" : "E",
				cv::Point(cvRound(b.centre.x * sx) + 4, cvRound(b.centre.y * sy)),
				cv::FONT_HERSHEY_SIMPLEX,
				0.3,
				cv::Scalar(0, 255, 0),
				1
			);
		}
	}
	// Frames per second and time of one frame
	std::string sInfo = cv::format("%.1f fps  detect %.1f ms", f64ShownFps, f64DetectMs);
	if(f64BoardSlowdown > 1.0) sInfo += cv::format("  (board guess, PC x%.1f)", f64BoardSlowdown);
	const int barH = cvRound(40 * textSize);
	cv::rectangle(debugSmall, cv::Rect(0, i32DebugHeight - barH, i32DebugWidth, barH), cv::Scalar(0, 0, 0), cv::FILLED);
	cv::putText(
		debugSmall, sInfo, cv::Point(6, i32DebugHeight - cvRound(12 * textSize)),
		cv::FONT_HERSHEY_SIMPLEX, textSize, cv::Scalar(255, 255, 255), 1, cv::LINE_AA
	);
	cv_bridge::CvImage out(header, "bgr8", debugSmall);
	pubDebugImage.publish(*out.toImageMsg());
}
