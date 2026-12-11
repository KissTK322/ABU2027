// BR vision camera model, pinhole with distortion, no ROS
// Robot Club KMITL (RB27) BR team
#ifndef BR_VISION_CAMERA_MODEL_HPP
#define BR_VISION_CAMERA_MODEL_HPP

#include <array>

#include <opencv2/core.hpp>

namespace br_vision{

struct Vec3{
	double x = 0.0, y = 0.0, z = 0.0;
};

// Camera matrix and distortion (k1 k2 p1 p2 k3), values of the C270 calibration
struct Intrinsics{
	int width = 1280, height = 720;
	double fx = 1522.8241182981392, fy = 1517.1308545529491;
	double cx = 768.53067585781957, cy = 380.91541933725438;
	double k1 = 0.1464461223556984, k2 = 0.27380329724286345;
	double p1 = 0.0093259423924284407, p2 = 0.024279238533790583;
	double k3 = -1.6366853713736187;
};

// Same camera at another image size (640x360 is half of 1280x720)
Intrinsics scaleIntrinsics(const Intrinsics& in, int width, int height);

// p_parent = R * p_child + t, R is row major
struct Pose3{
	std::array<double, 9> r{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
	Vec3 t;
};

Vec3 poseApply(const Pose3& pose, const Vec3& p);
Vec3 poseApplyInv(const Pose3& pose, const Vec3& p);
Pose3 poseCompose(const Pose3& a, const Pose3& b);
Pose3 poseFromRpy(double x, double y, double z, double roll, double pitch, double yaw);

// ROS camera_link (x forward, z up) to the optical frame (x right, y down, z forward)
Pose3 opticalFromLink(const Pose3& mapFromLink);

class CameraModel{
	public:

	CameraModel(const Intrinsics& in = Intrinsics());

	// pCam is in the optical frame, false if the point is behind the camera
	bool project(const Vec3& pCam, cv::Point2f& px) const;
	bool projectMap(const Pose3& mapFromCam, const Vec3& pMap, cv::Point2f& px) const;

	// Ray through a pixel in the optical frame (z = 1), distortion removed
	Vec3 ray(double u, double v) const;

	bool inImage(const cv::Point2f& px, float margin = 0.0f) const;

	// Corners of the view at a given depth, optical frame, for the rViz lines
	std::array<Vec3, 4> frustum(double depth) const;

	cv::Mat cameraMatrix() const;
	const Intrinsics& intrinsics() const { return in_; }

	private:

	Intrinsics in_;
};

}

#endif
