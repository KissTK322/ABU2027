// BR vision ArUco detector, DICT_ARUCO_ORIGINAL like the mobile robot project, no ROS
// Robot Club KMITL (RB27) BR team
#ifndef BR_VISION_ARUCO_DETECTOR_HPP
#define BR_VISION_ARUCO_DETECTOR_HPP

#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>

namespace br_vision{

struct ArucoMarker{
	int id = -1;
	cv::Vec3d rvec, tvec; // marker in the camera optical frame
	cv::Mat rot;          // 3x3 from rvec
	std::vector<cv::Point2f> corners;
};

class ArucoDetector{
	public:

	// K is 3x3, dist is k1 k2 p1 p2 k3, length is the black square side in metres
	ArucoDetector(const cv::Mat& K, const cv::Mat& dist, double length);

	void setCamera(const cv::Mat& K, const cv::Mat& dist);
	std::vector<ArucoMarker> detect(const cv::Mat& bgr);

	private:

	cv::Ptr<cv::aruco::Dictionary> dict_;
	cv::Ptr<cv::aruco::DetectorParameters> params_;
	cv::Mat K_, dist_;
	double length_;
};

}

#endif
