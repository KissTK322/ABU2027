// BR vision ArUco detector
// Robot Club KMITL (RB27) BR team

#include "br_vision/aruco_detector.hpp"

#include <opencv2/calib3d.hpp>

namespace br_vision{

ArucoDetector::ArucoDetector(const cv::Mat& K, const cv::Mat& dist, double length)
	: K_(K.clone()), dist_(dist.clone()), length_(length){
	dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL);
	params_ = cv::aruco::DetectorParameters::create();
	params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
}

void ArucoDetector::setCamera(const cv::Mat& K, const cv::Mat& dist){
	K_ = K.clone();
	dist_ = dist.clone();
}

std::vector<ArucoMarker> ArucoDetector::detect(const cv::Mat& bgr){
	std::vector<ArucoMarker> out;
	if(bgr.empty()) return out;

	std::vector<int> ids;
	std::vector<std::vector<cv::Point2f>> corners;
	cv::aruco::detectMarkers(bgr, dict_, corners, ids, params_);
	if(ids.empty()) return out;

	std::vector<cv::Vec3d> rvecs, tvecs;
	cv::aruco::estimatePoseSingleMarkers(corners, static_cast<float>(length_), K_, dist_, rvecs, tvecs);
	for(size_t i = 0; i < ids.size(); i++){
		ArucoMarker m;
		m.id = ids[i];
		m.rvec = rvecs[i];
		m.tvec = tvecs[i];
		m.corners = corners[i];
		cv::Rodrigues(m.rvec, m.rot);
		out.push_back(m);
	}
	return out;
}

}
