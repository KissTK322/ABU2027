// BR vision test helpers, draw fake camera images with OpenCV
// Robot Club KMITL (RB27) BR team
#ifndef BR_VISION_SYNTHETIC_HPP
#define BR_VISION_SYNTHETIC_HPP

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "br_vision/camera_model.hpp"

namespace synth{

using br_vision::CameraModel;
using br_vision::Pose3;
using br_vision::Vec3;

// BGR colours of the fake blocks
inline cv::Scalar kRed(){ return cv::Scalar(30, 30, 210); }
inline cv::Scalar kBlue(){ return cv::Scalar(200, 60, 30); }
inline cv::Scalar kGrey(){ return cv::Scalar(120, 125, 130); }

// Camera at eye, looking at target, x_opt right, y_opt down
inline Pose3 lookAt(const Vec3& eye, const Vec3& target){
	Vec3 f{target.x - eye.x, target.y - eye.y, target.z - eye.z};
	const double n = std::sqrt(f.x * f.x + f.y * f.y + f.z * f.z);
	f = Vec3{f.x / n, f.y / n, f.z / n};
	// right = f x up, up is +z
	Vec3 rgt{f.y, -f.x, 0.0};
	const double m = std::sqrt(rgt.x * rgt.x + rgt.y * rgt.y);
	rgt = Vec3{rgt.x / m, rgt.y / m, 0.0};
	// down = f x right
	const Vec3 dn{f.y * rgt.z - f.z * rgt.y, f.z * rgt.x - f.x * rgt.z, f.x * rgt.y - f.y * rgt.x};
	Pose3 p;
	p.r = {{rgt.x, dn.x, f.x, rgt.y, dn.y, f.y, rgt.z, dn.z, f.z}};
	p.t = eye;
	return p;
}

// Grey floor with a soft gradient
inline cv::Mat makeBackground(int w, int h){
	cv::Mat img(h, w, CV_8UC3);
	for(int y = 0; y < h; y++){
		const uchar v = static_cast<uchar>(110 + 40 * y / h);
		img.row(y).setTo(cv::Scalar(v, v + 3, v + 6));
	}
	return img;
}

inline bool projectPoly(const CameraModel& cam, const Pose3& pose, const std::vector<Vec3>& pts, std::vector<cv::Point>& out){
	out.clear();
	for(const auto& p : pts){
		cv::Point2f px;
		if(!cam.projectMap(pose, p, px)) return false;
		out.push_back(cv::Point(cvRound(px.x * 16.0f), cvRound(px.y * 16.0f)));
	}
	return true;
}

// A cube from zBottom to zTop. Side faces are darker, top face is the full colour
inline void drawBox(
	cv::Mat& img, const CameraModel& cam, const Pose3& pose,
	double cx, double cy, double zBottom, double zTop, double size, const cv::Scalar& col)
{
	const double h = size / 2.0;
	// outward normal and the two corners (x, y) of each side
	const double sides[4][6] = {
		{1, 0, h, -h, h, h}, {-1, 0, -h, -h, -h, h}, {0, 1, -h, h, h, h}, {0, -1, -h, -h, h, -h}
	};
	for(const auto& s : sides){
		const Vec3 mid{cx + s[0] * h, cy + s[1] * h, (zBottom + zTop) / 2.0};
		if((pose.t.x - mid.x) * s[0] + (pose.t.y - mid.y) * s[1] <= 0.0) continue;
		const std::vector<Vec3> face = {
			{cx + s[2], cy + s[3], zBottom}, {cx + s[4], cy + s[5], zBottom},
			{cx + s[4], cy + s[5], zTop}, {cx + s[2], cy + s[3], zTop}
		};
		std::vector<cv::Point> poly;
		if(projectPoly(cam, pose, face, poly))
			cv::fillConvexPoly(img, poly, col * 0.6, cv::LINE_AA, 4);
	}
	const std::vector<Vec3> top = {
		{cx - h, cy - h, zTop}, {cx + h, cy - h, zTop}, {cx + h, cy + h, zTop}, {cx - h, cy + h, zTop}
	};
	std::vector<cv::Point> poly;
	if(projectPoly(cam, pose, top, poly))
		cv::fillConvexPoly(img, poly, col, cv::LINE_AA, 4);
}

// Cover about half of a polygon (the part left of its mean x) with a colour
inline void occludeHalf(cv::Mat& img, const std::vector<cv::Point2f>& poly, const cv::Scalar& col){
	float mid = 0.0f;
	for(const auto& p : poly) mid += p.x;
	mid /= static_cast<float>(poly.size());
	std::vector<cv::Point2f> keep;
	for(size_t i = 0; i < poly.size(); i++){
		const cv::Point2f a = poly[i], b = poly[(i + 1) % poly.size()];
		const bool ain = a.x <= mid, bin = b.x <= mid;
		if(ain) keep.push_back(a);
		if(ain != bin){
			const float t = (mid - a.x) / (b.x - a.x);
			keep.push_back(a + (b - a) * t);
		}
	}
	std::vector<cv::Point> pts;
	for(const auto& p : keep) pts.push_back(cv::Point(cvRound(p.x * 16.0f), cvRound(p.y * 16.0f)));
	if(pts.size() >= 3) cv::fillConvexPoly(img, pts, col, cv::LINE_8, 4);
}

// Light change, gain per channel (b, g, r) and an offset
inline cv::Mat light(const cv::Mat& img, const cv::Scalar& gain, double offset){
	cv::Mat out;
	std::vector<cv::Mat> ch;
	cv::split(img, ch);
	for(int i = 0; i < 3; i++) ch[static_cast<size_t>(i)].convertTo(ch[static_cast<size_t>(i)], CV_8U, gain[i], offset);
	cv::merge(ch, out);
	return out;
}

inline void addNoise(cv::Mat& img, double sigma, uint64_t seed){
	cv::RNG rng(seed);
	cv::Mat noise(img.size(), CV_16SC3);
	rng.fill(noise, cv::RNG::NORMAL, cv::Scalar::all(0), cv::Scalar::all(sigma));
	cv::Mat tmp;
	img.convertTo(tmp, CV_16SC3);
	tmp += noise;
	tmp.convertTo(img, CV_8UC3);
}

inline void blur(cv::Mat& img, double sigma){
	if(sigma > 0.0) cv::GaussianBlur(img, img, cv::Size(0, 0), sigma);
}

// Marker with a white border, pose is the marker in the camera frame (cv convention).
// The camera has no distortion here.
inline void drawTag(cv::Mat& img, const CameraModel& cam, int id, double length, const cv::Vec3d& rvec, const cv::Vec3d& tvec){
	const int cells = 7;       // 5 bits + black border
	const int cell = 16;       // pixels per cell in the tag image
	const int quiet = 16;      // white margin in the tag image
	cv::Mat tag;
	cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL), id, cells * cell, tag, 1);
	cv::Mat canvas(cells * cell + 2 * quiet, cells * cell + 2 * quiet, CV_8UC1, cv::Scalar(255));
	tag.copyTo(canvas(cv::Rect(quiet, quiet, cells * cell, cells * cell)));
	cv::cvtColor(canvas, canvas, cv::COLOR_GRAY2BGR);

	// the marker length is the black square, 7 cells
	const double half = (length / cells) * (cells + 2.0 * quiet / cell) / 2.0;
	const std::vector<cv::Point3f> obj = {
		{static_cast<float>(-half), static_cast<float>(half), 0.0f}, {static_cast<float>(half), static_cast<float>(half), 0.0f},
		{static_cast<float>(half), static_cast<float>(-half), 0.0f}, {static_cast<float>(-half), static_cast<float>(-half), 0.0f}
	};
	std::vector<cv::Point2f> px;
	cv::projectPoints(obj, rvec, tvec, cam.cameraMatrix(), cv::Mat(), px);
	const float w = static_cast<float>(canvas.cols);
	const std::vector<cv::Point2f> src = {{0, 0}, {w, 0}, {w, w}, {0, w}};
	const cv::Mat H = cv::getPerspectiveTransform(src, px);
	cv::Mat warped, mask;
	cv::warpPerspective(canvas, warped, H, img.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
	cv::warpPerspective(cv::Mat(canvas.size(), CV_8UC1, cv::Scalar(255)), mask, H, img.size(), cv::INTER_NEAREST);
	warped.copyTo(img, mask);
}

}

#endif
