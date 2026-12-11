// BR vision camera model
// Robot Club KMITL (RB27) BR team

#include <cmath>

#include "br_vision/camera_model.hpp"

namespace br_vision{

Intrinsics scaleIntrinsics(const Intrinsics& in, int width, int height){
	Intrinsics out = in;
	const double sx = static_cast<double>(width) / in.width;
	const double sy = static_cast<double>(height) / in.height;
	out.width = width;
	out.height = height;
	out.fx = in.fx * sx;
	out.cx = in.cx * sx;
	out.fy = in.fy * sy;
	out.cy = in.cy * sy;
	return out;
}

Vec3 poseApply(const Pose3& pose, const Vec3& p){
	const auto& r = pose.r;
	Vec3 o;
	o.x = r[0] * p.x + r[1] * p.y + r[2] * p.z + pose.t.x;
	o.y = r[3] * p.x + r[4] * p.y + r[5] * p.z + pose.t.y;
	o.z = r[6] * p.x + r[7] * p.y + r[8] * p.z + pose.t.z;
	return o;
}

Vec3 poseApplyInv(const Pose3& pose, const Vec3& p){
	const auto& r = pose.r;
	const double dx = p.x - pose.t.x, dy = p.y - pose.t.y, dz = p.z - pose.t.z;
	Vec3 o;
	o.x = r[0] * dx + r[3] * dy + r[6] * dz;
	o.y = r[1] * dx + r[4] * dy + r[7] * dz;
	o.z = r[2] * dx + r[5] * dy + r[8] * dz;
	return o;
}

Pose3 poseCompose(const Pose3& a, const Pose3& b){
	Pose3 o;
	for(int i = 0; i < 3; i++){
		for(int j = 0; j < 3; j++){
			double s = 0.0;
			for(int k = 0; k < 3; k++) s += a.r[i * 3 + k] * b.r[k * 3 + j];
			o.r[i * 3 + j] = s;
		}
	}
	o.t = poseApply(a, b.t);
	return o;
}

Pose3 poseFromRpy(double x, double y, double z, double roll, double pitch, double yaw){
	const double cr = std::cos(roll), sr = std::sin(roll);
	const double cp = std::cos(pitch), sp = std::sin(pitch);
	const double cy = std::cos(yaw), sy = std::sin(yaw);
	Pose3 o;
	// Rz * Ry * Rx
	o.r = {{
		cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
		sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
		-sp, cp * sr, cp * cr
	}};
	o.t.x = x;
	o.t.y = y;
	o.t.z = z;
	return o;
}

Pose3 opticalFromLink(const Pose3& mapFromLink){
	Pose3 linkToOptical;
	linkToOptical.r = {{0, 0, 1, -1, 0, 0, 0, -1, 0}};
	return poseCompose(mapFromLink, linkToOptical);
}

CameraModel::CameraModel(const Intrinsics& in) : in_(in){
}

bool CameraModel::project(const Vec3& pCam, cv::Point2f& px) const{
	if(pCam.z < 0.02) return false;
	const double x = pCam.x / pCam.z;
	const double y = pCam.y / pCam.z;
	const double r2 = x * x + y * y;
	const double radial = 1.0 + in_.k1 * r2 + in_.k2 * r2 * r2 + in_.k3 * r2 * r2 * r2;
	const double xd = x * radial + 2.0 * in_.p1 * x * y + in_.p2 * (r2 + 2.0 * x * x);
	const double yd = y * radial + in_.p1 * (r2 + 2.0 * y * y) + 2.0 * in_.p2 * x * y;
	px.x = static_cast<float>(in_.fx * xd + in_.cx);
	px.y = static_cast<float>(in_.fy * yd + in_.cy);
	return true;
}

bool CameraModel::projectMap(const Pose3& mapFromCam, const Vec3& pMap, cv::Point2f& px) const{
	return project(poseApplyInv(mapFromCam, pMap), px);
}

Vec3 CameraModel::ray(double u, double v) const{
	const double xd = (u - in_.cx) / in_.fx;
	const double yd = (v - in_.cy) / in_.fy;
	// Fixed point iteration, same idea as cv::undistortPoints
	double x = xd, y = yd;
	for(int i = 0; i < 10; i++){
		const double r2 = x * x + y * y;
		const double radial = 1.0 + in_.k1 * r2 + in_.k2 * r2 * r2 + in_.k3 * r2 * r2 * r2;
		const double dx = 2.0 * in_.p1 * x * y + in_.p2 * (r2 + 2.0 * x * x);
		const double dy = in_.p1 * (r2 + 2.0 * y * y) + 2.0 * in_.p2 * x * y;
		x = (xd - dx) / radial;
		y = (yd - dy) / radial;
	}
	Vec3 o;
	o.x = x;
	o.y = y;
	o.z = 1.0;
	return o;
}

bool CameraModel::inImage(const cv::Point2f& px, float margin) const{
	return px.x >= margin && px.y >= margin &&
		px.x <= static_cast<float>(in_.width) - 1.0f - margin &&
		px.y <= static_cast<float>(in_.height) - 1.0f - margin;
}

std::array<Vec3, 4> CameraModel::frustum(double depth) const{
	const double us[4] = {0.0, static_cast<double>(in_.width), static_cast<double>(in_.width), 0.0};
	const double vs[4] = {0.0, 0.0, static_cast<double>(in_.height), static_cast<double>(in_.height)};
	std::array<Vec3, 4> o;
	for(int i = 0; i < 4; i++){
		Vec3 r = ray(us[i], vs[i]);
		o[static_cast<size_t>(i)] = Vec3{r.x * depth, r.y * depth, depth};
	}
	return o;
}

cv::Mat CameraModel::cameraMatrix() const{
	cv::Mat k = cv::Mat::eye(3, 3, CV_64F);
	k.at<double>(0, 0) = in_.fx;
	k.at<double>(1, 1) = in_.fy;
	k.at<double>(0, 2) = in_.cx;
	k.at<double>(1, 2) = in_.cy;
	return k;
}

}
