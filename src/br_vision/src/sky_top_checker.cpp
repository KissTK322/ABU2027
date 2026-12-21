// BR vision sky top checker
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

#include "br_vision/sky_top_checker.hpp"

namespace br_vision{

SkyTopChecker::SkyTopChecker(const CameraModel& cam, const ColourParams& colour, const CheckerParams& params)
	: cam_(cam), colour_(colour), params_(params){
}

void SkyTopChecker::setCamera(const CameraModel& cam){
	cam_ = cam;
}

bool SkyTopChecker::topPolygon(const Pose3& mapFromCam, const TowerTop& top, std::array<cv::Point2f, 4>& poly) const{
	// A top face is only visible from above
	if(mapFromCam.t.z < top.z + params_.min_top_clearance) return false;

	const double h = top.size / 2.0;
	const double cx[4] = {-h, h, h, -h};
	const double cy[4] = {-h, -h, h, h};
	for(size_t i = 0; i < 4; i++){
		Vec3 p{top.x + cx[i], top.y + cy[i], top.z};
		if(!cam_.projectMap(mapFromCam, p, poly[i])) return false;
		if(!cam_.inImage(poly[i], static_cast<float>(params_.edge_margin))) return false;
	}
	return true;
}

void SkyTopChecker::check(
	const cv::Mat& bgr, const Pose3& mapFromCam, const std::vector<TowerTop>& tops, std::vector<SkyTopResult>& out)
{
	out.clear();
	for(const auto& top : tops){
		SkyTopResult res;
		res.spot_id = top.spot_id;
		if(!topPolygon(mapFromCam, top, res.poly)) continue;
		const ColourResult cr = colour_.classify(bgr, res.poly.data(), 4);
		res.colour = cr.colour;
		res.confidence = cr.confidence;
		out.push_back(res);
	}
}

HeldSkyResult SkyTopChecker::checkHeld(const cv::Mat& bgr, const cv::Rect& roi, bool left_half_is_up){
	HeldSkyResult res;
	if(bgr.empty() || bgr.type() != CV_8UC3) return res;
	const cv::Rect clipped = roi & cv::Rect(0, 0, bgr.cols, bgr.rows);
	if(clipped.width < 4 || clipped.height < 2) return res;
	const int half = clipped.width / 2;
	const cv::Point2f leftPoly[4] = {
		cv::Point2f(clipped.x, clipped.y), cv::Point2f(clipped.x + half, clipped.y),
		cv::Point2f(clipped.x + half, clipped.y + clipped.height), cv::Point2f(clipped.x, clipped.y + clipped.height)
	};
	const cv::Point2f rightPoly[4] = {
		cv::Point2f(clipped.x + half, clipped.y), cv::Point2f(clipped.x + clipped.width, clipped.y),
		cv::Point2f(clipped.x + clipped.width, clipped.y + clipped.height), cv::Point2f(clipped.x + half, clipped.y + clipped.height)
	};
	const ColourResult left = colour_.classify(bgr, leftPoly, 4);
	const ColourResult right = colour_.classify(bgr, rightPoly, 4);
	res.left = left.colour;
	res.right = right.colour;
	res.confidence = std::min(left.confidence, right.confidence);
	const Colour up = left_half_is_up ? left.colour : right.colour;
	const Colour down = left_half_is_up ? right.colour : left.colour;
	if((up == Colour::Red && down == Colour::Blue) || (up == Colour::Blue && down == Colour::Red)){
		res.top_for_red = up;
		res.top_for_blue = up;
	}else{
		return res;
	}
	// Rotate when current upward side is not the team's colour.
	res.rotate_for_red = res.top_for_red != Colour::Red;
	res.rotate_for_blue = res.top_for_blue != Colour::Blue;
	return res;
}

TransferResult SkyTopChecker::checkTransfer(const cv::Mat& bgr, const Pose3& mapFromCam, const TransferBox& box){
	TransferResult res;
	if(bgr.empty() || bgr.type() != CV_8UC3) return res;

	// Floor corners must be in front of the camera and mostly inside the image
	const double xs[2] = {box.min_x, box.max_x};
	const double ys[2] = {box.min_y, box.max_y};
	int nIn = 0;
	float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
	for(double z : {box.z, box.z + box.earth_size}){
		for(double x : xs){
			for(double y : ys){
				cv::Point2f px;
				if(!cam_.projectMap(mapFromCam, Vec3{x, y, z}, px)) return res;
				if(z == box.z && cam_.inImage(px)) nIn++;
				x0 = std::min(x0, px.x);
				y0 = std::min(y0, px.y);
				x1 = std::max(x1, px.x);
				y1 = std::max(y1, px.y);
			}
		}
	}
	if(nIn < 3) return res;
	res.in_view = true;

	cv::Rect rect(
		static_cast<int>(std::floor(x0)),
		static_cast<int>(std::floor(y0)),
		static_cast<int>(std::ceil(x1 - x0)) + 1,
		static_cast<int>(std::ceil(y1 - y0)) + 1
	);
	rect &= cv::Rect(0, 0, bgr.cols, bgr.rows);
	if(rect.width < 4 || rect.height < 4) return res;

	const cv::Mat lab = colour_.label(bgr, rect);
	const double zEarth = box.z + box.earth_size;
	const double zSky = box.z + box.sky_size;
	float confSum = 0.0f;

	// Blobs of one colour, then size from the distance tells Earth from Sky
	for(int k = 1; k <= 2; k++){
		cv::compare(lab, cv::Scalar(k), blobMask_, cv::CMP_EQ);
		const int n = cv::connectedComponentsWithStats(blobMask_, blobLabels_, blobStats_, blobCentroids_, 8, CV_32S);
		for(int i = 1; i < n; i++){
			const int area = blobStats_.at<int>(i, cv::CC_STAT_AREA);
			if(area < params_.min_blob_px) continue;
			const double u = blobCentroids_.at<double>(i, 0) + rect.x;
			const double v = blobCentroids_.at<double>(i, 1) + rect.y;

			// Depth of the centre on the Earth top plane and on the Sky top plane
			const Vec3 ray = cam_.ray(u, v);
			const Vec3 o = mapFromCam.t;
			const Vec3 d = poseApply(mapFromCam, ray);
			const Vec3 dir{d.x - o.x, d.y - o.y, d.z - o.z};
			if(std::fabs(dir.z) < 1e-6) continue;
			double errE = 1e9, errS = 1e9;
			for(int h = 0; h < 2; h++){
				const double z = h == 0 ? zEarth : zSky;
				const double s = (z - o.z) / dir.z;
				if(s <= 0.0) continue;
				const double widthM = std::sqrt(static_cast<double>(area)) * s / cam_.intrinsics().fx;
				const double err = std::fabs(std::log(widthM / (h == 0 ? box.earth_size : box.sky_size)));
				(h == 0 ? errE : errS) = err;
			}
			const bool bSky = errS < errE;
			const double best = bSky ? errS : errE;
			if(best > 0.45) continue; // not the size of a block
			TransferBlock b;
			b.sky = bSky;
			b.colour = k == 1 ? Colour::Red : Colour::Blue;
			b.centre = cv::Point2f(static_cast<float>(u), static_cast<float>(v));
			res.blocks.push_back(b);
			if(bSky) res.n_sky++; else res.n_earth++;
			confSum += static_cast<float>(1.0 - best / 0.45);
		}
	}
	res.confidence = res.blocks.empty() ? 0.5f : confSum / static_cast<float>(res.blocks.size());
	return res;
}

}
