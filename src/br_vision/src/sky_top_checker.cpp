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
		if(params_.search_m > 0.0){
			// Not found: unknown, never the colour of something else at the map position
			if(findTop(bgr, mapFromCam, top, res) || topPolygon(mapFromCam, top, res.poly)) out.push_back(res);
			continue;
		}
		if(!topPolygon(mapFromCam, top, res.poly)) continue;
		const ColourResult cr = colour_.classify(bgr, res.poly.data(), 4);
		res.colour = cr.colour;
		res.confidence = cr.confidence;
		out.push_back(res);
	}
}

int SkyTopChecker::labelAt(const cv::Mat& lab, const cv::Rect& rect, const Pose3& mapFromCam, const Vec3& p) const{
	cv::Point2f px;
	if(!cam_.projectMap(mapFromCam, p, px)) return -1;
	const int u = cvRound(px.x) - rect.x;
	const int v = cvRound(px.y) - rect.y;
	if(u < 0 || v < 0 || u >= lab.cols || v >= lab.rows) return -1;
	return lab.at<uchar>(v, u);
}

double SkyTopChecker::fitTop(const cv::Mat& lab, const cv::Rect& rect, const Pose3& mapFromCam, const TowerTop& top, int c) const{
	const double h = top.size / 2.0;

	// 1. Top face, all of it in the picture. Most places stop here
	int nTop = 0;
	for(int i = -2; i <= 2; i++){
		for(int k = -2; k <= 2; k++){
			const int l = labelAt(lab, rect, mapFromCam, Vec3{top.x + 0.45 * i * h, top.y + 0.45 * k * h, top.z});
			if(l < 0) return 0.0;
			nTop += l == c;
		}
	}
	const double fTop = nTop / 25.0;
	if(fTop < 0.8) return 0.0;

	// 2. Each side: a far one ends at the background, a near one shows both colours
	const double out = h + 0.04;
	int nOut = 0, nOutOk = 0, nUp = 0, nUpOk = 0, nLow = 0, nLowOk = 0;
	const double nx[4] = {1, -1, 0, 0};
	const double ny[4] = {0, 0, 1, -1};
	for(int s = 0; s < 4; s++){
		const bool bNear = (mapFromCam.t.x - top.x) * nx[s] + (mapFromCam.t.y - top.y) * ny[s] > h + 0.03;
		for(int i = -2; i <= 2; i++){
			const double a = 0.4 * i * h;
			if(!bNear){
				const int l = labelAt(lab, rect, mapFromCam, Vec3{top.x + nx[s] * out + ny[s] * a, top.y + ny[s] * out + nx[s] * a, top.z});
				if(l < 0) continue;
				nOut++;
				nOutOk += l != c;
				continue;
			}
			const double x = top.x + nx[s] * h + ny[s] * a;
			const double y = top.y + ny[s] * h + nx[s] * a;
			const int up = labelAt(lab, rect, mapFromCam, Vec3{x, y, top.z - 0.25 * top.size});
			const int low = labelAt(lab, rect, mapFromCam, Vec3{x, y, top.z - 0.75 * top.size});
			if(up >= 0){ nUp++; nUpOk += up == c; }
			if(low >= 0){ nLow++; nLowOk += low == 3 - c; }
		}
	}
	const double fOut = nOut > 0 ? static_cast<double>(nOutOk) / nOut : 0.0;
	if(!params_.half_sides) return fOut < 0.6 ? 0.0 : (fTop + fOut) / 2.0;
	// A block of the same colour can stand behind, the two colours on the side say more
	if(fOut < 0.3) return 0.0;
	// Without the lower half it could be any block of this colour
	if(nLow < 3) return 0.0;
	const double fUp = nUp > 0 ? static_cast<double>(nUpOk) / nUp : 0.0;
	const double fLow = static_cast<double>(nLowOk) / nLow;
	if(fLow < 0.6 || fUp < 0.6) return 0.0;
	return (fTop + fOut + fUp + fLow) / 4.0;
}

bool SkyTopChecker::findTop(const cv::Mat& bgr, const Pose3& mapFromCam, const TowerTop& top, SkyTopResult& res){
	if(bgr.empty() || bgr.type() != CV_8UC3) return false;
	const double dx = top.x - mapFromCam.t.x;
	const double dy = top.y - mapFromCam.t.y;
	const double dist = std::hypot(dx, dy);
	if(dist < 0.2 || mapFromCam.t.z < top.z + params_.min_top_clearance) return false;
	const double ex = dx / dist, ey = dy / dist; // from the camera to the tower

	// Part of the picture where the block can be
	const double r = params_.search_m;
	float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
	for(double f : {-r - 0.2, r + 0.2}){
		for(double s : {-r - 0.2, r + 0.2}){
			for(double z : {-params_.search_z - top.size, params_.search_z}){
				cv::Point2f px;
				if(!cam_.projectMap(mapFromCam, Vec3{top.x + f * ex - s * ey, top.y + f * ey + s * ex, top.z + z}, px)) return false;
				x0 = std::min(x0, px.x);
				y0 = std::min(y0, px.y);
				x1 = std::max(x1, px.x);
				y1 = std::max(y1, px.y);
			}
		}
	}
	x0 = std::max(x0, 0.0f);
	y0 = std::max(y0, 0.0f);
	x1 = std::min(x1, static_cast<float>(bgr.cols));
	y1 = std::min(y1, static_cast<float>(bgr.rows));
	if(x1 - x0 < 8.0f || y1 - y0 < 8.0f) return false;
	const cv::Rect rect(static_cast<int>(x0), static_cast<int>(y0), static_cast<int>(x1 - x0), static_cast<int>(y1 - y0));
	const cv::Mat lab = colour_.label(bgr, rect);

	// Best place of each colour, a near one wins if two are the same
	double best[3] = {0.0, 0.0, 0.0};
	double conf[3] = {0.0, 0.0, 0.0};
	TowerTop place[3];
	const int nSide = static_cast<int>(std::ceil(r / 0.04));
	const int nFwd = static_cast<int>(std::ceil(r / 0.06));
	const int nZ = static_cast<int>(std::ceil(params_.search_z / 0.04));
	for(int f = -nFwd; f <= nFwd; f++){
		for(int s = -nSide; s <= nSide; s++){
			for(int z = -nZ; z <= nZ; z++){
				TowerTop t = top;
				t.x += 0.06 * f * ex - 0.04 * s * ey;
				t.y += 0.06 * f * ey + 0.04 * s * ex;
				t.z += 0.04 * z;
				const double away = std::hypot(0.06 * f, 0.04 * s) + 0.04 * std::abs(z);
				for(int c = 1; c <= 2; c++){
					const double fit = fitTop(lab, rect, mapFromCam, t, c);
					if(fit <= 0.0 || fit - 0.1 * away <= best[c]) continue;
					best[c] = fit - 0.1 * away;
					conf[c] = fit;
					place[c] = t;
				}
			}
		}
	}
	const int c = best[1] >= best[2] ? 1 : 2;
	if(best[c] <= 0.0 || best[c] - best[3 - c] < 0.1) return false;
	if(!topPolygon(mapFromCam, place[c], res.poly)) return false;
	res.colour = c == 1 ? Colour::Red : Colour::Blue;
	res.confidence = static_cast<float>(conf[c]);
	return true;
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

std::vector<ColourBox> SkyTopChecker::findBoxes(const cv::Mat& bgr){
	std::vector<ColourBox> res;
	if(bgr.empty() || bgr.type() != CV_8UC3) return res;
	const cv::Mat lab = colour_.label(bgr, cv::Rect(0, 0, bgr.cols, bgr.rows));
	for(int k = 1; k <= 2; k++){
		cv::compare(lab, cv::Scalar(k), blobMask_, cv::CMP_EQ);
		const int n = cv::connectedComponentsWithStats(blobMask_, blobLabels_, blobStats_, blobCentroids_, 8, CV_32S);
		for(int i = 1; i < n; i++){
			const int area = blobStats_.at<int>(i, cv::CC_STAT_AREA);
			if(area < params_.min_box_px) continue;
			ColourBox b;
			b.colour = k == 1 ? Colour::Red : Colour::Blue;
			b.box = cv::Rect(
				blobStats_.at<int>(i, cv::CC_STAT_LEFT), blobStats_.at<int>(i, cv::CC_STAT_TOP),
				blobStats_.at<int>(i, cv::CC_STAT_WIDTH), blobStats_.at<int>(i, cv::CC_STAT_HEIGHT)
			);
			b.fill = static_cast<float>(area) / static_cast<float>(b.box.area());
			res.push_back(b);
		}
	}
	return res;
}

}
