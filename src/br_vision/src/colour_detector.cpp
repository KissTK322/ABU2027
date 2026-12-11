// BR vision colour detector
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "br_vision/colour_detector.hpp"

namespace br_vision{

ColourDetector::ColourDetector(const ColourParams& params) : params_(params){
}

void ColourDetector::ensure(int w, int h){
	if(hsvBuf_.cols >= w && hsvBuf_.rows >= h) return;
	const int bw = std::max(w, hsvBuf_.cols);
	const int bh = std::max(h, hsvBuf_.rows);
	hsvBuf_.create(bh, bw, CV_8UC3);
	redBuf_.create(bh, bw, CV_8UC1);
	red2Buf_.create(bh, bw, CV_8UC1);
	blueBuf_.create(bh, bw, CV_8UC1);
	maskBuf_.create(bh, bw, CV_8UC1);
	tmpBuf_.create(bh, bw, CV_8UC1);
	labelBuf_.create(bh, bw, CV_8UC1);
}

void ColourDetector::makeMasks(const cv::Mat& bgr, const cv::Rect& rect, int w, int h){
	ensure(w, h);
	const cv::Rect view(0, 0, w, h);
	hsv_ = hsvBuf_(view);
	red_ = redBuf_(view);
	red2_ = red2Buf_(view);
	blue_ = blueBuf_(view);
	mask_ = maskBuf_(view);
	tmp_ = tmpBuf_(view);

	cv::cvtColor(bgr(rect), hsv_, cv::COLOR_BGR2HSV);
	cv::inRange(hsv_, cv::Scalar(0, params_.s_min, params_.v_min), cv::Scalar(params_.red_h_max, 255, 255), red_);
	cv::inRange(hsv_, cv::Scalar(params_.red_h_min2, params_.s_min, params_.v_min), cv::Scalar(179, 255, 255), red2_);
	cv::bitwise_or(red_, red2_, red_);
	cv::inRange(hsv_, cv::Scalar(params_.blue_h_min, params_.s_min, params_.v_min), cv::Scalar(params_.blue_h_max, 255, 255), blue_);
}

ColourResult ColourDetector::classify(const cv::Mat& bgr, const cv::Point2f* poly, int n){
	ColourResult res;
	if(bgr.empty() || bgr.type() != CV_8UC3 || n < 3) return res;

	// Scale the polygon down around its centre
	cv::Point2f c(0.0f, 0.0f);
	for(int i = 0; i < n; i++) c += poly[i];
	c *= 1.0f / static_cast<float>(n);
	std::vector<cv::Point2f> small(static_cast<size_t>(n));
	float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
	for(int i = 0; i < n; i++){
		small[static_cast<size_t>(i)] = c + (poly[i] - c) * static_cast<float>(params_.shrink);
		x0 = std::min(x0, small[static_cast<size_t>(i)].x);
		y0 = std::min(y0, small[static_cast<size_t>(i)].y);
		x1 = std::max(x1, small[static_cast<size_t>(i)].x);
		y1 = std::max(y1, small[static_cast<size_t>(i)].y);
	}
	cv::Rect rect(
		static_cast<int>(std::floor(x0)),
		static_cast<int>(std::floor(y0)),
		static_cast<int>(std::ceil(x1 - x0)) + 2,
		static_cast<int>(std::ceil(y1 - y0)) + 2
	);
	rect &= cv::Rect(0, 0, bgr.cols, bgr.rows);
	if(rect.width < 2 || rect.height < 2) return res;

	makeMasks(bgr, rect, rect.width, rect.height);

	// Polygon mask, 4 bits of sub pixel
	mask_.setTo(0);
	cv::Point pts[16];
	const int m = std::min(n, 16);
	for(int i = 0; i < m; i++){
		pts[i].x = static_cast<int>(std::lround((small[static_cast<size_t>(i)].x - rect.x) * 16.0f));
		pts[i].y = static_cast<int>(std::lround((small[static_cast<size_t>(i)].y - rect.y) * 16.0f));
	}
	cv::fillConvexPoly(mask_, pts, m, cv::Scalar(255), cv::LINE_8, 4);

	res.n_total = cv::countNonZero(mask_);
	cv::bitwise_and(red_, mask_, tmp_);
	res.n_red = cv::countNonZero(tmp_);
	cv::bitwise_and(blue_, mask_, tmp_);
	res.n_blue = cv::countNonZero(tmp_);
	if(res.n_total < 4) return res;

	const double total = static_cast<double>(res.n_total);
	const double fRed = res.n_red / total;
	const double fBlue = res.n_blue / total;
	const bool bRedWins = res.n_red >= res.n_blue;
	const double dom = bRedWins ? fRed : fBlue;
	const double other = bRedWins ? fBlue : fRed;
	const int nDom = bRedWins ? res.n_red : res.n_blue;
	if(nDom < params_.min_pixels || dom < params_.min_frac || other > dom * params_.other_ratio) return res;

	res.colour = bRedWins ? Colour::Red : Colour::Blue;
	res.confidence = static_cast<float>(std::min(1.0, std::max(0.0, dom - other)));
	return res;
}

cv::Mat ColourDetector::label(const cv::Mat& bgr, const cv::Rect& rectIn){
	cv::Rect rect = rectIn & cv::Rect(0, 0, bgr.cols, bgr.rows);
	if(rect.width < 1 || rect.height < 1) return cv::Mat();
	makeMasks(bgr, rect, rect.width, rect.height);
	cv::Mat lab = labelBuf_(cv::Rect(0, 0, rect.width, rect.height));
	// red is 1, blue is 2
	cv::bitwise_and(red_, cv::Scalar(1), lab);
	cv::bitwise_and(blue_, cv::Scalar(2), tmp_);
	cv::bitwise_or(lab, tmp_, lab);
	return lab;
}

}
