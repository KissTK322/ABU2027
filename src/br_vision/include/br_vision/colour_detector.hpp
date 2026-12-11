// BR vision colour detector, red or blue inside a polygon (HSV), no ROS
// Robot Club KMITL (RB27) BR team
#ifndef BR_VISION_COLOUR_DETECTOR_HPP
#define BR_VISION_COLOUR_DETECTOR_HPP

#include <opencv2/core.hpp>

namespace br_vision{

// Same numbers as SkyTop.msg
enum class Colour{ Unknown = 0, Red = 1, Blue = 2 };

// OpenCV hue is 0..179. Red wraps around, so it has two ranges
struct ColourParams{
	int red_h_max = 10;
	int red_h_min2 = 170;
	int blue_h_min = 100;
	int blue_h_max = 130;
	int s_min = 90;
	int v_min = 40;
	int min_pixels = 20;     // fewer colour pixels than this is unknown
	double min_frac = 0.25;  // colour pixels / polygon pixels
	double other_ratio = 0.25; // the other colour must be this much smaller
	double shrink = 0.8;     // polygon is scaled down, the edge pixels are blurred
};

struct ColourResult{
	Colour colour = Colour::Unknown;
	float confidence = 0.0f;
	int n_red = 0, n_blue = 0, n_total = 0;
};

class ColourDetector{
	public:

	ColourDetector(const ColourParams& params = ColourParams());

	// bgr is CV_8UC3, poly is a convex polygon in pixels
	ColourResult classify(const cv::Mat& bgr, const cv::Point2f* poly, int n);

	// Label each pixel of a rectangle, 0 none, 1 red, 2 blue. Result is a view of a buffer
	cv::Mat label(const cv::Mat& bgr, const cv::Rect& rect);

	const ColourParams& params() const { return params_; }

	private:

	void ensure(int w, int h);
	void makeMasks(const cv::Mat& bgr, const cv::Rect& rect, int w, int h);

	ColourParams params_;
	// Buffers are made once and reused, the Mat headers below are views into them
	cv::Mat hsvBuf_, redBuf_, red2Buf_, blueBuf_, maskBuf_, tmpBuf_, labelBuf_;
	cv::Mat hsv_, red_, red2_, blue_, mask_, tmp_;
};

}

#endif
