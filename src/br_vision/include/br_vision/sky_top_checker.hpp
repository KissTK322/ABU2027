// BR vision sky top checker, project the top face of a tower, then read the colour
// Robot Club KMITL (RB27) BR team
#ifndef BR_VISION_SKY_TOP_CHECKER_HPP
#define BR_VISION_SKY_TOP_CHECKER_HPP

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "br_vision/camera_model.hpp"
#include "br_vision/colour_detector.hpp"

namespace br_vision{

// Top face of a tower, centre in the map frame (square, axis aligned)
struct TowerTop{
	std::string spot_id;
	double x = 0.0, y = 0.0, z = 0.0;
	double size = 0.2;
};

struct SkyTopResult{
	std::string spot_id;
	Colour colour = Colour::Unknown;
	float confidence = 0.0f;
	std::array<cv::Point2f, 4> poly;
};

// A held Sky block is seen as two adjacent coloured faces in an image ROI.
struct HeldSkyResult{
	Colour left = Colour::Unknown;
	Colour right = Colour::Unknown;
	Colour top_for_red = Colour::Unknown;
	Colour top_for_blue = Colour::Unknown;
	bool rotate_for_red = false;
	bool rotate_for_blue = false;
	float confidence = 0.0f;
};

// Transfer Area box in the map frame, floor at z
struct TransferBox{
	double min_x = 3.0, max_x = 4.0, min_y = -1.8, max_y = -0.8;
	double z = 0.6;
	double earth_size = 0.35, sky_size = 0.2;
};

struct TransferBlock{
	bool sky = false;
	Colour colour = Colour::Unknown;
	cv::Point2f centre;
};

struct TransferResult{
	bool in_view = false;
	int n_earth = 0, n_sky = 0;
	float confidence = 0.0f;
	std::vector<TransferBlock> blocks;
};

// Box around one red or blue area of the image, only for the debug image
struct ColourBox{
	Colour colour = Colour::Unknown;
	cv::Rect box;
	float fill = 0.0f; // coloured pixels / box pixels
};

struct CheckerParams{
	double min_top_clearance = 0.02; // camera must be this much above the top face
	double edge_margin = 1.0;        // pixels
	int min_blob_px = 40;
	int min_box_px = 400;            // smaller colour areas get no box
	double search_m = 0.0;           // look for the block this far around the map position, 0 = off
	double search_z = 0.08;          // the same for the height
	bool half_sides = true;          // sides: upper half like the top, lower half the other colour
};

class SkyTopChecker{
	public:

	SkyTopChecker(const CameraModel& cam, const ColourParams& colour, const CheckerParams& params = CheckerParams());

	void setCamera(const CameraModel& cam);
	const CameraModel& camera() const { return cam_; }

	// Corners of the top face in pixels, false if the top is not fully inside the view
	bool topPolygon(const Pose3& mapFromCam, const TowerTop& top, std::array<cv::Point2f, 4>& poly) const;

	// One result for each tower that is inside the view
	void check(const cv::Mat& bgr, const Pose3& mapFromCam, const std::vector<TowerTop>& tops, std::vector<SkyTopResult>& out);

	// roi is the projected block face pair. Left and right are camera-image directions.
	HeldSkyResult checkHeld(const cv::Mat& bgr, const cv::Rect& roi, bool left_half_is_up = true);

	TransferResult checkTransfer(const cv::Mat& bgr, const Pose3& mapFromCam, const TransferBox& box);

	// All red and blue areas of the image, also a painted floor
	std::vector<ColourBox> findBoxes(const cv::Mat& bgr);

	private:

	// Moves the tower a little until the picture fits, the robot pose is never exact
	bool findTop(const cv::Mat& bgr, const Pose3& mapFromCam, const TowerTop& top, SkyTopResult& res);
	// How good the picture fits to a block at this place, 0..1
	double fitTop(const cv::Mat& lab, const cv::Rect& rect, const Pose3& mapFromCam, const TowerTop& top, int c) const;
	// Label at a map point, -1 outside of the picture
	int labelAt(const cv::Mat& lab, const cv::Rect& rect, const Pose3& mapFromCam, const Vec3& p) const;

	CameraModel cam_;
	ColourDetector colour_;
	CheckerParams params_;
	cv::Mat blobMask_, blobLabels_, blobStats_, blobCentroids_;
};

}

#endif
