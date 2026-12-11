// BR vision colour detector test, flat polygons on a grey image
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <vector>

#include <opencv2/imgproc.hpp>

#include "br_vision/colour_detector.hpp"
#include "synthetic.hpp"

using namespace br_vision;

static void squareAt(cv::Mat& img, cv::Rect r, const cv::Scalar& col){
	cv::rectangle(img, r, col, cv::FILLED);
}

static std::vector<cv::Point2f> polyOf(cv::Rect r){
	return {
		cv::Point2f(static_cast<float>(r.x), static_cast<float>(r.y)),
		cv::Point2f(static_cast<float>(r.x + r.width), static_cast<float>(r.y)),
		cv::Point2f(static_cast<float>(r.x + r.width), static_cast<float>(r.y + r.height)),
		cv::Point2f(static_cast<float>(r.x), static_cast<float>(r.y + r.height))
	};
}

TEST(ColourDetector, RedAndBlue){
	cv::Mat img = synth::makeBackground(320, 180);
	const cv::Rect a(40, 40, 40, 40), b(200, 60, 40, 40);
	squareAt(img, a, synth::kRed());
	squareAt(img, b, synth::kBlue());
	ColourDetector det;
	auto pa = polyOf(a), pb = polyOf(b);
	const ColourResult ra = det.classify(img, pa.data(), 4);
	const ColourResult rb = det.classify(img, pb.data(), 4);
	EXPECT_EQ(ra.colour, Colour::Red);
	EXPECT_EQ(rb.colour, Colour::Blue);
	EXPECT_GT(ra.confidence, 0.9f);
	EXPECT_GT(rb.confidence, 0.9f);
}

TEST(ColourDetector, GreyIsUnknown){
	cv::Mat img = synth::makeBackground(320, 180);
	ColourDetector det;
	auto p = polyOf(cv::Rect(100, 50, 40, 40));
	const ColourResult r = det.classify(img, p.data(), 4);
	EXPECT_EQ(r.colour, Colour::Unknown);
}

TEST(ColourDetector, GreenIsUnknown){
	cv::Mat img = synth::makeBackground(320, 180);
	const cv::Rect a(100, 50, 40, 40);
	squareAt(img, a, cv::Scalar(40, 200, 40));
	ColourDetector det;
	auto p = polyOf(a);
	EXPECT_EQ(det.classify(img, p.data(), 4).colour, Colour::Unknown);
}

TEST(ColourDetector, TooDarkIsUnknown){
	cv::Mat img = synth::makeBackground(320, 180);
	const cv::Rect a(100, 50, 40, 40);
	squareAt(img, a, cv::Scalar(3, 3, 20));
	ColourDetector det;
	auto p = polyOf(a);
	EXPECT_EQ(det.classify(img, p.data(), 4).colour, Colour::Unknown);
}

TEST(ColourDetector, HalfRedHalfBlueIsUnknown){
	cv::Mat img = synth::makeBackground(320, 180);
	squareAt(img, cv::Rect(100, 50, 20, 40), synth::kRed());
	squareAt(img, cv::Rect(120, 50, 20, 40), synth::kBlue());
	ColourDetector det;
	auto p = polyOf(cv::Rect(100, 50, 40, 40));
	EXPECT_EQ(det.classify(img, p.data(), 4).colour, Colour::Unknown);
}

TEST(ColourDetector, PolygonOutsideTheImage){
	cv::Mat img = synth::makeBackground(320, 180);
	ColourDetector det;
	auto p = polyOf(cv::Rect(400, 300, 40, 40));
	EXPECT_EQ(det.classify(img, p.data(), 4).colour, Colour::Unknown);
}

TEST(ColourDetector, LabelMap){
	cv::Mat img = synth::makeBackground(320, 180);
	squareAt(img, cv::Rect(20, 20, 30, 30), synth::kRed());
	squareAt(img, cv::Rect(100, 20, 30, 30), synth::kBlue());
	ColourDetector det;
	const cv::Mat lab = det.label(img, cv::Rect(0, 0, 200, 100));
	ASSERT_EQ(lab.cols, 200);
	EXPECT_EQ(lab.at<uchar>(30, 30), 1);
	EXPECT_EQ(lab.at<uchar>(30, 110), 2);
	EXPECT_EQ(lab.at<uchar>(80, 150), 0);
}

int main(int argc, char **argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
