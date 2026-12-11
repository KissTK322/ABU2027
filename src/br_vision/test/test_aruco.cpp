// BR vision ArUco test, a rendered tag must give id and pose within 1 cm and 1 deg
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

#include <opencv2/calib3d.hpp>

#include "br_vision/aruco_detector.hpp"
#include "synthetic.hpp"

using namespace br_vision;

// Angle between two rotations in degrees
static double angleBetween(const cv::Vec3d& ra, const cv::Vec3d& rb){
	cv::Mat A, B;
	cv::Rodrigues(ra, A);
	cv::Rodrigues(rb, B);
	const cv::Mat R = A.t() * B;
	const double c = (R.at<double>(0, 0) + R.at<double>(1, 1) + R.at<double>(2, 2) - 1.0) / 2.0;
	return std::acos(std::max(-1.0, std::min(1.0, c))) * 180.0 / M_PI;
}

TEST(Aruco, PoseWithinOneCmAndOneDegree){
	Intrinsics in;
	in.k1 = in.k2 = in.p1 = in.p2 = in.k3 = 0.0; // the tag is drawn with a plain pinhole
	CameraModel cam(in);
	const cv::Mat dist = cv::Mat::zeros(1, 5, CV_64F);
	ArucoDetector det(cam.cameraMatrix(), dist, 0.10);

	struct Case{ double x, y, z, rx, ry, rz; };
	const Case cases[] = {
		{0.00, 0.00, 0.60, 0.30, 0.00, 0.00},
		{0.10, -0.05, 0.80, -0.40, 0.30, 0.20},
		{-0.15, 0.05, 1.00, 0.20, -0.50, -0.30},
		{0.05, 0.10, 1.20, 0.60, 0.20, 1.00},
		{0.00, 0.00, 0.50, -0.35, -0.35, 2.50}
	};
	int k = 0;
	for(const auto& c : cases){
		cv::Mat img = synth::makeBackground(in.width, in.height);
		// rotation is relative to a tag that faces the camera (z axis pointing at it)
		cv::Mat Rflip = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, -1, 0, 0, 0, -1);
		cv::Mat Rx;
		cv::Rodrigues(cv::Vec3d(c.rx, c.ry, c.rz), Rx);
		cv::Mat R = Rx * Rflip;
		cv::Vec3d rvec;
		cv::Rodrigues(R, rvec);
		const cv::Vec3d tvec(c.x, c.y, c.z);
		synth::drawTag(img, cam, 23, 0.10, rvec, tvec);
		synth::blur(img, 0.8);
		synth::addNoise(img, 3.0, static_cast<uint64_t>(10 + k));

		const auto found = det.detect(img);
		ASSERT_EQ(found.size(), 1u) << "case " << k;
		EXPECT_EQ(found[0].id, 23);
		const double dpos = cv::norm(found[0].tvec - tvec);
		const double dang = angleBetween(found[0].rvec, rvec);
		std::printf("[ info ] case %d : position error %.2f mm, angle error %.2f deg\n", k, dpos * 1000.0, dang);
		EXPECT_LT(dpos, 0.01) << "case " << k;
		EXPECT_LT(dang, 1.0) << "case " << k;
		k++;
	}
}

TEST(Aruco, NothingInAnEmptyImage){
	Intrinsics in;
	CameraModel cam(in);
	ArucoDetector det(cam.cameraMatrix(), cv::Mat::zeros(1, 5, CV_64F), 0.10);
	EXPECT_TRUE(det.detect(synth::makeBackground(640, 360)).empty());
}

int main(int argc, char **argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
