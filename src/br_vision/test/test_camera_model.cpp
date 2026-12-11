// BR vision camera model test, projection against OpenCV and a hand made case
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

#include "br_vision/camera_model.hpp"

using namespace br_vision;

TEST(CameraModel, PinholeByHand){
	Intrinsics in;
	in.k1 = in.k2 = in.p1 = in.p2 = in.k3 = 0.0;
	CameraModel cam(in);
	cv::Point2f px;
	ASSERT_TRUE(cam.project(Vec3{0.1, 0.2, 2.0}, px));
	EXPECT_NEAR(px.x, in.fx * 0.05 + in.cx, 0.01);
	EXPECT_NEAR(px.y, in.fy * 0.10 + in.cy, 0.01);
}

TEST(CameraModel, SameAsOpenCvWithDistortion){
	const Intrinsics in = scaleIntrinsics(Intrinsics(), 640, 360);
	CameraModel cam(in);
	const cv::Mat dist = (cv::Mat_<double>(1, 5) << in.k1, in.k2, in.p1, in.p2, in.k3);
	const std::vector<cv::Point3f> pts = {
		{0.0f, 0.0f, 1.0f}, {0.3f, -0.1f, 1.5f}, {-0.4f, 0.2f, 2.0f}, {0.5f, 0.3f, 3.0f}, {-0.2f, -0.2f, 0.8f}
	};
	std::vector<cv::Point2f> ref;
	cv::projectPoints(pts, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cam.cameraMatrix(), dist, ref);
	for(size_t i = 0; i < pts.size(); i++){
		cv::Point2f px;
		ASSERT_TRUE(cam.project(Vec3{pts[i].x, pts[i].y, pts[i].z}, px));
		EXPECT_LT(cv::norm(px - ref[i]), 1.0) << "point " << i;
	}
}

TEST(CameraModel, MapPointToExpectedPixel){
	Intrinsics in;
	in.k1 = in.k2 = in.p1 = in.p2 = in.k3 = 0.0;
	CameraModel cam(in);
	// camera_link at (0, 0, 1) looking along +x, no tilt
	Pose3 link = poseFromRpy(0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
	const Pose3 optical = opticalFromLink(link);
	// point 2 m ahead, 0.5 m to the left and 0.25 m below the camera
	cv::Point2f px;
	ASSERT_TRUE(cam.projectMap(optical, Vec3{2.0, 0.5, 0.75}, px));
	EXPECT_NEAR(px.x, in.cx - in.fx * 0.25, 0.01);
	EXPECT_NEAR(px.y, in.cy + in.fy * 0.125, 0.01);
	// behind the camera
	EXPECT_FALSE(cam.projectMap(optical, Vec3{-1.0, 0.0, 1.0}, px));
}

TEST(CameraModel, PointOnTheTiltedAxis){
	Intrinsics in;
	in.k1 = in.k2 = in.p1 = in.p2 = in.k3 = 0.0;
	CameraModel cam(in);
	// 30 deg nose down, a point on the floor straight ahead must be below the centre
	const Pose3 optical = opticalFromLink(poseFromRpy(0.0, 0.0, 0.4, 0.0, 0.5236, 0.0));
	cv::Point2f px;
	ASSERT_TRUE(cam.projectMap(optical, Vec3{0.4 / std::tan(0.5236), 0.0, 0.0}, px));
	// that point is exactly on the optical axis
	EXPECT_NEAR(px.x, in.cx, 0.01);
	EXPECT_NEAR(px.y, in.cy, 0.01);
}

TEST(CameraModel, ScaleHalf){
	const Intrinsics a;
	const Intrinsics b = scaleIntrinsics(a, 640, 360);
	EXPECT_DOUBLE_EQ(b.fx, a.fx / 2.0);
	EXPECT_DOUBLE_EQ(b.cy, a.cy / 2.0);
	cv::Point2f p1, p2;
	CameraModel ca(a), cb(b);
	ASSERT_TRUE(ca.project(Vec3{0.2, 0.1, 1.5}, p1));
	ASSERT_TRUE(cb.project(Vec3{0.2, 0.1, 1.5}, p2));
	EXPECT_NEAR(p1.x / 2.0f, p2.x, 0.01);
	EXPECT_NEAR(p1.y / 2.0f, p2.y, 0.01);
}

TEST(CameraModel, RayGoesBackToThePixel){
	const Intrinsics in = scaleIntrinsics(Intrinsics(), 640, 360);
	CameraModel cam(in);
	const double us[] = {100.0, 320.0, 500.0};
	const double vs[] = {60.0, 180.0, 300.0};
	for(double u : us){
		for(double v : vs){
			const Vec3 r = cam.ray(u, v);
			cv::Point2f px;
			ASSERT_TRUE(cam.project(Vec3{r.x * 2.0, r.y * 2.0, 2.0}, px));
			EXPECT_NEAR(px.x, u, 0.05);
			EXPECT_NEAR(px.y, v, 0.05);
		}
	}
}

int main(int argc, char **argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
