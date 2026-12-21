// BR vision sky top checker test, fake towers: perspective, light, blur, occlusion, time
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "br_vision/sky_top_checker.hpp"
#include "synthetic.hpp"

using namespace br_vision;

static const double kTopZ = 0.9;   // Earth 0.35, Earth 0.35, Sky 0.2 on the ground
static const double kCamZ = 1.6;

static CameraModel makeCam(){
	return CameraModel(scaleIntrinsics(Intrinsics(), 640, 360));
}

// Two Earth blocks and a Sky block on top
static void drawTower(cv::Mat& img, const CameraModel& cam, const Pose3& pose, double x, double y, const cv::Scalar& top){
	synth::drawBox(img, cam, pose, x, y, 0.0, 0.7, 0.35, synth::kGrey());
	synth::drawBox(img, cam, pose, x, y, 0.7, kTopZ, 0.2, top);
}

static TowerTop topAt(const std::string& id, double x, double y){
	TowerTop t;
	t.spot_id = id;
	t.x = x;
	t.y = y;
	t.z = kTopZ;
	t.size = 0.2;
	return t;
}

// Camera on a circle around the tower, looking at the tower top a bit off centre
static Pose3 camAround(double tx, double ty, double dist, double azDeg){
	const double az = azDeg * M_PI / 180.0;
	const Vec3 eye{tx + dist * std::cos(az), ty + dist * std::sin(az), kCamZ};
	const Vec3 target{tx - 0.15 * std::sin(az), ty + 0.15 * std::cos(az), kTopZ};
	return synth::lookAt(eye, target);
}

TEST(SkyTopChecker, ColourAccuracyAndNoWrongColour){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	const double dists[] = {1.0, 1.5, 2.0, 2.5};
	const double azs[] = {0.0, 35.0, -35.0};
	const cv::Scalar gains[] = {
		cv::Scalar(1.0, 1.0, 1.0), cv::Scalar(0.5, 0.5, 0.5), cv::Scalar(1.3, 1.3, 1.3),
		cv::Scalar(0.8, 1.0, 1.2), cv::Scalar(1.2, 1.0, 0.8)
	};
	int n = 0, ok = 0, wrongConfident = 0, notSeen = 0;
	uint64_t seed = 1;
	for(double d : dists){
		for(double az : azs){
			for(const auto& g : gains){
				for(int c = 0; c < 2; c++){
					for(double blurSigma : {0.0, 1.5}){
						const Pose3 pose = camAround(2.0, -1.0, d, az + 180.0);
						cv::Mat img = synth::makeBackground(640, 360);
						const cv::Scalar col = c == 0 ? synth::kRed() : synth::kBlue();
						drawTower(img, cam, pose, 2.0, -1.0, col);
						img = synth::light(img, g, g[0] < 0.6 ? 0.0 : 8.0);
						synth::blur(img, blurSigma);
						synth::addNoise(img, 5.0, seed++);

						std::vector<SkyTopResult> res;
						checker.check(img, pose, {topAt("L1_own_S", 2.0, -1.0)}, res);
						n++;
						if(res.empty()){
							notSeen++;
							continue;
						}
						const Colour want = c == 0 ? Colour::Red : Colour::Blue;
						if(res[0].colour == want) ok++;
						if(res[0].colour != Colour::Unknown && res[0].colour != want && res[0].confidence > 0.6f)
							wrongConfident++;
					}
				}
			}
		}
	}
	std::printf("[ info ] %d scenes, %d correct, %d not in view, %d confident and wrong\n", n, ok, notSeen, wrongConfident);
	EXPECT_EQ(notSeen, 0);
	EXPECT_EQ(wrongConfident, 0);
	EXPECT_GE(ok, static_cast<int>(0.95 * n));
}

TEST(SkyTopChecker, HalfHiddenTopIsUnknownOrCorrect){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	int n = 0, bad = 0;
	for(double d : {1.0, 1.5, 2.0}){
		for(int c = 0; c < 2; c++){
			for(int cover = 0; cover < 2; cover++){
				const Pose3 pose = camAround(2.0, -1.0, d, 200.0);
				cv::Mat img = synth::makeBackground(640, 360);
				const cv::Scalar col = c == 0 ? synth::kRed() : synth::kBlue();
				drawTower(img, cam, pose, 2.0, -1.0, col);
				std::vector<SkyTopResult> res;
				checker.check(img, pose, {topAt("L1_own_S", 2.0, -1.0)}, res);
				ASSERT_EQ(res.size(), 1u);
				// cover the left half with grey, or with the other colour
				const cv::Scalar hide = cover == 0 ? synth::kGrey() : (c == 0 ? synth::kBlue() : synth::kRed());
				synth::occludeHalf(img, std::vector<cv::Point2f>(res[0].poly.begin(), res[0].poly.end()), hide);
				synth::blur(img, 1.0);
				checker.check(img, pose, {topAt("L1_own_S", 2.0, -1.0)}, res);
				ASSERT_EQ(res.size(), 1u);
				const Colour want = c == 0 ? Colour::Red : Colour::Blue;
				n++;
				if(res[0].colour != Colour::Unknown && res[0].colour != want) bad++;
				if(res[0].colour != Colour::Unknown && res[0].colour != want) ADD_FAILURE() << "d=" << d << " c=" << c << " cover=" << cover;
				// the other colour covers half: never a confident answer
				if(cover == 1){
					EXPECT_LT(res[0].confidence, 0.6f);
				}
			}
		}
	}
	EXPECT_EQ(bad, 0);
	EXPECT_GT(n, 0);
}

TEST(SkyTopChecker, TopBelowTheCameraIsNotSeen){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	// camera lower than the top face, only the side faces would show
	const Vec3 eye{3.5, -1.0, 0.6};
	const Pose3 pose = synth::lookAt(eye, Vec3{2.0, -1.0, 0.8});
	cv::Mat img = synth::makeBackground(640, 360);
	drawTower(img, cam, pose, 2.0, -1.0, synth::kRed());
	std::vector<SkyTopResult> res;
	checker.check(img, pose, {topAt("L1_own_S", 2.0, -1.0)}, res);
	EXPECT_TRUE(res.empty());
}

TEST(SkyTopChecker, HeldBlockUsesOnlyTheRoiAndReportsRotation){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	cv::Mat img = synth::makeBackground(640, 360);
	const cv::Rect roi(200, 120, 80, 40);
	img(cv::Rect(200, 120, 40, 40)).setTo(synth::kBlue());
	img(cv::Rect(240, 120, 40, 40)).setTo(synth::kRed());
	// Strong distractors outside the block ROI must not affect the result.
	img(cv::Rect(20, 20, 100, 100)).setTo(synth::kRed());
	img(cv::Rect(500, 200, 100, 100)).setTo(synth::kBlue());
	const HeldSkyResult result = checker.checkHeld(img, roi, true);
	EXPECT_EQ(result.left, Colour::Blue);
	EXPECT_EQ(result.right, Colour::Red);
	EXPECT_EQ(result.top_for_red, Colour::Blue);
	EXPECT_EQ(result.top_for_blue, Colour::Blue);
	EXPECT_TRUE(result.rotate_for_red);
	EXPECT_FALSE(result.rotate_for_blue);
	EXPECT_GT(result.confidence, 0.8f);
}

TEST(SkyTopChecker, HeldBlockOcclusionIsUnknown){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	cv::Mat img = synth::makeBackground(640, 360);
	const cv::Rect roi(200, 120, 80, 40);
	img(cv::Rect(200, 120, 40, 40)).setTo(synth::kBlue());
	// Half of one face is hidden, so that face cannot meet min_pixels.
	img(cv::Rect(200, 120, 40, 30)).setTo(synth::kGrey());
	img(cv::Rect(240, 120, 40, 40)).setTo(synth::kRed());
	const HeldSkyResult result = checker.checkHeld(img, roi, true);
	EXPECT_EQ(result.top_for_red, Colour::Unknown);
}

TEST(SkyTopChecker, TowerOutsideTheViewIsNotListed){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	const Pose3 pose = camAround(2.0, -1.0, 2.0, 180.0);
	cv::Mat img = synth::makeBackground(640, 360);
	drawTower(img, cam, pose, 2.0, -1.0, synth::kRed());
	std::vector<SkyTopResult> res;
	// one tower in view, one behind the camera, one far to the side
	checker.check(img, pose, {topAt("a", 2.0, -1.0), topAt("b", -2.0, -1.0), topAt("c", 2.0, 4.0)}, res);
	ASSERT_EQ(res.size(), 1u);
	EXPECT_EQ(res[0].spot_id, "a");
}

TEST(SkyTopChecker, ProjectionCornersWithinOnePixel){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	const Pose3 pose = camAround(2.0, -1.0, 1.5, 150.0);
	std::array<cv::Point2f, 4> poly;
	ASSERT_TRUE(checker.topPolygon(pose, topAt("a", 2.0, -1.0), poly));
	// the same corners by hand: camera frame, camera matrix, distortion
	const double h = 0.1;
	const double cx[4] = {-h, h, h, -h};
	const double cy[4] = {-h, -h, h, h};
	const Intrinsics in = cam.intrinsics();
	for(size_t i = 0; i < 4; i++){
		const Vec3 p = poseApplyInv(pose, Vec3{2.0 + cx[i], -1.0 + cy[i], kTopZ});
		const double x = p.x / p.z, y = p.y / p.z;
		const double r2 = x * x + y * y;
		const double rad = 1.0 + in.k1 * r2 + in.k2 * r2 * r2 + in.k3 * r2 * r2 * r2;
		const double u = in.fx * (x * rad + 2 * in.p1 * x * y + in.p2 * (r2 + 2 * x * x)) + in.cx;
		const double v = in.fy * (y * rad + in.p1 * (r2 + 2 * y * y) + 2 * in.p2 * x * y) + in.cy;
		EXPECT_LT(std::hypot(poly[i].x - u, poly[i].y - v), 1.0);
	}
}

TEST(SkyTopChecker, TransferAreaCountsEarthAndSky){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	TransferBox box;
	const Pose3 pose = synth::lookAt(Vec3{0.5, -1.3, 3.2}, Vec3{3.5, -1.3, 0.6});
	cv::Mat img = synth::makeBackground(640, 360);
	// one Earth (red), two Sky (blue and red)
	synth::drawBox(img, cam, pose, 3.3, -1.6, box.z, box.z + 0.35, 0.35, synth::kRed());
	synth::drawBox(img, cam, pose, 3.5, -1.2, box.z, box.z + 0.2, 0.2, synth::kBlue());
	synth::drawBox(img, cam, pose, 3.7, -0.9, box.z, box.z + 0.2, 0.2, synth::kRed());
	synth::addNoise(img, 4.0, 7);
	const TransferResult tr = checker.checkTransfer(img, pose, box);
	ASSERT_TRUE(tr.in_view);
	EXPECT_EQ(tr.n_earth, 1);
	EXPECT_EQ(tr.n_sky, 2);
	int blue = 0;
	for(const auto& b : tr.blocks) if(b.colour == Colour::Blue) blue++;
	EXPECT_EQ(blue, 1);
}

TEST(SkyTopChecker, TransferAreaNotInView){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	const Pose3 pose = synth::lookAt(Vec3{-2.0, 1.0, 2.0}, Vec3{-3.5, 1.0, 0.7});
	cv::Mat img = synth::makeBackground(640, 360);
	EXPECT_FALSE(checker.checkTransfer(img, pose, TransferBox()).in_view);
}

TEST(SkyTopChecker, OneFrameFourTowersAndTransferUnderThreeMs){
	const CameraModel cam = makeCam();
	SkyTopChecker checker(cam, ColourParams());
	// camera sees 4 towers and the Transfer Area in one frame
	const Pose3 pose = synth::lookAt(Vec3{-0.5, -1.3, 3.0}, Vec3{3.0, -1.3, 0.8});
	cv::Mat img = synth::makeBackground(640, 360);
	std::vector<TowerTop> tops = {
		topAt("a", 2.0, -2.2), topAt("b", 2.0, -0.4), topAt("c", 2.4, -1.8), topAt("d", 2.4, -0.8)
	};
	for(size_t i = 0; i < tops.size(); i++)
		drawTower(img, cam, pose, tops[i].x, tops[i].y, i % 2 ? synth::kBlue() : synth::kRed());
	synth::drawBox(img, cam, pose, 3.3, -1.6, 0.6, 0.95, 0.35, synth::kRed());
	synth::drawBox(img, cam, pose, 3.5, -1.2, 0.6, 0.8, 0.2, synth::kBlue());
	synth::addNoise(img, 4.0, 3);

	std::vector<SkyTopResult> res;
	TransferBox box;
	std::vector<double> ms;
	for(int i = 0; i < 60; i++){
		const auto t0 = std::chrono::steady_clock::now();
		checker.check(img, pose, tops, res);
		const TransferResult tr = checker.checkTransfer(img, pose, box);
		const auto t1 = std::chrono::steady_clock::now();
		ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
		(void)tr;
	}
	ASSERT_EQ(res.size(), 4u);
	std::sort(ms.begin(), ms.end());
	const double median = ms[ms.size() / 2];
	std::printf("[ info ] frame with 4 towers and the transfer area: median %.3f ms, worst %.3f ms\n", median, ms.back());
#ifdef NDEBUG
	EXPECT_LT(median, 3.0);
#endif
}

int main(int argc, char **argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
