// Unit tests of the pose from the Central Pillar and the gyro
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <cmath>

#include "pillar_pose.hpp"

using br::Pose2;
using br_autonomy::GyroYaw;
using br_autonomy::PillarPose;
using br_autonomy::PointXY;
using br_autonomy::PoseFix;

namespace{
constexpr double kDeg = M_PI / 180.0;

PointXY toBase(const Pose2& at, double x, double y){
	const double c = std::cos(at.yaw), s = std::sin(at.yaw);
	return {c * (x - at.x) + s * (y - at.y), -s * (x - at.x) + c * (y - at.y)};
}

// Front side of a pillar at (x, y), like the lidar columns of 0.6 deg
std::vector<PointXY> pillar(const Pose2& at, double x = 0, double y = 0, double r = 0.135, int beams = 4){
	std::vector<PointXY> v;
	const PointXY o = toBase(at, x, y);
	const double d = std::hypot(o.x, o.y), a0 = std::atan2(o.y, o.x);
	for(double a = -0.2; a <= 0.2; a += 0.0105){
		const double h = d * std::sin(a);
		if(std::fabs(h) > r) continue;
		const double l = d * std::cos(a) - std::sqrt(r * r - h * h);
		const double e = 0.008 * std::sin(1000.0 * a); // range noise
		for(int beam = 0; beam < beams; ++beam) v.push_back({(l + e) * std::cos(a0 + a), (l + e) * std::sin(a0 + a)});
	}
	return v;
}

// One face of a block tower, 0.35 m wide
void addTower(std::vector<PointXY>& v, const Pose2& at, double x, double y){
	for(double k = -0.17; k < 0.17; k += 0.03) v.push_back(toBase(at, x + 0.175, y + k));
}
} // namespace

// The error of the big matches: the estimate is turned by 6 deg around the pillar
TEST(PillarPose, FindsThePoseWhenTheEstimateIsTurned){
	const Pose2 at{3.02, -1.70, -7.7 * kDeg};
	const Pose2 est{3.09, -1.31, -1.7 * kDeg};
	auto v = pillar(at);
	addTower(v, at, 2.72, -2.72);
	addTower(v, at, 0.0, -2.72);
	const auto r = PillarPose().pose(v, est, at.yaw);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(r->x, at.x, 0.02);
	EXPECT_NEAR(r->y, at.y, 0.02);
	EXPECT_NEAR(r->yaw, at.yaw, 1e-9);
}

// Every place on L1, also with one beam only: right or no answer, never a wrong one
TEST(PillarPose, NeverWrongFromAnyPlaceOnL1){
	int n = 0, ok = 0;
	for(double x = -2.6; x <= 3.2; x += 0.1)
		for(double y = -2.6; y <= 2.6; y += 0.1){
			if(std::max(std::fabs(x), std::fabs(y)) < 1.9) continue;
			for(int beams : {1, 4})
				for(double ex : {-0.3, 0.0, 0.3}){
					const Pose2 at{x, y, 10.0 * x};
					++n;
					const auto r = PillarPose().pose(pillar(at, 0, 0, 0.135, beams), {x + ex, y - ex, at.yaw + 0.05}, at.yaw);
					if(!r) continue;
					++ok;
					ASSERT_LT(std::hypot(r->x - x, r->y - y), 0.03) << x << " " << y << " beams " << beams;
				}
		}
	EXPECT_GT(ok, 0.8 * n);
}

// A tower or a robot next to the middle is flat, not round
TEST(PillarPose, NoPoseFromAWall){
	const Pose2 at{3.1, -1.3, 0};
	std::vector<PointXY> v;
	for(int k = 0; k < 3; ++k) addTower(v, at, 0.0, -0.3 + 0.34 * k);
	EXPECT_FALSE(PillarPose().find(v, at).has_value());
}

TEST(PillarPose, NoPoseWithoutThePillarOrWithFewPoints){
	const Pose2 at{3.1, -1.3, 0};
	EXPECT_FALSE(PillarPose().find({}, at).has_value());
	auto v = pillar(at);
	v.resize(5);
	EXPECT_FALSE(PillarPose().find(v, at).has_value());
}

TEST(PoseFix, BringsTheEstimateToTheMeasuredPoseAndClears){
	PoseFix f(0.3);
	const Pose2 raw{3.09, -1.31, -1.7 * kDeg}, m{3.02, -1.70, -7.7 * kDeg};
	for(int i = 0; i < 25; ++i) ASSERT_TRUE(f.add(f.apply(raw), m));
	const Pose2 r = f.apply(raw);
	EXPECT_NEAR(r.x, m.x, 1e-3);
	EXPECT_NEAR(r.y, m.y, 1e-3);
	EXPECT_NEAR(r.yaw, m.yaw, 1e-3);
	EXPECT_NEAR(f.offset(r), std::hypot(0.07, 0.39), 2e-3);
	f.clear();
	EXPECT_NEAR(f.apply(raw).x, raw.x, 1e-12);
}

TEST(PoseFix, AFarPoseIsNotUsed){
	PoseFix f(0.3);
	EXPECT_FALSE(f.add({3, -1, 0}, {1.5, -1, 0}));
	EXPECT_FALSE(f.add({3, -1, 0}, {3, -1, 1.5}));
	EXPECT_NEAR(f.apply({3, -1, 0}).x, 3.0, 1e-12);
}

TEST(GyroYaw, TakesOffTheBiasSeenWhileStanding){
	GyroYaw g;
	const double b = 0.1 * kDeg; // 18 deg in a match
	double t = 100.0;
	for(int i = 0; i < 200 * 20; ++i) g.add(t += 0.005, b, true);
	EXPECT_NEAR(g.bias(), b, 0.02 * b);
	g.set(M_PI / 2);
	for(int i = 0; i < 200 * 60; ++i) g.add(t += 0.005, b, false);
	EXPECT_NEAR(g.yaw(), M_PI / 2, 0.2 * kDeg);
	for(int i = 0; i < 200; ++i) g.add(t += 0.005, b - M_PI / 2, false);
	EXPECT_NEAR(g.yaw(), 0.0, 0.3 * kDeg);
	EXPECT_NEAR(g.yawAt(t - 0.5), M_PI / 4, 1.0 * kDeg);
	EXPECT_NEAR(g.rate(), M_PI / 2, 0.01);
	EXPECT_TRUE(g.ok(t));
}

TEST(GyroYaw, ATurnIsNotABias){
	GyroYaw g;
	double t = 100.0;
	g.set(0);
	for(int i = 0; i < 2000; ++i) g.add(t += 0.005, 0.5, true); // turned by hand
	EXPECT_NEAR(g.bias(), 0.0, 1e-9);
	EXPECT_NEAR(g.yaw(), 5.0, 0.01);
}

TEST(GyroYaw, NotOkWithoutStartYawOrWithAHole){
	GyroYaw g;
	g.add(10.0, 0, false);
	EXPECT_FALSE(g.ok(10.0));
	g.set(1.0);
	g.add(10.1, 0, false);
	EXPECT_TRUE(g.ok(10.1));
	EXPECT_FALSE(g.ok(11.0)) << "IMU is gone";
	g.add(12.0, 0, false);
	EXPECT_FALSE(g.ok(12.0)) << "the turn in the hole is not known";
	g.set(1.0);
	EXPECT_TRUE(g.ok(12.0));
}
