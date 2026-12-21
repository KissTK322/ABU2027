// BR trajectory maker math tests (T13 cases plus smoothing)
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <random>
#include <vector>

#include "br_traj/interpolate.hpp"

using br_traj::Waypoint;

TEST(TrajMaker, YawUnwrap){
	std::vector<Waypoint> wps = {{0.0, 0.0, 3.1}, {1.0, 0.0, -3.1}};
	auto out = br_traj::interpolate(wps, 20.0, false);
	ASSERT_FALSE(out.empty());
	for(const auto& p : out){
		EXPECT_GE(p.yaw, 3.1 - 1e-9);
		EXPECT_LE(p.yaw, 3.1 + 0.1 + 1e-9);
	}
	EXPECT_NEAR(out.back().yaw, 2.0 * M_PI - 3.1, 1e-9);
}

TEST(TrajMaker, UnwrapMatchesNumpy){
	auto u = br_traj::unwrapYaw({0.0, 3.0, -3.0, 3.0, 0.1});
	ASSERT_EQ(u.size(), 5u);
	EXPECT_NEAR(u[2], 2.0 * M_PI - 3.0, 1e-12);
	EXPECT_NEAR(u[3], 3.0, 1e-12);
	EXPECT_NEAR(u[4], 0.1, 1e-12);
}

TEST(TrajMaker, NoSmoothKeepsWaypoints){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.5}, {1.0, 0.7, 1.0}, {-0.3, 0.9, -1.0}};
	auto out = br_traj::interpolate(wps, 20.0, false);
	for(const auto& wp : wps){
		bool found = false;
		for(const auto& p : out)
			if(p.x == wp.x && p.y == wp.y)
				found = true;
		EXPECT_TRUE(found) << wp.x << " " << wp.y;
	}
}

TEST(TrajMaker, CountPerSegment){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 0.33, 0.0}, {1.0, 0.33, 0.0}};
	auto out = br_traj::interpolate(wps, 20.0, false, 300, 3, false);
	// round(20) + 2, round(6.6) + 2, round(0) + 2
	EXPECT_EQ(out.size(), 22u + 9u + 2u);
	// python round() is half to even: 0.125 * 20 = 2.5 -> 2
	auto half = br_traj::interpolate({{0.0, 0.0, 0.0}, {0.125, 0.0, 0.0}}, 20.0, false, 300, 3, false);
	EXPECT_EQ(half.size(), 4u);
}

TEST(TrajMaker, ShortInputIsReturned){
	EXPECT_EQ(br_traj::interpolate({{1.0, 2.0, 3.0}}, 20.0, true).size(), 1u);
}

TEST(TrajSmooth, StraightLineStaysStraight){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {2.0, 1.0, 0.0}, {4.0, 2.0, 0.0}};
	auto out = br_traj::interpolate(wps, 20.0, true, 300, 3);
	auto lin = br_traj::interpolate(wps, 20.0, false);
	ASSERT_EQ(out.size(), lin.size());
	for(const auto& p : out)
		EXPECT_NEAR(p.y, 0.5 * p.x, 1e-9);
}

TEST(TrajSmooth, OutputLengthEndpointsAndYaw){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.1}, {1.0, 0.0, 0.2}, {1.0, 1.0, 0.3}, {2.0, 1.0, 0.4}};
	auto lin = br_traj::interpolate(wps, 20.0, false);
	auto out = br_traj::interpolate(wps, 20.0, true, 10, 3);
	ASSERT_EQ(out.size(), lin.size());
	EXPECT_DOUBLE_EQ(out.front().x, 0.0);
	EXPECT_DOUBLE_EQ(out.front().y, 0.0);
	EXPECT_DOUBLE_EQ(out.back().x, 2.0);
	EXPECT_DOUBLE_EQ(out.back().y, 1.0);
	for(size_t i = 0; i < out.size(); i++)
		EXPECT_DOUBLE_EQ(out[i].yaw, lin[i].yaw);
}

TEST(TrajSmooth, NoiseIsReduced){
	std::mt19937 rng(42);
	std::normal_distribution<double> noise(0.0, 0.01);
	std::vector<Waypoint> pts;
	for(int i = 0; i < 400; i++)
		pts.push_back({0.05 * i, noise(rng), 0.0});
	auto out = br_traj::ccmaSmooth(pts, 10, 3);
	ASSERT_EQ(out.size(), pts.size());
	double rmsIn = 0.0;
	double rmsOut = 0.0;
	for(size_t i = 50; i < pts.size() - 50; i++){
		rmsIn += pts[i].y * pts[i].y;
		rmsOut += out[i].y * out[i].y;
	}
	EXPECT_LT(rmsOut, 0.2 * rmsIn);
}

TEST(TrajSmooth, CornerIsRoundedButNotCut){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 0.0}};
	auto out = br_traj::interpolate(wps, 20.0, true, 10, 3);
	// closest approach to the corner (2, 0): smoothed but still close to the waypoint
	double best = 1e9;
	for(const auto& p : out)
		best = std::min(best, std::hypot(p.x - 2.0, p.y));
	EXPECT_GT(best, 0.01);
	EXPECT_LT(best, 0.3);
}

// Same inputs as the patched irob_trajectory_maker.py interpolate()
// (irob_trajectory_maker/src/irob_trajectory_maker.py:21-60): n = round(d * ppm),
// n + 2 points per segment (np.linspace), yaw by np.unwrap, smooth=False keeps waypoints
TEST(TrajMaker, MatchesPatchedPythonInterpolate){
	std::vector<Waypoint> wps = {{0.0, 0.0, 3.1}, {1.0, 0.0, -3.1}, {1.0, 0.5, 0.0}};
	auto out = br_traj::interpolate(wps, 20.0, false, 300, 3, false);
	// python: (round(20.0) + 2) + (round(10.0) + 2)
	ASSERT_EQ(out.size(), 22u + 12u);
	EXPECT_EQ(out[0].x, 0.0);
	EXPECT_EQ(out[21].x, 1.0);
	EXPECT_EQ(out[22].x, 1.0);
	EXPECT_EQ(out[22].y, 0.0);
	EXPECT_EQ(out.back().y, 0.5);
	for(size_t i = 0; i < 22; i++){
		EXPECT_GE(out[i].yaw, 3.1 - 1e-9);
		EXPECT_LE(out[i].yaw, 3.1 + 0.1 + 1e-9);
	}
	// linspace(0, 1, 22)[7]
	EXPECT_NEAR(out[7].x, 7.0 / 21.0, 1e-12);
}

TEST(TrajDedupe, NoTwoNeighboursEqual){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.5}, {1.0, 0.7, 1.0}, {-0.3, 0.9, -1.0}, {-0.3, 0.9, 2.0}};
	auto out = br_traj::interpolate(wps, 20.0, false);
	ASSERT_GT(out.size(), 4u);
	for(size_t i = 1; i < out.size(); i++)
		EXPECT_FALSE(out[i].x == out[i - 1].x && out[i].y == out[i - 1].y) << "index " << i;
	// every waypoint once
	for(size_t w = 0; w + 1 < wps.size(); w++){
		int hits = 0;
		for(const auto& p : out)
			if(p.x == wps[w].x && p.y == wps[w].y)
				hits++;
		EXPECT_EQ(hits, 1) << "waypoint " << w;
	}
}

TEST(TrajDedupe, EndPointsUnchanged){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.3}, {1.0, 0.0, 0.5}, {1.0, 0.7, 1.0}, {2.0, 0.7, -2.0}};
	auto on = br_traj::interpolate(wps, 20.0, false, 300, 3, true);
	auto off = br_traj::interpolate(wps, 20.0, false, 300, 3, false);
	EXPECT_EQ(on.front().x, off.front().x);
	EXPECT_EQ(on.front().y, off.front().y);
	EXPECT_EQ(on.front().yaw, off.front().yaw);
	EXPECT_EQ(on.back().x, off.back().x);
	EXPECT_EQ(on.back().y, off.back().y);
	EXPECT_EQ(on.back().yaw, off.back().yaw);
	// one point less per joint
	EXPECT_EQ(on.size() + 2u, off.size());
}

TEST(TrajDedupe, OffKeepsDuplicates){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}};
	auto off = br_traj::interpolate(wps, 20.0, false, 300, 3, false);
	EXPECT_EQ(off[21].x, off[22].x);
	EXPECT_EQ(off[21].y, off[22].y);
}

TEST(TrajDedupe, SmoothedPathAlsoHasNoDuplicates){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}};
	auto out = br_traj::interpolate(wps, 20.0, true, 10, 3);
	for(size_t i = 1; i < out.size(); i++)
		EXPECT_GT(std::hypot(out[i].x - out[i - 1].x, out[i].y - out[i - 1].y), 1e-6) << "index " << i;
}

// w_ma 30: straight runs stay on the line, only the corner is rounded (by a few cm)
TEST(TrajSmooth, SmallWindowKeepsStraightRuns){
	std::vector<Waypoint> wps = {{0.0, 0.0, 0.0}, {0.0, 3.0, 0.0}, {-1.5, 3.0, 0.0}, {-1.5, 0.5, 0.0}};
	auto raw = br_traj::interpolate(wps, 20.0, false);
	auto out = br_traj::interpolate(wps, 20.0, true, 30, 3);
	ASSERT_EQ(out.size(), raw.size());
	double cut = 1e9;
	for(size_t i = 0; i < out.size(); i++){
		const double dCorner = std::min(std::hypot(raw[i].x - 0.0, raw[i].y - 3.0), std::hypot(raw[i].x + 1.5, raw[i].y - 3.0));
		if(dCorner > 0.6){
			// sideways move under 0.1 mm on the straight parts
			if(raw[i].x == 0.0){
				EXPECT_NEAR(out[i].x, 0.0, 1e-4);
			}
			if(raw[i].y == 3.0){
				EXPECT_NEAR(out[i].y, 3.0, 1e-4);
			}
		}
		cut = std::min(cut, std::hypot(out[i].x - 0.0, out[i].y - 3.0));
	}
	EXPECT_GT(cut, 0.02);
	EXPECT_LT(cut, 0.08);
}
