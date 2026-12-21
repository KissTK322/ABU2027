// BR trajectory maker grid check tests (smoothed path against a tier grid)
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "br_traj/grid_check.hpp"

using br_traj::TierMap;
using br_traj::Waypoint;

// nx x ny cells of 0.25 m from (0, 0), all free, `walls` are blocked cells
static TierMap makeMap(int nx, int ny, const std::vector<std::pair<int, int>>& walls){
	TierMap m;
	m.ox = 0.0;
	m.oy = 0.0;
	m.res = 0.25;
	m.nx = nx;
	m.ny = ny;
	m.blocked.assign(static_cast<size_t>(nx * ny), 0);
	for(const auto& w : walls)
		m.blocked[static_cast<size_t>(w.second * nx + w.first)] = 1;
	return m;
}

TEST(GridCheck, FreeAtAndOutside){
	TierMap m = makeMap(8, 8, {{3, 3}});
	EXPECT_TRUE(m.freeAt(0.1, 0.1));
	EXPECT_FALSE(m.freeAt(0.8, 0.8));	// cell (3, 3)
	EXPECT_FALSE(m.freeAt(-0.1, 0.5));
	EXPECT_FALSE(m.freeAt(0.5, 2.1));
}

TEST(GridCheck, Clearance){
	TierMap m = makeMap(8, 8, {{3, 3}});
	// blocked centre (0.875, 0.875)
	EXPECT_NEAR(br_traj::clearanceAt(m, 0.875, 0.375, 1.0), 0.5, 1e-9);
	EXPECT_NEAR(br_traj::clearanceAt(m, 0.875, 0.875, 1.0), 0.0, 1e-9);
	// cap
	TierMap open = makeMap(40, 40, {});
	EXPECT_NEAR(br_traj::clearanceAt(open, 5.0, 5.0, 0.4), 0.4, 1e-9);
	// grid edge counts as blocked: cell centre (-0.125, 1) is 0.2 from x = 0.075
	EXPECT_NEAR(br_traj::clearanceAt(open, 0.075, 5.125, 1.0), 0.2, 1e-9);
}

TEST(GridCheck, SmoothKeptInOpenSpace){
	TierMap m = makeMap(40, 40, {});
	std::vector<Waypoint> raw = {{2.0, 2.0, 0.0}, {2.1, 2.0, 0.0}, {2.2, 2.0, 0.0}};
	std::vector<Waypoint> sm = {{2.0, 2.0, 0.0}, {2.1, 2.05, 0.0}, {2.2, 2.0, 0.0}};
	int replaced = -1;
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4, 10, &replaced);
	EXPECT_EQ(replaced, 0);
	EXPECT_DOUBLE_EQ(out[1].y, 2.05);
}

TEST(GridCheck, EndPointsStayFixed){
	TierMap m = makeMap(40, 40, {});
	std::vector<Waypoint> raw = {{2.0, 2.0, 0.3}, {2.1, 2.0, 0.3}, {2.2, 2.0, 0.3}};
	std::vector<Waypoint> sm = raw;
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4);
	EXPECT_DOUBLE_EQ(out.front().x, 2.0);
	EXPECT_DOUBLE_EQ(out.back().x, 2.2);
	EXPECT_DOUBLE_EQ(out.back().yaw, 0.3);
}

TEST(GridCheck, PointInBlockedCellIsReplaced){
	// free lane along y = 0.625, walls above (row 3) from x index 4 on
	std::vector<std::pair<int, int>> walls;
	for(int i = 4; i < 20; i++)
		walls.push_back({i, 3});
	TierMap m = makeMap(20, 6, walls);
	std::vector<Waypoint> raw, sm;
	for(int k = 0; k < 40; k++){
		raw.push_back({1.5 + 0.05 * k, 0.625, 0.0});
		sm.push_back({1.5 + 0.05 * k, 0.625, 0.0});
	}
	// the smoothing pushes point 30 up into the wall row (y 0.75 .. 1.0)
	sm[30].y = 0.8;
	int replaced = 0;
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4, 0, &replaced);
	EXPECT_EQ(replaced, 1);
	EXPECT_DOUBLE_EQ(out[30].y, 0.625);
}

TEST(GridCheck, CloserThanRawClearanceIsReplaced){
	// wall row 4 (y 1.0 .. 1.25, centre 1.125), raw lane at y = 0.625: clearance 0.5
	std::vector<std::pair<int, int>> walls;
	for(int i = 0; i < 20; i++)
		walls.push_back({i, 4});
	TierMap m = makeMap(20, 8, walls);
	std::vector<Waypoint> raw, sm;
	for(int k = 0; k < 20; k++){
		raw.push_back({1.0 + 0.05 * k, 0.625, 0.0});
		sm.push_back({1.0 + 0.05 * k, 0.625, 0.0});
	}
	sm[10].y = 0.70;	// still a free cell, clearance 0.425 < min(0.5, 0.4) is false: 0.425 >= 0.4 ok
	sm[11].y = 0.74;	// clearance 0.385 < 0.4, replaced
	int replaced = 0;
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4, 0, &replaced);
	EXPECT_EQ(replaced, 1);
	EXPECT_DOUBLE_EQ(out[10].y, 0.70);
	EXPECT_DOUBLE_EQ(out[11].y, 0.625);
}

TEST(GridCheck, NoLessClearanceThanRawWhenRawIsTight){
	// raw lane with clearance 0.25 (blocked cell next to it), smoothing may not get closer
	TierMap m = makeMap(20, 8, {{5, 2}});
	std::vector<Waypoint> raw, sm;
	for(int k = 0; k < 10; k++){
		raw.push_back({1.0 + 0.05 * k, 0.375, 0.0});	// y 0.375, wall centre y 0.625
		sm.push_back({1.0 + 0.05 * k, 0.375, 0.0});
	}
	sm[5].y = 0.45;	// toward the wall cell (5, 2), closer than raw
	sm[2].y = 0.30;	// away, fine
	int replaced = 0;
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4, 0, &replaced);
	EXPECT_EQ(replaced, 1);
	EXPECT_DOUBLE_EQ(out[5].y, 0.375);
	EXPECT_DOUBLE_EQ(out[2].y, 0.30);
}

TEST(GridCheck, TaperBlendsBackWithoutStep){
	std::vector<Waypoint> raw, sm;
	for(int k = 0; k < 41; k++){
		raw.push_back({2.0 + 0.05 * k, 4.0, 0.0});
		sm.push_back({2.0 + 0.05 * k, 4.0 + 0.1, 0.0});
	}
	TierMap m2 = makeMap(40, 40, {{12, 16}});	// x 3.0 .. 3.25, y 4.0 .. 4.25
	int replaced = 0;
	auto out = br_traj::guardSmoothed(raw, sm, {m2}, 0.4, 10, &replaced);
	EXPECT_GT(replaced, 5);
	// the point on the wall is raw, the ends of the taper are smoothed
	EXPECT_DOUBLE_EQ(out[20].y, 4.0);
	EXPECT_NEAR(out[0].y, 4.1, 1e-9);
	EXPECT_NEAR(out[40].y, 4.1, 1e-9);
	for(size_t i = 1; i < out.size(); i++)
		EXPECT_LT(std::fabs(out[i].y - out[i - 1].y), 0.02);
}

TEST(GridCheck, RawNotFreeInAnyGridIsKeptRaw){
	TierMap m = makeMap(8, 8, {{2, 2}});
	std::vector<Waypoint> raw = {{0.5, 0.5, 0.0}, {0.6, 0.6, 0.0}, {0.7, 0.7, 0.0}};	// middle is in a blocked cell
	std::vector<Waypoint> sm = {{0.5, 0.5, 0.0}, {0.62, 0.62, 0.0}, {0.7, 0.7, 0.0}};
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4, 0);
	EXPECT_DOUBLE_EQ(out[1].x, 0.6);
}

TEST(GridCheck, UsesTheGridWhereRawIsFree){
	// grid A blocks the area of the path, grid B (other tier) is free there
	TierMap a = makeMap(40, 40, {});
	for(int j = 0; j < 40; j++)
		for(int i = 0; i < 40; i++)
			a.blocked[static_cast<size_t>(j * 40 + i)] = 1;
	TierMap b = makeMap(40, 40, {});
	std::vector<Waypoint> raw = {{2.0, 2.0, 0.0}, {2.1, 2.0, 0.0}, {2.2, 2.0, 0.0}};
	std::vector<Waypoint> sm = {{2.0, 2.0, 0.0}, {2.1, 2.04, 0.0}, {2.2, 2.0, 0.0}};
	auto out = br_traj::guardSmoothed(raw, sm, {a, b}, 0.4, 0);
	EXPECT_DOUBLE_EQ(out[1].y, 2.04);
}

TEST(GridCheck, NoGridMeansRaw){
	std::vector<Waypoint> raw = {{2.0, 2.0, 0.0}, {2.1, 2.0, 0.0}, {2.2, 2.0, 0.0}};
	std::vector<Waypoint> sm = {{2.0, 2.0, 0.0}, {2.1, 2.04, 0.0}, {2.2, 2.0, 0.0}};
	auto out = br_traj::guardSmoothed(raw, sm, {}, 0.4, 0);
	EXPECT_DOUBLE_EQ(out[1].y, 2.0);
}

TEST(GridCheck, LengthMismatchGivesRaw){
	TierMap m = makeMap(8, 8, {});
	std::vector<Waypoint> raw = {{0.5, 0.5, 0.0}, {0.6, 0.5, 0.0}};
	std::vector<Waypoint> sm = {{0.5, 0.5, 0.0}};
	int replaced = 0;
	auto out = br_traj::guardSmoothed(raw, sm, {m}, 0.4, 0, &replaced);
	EXPECT_EQ(out.size(), 2u);
	EXPECT_EQ(replaced, 2);
}
