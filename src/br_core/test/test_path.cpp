// BR core path tests: A*, PathBuilder, MultiTierRouter, PoiTimeTable, time model
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <queue>
#include <string>

#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"
#include "br_core/path_planner.hpp"
#include "br_core/time_model.hpp"

using namespace br;

namespace {
const std::string kSrc = BR_CORE_SOURCE_DIR;
const std::string kField = kSrc + "/config/field_2027.yaml";
const std::string kParams = kSrc + "/config/grid_params.yaml";
const std::string kTime = kSrc + "/config/time_model.yaml";

// Hand-written grid fixture (no field spec): `rows` row 0 = lowest y.
Grid fixtureGrid(const std::vector<std::string>& rows, double res = 0.25, Vec2 origin = {0.0, 0.0}){
	Grid::Parts p;
	p.tier = Tier::L1;
	p.resolution = res;
	p.origin = origin;
	p.ny = static_cast<int>(rows.size());
	p.nx = static_cast<int>(rows[0].size());
	p.rows = rows;
	return Grid::fromParts(p);
}

// Independent reference: shortest 8-connected octile distance, no turn penalty
// (Dijkstra).
double referenceLength(const Grid& g, CellIdx a, CellIdx b){
	std::vector<double> d(static_cast<size_t>(g.nx() * g.ny()), 1e18);
	using It = std::pair<double, int>;
	std::priority_queue<It, std::vector<It>, std::greater<It> > q;
	d[static_cast<size_t>(g.cellId(a.i, a.j))] = 0;
	q.push({0, g.cellId(a.i, a.j)});
	while(!q.empty()){
		auto [dd, id] = q.top();
		q.pop();
		if(dd > d[static_cast<size_t>(id)]) continue;
		const int ci = id % g.nx(), cj = id / g.nx();
		for(int di = -1; di <= 1; ++di)
			for(int dj = -1; dj <= 1; ++dj){
				if(!di && !dj) continue;
				if(!g.traversable(ci + di, cj + dj)) continue;
				if(di && dj && !(g.traversable(ci + di, cj) && g.traversable(ci, cj + dj))) continue;
				const double nd = dd + std::hypot(di, dj);
				const int nid = g.cellId(ci + di, cj + dj);
				if(nd < d[static_cast<size_t>(nid)]){
					d[static_cast<size_t>(nid)] = nd;
					q.push({nd, nid});
				}
			}
	}
	return d[static_cast<size_t>(g.cellId(b.i, b.j))];
}

double cellsLength(const std::vector<CellIdx>& c){
	double l = 0;
	for(size_t k = 1; k < c.size(); ++k) l += std::hypot(c[k].i - c[k - 1].i, c[k].j - c[k - 1].j);
	return l;
}

bool isCellCentre(const Grid& g, const Pose2& p){
	const double fx = (p.x - g.origin().x) / g.resolution() - 0.5, fy = (p.y - g.origin().y) / g.resolution() - 0.5;
	return std::fabs(fx - std::round(fx)) < 1e-9 && std::fabs(fy - std::round(fy)) < 1e-9;
}

struct World {
	FieldSpec spec = FieldSpec::load(kField, Team::Blue);
	GridParams gp = GridParams::load(kParams);
	TimeModel tm = TimeModel::load(kTime);
	MultiTierRouter router = MultiTierRouter::make(spec, gp, tm);
};
World& world(){
	static World w;
	return w;
}
} // namespace

// ---- A* ---------------------------------------------------------------------
TEST(AStar, OptimalOnEmpty10x10){
	const Grid g = fixtureGrid(std::vector<std::string>(10, std::string(10, '.')));
	for(CellIdx goal : {CellIdx{9, 9}, CellIdx{9, 0}, CellIdx{3, 8}, CellIdx{9, 4}, CellIdx{0, 0}}){
		const AStarResult r = astar(g, {0, 0}, goal, 0.0);
		ASSERT_TRUE(r.ok);
		EXPECT_NEAR(cellsLength(r.cells), referenceLength(g, {0, 0}, goal), 1e-9);
		EXPECT_NEAR(r.cost, referenceLength(g, {0, 0}, goal), 1e-9);
		// with the default turn penalty the path is still octile-shortest on an empty grid
		const AStarResult t = astar(g, {0, 0}, goal);
		EXPECT_NEAR(cellsLength(t.cells), referenceLength(g, {0, 0}, goal), 1e-9);
	}
	// 9 x 4 grid steps: 4 diagonal + 5 straight
	EXPECT_NEAR(astar(g, {0, 0}, {9, 4}, 0.0).cost, 5 + 4 * std::sqrt(2.0), 1e-9);
}

TEST(AStar, MatchesReferenceAndNeverCutsCorners){
	std::vector<std::string> rows = {
		"..........", ".####.###.", "....#.....", ".##.#.###.", ".#..#...#.", ".#.####.#.", ".#......#.", ".########.",
			"..........", "#........."};
	const Grid g = fixtureGrid(rows);
	int paths = 0;
	for(int a = 0; a < 100; a += 7)
		for(int b = 3; b < 100; b += 11){
			const CellIdx s{a % 10, a / 10}, e{b % 10, b / 10};
			if(!g.traversable(s) || !g.traversable(e)) continue;
			const AStarResult r = astar(g, s, e, 0.0);
			const double ref = referenceLength(g, s, e);
			if(ref > 1e17){
				EXPECT_FALSE(r.ok);
				continue;
			}
			ASSERT_TRUE(r.ok);
			++paths;
			EXPECT_NEAR(cellsLength(r.cells), ref, 1e-9);
			for(size_t k = 0; k < r.cells.size(); ++k){
				EXPECT_TRUE(g.traversable(r.cells[k]));
				if(k > 0){
					const int di = r.cells[k].i - r.cells[k - 1].i, dj = r.cells[k].j - r.cells[k - 1].j;
					ASSERT_LE(std::abs(di), 1);
					ASSERT_LE(std::abs(dj), 1);
					if(di && dj){
						EXPECT_TRUE(g.traversable(r.cells[k - 1].i + di, r.cells[k - 1].j));
						EXPECT_TRUE(g.traversable(r.cells[k - 1].i, r.cells[k - 1].j + dj));
					}
				}
			}
		}
	EXPECT_GT(paths, 10);
}

TEST(AStar, UnreachableAndBlockedEndpoints){
	const Grid g = fixtureGrid({"..#..", "..#..", "..#.."});
	EXPECT_FALSE(astar(g, {0, 0}, {4, 0}).ok);
	EXPECT_FALSE(astar(g, {2, 0}, {4, 0}).ok); // start on '#'
	EXPECT_TRUE(astar(g, {0, 0}, {1, 2}).ok);
}

TEST(AStar, TurnPenaltyPrefersStraightRuns){
	const Grid g = fixtureGrid(std::vector<std::string>(10, std::string(10, '.')));
	const AStarResult r = astar(g, {0, 0}, {9, 4}, 0.1);
	ASSERT_TRUE(r.ok);
	int turns = 0;
	for(size_t k = 2; k < r.cells.size(); ++k){
		const CellIdx a{r.cells[k - 1].i - r.cells[k - 2].i, r.cells[k - 1].j - r.cells[k - 2].j};
		const CellIdx b{r.cells[k].i - r.cells[k - 1].i, r.cells[k].j - r.cells[k - 1].j};
		if(a != b) ++turns;
	}
	EXPECT_LE(turns, 1); // one straight run and one diagonal run
}

// ---- PathBuilder ------------------------------------------------------------
TEST(PathBuilder, NoPathThroughForbiddenOrObstacleCells){
	const Grid& g = world().router.grid(Tier::L1);
	PathBuilder pb(g);
	int n = 0;
	for(double sy : {-2.0, 0.1, 2.0})
		for(double gy : {-2.2, 0.3, 2.3}){
			const PathResult r = pb.build({2.125, sy, 0}, {2.125, gy, 1.0});
			ASSERT_TRUE(r.ok) << r.error;
			++n;
			for(const CellIdx& c : r.cells){
				EXPECT_NE(g.at(c), '#');
				EXPECT_NE(g.at(c), 'x');
				EXPECT_TRUE(g.traversable(c));
			}
		}
	EXPECT_EQ(n, 9);
}

TEST(PathBuilder, InteriorWaypointsAreCellCentresAndNeverCollinear){
	const Grid& g = world().router.grid(Tier::L1);
	PathBuilder pb(g);
	const Pose2 start{2.08, -2.0, 0.2}, goal{2.55, 2.05, 1.5707963}; // both off cell centres
	const PathResult r = pb.build(start, goal);
	ASSERT_TRUE(r.ok) << r.error;
	ASSERT_GE(r.poses.size(), 2u);
	EXPECT_DOUBLE_EQ(r.poses.front().x, start.x);
	EXPECT_DOUBLE_EQ(r.poses.front().y, start.y);
	EXPECT_DOUBLE_EQ(r.poses.back().x, goal.x);
	EXPECT_DOUBLE_EQ(r.poses.back().y, goal.y);
	for(size_t k = 1; k + 1 < r.poses.size(); ++k) EXPECT_TRUE(isCellCentre(g, r.poses[k])) << k;
	for(size_t k = 2; k < r.poses.size(); ++k){
		const double ax = r.poses[k - 1].x - r.poses[k - 2].x, ay = r.poses[k - 1].y - r.poses[k - 2].y;
		const double bx = r.poses[k].x - r.poses[k - 1].x, by = r.poses[k].y - r.poses[k - 1].y;
		const bool collinear = std::fabs(ax * by - ay * bx) < 1e-9 && ax * bx + ay * by > 0;
		EXPECT_FALSE(collinear) << "waypoints " << k - 2 << ".." << k;
	}
}

TEST(PathBuilder, LongStraightRunIsPrunedToTwoPoses){
	const Grid g = fixtureGrid(std::vector<std::string>(10, std::string(10, '.')));
	const PathResult r = PathBuilder(g).build({0.125, 0.125, 0}, {2.375, 0.125, 0});
	ASSERT_TRUE(r.ok);
	EXPECT_EQ(r.poses.size(), 2u);
	EXPECT_NEAR(r.length_m, 2.25, 1e-9);
}

TEST(PathBuilder, YawIsUnwrappedAndContinuous){
	const Grid& g = world().router.grid(Tier::L1);
	const PathResult r = PathBuilder(g).build({2.125, -1.0, -3.1}, {2.125, 1.0, kPi});
	ASSERT_TRUE(r.ok) << r.error;
	EXPECT_DOUBLE_EQ(r.poses.front().yaw, -3.1);
	for(size_t k = 1; k < r.poses.size(); ++k){
		EXPECT_LE(std::fabs(r.poses[k].yaw - r.poses[k - 1].yaw), kPi + 1e-12);
		EXPECT_NEAR(wrapAngle(r.poses[k].yaw - kPi), 0.0, 1e-9); // equals the goal yaw modulo 2*pi
	}
	EXPECT_NEAR(r.poses.back().yaw, -kPi, 1e-9); // unwrapped next to -3.1
}

TEST(PathBuilder, StartCellFallbackWithinHalfMetre){
	const Grid& g = world().router.grid(Tier::L1);
	// 0.2 m inside the L2 wall obstacle (cell '#'): start snaps to the nearest free cell
	const PathResult r = PathBuilder(g).build({1.8, 0.1, 0}, {2.125, 2.0, 0});
	ASSERT_TRUE(r.ok) << r.error;
	EXPECT_DOUBLE_EQ(r.poses.front().x, 1.8);
	// too far from anything traversable
	const PathResult far = PathBuilder(g).build({-2.5, 0.1, 0}, {2.125, 2.0, 0});
	EXPECT_FALSE(far.ok);
	EXPECT_FALSE(far.error.empty());
}

TEST(PathBuilder, StringPulledNeverLongerAndStillOnFreeCells){
	const Grid& g = world().router.grid(Tier::L1);
	PathParams pp;
	pp.mode = PathParams::parseMode("string_pulled");
	const PathResult a = PathBuilder(g).build({2.125, -2.0, 0}, {2.125, 2.0, 0});
	const PathResult b = PathBuilder(g, pp).build({2.125, -2.0, 0}, {2.125, 2.0, 0});
	ASSERT_TRUE(a.ok && b.ok);
	EXPECT_LE(b.length_m, a.length_m + 1e-9);
	EXPECT_LE(b.poses.size(), a.poses.size());
	EXPECT_THROW(PathParams::parseMode("nope"), std::runtime_error);
}

TEST(PathBuilder, StartEqualsGoalStillGivesTwoPoses){
	const Grid& g = world().router.grid(Tier::L1);
	const PathResult r = PathBuilder(g).build({2.125, 0.125, 0}, {2.125, 0.125, 0});
	ASSERT_TRUE(r.ok);
	EXPECT_GE(r.poses.size(), 2u);
}

// ---- Time model -------------------------------------------------------------
TEST(TimeModel, StraightTimeMatchesFormula){
	const TimeModel tm = TimeModel::defaults();
	// 2 m at 1.5 m/s with a = 1: v^2/a = 2.25 > 2 -> triangular profile 2 * sqrt(d / a)
	EXPECT_NEAR(tm.straightTime(2.0, 1.5), 2.0 * std::sqrt(2.0), 1e-12);
	// 8 m: trapezoid d / v + v / a
	EXPECT_NEAR(tm.straightTime(8.0, 1.5), 8.0 / 1.5 + 1.5, 1e-12);
	// continuity at d = v^2 / a
	EXPECT_NEAR(tm.straightTime(2.25 - 1e-9, 1.5), tm.straightTime(2.25 + 1e-9, 1.5), 1e-6);
	// a 2 m straight path of two poses on the ground: formula plus the settle time
	const std::vector<Pose2> p{{0, 0, 0}, {2.0, 0, 0}};
	EXPECT_NEAR(tm.pathTime(p, tm.v_max_ground), 2.0 * std::sqrt(2.0) + tm.settle_s, 1e-12);
	EXPECT_NEAR(tm.pathTime(p, tm.v_max_ground, false), 2.0 * std::sqrt(2.0), 1e-12);
	// one 90 degree corner adds turn_s; a 20 degree one does not
	const std::vector<Pose2> corner{{0, 0, 0}, {2.0, 0, 0}, {2.0, 2.0, 0}};
	EXPECT_NEAR(tm.pathTime(corner, 1.5, false), 2 * (2.0 * std::sqrt(2.0)) + tm.turn_s, 1e-12);
	const std::vector<Pose2> shallow{{0, 0, 0}, {2.0, 0, 0}, {4.0, 0.7, 0}};
	EXPECT_LT(tm.pathTime(shallow, 1.5, false), 2.0 * tm.straightTime(2.0, 1.5) + 0.2);
}

TEST(TimeModel, DefaultYamlMatchesDefaultsAndErrorsNameTheKey){
	const TimeModel d = TimeModel::defaults(), l = TimeModel::load(kTime);
	EXPECT_DOUBLE_EQ(l.v_max_ground, d.v_max_ground);
	EXPECT_DOUBLE_EQ(l.v_max_L1, 1.2);
	EXPECT_DOUBLE_EQ(l.v_max_L2, 0.6);
	EXPECT_DOUBLE_EQ(l.v_ramp, 0.8);
	EXPECT_DOUBLE_EQ(l.climb_up_s, 6.0);
	EXPECT_DOUBLE_EQ(l.climb_down_s, 4.0);
	EXPECT_DOUBLE_EQ(l.stairs_climb_s, 8.0);
	EXPECT_DOUBLE_EQ(l.pickTime(1), 2.5);
	EXPECT_DOUBLE_EQ(l.pickTime(2), 4.0);
	EXPECT_DOUBLE_EQ(l.placeTime(BlockType::Earth, 0, Tier::L1), 3.0);
	EXPECT_DOUBLE_EQ(l.placeTime(BlockType::Earth, 1, Tier::L1), 3.5);
	EXPECT_DOUBLE_EQ(l.placeTime(BlockType::Sky, 2, Tier::L1), 4.0);
	EXPECT_DOUBLE_EQ(l.placeTime(BlockType::Sky, 2, Tier::L2), 5.0);
	EXPECT_DOUBLE_EQ(l.p_fail_place_sky, 0.08);
	EXPECT_DOUBLE_EQ(l.tr_first_delivery_s, 18.0);
	const std::string bad = ::testing::TempDir() + "bad_time_model.yaml";
	FILE* f = std::fopen(bad.c_str(), "w");
	std::fputs("time_model:\n  motion:\n    a_max: fast\n", f);
	std::fclose(f);
	try{
		TimeModel::load(bad);
		FAIL() << "expected an exception";
	}catch(const std::runtime_error& e){
		EXPECT_NE(std::string(e.what()).find("a_max"), std::string::npos) << e.what();
	}
	EXPECT_THROW(TimeModel::load(::testing::TempDir() + "does_not_exist.yaml"), std::runtime_error);
}

// ---- MultiTierRouter --------------------------------------------------------
TEST(Router, GroundStartToTransferIsOneDriveLegIncludingTheRamp){
	World& w = world();
	const PoiSpec& start = w.spec.poi("start_B");
	const Route r = w.router.route(Tier::Ground, start.pose, "transfer");
	ASSERT_TRUE(r.ok) << r.error;
	ASSERT_EQ(r.legs.size(), 1u);
	const RouteLeg& leg = r.legs[0];
	EXPECT_EQ(leg.kind, RouteLeg::Kind::Drive);
	EXPECT_EQ(leg.tier, Tier::Ground);
	EXPECT_EQ(leg.end_tier, Tier::L1);
	ASSERT_GE(leg.poses.size(), 5u);
	EXPECT_DOUBLE_EQ(leg.poses.front().x, start.pose.x);
	EXPECT_DOUBLE_EQ(leg.poses.front().y, start.pose.y);
	const Pose2& last = leg.poses.back();
	const Pose2& approach = w.spec.poi("transfer").approach.at(0);
	EXPECT_DOUBLE_EQ(last.x, approach.x);
	EXPECT_DOUBLE_EQ(last.y, approach.y);
	// the three ramp_up waypoints appear in order
	const auto& ramp = w.spec.connectors()[0];
	ASSERT_EQ(ramp.id, "ramp_up");
	size_t pos = 0;
	for(const Pose2& wp : ramp.waypoints){
		bool found = false;
		for(; pos < leg.poses.size(); ++pos)
			if(std::fabs(leg.poses[pos].x - wp.x) < 1e-9 && std::fabs(leg.poses[pos].y - wp.y) < 1e-9){
				found = true;
				break;
			}
		EXPECT_TRUE(found) << "ramp waypoint " << wp.x << "," << wp.y;
	}
	for(size_t k = 1; k < leg.poses.size(); ++k) EXPECT_LE(std::fabs(leg.poses[k].yaw - leg.poses[k - 1].yaw), kPi + 1e-9);
	EXPECT_NEAR(r.time_s, leg.time_s, 1e-9);
	EXPECT_GT(r.time_s, 10.0);
	EXPECT_LT(r.time_s, 40.0);
	// the planned time agrees with the table (edge estimates) within 25%
	EXPECT_NEAR(w.router.table().time("start_B", "transfer"), r.time_s, 0.25 * r.time_s);
}

TEST(Router, TransferToL2SpotContainsClimbUp){
	World& w = world();
	const Pose2 from = w.spec.poi("transfer").approach.at(0);
	const Route r = w.router.route(Tier::L1, from, "L2_NE");
	ASSERT_TRUE(r.ok) << r.error;
	ASSERT_EQ(r.legs.size(), 3u);
	EXPECT_EQ(r.legs[0].kind, RouteLeg::Kind::Drive);
	EXPECT_EQ(r.legs[1].kind, RouteLeg::Kind::Mech);
	EXPECT_EQ(r.legs[1].action, "climb_up");
	EXPECT_EQ(r.legs[1].tier, Tier::L1);
	EXPECT_EQ(r.legs[1].end_tier, Tier::L2);
	EXPECT_DOUBLE_EQ(r.legs[1].time_s, 6.0);
	EXPECT_EQ(r.legs[2].kind, RouteLeg::Kind::Drive);
	EXPECT_EQ(r.legs[2].tier, Tier::L2);
	const Pose2& end = r.legs[2].poses.back();
	const Pose2& ap = w.spec.poi("L2_NE").approach.at(0);
	EXPECT_DOUBLE_EQ(end.x, ap.x);
	EXPECT_DOUBLE_EQ(end.y, ap.y);
	// the L1 leg ends exactly at the mech leg's from pose; the L2 leg starts at its to pose
	EXPECT_DOUBLE_EQ(r.legs[0].poses.back().x, r.legs[1].from.x);
	EXPECT_DOUBLE_EQ(r.legs[2].poses.front().x, r.legs[1].to.x);
	double sum = 0;
	for(const auto& l : r.legs) sum += l.time_s;
	EXPECT_NEAR(sum, r.time_s, 1e-9);
	// Descending again uses climb_down
	const Route d = w.router.route(Tier::L2, ap, "transfer");
	ASSERT_TRUE(d.ok) << d.error;
	bool down = false;
	for(const auto& l : d.legs) down = down || (l.kind == RouteLeg::Kind::Mech && l.action == "climb_down");
	EXPECT_TRUE(down);
}

TEST(Router, RampIsDrivenBackwardsAndStairsAreAnOption){
	World& w = world();
	const Route down = w.router.route(Tier::L1, w.spec.poi("transfer").approach.at(0), "start_A");
	ASSERT_TRUE(down.ok) << down.error;
	ASSERT_EQ(down.legs.size(), 1u);
	EXPECT_EQ(down.legs[0].end_tier, Tier::Ground);
	// With the stairs enabled the cheaper stairs connector is chosen (8 s mech leg).
	RouterOptions opt;
	opt.disabled_connectors.clear();
	const MultiTierRouter with_stairs = MultiTierRouter::make(w.spec, w.gp, w.tm, {}, opt);
	const Route s = with_stairs.route(Tier::Ground, w.spec.poi("start_B").pose, "transfer");
	ASSERT_TRUE(s.ok) << s.error;
	bool stairs = false;
	for(const auto& l : s.legs) stairs = stairs || (l.kind == RouteLeg::Kind::Mech && l.action == "climb_stairs");
	EXPECT_TRUE(stairs);
	EXPECT_LT(s.time_s, w.router.route(Tier::Ground, w.spec.poi("start_B").pose, "transfer").time_s);
}

TEST(Router, EveryAccessiblePoiOfEveryTierIsRoutableFromTheStart){
	World& w = world();
	for(const PoiSpec& p : w.spec.allPois()){
		if(!p.accessible) continue;
		const Route r = w.router.route(Tier::Ground, w.spec.poi("start_A").pose, p.id);
		EXPECT_TRUE(r.ok) << p.id << ": " << r.error;
		for(const auto& leg : r.legs)
			if(leg.kind == RouteLeg::Kind::Drive){
				EXPECT_GE(leg.poses.size(), 2u);
				for(size_t k = 1; k < leg.poses.size(); ++k) EXPECT_LE(std::fabs(leg.poses[k].yaw - leg.poses[k - 1].yaw), kPi + 1e-9);
			}
	}
	EXPECT_FALSE(w.router.route(Tier::Ground, w.spec.poi("start_A").pose, "L1_opp_S").ok); // inaccessible
	EXPECT_FALSE(w.router.route(Tier::Ground, w.spec.poi("start_A").pose, "no_such_poi").ok);
	EXPECT_FALSE(w.router.route(Tier::Ground, w.spec.poi("start_A").pose, "L1_own_S", 5).ok); // approach index out of range
	const Route second = w.router.route(Tier::L1, w.spec.poi("transfer").approach.at(0), "L1_own_S", 1);
	ASSERT_TRUE(second.ok) << second.error;
	EXPECT_DOUBLE_EQ(second.legs.back().poses.back().x, w.spec.poi("L1_own_S").approach.at(1).x);
}

TEST(Router, RouteToExplicitPoseAndRedMirror){
	World& w = world();
	const Route r = w.router.route(Tier::L1, {2.125, -2.0, 0}, Tier::L1, {2.125, 2.0, 0});
	ASSERT_TRUE(r.ok) << r.error;
	EXPECT_EQ(r.legs.size(), 1u);
	const FieldSpec red = FieldSpec::load(kField, Team::Red);
	const MultiTierRouter rr = MultiTierRouter::make(red, w.gp, w.tm);
	const Route m = rr.route(Tier::L1, {-2.125, -2.0, 0}, Tier::L1, {-2.125, 2.0, 0});
	ASSERT_TRUE(m.ok) << m.error;
	EXPECT_NEAR(m.time_s, r.time_s, 1e-9);
	const Route rs = rr.route(Tier::Ground, red.poi("start_B").pose, "transfer");
	const Route bs = w.router.route(Tier::Ground, w.spec.poi("start_B").pose, "transfer");
	ASSERT_TRUE(rs.ok) << rs.error;
	EXPECT_NEAR(rs.time_s, bs.time_s, 0.05 * bs.time_s); // equal-cost paths may tie-break differently
}

// ---- PoiTimeTable -----------------------------------------------------------
TEST(PoiTimeTable, SymmetricWithin5PercentForDriveOnlyPairs){
	World& w = world();
	const PoiTimeTable& t = w.router.table();
	std::vector<std::string> ids;
	for(const PoiSpec& p : w.spec.allPois())
		if(p.accessible && p.tier != Tier::L2 && t.has(p.id)) ids.push_back(p.id);
	ASSERT_GE(ids.size(), 8u);
	int pairs = 0;
	for(const auto& a : ids)
		for(const auto& b : ids){
			if(a == b){
				EXPECT_EQ(t.time(a, b), 0.0);
				continue;
			}
			const double ab = t.time(a, b), ba = t.time(b, a);
			ASSERT_TRUE(std::isfinite(ab) && std::isfinite(ba)) << a << " " << b;
			// 5 %, but 10 % for the pairs with the Transfer Area: with the 0.60 m robot the
			// window has two cell rows (6 T cells, was 3),
			// the table starts from the approach pose with one more neighbour choice, the
			// largest gap is 0.55 s of 6.7 s (8 %)
			const double tol = (a == "transfer" || b == "transfer") ? 0.10 : 0.05;
			EXPECT_LE(std::fabs(ab - ba), tol * std::max(ab, ba)) << a << " -> " << b << ": " << ab << " vs " << ba;
			++pairs;
		}
	EXPECT_GE(pairs, 50);
}

TEST(PoiTimeTable, ContentsAndConnectors){
	World& w = world();
	const PoiTimeTable& t = w.router.table();
	for(const char* id : {"start_A", "start_B", "L1_retry", "transfer", "L1_own_S", "L1_own_N", "L1_sh_S", "L1_sh_N", "L2_NE", "L2_NW",
	                      "L2_SW", "L2_SE", "central_pillar", "transfer#0", "L1_own_S#1", "climb_E", "climb_N", "climb_S", "climb_L2_E0:from"})
		EXPECT_TRUE(t.has(id)) << id;
	EXPECT_FALSE(t.has("L1_opp_S"));
	EXPECT_FALSE(t.has("mustika_pillar"));
	EXPECT_TRUE(std::isinf(t.time("nope", "transfer")));
	// going up costs the 6 s climb, going down 4 s: so L1 -> L2 is slower than the way back
	const double up = t.time("climb_E", "L2_NE"), down = t.time("L2_NE", "climb_E");
	EXPECT_GT(up, 6.0);
	EXPECT_GT(down, 4.0);
	EXPECT_GT(t.time("start_A", "L2_NE"), t.time("start_A", "transfer") + 6.0);
	// an explicit matrix table works as a stub for the planner
	const PoiTimeTable stub({"a", "b"}, {0.0, 3.0, 4.0, 0.0});
	EXPECT_DOUBLE_EQ(stub.time("a", "b"), 3.0);
	EXPECT_DOUBLE_EQ(stub.time("b", "a"), 4.0);
	EXPECT_THROW(PoiTimeTable({"a"}, {0.0, 1.0}), std::invalid_argument);
	const ITimeTable& base = stub;
	EXPECT_TRUE(base.has("a"));
}

TEST(PoiTimeTable, BuildsInUnderFiveMilliseconds){
	World& w = world();
	MultiTierRouter& r = w.router;
	double best = 1e9;
	for(int k = 0; k < 7; ++k){
		const auto t0 = std::chrono::steady_clock::now();
		r.rebuild(); // node graph (one flood per node) + all-pairs table
		const auto t1 = std::chrono::steady_clock::now();
		best = std::min(best, std::chrono::duration<double, std::milli>(t1 - t0).count());
	}
	RecordProperty("table_build_ms", std::to_string(best));
	std::printf("PoiTimeTable rebuild: %.3f ms (%zu ids)\n", best, r.table().size());
#ifdef NDEBUG
	EXPECT_LT(best, 5.0);
#endif
}

TEST(PoiTimeTable, DynamicSpotBlockingChangesTheTable){
	World& w = world();
	Grid l1 = w.router.grid(Tier::L1);
	const double before = w.router.table().time("transfer", "L1_own_S");
	ASSERT_TRUE(l1.setSpotBlocked("L1_own_S", true));
	MultiTierRouter r = MultiTierRouter::make(w.spec, w.gp, w.tm);
	r.setGrid(Tier::L1, l1);
	EXPECT_TRUE(r.table().has("L1_own_S")); // approach cells next to the tower may be blocked, the POI stays a node if one remains
	EXPECT_GE(r.table().time("transfer", "L1_own_S"), before - 1e-9);
}

// ---- Route time == table time (one shared cost function) --------------------
TEST(TimeModel, DriveTimeIsOneTrapezoidPlusCorners){
	const TimeModel tm = TimeModel::defaults();
	// a 0.25 m cell staircase of 4 m must cost like one 4 m drive, not 16 stop-and-go parts
	std::vector<Pose2> line;
	for(int k = 0; k <= 16; ++k) line.push_back({0.25 * k, 0.0, 0.0});
	EXPECT_NEAR(tm.driveTime(line, 1.5), tm.straightTime(4.0, 1.5), 1e-9);
	EXPECT_LT(tm.driveTime(line, 1.5), 0.5 * tm.pathTime(line, 1.5, false));
	const std::vector<Pose2> corner{{0, 0, 0}, {2, 0, 0}, {2, 2, 0}};
	EXPECT_NEAR(tm.driveTime(corner, 1.5), tm.straightTime(4.0, 1.5) + tm.turn_s, 1e-9);
	EXPECT_EQ(tm.countCorners(corner), 1);
	EXPECT_EQ(tm.countCorners({{0, 0, 0}, {1, 0, 0}, {2, 0.2, 0}}), 0); // 11 degrees: no corner
	EXPECT_EQ(tm.driveTime({{1, 1, 0}, {1, 1, 0}}, 1.5), 0.0);
	EXPECT_EQ(tm.driveTime({{1, 1, 0}}, 1.5), 0.0);
	EXPECT_EQ(tm.legTime(0.0, 3, 1.5), 0.0);
}

namespace {
struct Node {
	std::string id; // table id: "<poi>#k" or "<poi>"
	std::string poi;
	int approach; // -1: the POI pose itself
	Tier tier;
	Pose2 pose;
};
std::vector<Node> poiNodes(const FieldSpec& spec, const PoiTimeTable& t){
	std::vector<Node> v;
	for(const PoiSpec& p : spec.allPois()){
		if(!p.accessible || !t.has(p.id)) continue;
		if(p.approach.empty()) v.push_back({p.id, p.id, -1, p.tier, p.pose});
		for(size_t k = 0; k < p.approach.size(); ++k)
			if(t.has(p.id + "#" + std::to_string(k))) v.push_back({p.id + "#" + std::to_string(k), p.id, static_cast<int>(k), p.tier,
				p.approach[k]});
	}
	return v;
}
} // namespace

TEST(RouteVsTable, RouteTimeMatchesTableTimeWithin10PercentOnBothTeams){
	const GridParams gp = GridParams::load(kParams);
	const TimeModel tm = TimeModel::load(kTime);
	for(const Team team : {Team::Blue, Team::Red}){
		const FieldSpec spec = FieldSpec::load(kField, team);
		const MultiTierRouter router = MultiTierRouter::make(spec, gp, tm);
		const PoiTimeTable& t = router.table();
		const std::vector<Node> nodes = poiNodes(spec, t);
		ASSERT_GE(nodes.size(), 15u);
		int pairs = 0;
		double worst = 0.0;
		std::string worst_pair;
		for(const Node& a : nodes)
			for(const Node& b : nodes){
				if(a.poi == b.poi) continue;
				const double tab = t.time(a.id, b.id);
				if(!std::isfinite(tab)) continue;
				const Route r = router.route(a.tier, a.pose, b.poi, b.approach);
				ASSERT_TRUE(r.ok) << a.id << " -> " << b.id << ": " << r.error;
				const double err = std::fabs(r.time_s - tab) / std::max(tab, 1e-9);
				EXPECT_LE(err, 0.10) << a.id << " -> " << b.id << " route " << r.time_s << " table " << tab;
				if(err > worst){
					worst = err;
					worst_pair = a.id + "->" + b.id;
				}
				++pairs;
			}
		EXPECT_GE(pairs, 150) << "team " << static_cast<int>(team);
		std::printf("route vs table, team %d: %d pairs, worst deviation %.1f%% (%s)\n", static_cast<int>(team), pairs,
			100.0 * worst, worst_pair.c_str());
		// POI level: the table is the minimum over the approach pairs, so is the best route
		for(const PoiSpec& pa : spec.allPois())
			for(const PoiSpec& pb : spec.allPois()){
				if(pa.id == pb.id || !pa.accessible || !pb.accessible || !t.has(pa.id) || !t.has(pb.id)) continue;
				const double tab = t.time(pa.id, pb.id);
				if(!std::isfinite(tab)) continue;
				double best = 1e18;
				for(const Node& a : nodes)
					if(a.poi == pa.id){
						const Route r = router.route(a.tier, a.pose, pb.id);
						if(r.ok) best = std::min(best, r.time_s);
					}
				EXPECT_NEAR(best, tab, 0.10 * tab) << pa.id << " -> " << pb.id;
			}
	}
}

TEST(RouteVsTable, SamePlaceCostsNothingAndShortMovesDoNotWiggle){
	World& w = world();
	const Pose2 ap = w.spec.poi("transfer").approach.at(0);
	const Route same = w.router.route(Tier::L1, ap, "transfer", 0);
	ASSERT_TRUE(same.ok) << same.error;
	EXPECT_NEAR(same.time_s, 0.0, 1e-9);
	ASSERT_EQ(same.legs.size(), 1u);
	EXPECT_GE(same.legs[0].poses.size(), 2u);
	const Route same_pose = w.router.route(Tier::L1, ap, Tier::L1, ap);
	ASSERT_TRUE(same_pose.ok) << same_pose.error;
	EXPECT_NEAR(same_pose.time_s, 0.0, 1e-9);
	EXPECT_EQ(w.router.table().time("transfer", "transfer"), 0.0);
	for(const Node& n : poiNodes(w.spec, w.router.table())){
		const Route r = w.router.route(n.tier, n.pose, n.poi, n.approach);
		ASSERT_TRUE(r.ok) << n.id << ": " << r.error;
		EXPECT_NEAR(r.time_s, 0.0, 1e-9) << n.id;
	}
	// Transfer pose to its approach pose is 0.4 m: one short drive, not a detour through
	// the cell centre and back (it was 3.84 s).
	const Pose2 tp = w.spec.poi("transfer").pose;
	const Route r = w.router.route(Tier::L1, tp, "transfer", 0);
	ASSERT_TRUE(r.ok) << r.error;
	double len = 0.0;
	const auto& poses = r.legs.at(0).poses;
	for(size_t k = 1; k < poses.size(); ++k) len += std::hypot(poses[k].x - poses[k - 1].x, poses[k].y - poses[k - 1].y);
	const double direct = std::hypot(tp.x - ap.x, tp.y - ap.y);
	EXPECT_LE(len, 1.25 * direct + 1e-9);
	EXPECT_LT(r.time_s, w.tm.legTime(direct, 2, w.tm.v_max_L1) + w.tm.settle_s + 1e-9);
	// the table agrees with the router for the same short hop between two approach poses
	const PoiSpec& own_s = w.spec.poi("L1_own_S");
	ASSERT_GE(own_s.approach.size(), 2u);
	const Route hop = w.router.route(Tier::L1, own_s.approach[0], "L1_own_S", 1);
	ASSERT_TRUE(hop.ok) << hop.error;
	EXPECT_NEAR(hop.time_s, w.router.table().time("L1_own_S#0", "L1_own_S#1"), 0.10 * hop.time_s + 1e-9);
}

TEST(RouteVsTable, InteriorWaypointsStayCellCentresAndNeverCutCorners){
	World& w = world();
	const Grid& g = w.router.grid(Tier::L1);
	const Route r = w.router.route(Tier::L1, w.spec.poi("transfer").approach.at(0), "L1_sh_N");
	ASSERT_TRUE(r.ok) << r.error;
	const auto& poses = r.legs.at(0).poses;
	ASSERT_GE(poses.size(), 3u);
	// every segment samples only free cells; middle poses are cell centres (first = start,
	// last = exact goal, an own-cell start/goal joins straight to its neighbour's centre)
	// (a pose that repeats the start, the router goes through the transfer approach
	// node, is not a waypoint)
	for(size_t k = 1; k + 1 < poses.size(); ++k){
		if(std::hypot(poses[k].x - poses[0].x, poses[k].y - poses[0].y) < 1e-9) continue;
		if(std::fabs(poses[k].x - 2.65) < 0.021) continue; // the pose where the no turn area ends
		EXPECT_TRUE(isCellCentre(g, poses[k])) << k;
	}
	for(size_t k = 1; k < poses.size(); ++k){
		const double d = std::hypot(poses[k].x - poses[k - 1].x, poses[k].y - poses[k - 1].y);
		const int n = std::max(1, static_cast<int>(std::ceil(d / (0.25 * g.resolution()))));
		for(int s = 0; s <= n; ++s){
			const double u = static_cast<double>(s) / n;
			const CellIdx c = g.cellOf({poses[k - 1].x + u * (poses[k].x - poses[k - 1].x), poses[k - 1].y + u * (poses[k].y - poses[k - 1].y)});
			// (an approach pose can be in a blocked cell next to a tower: its own cell is ok)
			const CellIdx gcell = g.cellOf({poses.back().x, poses.back().y});
			EXPECT_TRUE(g.traversable(c) || (c.i == gcell.i && c.j == gcell.j)) << "segment " << k << " leaves the free cells";
		}
	}
	EXPECT_DOUBLE_EQ(poses.back().x, w.spec.poi("L1_sh_N").approach.at(0).x);
}

// ---- Ramp yaw lock ----------------------------------------------------------
namespace {
// Poses of the leg from the ramp bottom to the ramp top (either order) must share one
// yaw, the ramp axis or its opposite.
void expectRampYawHeld(const FieldSpec& spec, const Route& r){
	ASSERT_TRUE(r.ok) << r.error;
	const ConnectorSpec& ramp = spec.connectors()[0];
	ASSERT_EQ(ramp.id, "ramp_up");
	ASSERT_TRUE(ramp.hold_yaw);
	const Pose2& bot = ramp.waypoints[ramp.waypoints.size() - 2];
	const Pose2& top = ramp.waypoints.back();
	const double axis = std::atan2(top.y - bot.y, top.x - bot.x);
	auto at = [](const std::vector<Pose2>& p, const Pose2& q) {
				  for(size_t k = 0; k < p.size(); ++k)
					  if(std::hypot(p[k].x - q.x, p[k].y - q.y) < 1e-6) return static_cast<int>(k);
				  return -1;
			  };
	bool found = false;
	for(const RouteLeg& leg : r.legs){
		const int ib = at(leg.poses, bot), it = at(leg.poses, top);
		if(ib < 0 || it < 0) continue;
		found = true;
		const int lo = std::min(ib, it), hi = std::max(ib, it);
		const double d = std::fabs(wrapAngle(leg.poses[static_cast<size_t>(lo)].yaw - axis));
		EXPECT_TRUE(d < 1e-6 || std::fabs(d - kPi) < 1e-6) << "yaw off the ramp axis: " << d;
		for(int k = lo; k <= hi; ++k)
			EXPECT_NEAR(leg.poses[static_cast<size_t>(k)].yaw, leg.poses[static_cast<size_t>(lo)].yaw, 1e-6) << "pose " << k;
	}
	EXPECT_TRUE(found) << "no leg crosses the ramp";
}
} // namespace

TEST(Router, RampYawIsHeldBothTeamsBothDirections){
	World& w = world();
	const FieldSpec red = FieldSpec::load(kField, Team::Red);
	const MultiTierRouter rr = MultiTierRouter::make(red, w.gp, w.tm);
	expectRampYawHeld(w.spec, w.router.route(Tier::Ground, w.spec.poi("start_B").pose, "transfer"));
	expectRampYawHeld(w.spec, w.router.route(Tier::L1, w.spec.poi("transfer").approach.at(0), "start_A"));
	expectRampYawHeld(red, rr.route(Tier::Ground, red.poi("start_B").pose, "transfer"));
	expectRampYawHeld(red, rr.route(Tier::L1, red.poi("transfer").approach.at(0), "start_A"));
}

TEST(FieldSpec, HoldYawFlagDefaultsToFalseAndIsSetOnTheRamp){
	const FieldSpec s = FieldSpec::load(kField, Team::Blue);
	EXPECT_TRUE(s.connectors()[0].hold_yaw);
	for(const auto& c : s.connectors())
		if(c.id != "ramp_up"){
			EXPECT_FALSE(c.hold_yaw) << c.id;
		}
}

// ---- No turn in the opening of the Transfer Area ----------------------------
TEST(Router, YawIsHeldInTheTransferOpeningBothTeamsBothDirections){
	World& w = world();
	const FieldSpec red = FieldSpec::load(kField, Team::Red);
	const MultiTierRouter rr = MultiTierRouter::make(red, w.gp, w.tm);
	for(const bool blue : {true, false}){
		const FieldSpec& spec = blue ? w.spec : red;
		const MultiTierRouter& router = blue ? w.router : rr;
		const Pose2 pick = spec.poi("transfer").approach.at(0);
		for(const char* id : {"L1_own_S", "L1_own_N", "L1_sh_S", "L1_sh_N"}){
			for(const bool out : {true, false}){
				const Pose2 spot = spec.poi(id).approach.at(0);
				const Route r = out ? router.route(Tier::L1, pick, id) : router.route(Tier::L1, spot, "transfer");
				ASSERT_TRUE(r.ok) << r.error;
				ASSERT_EQ(r.legs.size(), 1u);
				const std::vector<Pose2>& p = r.legs[0].poses;
				double inside_m = 0.0;
				for(size_t k = 0; k + 1 < p.size(); ++k){
					// both ends of a segment in the opening: the pickup yaw on both
					if(std::fabs(p[k].x) < 2.627 || std::fabs(p[k + 1].x) < 2.627) continue;
					inside_m += std::hypot(p[k + 1].x - p[k].x, p[k + 1].y - p[k].y);
					EXPECT_NEAR(wrapAngle(p[k].yaw - pick.yaw), 0.0, 1e-6) << id << " out " << out << " pose " << k;
					EXPECT_NEAR(wrapAngle(p[k + 1].yaw - pick.yaw), 0.0, 1e-6) << id << " out " << out << " pose " << k + 1;
				}
				EXPECT_GT(inside_m, 0.4) << id;
				if(!out){ // in line with the opening at least 0.5 m before it
					size_t e = 0;
					while(std::fabs(p[e].x) < 2.65) ++e;
					ASSERT_GE(e, 1u);
					EXPECT_NEAR(p[e - 1].y, p[e].y, 1e-6) << id;
					EXPECT_LT(std::fabs(p[e - 1].x), 2.15) << id;
				}
				EXPECT_NEAR(wrapAngle(p.back().yaw - (out ? spot.yaw : pick.yaw)), 0.0, 1e-6) << id;
			}
		}
	}
}

TEST(FieldSpec, NoTurnAreaIsNotAFloorArea){
	const FieldSpec s = FieldSpec::load(kField, Team::Blue);
	int n = 0;
	for(const AreaSpec& a : s.areas()) n += a.no_turn;
	EXPECT_EQ(n, 1);
	for(const AreaSpec& a : s.areasFor(Tier::L1)) EXPECT_FALSE(a.no_turn) << a.id;
}
