// BR core grid tests: builder, dynamic layer, YAML round trip, PGM
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cmath>
#include <algorithm>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>

#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"

using namespace br;

namespace {
const std::string kSrc = BR_CORE_SOURCE_DIR;
const std::string kField = kSrc + "/config/field_2027.yaml";
const std::string kParams = kSrc + "/config/grid_params.yaml";

struct Fixture {
	FieldSpec blue = FieldSpec::load(kField, Team::Blue);
	FieldSpec red = FieldSpec::load(kField, Team::Red);
	GridParams gp = GridParams::load(kParams);
	Grid g(Team t, Tier tier) const { return Grid::build(t == Team::Blue ? blue : red, gp, tier); }
};

// Cell containing the point.
CellIdx cellAt(const Grid& g, double x, double y){ return g.cellOf({x, y}); }

bool reachable(const Grid& g, CellIdx from, CellIdx to){
	std::vector<char> seen(static_cast<size_t>(g.nx() * g.ny()), 0);
	std::deque<CellIdx> q{from};
	seen[static_cast<size_t>(g.cellId(from.i, from.j))] = 1;
	while(!q.empty()){
		const CellIdx c = q.front();
		q.pop_front();
		if(c == to) return true;
		for(int di = -1; di <= 1; ++di)
			for(int dj = -1; dj <= 1; ++dj){
				if(!di && !dj) continue;
				const int i = c.i + di, j = c.j + dj;
				if(!g.traversable(i, j) || seen[static_cast<size_t>(g.cellId(i, j))]) continue;
				if(di && dj && !(g.traversable(c.i + di, c.j) && g.traversable(c.i, c.j + dj))) continue; // no corner cutting
				seen[static_cast<size_t>(g.cellId(i, j))] = 1;
				q.push_back({i, j});
			}
	}
	return false;
}
} // namespace

TEST(Grid, SizesOriginsAndCentreFormula){
	Fixture f;
	const Grid ground = f.g(Team::Blue, Tier::Ground), l1 = f.g(Team::Blue, Tier::L1), l2 = f.g(Team::Blue, Tier::L2);
	EXPECT_EQ(ground.nx(), 44);
	EXPECT_EQ(ground.ny(), 44);
	EXPECT_EQ(l1.nx(), 28);
	EXPECT_EQ(l1.ny(), 24);
	EXPECT_EQ(l2.nx(), 12);
	EXPECT_EQ(l2.ny(), 12);
	EXPECT_EQ(l1.rows().size(), 24u);
	EXPECT_DOUBLE_EQ(l1.origin().x, -3.0);
	EXPECT_DOUBLE_EQ(l1.z(), 0.6);
	for(const Grid* g : {&ground, &l1, &l2})
		for(int j : {0, 3, g->ny() - 1})
			for(int i : {0, 5, g->nx() - 1}){
				const Vec2 c = g->centre(i, j);
				EXPECT_NEAR(c.x, g->origin().x + (i + 0.5) * 0.25, 1e-12);
				EXPECT_NEAR(c.y, g->origin().y + (j + 0.5) * 0.25, 1e-12);
				EXPECT_EQ(g->cellOf(c), (CellIdx{i, j}));
				EXPECT_EQ(g->cellId(i, j), j * g->nx() + i);
			}
	EXPECT_EQ(f.g(Team::Red, Tier::L1).origin().x, -4.0); // mirrored region [-4, 3]
	EXPECT_EQ(f.g(Team::Red, Tier::L1).nx(), 28);
}

TEST(Grid, OwnSpotCellsAreS){
	Fixture f;
	const Grid g = f.g(Team::Blue, Tier::L1);
	int n = 0;
	for(int j = 0; j < g.ny(); ++j)
		for(int i = 0; i < g.nx(); ++i){
			const Vec2 c = g.centre(i, j);
			if(std::fabs(c.x - 2.72) <= 0.25 && std::fabs(c.y + 2.72) <= 0.25){
				EXPECT_EQ(g.at(i, j), 'S') << i << "," << j;
				++n;
			}
		}
	EXPECT_EQ(n, 4);
	EXPECT_EQ(g.count('S'), 16u); // 4 accessible L1 spots (2 own, 2 shared) x 2x2 cells
}

TEST(Grid, L1FreeCellsPerTeam){
	Fixture f;
	const Grid blue = f.g(Team::Blue, Tier::L1), red = f.g(Team::Red, Tier::L1);
	CellIdx c = cellAt(blue, 2.125, 0.125);
	EXPECT_NEAR(blue.centre(c).x, 2.125, 1e-12);
	EXPECT_EQ(blue.at(c), '.');
	c = cellAt(red, -2.125, 0.125);
	EXPECT_NEAR(red.centre(c).x, -2.125, 1e-12);
	EXPECT_EQ(red.at(c), '.');
	// Opponent half (non-shared) is forbidden for Blue, and mirrored for Red.
	EXPECT_EQ(blue.at(cellAt(blue, -1.0, 0.125)), 'x');
	EXPECT_EQ(red.at(cellAt(red, 1.0, 0.125)), 'x');
}

TEST(Grid, L1StripClearances){
	Fixture f;
	const Grid g = f.g(Team::Blue, Tier::L1);
	EXPECT_EQ(g.at(cellAt(g, 1.625, 0.125)), '#');
	// Clearance is robot_radius + margin = 0.35 m since the 0.60 m robot (was 0.45
	// m): the cell at 1.875 is 0.375 m from the L2 wall, free now (a climb station
	// cell)
	EXPECT_EQ(g.at(cellAt(g, 1.875, 0.125)), 'C');
	EXPECT_EQ(g.at(cellAt(g, 2.125, 0.125)), '.');
	EXPECT_EQ(g.at(cellAt(g, 2.375, 0.125)), '.');
	EXPECT_EQ(g.at(cellAt(g, 2.625, 0.125)), 'x');
}

TEST(Grid, L2PillarClearance){
	Fixture f;
	const Grid g = f.g(Team::Blue, Tier::L2);
	int checked = 0;
	for(int j = 0; j < g.ny(); ++j)
		for(int i = 0; i < g.nx(); ++i){
			const Vec2 c = g.centre(i, j);
			if(std::hypot(c.x, c.y) < 0.135 + f.gp.footprintRadius() - 1e-9){
				EXPECT_FALSE(g.traversable(i, j)) << i << "," << j;
				++checked;
			}
		}
	EXPECT_GE(checked, 8);
	EXPECT_TRUE(g.traversable(cellAt(g, 0.625, 0.125)));
	EXPECT_TRUE(g.traversable(cellAt(g, -0.125, -0.875)));
}

TEST(Grid, TransferAreaAndStartZonesAreReachable){
	Fixture f;
	const Grid l1 = f.g(Team::Blue, Tier::L1);
	EXPECT_GE(l1.count('T'), 3u);
	EXPECT_TRUE(reachable(l1, cellAt(l1, 2.125, 0.125), cellAt(l1, 3.625, -1.375)));
	EXPECT_EQ(l1.at(cellAt(l1, 3.625, -1.375)), 'T');
	// approach pose of the transfer POI maps to a traversable cell
	ASSERT_NE(l1.findPoi("transfer"), nullptr);
	const GridApproach& a = l1.findPoi("transfer")->approach.at(0);
	EXPECT_TRUE(l1.traversable(a.cell));
	// retry zone cells are traversable and connected to the interior
	EXPECT_GE(l1.count('R'), 4u);
	EXPECT_TRUE(reachable(l1, cellAt(l1, 1.875, 2.625), cellAt(l1, 2.125, 0.125)));
	const Grid ground = f.g(Team::Blue, Tier::Ground);
	EXPECT_GE(ground.count('R'), 18u); // two 700 mm start zones
	EXPECT_TRUE(reachable(ground, cellAt(ground, 4.375, -5.125), cellAt(ground, 4.625, 3.125))); // start -> ramp foot
	EXPECT_TRUE(reachable(ground, cellAt(ground, 5.125, -5.125), cellAt(ground, 4.625, 3.125)));
}

TEST(Grid, EveryApproachPoseIsFootprintValidAndSnapped){
	Fixture f;
	for(Team team : {Team::Blue, Team::Red})
		for(Tier tier : {Tier::Ground, Tier::L1, Tier::L2}){
			const Grid g = f.g(team, tier);
			for(const auto& p : g.pois()){
				if(!p.accessible) continue;
				for(const auto& a : p.approach){
					EXPECT_TRUE(a.valid) << toString(team) << " " << p.id << " approach (" << a.pose.x << "," << a.pose.y << ")";
					EXPECT_TRUE(g.traversable(a.cell)) << p.id;
					const Vec2 c = g.centre(a.cell);
					EXPECT_LE(std::hypot(c.x - a.pose.x, c.y - a.pose.y), Grid::kSnapRadius + 1e-9) << p.id;
				}
			}
		}
}

TEST(Grid, ClimbStationsAreGeneratedWithExactPoseAndFreeCell){
	Fixture f;
	const Grid l1 = f.g(Team::Blue, Tier::L1), l2 = f.g(Team::Blue, Tier::L2);
	int up = 0, east = 0;
	for(const auto& c : l1.connectors()){
		if(c.action != "climb_up") continue;
		++up;
		EXPECT_EQ(c.to_tier, Tier::L2);
		EXPECT_TRUE(l1.traversable(c.from_cell));
		EXPECT_EQ(l1.at(c.from_cell), 'C');
		// exact pose: 0.45 m outside the L2 edge, facing in; the cell is the nearest free one
		const Vec2 cc = l1.centre(c.from_cell);
		EXPECT_LE(std::hypot(cc.x - c.from_pose.x, cc.y - c.from_pose.y), Grid::kSnapRadius);
		if(c.id.find("_E") != std::string::npos){
			++east;
			EXPECT_NEAR(c.from_pose.x, 1.95, 1e-9);
			EXPECT_NEAR(std::fabs(c.from_pose.yaw), kPi, 1e-9);
			EXPECT_NEAR(c.to_pose.x, 1.05, 1e-9);
		}
		EXPECT_GT(c.from_pose.x, -1e-9); // never on the opponent half of L1 (Blue)
	}
	EXPECT_EQ(east, 5);
	EXPECT_GE(up, 7);
	int down = 0;
	for(const auto& c : l2.connectors())
		if(c.action == "climb_down"){
			++down;
			EXPECT_TRUE(l2.traversable(c.from_cell));
			EXPECT_EQ(c.to_tier, Tier::L1);
		}
	EXPECT_GE(down, 12);
	// Red gets the mirrored stations
	const Grid rl1 = f.g(Team::Red, Tier::L1);
	int rup = 0;
	for(const auto& c : rl1.connectors())
		if(c.action == "climb_up"){
			++rup;
			EXPECT_LT(c.from_pose.x, 1e-9 + 1.0);
		}
	EXPECT_EQ(rup, up);
}

TEST(Grid, StairsAndRampEndpointsAreListedOnTheGround){
	Fixture f;
	const Grid g = f.g(Team::Blue, Tier::Ground);
	bool ramp = false, stairs = false;
	for(const auto& c : g.connectors()){
		if(c.id == "ramp_up") ramp = (c.kind == "drive" && c.to_tier == Tier::L1 && g.traversable(c.from_cell));
		if(c.id == "stairs_up") stairs = (c.kind == "mech" && c.action == "climb_stairs" && g.traversable(c.from_cell));
	}
	EXPECT_TRUE(ramp);
	EXPECT_TRUE(stairs);
}

// Red is the mirror of Blue. The climb station marks 'C' are left out: a station
// pose on a cell
// border (since the 0.60 m robot the cell under it is free, so the tie rule of
// nearestTraversable is not used)
// goes to the cell on the other side for Red (cellOf rounds the same way in both
// mirrored grids)
TEST(Grid, RedIsTheMirrorOfBlue){
	Fixture f;
	for(Tier tier : {Tier::Ground, Tier::L1, Tier::L2}){
		const Grid b = f.g(Team::Blue, tier), r = f.g(Team::Red, tier);
		ASSERT_EQ(b.nx(), r.nx());
		for(int j = 0; j < b.ny(); ++j){
			std::string rev(b.rows()[static_cast<size_t>(j)].rbegin(), b.rows()[static_cast<size_t>(j)].rend());
			std::string red = r.rows()[static_cast<size_t>(j)];
			std::replace(rev.begin(), rev.end(), 'C', '.');
			std::replace(red.begin(), red.end(), 'C', '.');
			EXPECT_EQ(rev, red) << toString(tier) << " row " << j;
		}
	}
}

TEST(Grid, DynamicSpotBlocking){
	Fixture f;
	Grid g = f.g(Team::Blue, Tier::L1);
	const size_t free0 = g.countTraversable();
	const size_t s0 = g.count('S');
	EXPECT_FALSE(g.setSpotBlocked("nope", true));
	EXPECT_FALSE(g.setSpotBlocked("transfer", true)); // not a building spot
	ASSERT_TRUE(g.setSpotBlocked("L1_own_S", true));
	EXPECT_TRUE(g.spotBlocked("L1_own_S"));
	EXPECT_LT(g.countTraversable(), free0);
	EXPECT_EQ(g.count('S'), s0 - 4u); // the four spot cells became '#'
	EXPECT_EQ(g.at(cellAt(g, 2.625, -2.625)), '#');
	EXPECT_EQ(g.at(cellAt(g, 2.375, -2.375)), '#'); // inflated, but only as far as the approach poses allow
	EXPECT_LT(g.towerInflation("L1_own_S"), 0.4);
	for(const auto& a : g.findPoi("L1_own_S")->approach) EXPECT_TRUE(g.traversable(a.cell)); // approach cells stay reachable
	EXPECT_EQ(g.at(cellAt(g, 2.375, 0.125)), '.'); // far away: untouched
	// the static layer is untouched and the change is reversible
	EXPECT_EQ(g.baseRows(), f.g(Team::Blue, Tier::L1).rows());
	g.setSpotBlocked("L1_own_S", false);
	EXPECT_EQ(g.countTraversable(), free0);
	EXPECT_EQ(g.rows(), f.g(Team::Blue, Tier::L1).rows());
}

TEST(GridYaml, RoundTripIsIdentical){
	Fixture f;
	for(Team team : {Team::Blue, Team::Red})
		for(Tier tier : {Tier::Ground, Tier::L1, Tier::L2}){
			const Grid g = f.g(team, tier);
			const std::string y1 = gridToYaml(g);
			const Grid g2 = gridFromYaml(y1);
			EXPECT_EQ(gridToYaml(g2), y1) << toString(team) << " " << toString(tier);
			EXPECT_EQ(g2.rows(), g.rows());
			EXPECT_EQ(g2.team(), g.team());
			EXPECT_EQ(g2.tier(), g.tier());
			EXPECT_DOUBLE_EQ(g2.origin().x, g.origin().x);
			EXPECT_EQ(g2.fieldSha1(), f.blue.sha1());
			ASSERT_EQ(g2.pois().size(), g.pois().size());
			ASSERT_EQ(g2.connectors().size(), g.connectors().size());
		}
	// the dynamic layer survives the round trip and can be modified on a loaded grid
	Grid g = f.g(Team::Blue, Tier::L1);
	g.setSpotBlocked("L1_sh_N", true);
	Grid g2 = gridFromYaml(gridToYaml(g));
	EXPECT_TRUE(g2.spotBlocked("L1_sh_N"));
	EXPECT_EQ(g2.rows(), g.rows());
	g2.setSpotBlocked("L1_sh_N", false);
	EXPECT_EQ(g2.rows(), f.g(Team::Blue, Tier::L1).rows());
}

TEST(GridYaml, SchemaErrorsNameTheKey){
	Fixture f;
	std::string y = gridToYaml(f.g(Team::Blue, Tier::L2));
	const size_t p = y.find("  resolution:");
	ASSERT_NE(p, std::string::npos);
	y.erase(p, y.find('\n', p) - p + 1);
	try{
		gridFromYaml(y);
		FAIL() << "expected an exception";
	}catch(const std::runtime_error& e){
		EXPECT_NE(std::string(e.what()).find("resolution"), std::string::npos) << e.what();
	}
	EXPECT_THROW(gridFromYaml("grid:\n  team: blue\n"), std::runtime_error);
}

TEST(GridYaml, PgmExportWritesImageAndMapYaml){
	Fixture f;
	const Grid g = f.g(Team::Blue, Tier::L2);
	const std::string pgm = ::testing::TempDir() + "br_grid_l2.pgm";
	saveGridPgm(g, pgm);
	std::ifstream in(pgm, std::ios::binary);
	std::string magic;
	int w = 0, h = 0, mx = 0;
	in >> magic >> w >> h >> mx;
	EXPECT_EQ(magic, "P5");
	EXPECT_EQ(w, 12);
	EXPECT_EQ(h, 12);
	std::ifstream yaml(::testing::TempDir() + "br_grid_l2.yaml");
	std::stringstream ss;
	ss << yaml.rdbuf();
	EXPECT_NE(ss.str().find("resolution: 0.25"), std::string::npos);
	EXPECT_NE(ss.str().find("origin: [-1.5, -1.5, 0.0]"), std::string::npos);
}
