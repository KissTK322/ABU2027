// BR core footprint tests: biggest robot_radius that still reaches L1 and L2 (S1
// placeholder)
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include <yaml-cpp/yaml.h>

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

// Routes from start_A and start_B to every accessible POI (all approach poses).
// Returns the ids that fail, empty = all ok.
std::string failures(double radius, double margin, Team team){
	GridParams gp = GridParams::load(kParams);
	gp.robot_radius = radius;
	gp.safety_margin = margin;
	const FieldSpec spec = FieldSpec::load(kField, team);
	const TimeModel tm = TimeModel::load(kTime);
	const MultiTierRouter router = MultiTierRouter::make(spec, gp, tm);
	std::string bad;
	for(const char* start : {"start_A", "start_B"})
		for(const PoiSpec& p : spec.allPois()){
			if(!p.accessible) continue;
			const int n = p.approach.empty() ? 1 : static_cast<int>(p.approach.size());
			for(int k = 0; k < n; ++k){
				const Route r = router.route(Tier::Ground, spec.poi(start).pose, p.id, p.approach.empty() ? -1 : k);
				if(!r.ok && bad.find(p.id + " ") == std::string::npos) bad += p.id + " ";
			}
		}
	return bad;
}

bool allReachable(double radius, double margin){
	return failures(radius, margin, Team::Blue).empty() && failures(radius, margin, Team::Red).empty();
}
} // namespace


// Placeholder footprint (S1): the default must reach L1 and L2 on both teams.
TEST(Footprint, DefaultReachesL1AndL2){
	const GridParams gp = GridParams::load(kParams);
	for(const Team t : {Team::Blue, Team::Red}) EXPECT_EQ(failures(gp.robot_radius, gp.safety_margin, t), "") << static_cast<int>(t);
}

// radius 0.41 fails (known): L2 climb stations are lost (clearance 0.46 >
// station_offset 0.45)
TEST(Footprint, RadiusOver040IsTheDocumentedFailure){
	const GridParams gp = GridParams::load(kParams);
	const std::string bad = failures(0.41, gp.safety_margin, Team::Blue);
	EXPECT_NE(bad.find("L2_NE"), std::string::npos) << bad;
	EXPECT_NE(bad.find("central_pillar"), std::string::npos) << bad;
}

// sweep limits (margin 0.05): L2 fails above radius 0.40 (clearance > station_offset
// 0.45), L1 above 0.42
TEST(Footprint, SweepLimitsDidNotMove){
	EXPECT_TRUE(allReachable(0.40, 0.05));
	EXPECT_TRUE(allReachable(0.40, 0.00));
	const std::string l2 = failures(0.42, 0.05, Team::Blue);
	EXPECT_NE(l2.find("L2_NE"), std::string::npos);
	EXPECT_EQ(l2.find("transfer"), std::string::npos) << l2;
	EXPECT_NE(failures(0.43, 0.05, Team::Blue).find("transfer"), std::string::npos);
}

// Single source of the placeholder: footprint_width is the square W = 2 * robot_radius
TEST(Footprint, WidthIsTwiceTheRadius){
	const YAML::Node n = YAML::LoadFile(kParams)["grid_params"];
	EXPECT_NEAR(n["footprint_width"].as<double>(), 2.0 * n["robot_radius"].as<double>(), 1e-9);
}
