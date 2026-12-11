// Tier detection and the OccupancyGrid conversion (docs/design.md D5.4, D3.5)
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"
#include "tier_grid_manager.hpp"

using br_autonomy::TierDetector;

TEST(TierDetector, ClassifiesWithHysteresis){
	using br::Tier;
	EXPECT_EQ(TierDetector::classify(0.0, Tier::Ground, 0.05), Tier::Ground);
	EXPECT_EQ(TierDetector::classify(0.32, Tier::Ground, 0.05), Tier::Ground); // inside the hysteresis band
	EXPECT_EQ(TierDetector::classify(0.36, Tier::Ground, 0.05), Tier::L1);
	EXPECT_EQ(TierDetector::classify(0.28, Tier::L1, 0.05), Tier::L1);
	EXPECT_EQ(TierDetector::classify(0.24, Tier::L1, 0.05), Tier::Ground);
	EXPECT_EQ(TierDetector::classify(0.78, Tier::L1, 0.05), Tier::L1);
	EXPECT_EQ(TierDetector::classify(0.81, Tier::L1, 0.05), Tier::L2);
	EXPECT_EQ(TierDetector::classify(0.72, Tier::L2, 0.05), Tier::L2);
	EXPECT_EQ(TierDetector::classify(0.60, Tier::L2, 0.05), Tier::L1);
}

TEST(TierDetector, DebouncesAndSubtractsBaseLinkHeight){
	TierDetector d(0.3);
	EXPECT_EQ(d.update(0.3, 0.0), br::Tier::Ground);
	EXPECT_EQ(d.update(0.9, 1.0), br::Tier::Ground); // candidate L1 starts
	EXPECT_EQ(d.update(0.9, 1.3), br::Tier::Ground); // not yet 0.5 s
	EXPECT_EQ(d.update(0.9, 1.6), br::Tier::L1);
	EXPECT_EQ(d.update(0.3, 2.0), br::Tier::L1);     // blip back is debounced as well
	EXPECT_EQ(d.update(0.9, 2.1), br::Tier::L1);
}

TEST(TierGrid, OccupancyGridMatchesGrid){
	const std::string dir = BR_CORE_CONFIG_DIR;
	const auto spec = br::FieldSpec::load(dir + "/field_2027.yaml", br::Team::Blue);
	const auto gp = br::GridParams::load(dir + "/grid_params.yaml");
	const br::Grid g = br::Grid::build(spec, gp, br::Tier::L1);
	const auto m = br_autonomy::toOccupancyGrid(g, "map", rclcpp::Time(0, 0));
	EXPECT_EQ(m.header.frame_id, "map");
	EXPECT_EQ(int(m.info.width), g.nx());
	EXPECT_EQ(int(m.info.height), g.ny());
	EXPECT_NEAR(m.info.resolution, g.resolution(), 1e-6);
	EXPECT_NEAR(m.info.origin.position.x, g.origin().x, 1e-9);
	size_t free_cells = 0;
	for(auto v : m.data) free_cells += v == 0;
	EXPECT_EQ(free_cells, g.countTraversable());
	const auto c = g.centre(3, 4);
	EXPECT_EQ(m.data[size_t(g.cellId(3, 4))], g.traversable(3, 4) ? 0 : 100);
	EXPECT_NEAR(c.x, m.info.origin.position.x + 3.5 * m.info.resolution, 1e-6);
}
