// BR sim player tests, the opponent that plays by itself
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cmath>

#include "sim_player.hpp"

using namespace brsim;

namespace {
ResourceSpec redSpec(double noise){
	ResourceSpec rs;
	rs.field_path = defaultConfigPath("field_2027.yaml");
	rs.grid_path = defaultConfigPath("grid_params.yaml");
	rs.time_path = defaultConfigPath("time_model.yaml");
	rs.planner_path = defaultConfigPath("planner.yaml");
	rs.scenario.team = br::Team::Red;
	rs.scenario.noise.scale = noise;
	rs.tm = br::TimeModel::load(rs.time_path);
	rs.planner = br::loadPlannerParams(rs.planner_path);
	return rs;
}

br::Spot tower(const SimPlayer& p, const std::string& id, int height, br::Team team){
	br::Spot s = *br::findSpot(p.world(), id);
	for(int k = s.height; k < height; ++k) br::pushLayer(s, k < 2 ? br::BlockType::Earth : br::BlockType::Sky, team);
	return s;
}
} // namespace

TEST(SimPlayer, PlaysAMatchOnTheRedSideAndMovesSmoothly){
	const SimResources res(redSpec(0.0));
	SimPlayer p(res, 1);
	br::Pose2 last = p.pose();
	EXPECT_LT(last.x, 0.0);
	bool on_l1 = false;
	for(double t = 0.02; t < 180.0; t += 0.02){
		p.tick(t);
		const br::Pose2 q = p.pose();
		// at most 2.5 m/s and 1.1 rad/s, no jumps
		ASSERT_LT(std::hypot(q.x - last.x, q.y - last.y), 0.05) << "t " << t << " " << p.task();
		ASSERT_LT(std::fabs(br::wrapAngle(q.yaw - last.yaw)), 0.0221) << "t " << t;
		ASSERT_LT(q.x, 0.0) << "it stays on its half, t " << t;
		on_l1 = on_l1 || p.world().br.tier == br::Tier::L1;
		last = q;
	}
	EXPECT_TRUE(on_l1);
	EXPECT_GE(p.score(), 200);
	EXPECT_EQ(br::findSpot(p.world(), "L1_opp_S")->height, 0) << "never on the spots of the other team";
	int n = 0;
	for(const PlayerEvent& e : p.takeEvents()) n += e.text.find("Place") == 0;
	EXPECT_GE(n, 6);
	EXPECT_TRUE(p.takeEvents().empty());
}

TEST(SimPlayer, SameSeedSameMatch){
	const SimResources res(redSpec(1.0));
	SimPlayer a(res, 5), b(res, 5);
	for(double t = 0.02; t < 180.0; t += 0.02) a.tick(t);
	for(double t = 0.02; t < 180.0; t += 0.02) b.tick(t);
	EXPECT_EQ(a.score(), b.score());
	EXPECT_NEAR(a.pose().x, b.pose().x, 1e-9);
}

TEST(SimPlayer, TakesOverTheTowersOfTheOtherTeam){
	const SimResources res(redSpec(0.0));
	SimPlayer p(res, 1);
	p.tick(1.0);
	EXPECT_TRUE(p.setSpot(tower(p, "L1_sh_S", 3, br::Team::Blue)));
	EXPECT_FALSE(p.setSpot(tower(p, "L1_sh_S", 3, br::Team::Blue))) << "no change";
	for(double t = 1.0; t < 180.0; t += 0.05) p.tick(t);
	const br::Spot* s = br::findSpot(p.world(), "L1_sh_S");
	EXPECT_EQ(s->height, 3);
	EXPECT_EQ(s->layer[2].team, br::Team::Blue);
	EXPECT_GT(p.score(), 100) << "it builds on the other spots";
}

TEST(SimPlayer, StaysAwayFromTheSpotWhereTheOtherRobotWorks){
	const SimResources res(redSpec(0.0));
	SimPlayer p(res, 1);
	p.setRivalSpot("L1_sh_S");
	for(double t = 0.02; t < 180.0; t += 0.02) p.tick(t);
	EXPECT_EQ(br::findSpot(p.world(), "L1_sh_S")->height, 0);
	EXPECT_GT(p.score(), 100);
}
