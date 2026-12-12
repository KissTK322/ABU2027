// BR BT max_tier tests: L1 never climbs or runs the Mustika, L2 still does
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include "rig.hpp"

using namespace brtest;

namespace {
bool used(const Rig& rig, br::ActionType t){
	for(const auto& h : rig.ctx->history)
		if(h.action.type == t) return true;
	return false;
}

bool placedOnL2(const br::WorldState& w){
	for(const auto& s : w.spots)
		if(s.tier == br::Tier::L2 && s.height > 0) return true;
	return false;
}
} // namespace

TEST(MaxTier, L1MatchNeverClimbsOrRunsMustika){
	for(const char* strat : {"lookahead", "greedy"}){
		Rig rig(strat, br::Team::Blue, {}, "L1");
		ASSERT_EQ(rig.ctx->rules.max_tier, br::Tier::L1);
		rig.press();
		rig.run(181.0);
		EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
		EXPECT_TRUE(rig.ctx->violations.empty()) << rig.ctx->violations.front();
		EXPECT_FALSE(used(rig, br::ActionType::ClimbUp)) << strat;
		EXPECT_FALSE(used(rig, br::ActionType::GetMustika)) << strat;
		EXPECT_FALSE(used(rig, br::ActionType::Enshrine)) << strat;
		EXPECT_NE(rig.mock->truth.br.tier, br::Tier::L2);
		EXPECT_NE(rig.ctx->active_tier, br::Tier::L2);
		EXPECT_FALSE(placedOnL2(rig.mock->truth));
		EXPECT_NE(rig.mock->truth.mustika, br::MustikaState::Enshrined);
		EXPECT_FALSE(rig.mock->truth.br.mustika);
		EXPECT_GT(br::scoreFor(rig.mock->truth, br::Team::Blue).total(), 50);
	}
}

TEST(MaxTier, L2MatchStillClimbsAndRunsMustika){
	Rig rig("lookahead", br::Team::Blue, {}, "L2");
	ASSERT_EQ(rig.ctx->rules.max_tier, br::Tier::L2);
	rig.press();
	rig.run(181.0);
	EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
	EXPECT_TRUE(used(rig, br::ActionType::ClimbUp));
	EXPECT_TRUE(used(rig, br::ActionType::GetMustika));
	EXPECT_NE(rig.mock->truth.mustika, br::MustikaState::OnPillar); // fetched or enshrined
}

TEST(MaxTier, DefaultFromPlannerYamlIsL1){
	auto ctx = br_bt::BrContext::fromConfigDir(BR_CORE_CONFIG_DIR, br::Team::Blue);
	EXPECT_EQ(ctx->rules.max_tier, br::Tier::L1);
	EXPECT_EQ(ctx->planner.params().max_tier, br::Tier::L1);
	EXPECT_EQ(br_bt::BrContext::fromConfigDir(BR_CORE_CONFIG_DIR, br::Team::Blue, {}, "", "L2")->rules.max_tier, br::Tier::L2);
	EXPECT_THROW(br_bt::BrContext::fromConfigDir(BR_CORE_CONFIG_DIR, br::Team::Blue, {}, "", "L3"), std::runtime_error);
}

TEST(MaxTier, L1RefusesL2TierAndMechOps){
	Rig rig("lookahead", br::Team::Blue, {}, "L1");
	rig.press();
	rig.run(2.0);
	rig.ctx->setTier(*rig.mock, br::Tier::L2, "test");
	EXPECT_NE(rig.ctx->world.br.tier, br::Tier::L2);
	EXPECT_NE(rig.ctx->active_tier, br::Tier::L2);
	// the legality check behind the MechAction node
	br::Action a;
	a.type = br::ActionType::ClimbUp;
	EXPECT_FALSE(br::checkLegal(rig.ctx->world, a, rig.ctx->rules).ok);
	a.type = br::ActionType::GetMustika;
	EXPECT_FALSE(br::checkLegal(rig.ctx->world, a, rig.ctx->rules).ok);
}
