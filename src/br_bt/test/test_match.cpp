// BR BT short match tests against the mock backend
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cstdlib>
#include <iostream>

#include "rig.hpp"

using namespace brtest;

namespace {
void dump(const Rig& rig){
	if(!std::getenv("BR_BT_VERBOSE")) return;
	for(const auto& h : rig.ctx->history) std::cout << "  t=" << h.t << " " << br::describe(h.action) << "  [" << h.why << "]\n";
	for(const auto& e : rig.ctx->events) std::cout << "  ev t=" << e.t << " " << e.what << "\n";
}

int placedBlocks(const br::WorldState& w){
	int n = 0;
	for(const auto& s : w.spots) n += s.height;
	return n;
}

void expectModelMatchesTruth(const Rig& rig){
	const br::WorldState& m = rig.ctx->world;
	const br::WorldState& t = rig.mock->truth;
	for(const auto& s : t.spots){
		const br::Spot* ms = br::findSpot(m, s.id);
		ASSERT_NE(ms, nullptr);
		EXPECT_EQ(ms->height, s.height) << s.id;
		for(int i = 0; i < s.height; ++i){
			EXPECT_EQ(ms->layer[size_t(i)].type, s.layer[size_t(i)].type) << s.id << " layer " << i;
		}
	}
	EXPECT_EQ(m.br.n_carry, t.br.n_carry);
	EXPECT_EQ(m.br.tier, t.br.tier);
	EXPECT_EQ(m.mandate_met, t.mandate_met);
}
} // namespace

TEST(Match, ShortMatchBuildsTowersWithoutIllegalActions){
	Rig rig;
	rig.press();
	rig.run(80.0);
	dump(rig);
	EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
	EXPECT_TRUE(rig.ctx->violations.empty()) << rig.ctx->violations.front();
	// The BR entered L1, picked up and placed something.
	EXPECT_EQ(rig.mock->truth.br.tier == br::Tier::Ground, false);
	EXPECT_TRUE(rig.ctx->world.br.entered_L1_once);
	EXPECT_GE(placedBlocks(rig.mock->truth), 2);
	EXPECT_GT(br::scoreFor(rig.mock->truth, br::Team::Blue).total(), 10);
	expectModelMatchesTruth(rig);
	// The planner's world and the truth agree on the score too.
	EXPECT_EQ(br::scoreFor(rig.ctx->world, br::Team::Blue).earth + br::scoreFor(rig.ctx->world, br::Team::Blue).sky,
		br::scoreFor(rig.mock->truth, br::Team::Blue).earth + br::scoreFor(rig.mock->truth, br::Team::Blue).sky);
}

TEST(Match, FullMatchScoresEndsParkedAndNeverIllegal){
	Rig rig;
	rig.press();
	rig.run(181.0);
	dump(rig);
	EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
	EXPECT_TRUE(rig.ctx->violations.empty()) << rig.ctx->violations.front();
	const int score = br::scoreFor(rig.mock->truth, br::Team::Blue).total();
	std::cout << "[ match ] truth score " << score << ", towers blocks " << placedBlocks(rig.mock->truth)
	          << ", mandate " << rig.mock->truth.mandate_met << ", mustika " << int(rig.mock->truth.mustika)
	          << ", tasks " << rig.ctx->history.size() << "\n";
	EXPECT_GT(score, 100);
	expectModelMatchesTruth(rig);
	// Endgame: nothing carried, motors stopped, tree still running (HoldUntilBuzzer).
	EXPECT_EQ(rig.mock->truth.br.n_carry, 0);
	EXPECT_TRUE(rig.ctx->endgame_done);
	EXPECT_EQ(rig.step(), BT::NodeStatus::RUNNING);
	EXPECT_EQ(rig.mock->motionStatus() == br_bt::OpStatus::Running, false);
}

TEST(Match, RedTeamMirrorsAndStillLegal){
	Rig rig("lookahead", br::Team::Red);
	rig.mock->start.team = br::Team::Red;
	rig.press();
	rig.run(70.0);
	EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
	EXPECT_TRUE(rig.ctx->violations.empty());
	EXPECT_GE(placedBlocks(rig.mock->truth), 1);
}

TEST(Match, GreedyStrategyIsLegalToo){
	Rig rig("greedy");
	rig.press();
	rig.run(90.0);
	EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
	EXPECT_TRUE(rig.ctx->violations.empty());
	EXPECT_GE(placedBlocks(rig.mock->truth), 1);
}

TEST(Match, WithoutPerceptionTheBtAssumesDeliveriesAndStaysLegal){
	Rig rig;
	rig.mock->perception = false;
	rig.press();
	rig.run(90.0);
	EXPECT_TRUE(rig.ctx->violations.empty());
	// Mech goals may fail when a block is not there yet, but never illegally
	for(const auto& v : rig.mock->violations) EXPECT_EQ(v.find("illegal"), std::string::npos) << v;
}

TEST(Match, InjectedMechanismFailureIsRecoveredAndModelFollowsSensors){
	Rig rig;
	rig.press();
	rig.run(25.0);
	// Make the next mechanism goal fail, the model must follow the gripper sensors
	rig.mock->fail_next_mech = true;
	rig.run(60.0);
	dump(rig);
	EXPECT_TRUE(rig.mock->violations.empty()) << rig.mock->violations.front();
	bool saw_failure = false;
	for(const auto& e : rig.ctx->events)
		if(e.what.find("mechanism reported failure") != std::string::npos) saw_failure = true;
	EXPECT_TRUE(saw_failure);
	expectModelMatchesTruth(rig);
	EXPECT_GE(placedBlocks(rig.mock->truth), 1);
}
