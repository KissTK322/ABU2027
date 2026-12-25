// BR BT tier state tests: events change the tier, z only sets a flag (D5.4)
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include "rig.hpp"

using namespace brtest;
using br::Tier;

namespace {

BT::Tree treeOf(Rig& rig, const std::string& body){
	return rig.factory.createTreeFromText(
		std::string(R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">)") + body + "</BehaviorTree></root>");
}

// Tick the tree and advance the mock until it is not RUNNING (at most max_s)
BT::NodeStatus finish(Rig& rig, BT::Tree& t, double max_s = 60.0){
	BT::NodeStatus st = BT::NodeStatus::RUNNING;
	for(int i = 0; i < int(max_s / 0.05) && st == BT::NodeStatus::RUNNING; ++i){
		rig.mock->advance(0.05);
		st = t.tickOnce();
	}
	return st;
}

void place(Rig& rig, Tier tier, const br::Pose2& pose){
	for(br::WorldState* w : {&rig.ctx->world, &rig.mock->truth}){
		w->br.tier = tier;
		w->br.pose = pose;
		w->br.entered_L1_once = tier != Tier::Ground;
	}
	rig.ctx->active_tier = tier;
	rig.mock->setPose(pose);
}

// Climb station pose of the first mech connector with this action on a tier
br::Pose2 stationOf(Rig& rig, Tier tier, const std::string& action){
	for(const auto& c : rig.ctx->router.grid(tier).connectors())
		if(c.kind == "mech" && c.action == action && c.from_cell.i >= 0) return c.from_pose;
	ADD_FAILURE() << "no station " << action;
	return {};
}

bool logHas(const Rig& rig, const std::string& part){
	for(const auto& e : rig.ctx->events)
		if(e.what.find(part) != std::string::npos) return true;
	return false;
}

br_bt::BrParams zMode(){
	br_bt::BrParams p;
	p.tier_from_z = true;
	return p;
}
} // namespace

TEST(TierEvents, RampUpDriveSetsL1AndItsGrid){
	Rig rig;
	place(rig, Tier::Ground, rig.ctx->spec.poi("start_B").pose);
	BT::Tree t = treeOf(rig, R"(<NavigateToPoi poi="transfer"/>)");
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::Ground);
	ASSERT_EQ(finish(rig, t), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_EQ(rig.ctx->active_tier, Tier::L1) << "the grid follows the tier state";
	ASSERT_FALSE(rig.mock->activated.empty());
	EXPECT_EQ(rig.mock->activated.back(), Tier::L1);
	EXPECT_TRUE(rig.ctx->world.br.entered_L1_once);
}

// The drive to L1 can stop on the ramp or a few cm before the goal. The ground grid has
// no cell there, the robot stood for the rest of the match
TEST(TierEvents, StoppedOnTheRampOrJustBeforeTheGoalStillGetsToL1){
	for(const br::Pose2& at : {br::Pose2{3.50, 0.40, -1.57}, br::Pose2{3.49, -0.90, -1.57}, br::Pose2{3.19, -1.34, -0.44}}){
		Rig rig;
		place(rig, Tier::Ground, rig.ctx->spec.poi("start_B").pose);
		BT::Tree t = treeOf(rig, R"(<NavigateToPoi poi="transfer"/>)");
		rig.mock->advance(0.05);
		ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
		const br::Pose2 goal = rig.mock->last_path.back();
		rig.mock->failMotionAt(at);
		ASSERT_EQ(finish(rig, t), BT::NodeStatus::SUCCESS) << at.x << " " << at.y;
		EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
		const auto& p = rig.mock->last_path;
		ASSERT_GE(p.size(), 2u);
		for(const auto& q : p) EXPECT_LT(q.y, at.y + 0.1) << "never back down the ramp";
		EXPECT_NEAR(p.back().x, goal.x, 1e-6);
		EXPECT_NEAR(p.back().y, goal.y, 1e-6);
		EXPECT_TRUE(rig.mock->violations.empty());
	}
}

// The same after the node was stopped (freeze) or failed more than nav_replans times
TEST(TierEvents, NewStartOnTheRampDrivesTheRestOfThePath){
	Rig rig;
	place(rig, Tier::Ground, rig.ctx->spec.poi("start_B").pose);
	BT::Tree t = treeOf(rig, R"(<NavigateToPoi poi="transfer"/>)");
	rig.mock->advance(0.05);
	ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
	t.haltTree();
	rig.mock->setPose({3.50, 0.40, -1.57});
	ASSERT_EQ(finish(rig, t), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
}

// Moved away by hand: no old path, the drive fails as before
TEST(TierEvents, OldPathIsNotUsedFarFromIt){
	Rig rig;
	place(rig, Tier::Ground, rig.ctx->spec.poi("start_B").pose);
	BT::Tree t = treeOf(rig, R"(<NavigateToPoi poi="transfer"/>)");
	rig.mock->advance(0.05);
	ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
	const int n = rig.mock->n_start_path;
	rig.mock->failMotionAt({0.0, 2.0, 0.0}); // on L1, far from the path
	EXPECT_EQ(finish(rig, t), BT::NodeStatus::FAILURE);
	EXPECT_EQ(rig.mock->n_start_path, n);
}

TEST(TierEvents, DriveOnTheSameTierKeepsTheTier){
	Rig rig;
	place(rig, Tier::L1, rig.ctx->spec.poi("transfer").pose);
	BT::Tree t = treeOf(rig, R"(<NavigateToPoi poi="L1_own_S"/>)");
	ASSERT_EQ(finish(rig, t), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_TRUE(rig.mock->activated.empty());
}

TEST(TierEvents, RampDownDriveSetsGround){
	Rig rig;
	place(rig, Tier::L1, rig.ctx->spec.poi("transfer").pose);
	BT::Tree t = treeOf(rig, R"(<NavigateToPoi poi="start_B"/>)");
	ASSERT_EQ(finish(rig, t), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::Ground);
	EXPECT_EQ(rig.ctx->active_tier, Tier::Ground);
	ASSERT_FALSE(rig.mock->activated.empty());
	EXPECT_EQ(rig.mock->activated.back(), Tier::Ground);
}

TEST(TierEvents, ClimbUpAndDownSetTheTier){
	Rig rig;
	place(rig, Tier::L1, stationOf(rig, Tier::L1, "climb_up"));
	BT::Tree up = treeOf(rig, R"(<Sequence><MechAction op="CLIMB_UP"/><ConfirmTier tier="auto" timeout_s="2"/>
		<ActivateTierGrid tier="auto"/></Sequence>)");
	ASSERT_EQ(finish(rig, up), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L2);
	EXPECT_EQ(rig.ctx->active_tier, Tier::L2);
	EXPECT_EQ(rig.mock->activated.back(), Tier::L2);

	place(rig, Tier::L2, stationOf(rig, Tier::L2, "climb_down"));
	BT::Tree down = treeOf(rig, R"(<Sequence><MechAction op="CLIMB_DOWN"/><ConfirmTier tier="auto" timeout_s="2"/></Sequence>)");
	ASSERT_EQ(finish(rig, down), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_EQ(rig.ctx->active_tier, Tier::L1);
	EXPECT_EQ(rig.mock->activated.back(), Tier::L1);
}

TEST(TierEvents, FailedClimbKeepsTheTier){
	Rig rig;
	place(rig, Tier::L1, stationOf(rig, Tier::L1, "climb_up"));
	rig.mock->fail_next_mech = true;
	BT::Tree t = treeOf(rig, R"(<MechAction op="CLIMB_UP"/>)");
	EXPECT_EQ(finish(rig, t), BT::NodeStatus::FAILURE);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_TRUE(rig.mock->activated.empty());
}

TEST(TierEvents, ConfirmTierAcceptsTheEventResultWhenZDisagrees){
	Rig rig;
	place(rig, Tier::L2, {0.8, 0.8, 0});
	rig.mock->truth.br.tier = Tier::L1; // z reads 0.6 but the state is L2
	BT::Tree t = treeOf(rig, R"(<ConfirmTier tier="L2" timeout_s="2"/>)");
	EXPECT_EQ(finish(rig, t, 5.0), BT::NodeStatus::SUCCESS) << "z may only warn";
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L2);
	EXPECT_TRUE(logHas(rig, "WARN: ConfirmTier"));
	// The state is another tier than asked: that is not a z problem, the node fails
	BT::Tree t2 = treeOf(rig, R"(<ConfirmTier tier="ground" timeout_s="2"/>)");
	EXPECT_EQ(finish(rig, t2, 5.0), BT::NodeStatus::FAILURE);
}

TEST(TierEvents, ActivateTierGridFollowsTheStateNotThePort){
	Rig rig;
	place(rig, Tier::L1, rig.ctx->spec.poi("transfer").pose);
	rig.ctx->active_tier = Tier::Ground; // the grid of the state is not active yet
	BT::Tree t = treeOf(rig, R"(<ActivateTierGrid tier="L2"/>)");
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_EQ(rig.ctx->active_tier, Tier::L1);
	ASSERT_FALSE(rig.mock->activated.empty());
	EXPECT_EQ(rig.mock->activated.back(), Tier::L1);
	EXPECT_TRUE(logHas(rig, "ignored"));
}

TEST(TierEvents, StartAndRetryPressSetTheZoneTier){
	Rig rig;
	rig.press(1);
	rig.run(1.0);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::Ground);
	ASSERT_FALSE(rig.mock->activated.empty());
	EXPECT_EQ(rig.mock->activated.front(), Tier::Ground) << "the start zone grid is active from the first press";

	rig.mock->setPose(rig.ctx->spec.poi("L1_retry").pose);
	rig.press(2, true);
	rig.run(1.0);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_EQ(rig.ctx->active_tier, Tier::L1);
	EXPECT_EQ(rig.mock->activated.back(), Tier::L1);

	rig.mock->setPose(rig.ctx->spec.poi("start_A").pose);
	rig.press(0, true);
	rig.run(1.0);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::Ground);
	EXPECT_EQ(rig.ctx->active_tier, Tier::Ground);
}

TEST(TierEvents, OperatorForcesTheTier){
	Rig rig;
	rig.ctx->setTier(*rig.mock, Tier::L2, "operator");
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L2);
	EXPECT_EQ(rig.ctx->active_tier, Tier::L2);
	EXPECT_EQ(rig.mock->activated.back(), Tier::L2);
}

// z error of +-0.4 m on L1 (over the 0.3 m margin): the tier never changes, no stall
TEST(TierEvents, ZNoiseOnL1NeverChangesTheTierOrStallsTheTree){
	Rig noisy, clean;
	noisy.mock->z_noise = 0.4;
	std::vector<Tier> seq_noisy, seq_clean;
	auto track = [](Rig& r, std::vector<Tier>& seq){
		if(seq.empty() || seq.back() != r.ctx->world.br.tier) seq.push_back(r.ctx->world.br.tier);
		EXPECT_EQ(r.ctx->world.br.tier, r.mock->truth.br.tier) << "state and truth differ at t=" << r.ctx->world.t;
	};
	noisy.press();
	clean.press();
	for(int i = 0; i < int(150.0 / 0.05); ++i){
		noisy.step();
		clean.step();
		track(noisy, seq_noisy);
		track(clean, seq_clean);
	}
	EXPECT_EQ(seq_noisy, seq_clean) << "noise changed the tier sequence";
	ASSERT_GE(seq_noisy.size(), 2u);
	EXPECT_EQ(seq_noisy[1], Tier::L1);
	EXPECT_FALSE(logHas(noisy, "FAIL"));
	EXPECT_TRUE(noisy.ctx->violations.empty());
	EXPECT_TRUE(noisy.mock->violations.empty());
	// Same decisions as without noise (times may differ a little)
	ASSERT_GE(noisy.ctx->history.size(), 5u);
	const size_t n = std::min(noisy.ctx->history.size(), clean.ctx->history.size());
	for(size_t i = 0; i < n; ++i) EXPECT_EQ(br::describe(noisy.ctx->history[i].action), br::describe(clean.ctx->history[i].action));
	EXPECT_GE(noisy.ctx->world.tr_delivered, 1);
	EXPECT_FALSE(noisy.ctx->localization_suspect) << "noise alone does not hold the flag";
}

TEST(TierEvents, LongRealDisagreementRaisesTheSuspectFlagOnly){
	Rig rig;
	rig.press();
	rig.run(40.0);
	ASSERT_EQ(rig.ctx->world.br.tier, Tier::L1);
	ASSERT_FALSE(rig.ctx->localization_suspect);

	// A short disagreement (2 s) is no alarm
	rig.mock->z_offset = -0.6;
	rig.run(2.0);
	EXPECT_FALSE(rig.ctx->localization_suspect);
	rig.mock->z_offset = 0.0;
	rig.run(1.0);
	EXPECT_FALSE(rig.ctx->localization_suspect);

	// A long one is: flag set, tier and tree untouched
	const size_t decisions = rig.ctx->history.size();
	rig.mock->z_offset = -0.6;
	rig.run(4.0);
	EXPECT_TRUE(rig.ctx->localization_suspect);
	EXPECT_TRUE(logHas(rig, "localization_suspect"));
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	rig.run(20.0);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_GT(rig.ctx->history.size(), decisions) << "the tree stalled";
	EXPECT_FALSE(logHas(rig, "FAIL: ConfirmTier"));

	// z is right again: the flag clears
	rig.mock->z_offset = 0.0;
	rig.run(1.0);
	EXPECT_FALSE(rig.ctx->localization_suspect);
}

// On the way up the ramp z is between the two floors, this is no alarm
TEST(TierEvents, RampHeightIsNotSuspect){
	Rig rig;
	rig.mock->motion_extra_s = 20.0; // a slow drive
	rig.press();
	rig.run(3.0);
	ASSERT_EQ(rig.ctx->world.br.tier, Tier::Ground);
	ASSERT_EQ(rig.ctx->leg_tier, Tier::L1);
	rig.mock->z_offset = 0.5;
	rig.run(5.0);
	ASSERT_EQ(rig.ctx->world.br.tier, Tier::Ground);
	EXPECT_FALSE(rig.ctx->localization_suspect);
	// Under the ground or over L1 is still wrong
	rig.mock->z_offset = -0.5;
	rig.run(4.0);
	EXPECT_TRUE(rig.ctx->localization_suspect);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::Ground);
}

TEST(TierZMode, ConfirmTierFailsWhenZDisagrees){
	Rig rig("lookahead", br::Team::Blue, zMode());
	place(rig, Tier::L2, {0.8, 0.8, 0});
	rig.mock->truth.br.tier = Tier::L1;
	BT::Tree t = treeOf(rig, R"(<ConfirmTier tier="L2" timeout_s="1"/>)");
	EXPECT_EQ(finish(rig, t, 5.0), BT::NodeStatus::FAILURE);
	EXPECT_TRUE(logHas(rig, "FAIL: ConfirmTier"));
}

TEST(TierZMode, OnlyActivateTierGridChangesTheTier){
	Rig rig("lookahead", br::Team::Blue, zMode());
	place(rig, Tier::Ground, rig.ctx->spec.poi("start_B").pose);
	BT::Tree nav = treeOf(rig, R"(<NavigateToPoi poi="transfer"/>)");
	ASSERT_EQ(finish(rig, nav), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::Ground) << "a drive is no event in z mode";
	EXPECT_TRUE(rig.mock->activated.empty());
	BT::Tree t = treeOf(rig, R"(<Sequence><ConfirmTier tier="L1" timeout_s="1"/><ActivateTierGrid tier="L1"/></Sequence>)");
	EXPECT_EQ(finish(rig, t, 5.0), BT::NodeStatus::SUCCESS);
	EXPECT_EQ(rig.ctx->world.br.tier, Tier::L1);
	EXPECT_EQ(rig.mock->activated.back(), Tier::L1);
}

TEST(TierZMode, NoSuspectFlagAndLocalizationOkJudgesZ){
	Rig rig("lookahead", br::Team::Blue, zMode());
	rig.press();
	rig.run(1.0);
	rig.mock->z_offset = -0.6;
	rig.run(5.0);
	EXPECT_FALSE(rig.ctx->localization_suspect);
	BT::Tree t = treeOf(rig, R"(<LocalizationOk/>)");
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::FAILURE);
	rig.mock->z_offset = 0.0;
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST(TierEvents, LocalizationOkNeverFailsOnZ){
	Rig rig;
	rig.press();
	rig.run(1.0);
	rig.mock->z_offset = -0.6;
	BT::Tree t = treeOf(rig, R"(<LocalizationOk/>)");
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::SUCCESS);
}
