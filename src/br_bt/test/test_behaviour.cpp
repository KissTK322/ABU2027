// BR BT behaviour tests: freeze/resume, endgame, retry, halting, illegal actions
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include "rig.hpp"

using namespace brtest;
using br_bt::OpStatus;

namespace {

// Run until pred is true (at most max_s seconds), returns if it was
template <class Pred>
bool runUntil(Rig& rig, double max_s, Pred pred){
	for(int i = 0; i < int(max_s / 0.05); ++i){
		if(pred()) return true;
		rig.step();
	}
	return pred();
}

// Keep the robot frozen while start and init finish, then a test can change the
// world (ctx and truth) and the clock before the first task is chosen
void startFrozen(Rig& rig, int zone = 1){
	rig.mock->frozen_flag = true;
	rig.press(zone);
	rig.run(0.5);
}

void setScenario(Rig& rig, br::Tier tier, const br::Pose2& pose, const std::string& spot, std::initializer_list<br::BlockType> layers,
		std::initializer_list<br::BlockType> carry){
	for(br::WorldState* w : {&rig.ctx->world, &rig.mock->truth}){
		w->br.tier = tier;
		w->br.pose = pose;
		w->br.entered_L1_once = tier != br::Tier::Ground;
		if(!spot.empty()){
			br::Spot* s = br::findSpot(*w, spot);
			for(auto b : layers) br::pushLayer(*s, b, br::Team::Blue);
		}
		w->br.carry = {br::BlockType::None, br::BlockType::None};
		w->br.n_carry = 0;
		for(auto b : carry) br::addCarry(w->br, b);
	}
	rig.mock->setPose(pose);
}
} // namespace

TEST(Freeze, StopsRunningNavigationWithinOneTickAndReplansOnResume){
	Rig rig;
	rig.press();
	ASSERT_TRUE(runUntil(rig, 5.0, [&] { return rig.mock->motionStatus() == OpStatus::Running; }));
	const int stops = rig.mock->n_stop_motion;
	const int paths = rig.mock->n_start_path;
	const size_t tasks = rig.ctx->history.size();

	rig.mock->frozen_flag = true;
	EXPECT_EQ(rig.step(), BT::NodeStatus::RUNNING); // one tick
	EXPECT_EQ(rig.mock->n_stop_motion, stops + 1) << "NavigateToPoi::onHalted must call stopMotion within one tick";
	EXPECT_NE(rig.mock->motionStatus(), OpStatus::Running);

	rig.run(5.0); // frozen: nothing starts and no new decision
	EXPECT_EQ(rig.mock->n_start_path, paths);
	EXPECT_EQ(rig.mock->n_start_mech, 0);
	EXPECT_EQ(rig.ctx->history.size(), tasks);
	EXPECT_TRUE(rig.mock->violations.empty());

	rig.mock->frozen_flag = false;
	rig.step();
	EXPECT_EQ(rig.ctx->history.size(), tasks + 1) << "SelectNextTask must run again after the unfreeze";
	EXPECT_GT(rig.mock->n_start_path, paths);
	// The match continues normally afterwards.
	rig.run(30.0);
	EXPECT_TRUE(rig.mock->violations.empty());
	EXPECT_TRUE(rig.ctx->world.br.entered_L1_once);
}

TEST(Freeze, CancelsARunningMechanismGoal){
	Rig rig;
	rig.press();
	ASSERT_TRUE(runUntil(rig, 60.0, [&] { return rig.mock->mechStatus() == OpStatus::Running; }));
	const int cancels = rig.mock->n_cancel_mech;
	const size_t tasks = rig.ctx->history.size();
	rig.mock->frozen_flag = true;
	rig.step();
	EXPECT_EQ(rig.mock->n_cancel_mech, cancels + 1);
	rig.run(3.0);
	rig.mock->frozen_flag = false;
	rig.step();
	EXPECT_GT(rig.ctx->history.size(), tasks);
	rig.run(40.0);
	EXPECT_TRUE(rig.mock->violations.empty());
}

TEST(Freeze, TreeSurvivesFreezeBeforeAndAfterTheStart){
	Rig rig;
	rig.mock->frozen_flag = true;
	for(int i = 0; i < 20; ++i) EXPECT_EQ(rig.step(), BT::NodeStatus::RUNNING); // waiting for the start
	EXPECT_EQ(rig.ctx->t0, -1.0);
	rig.press();
	rig.run(1.0);
	EXPECT_GE(rig.ctx->t0, 0.0);
	EXPECT_EQ(rig.mock->n_start_path, 0); // frozen: no motion
	rig.mock->frozen_flag = false;
	rig.run(1.0);
	EXPECT_GE(rig.mock->n_start_path, 1);
	EXPECT_EQ(rig.mock->n_reinit, 1) << "a freeze must not re-initialise localization";
}

TEST(Endgame, At175ReleasesRetreatsThenHolds){
	Rig rig;
	startFrozen(rig, 2);
	// On L1 at the approach pose of L1_own_S, tower of height 2, carrying the Sky block
	setScenario(rig, br::Tier::L1, {2.55, -2.05, -1.5707963}, "L1_own_S", {br::BlockType::Earth, br::BlockType::Earth},
		{br::BlockType::Sky});
	rig.mock->setTime(175.0);
	rig.mock->frozen_flag = false;
	const size_t tasks = rig.ctx->history.size();
	const size_t log0 = rig.mock->log.size();

	rig.run(15.0);

	EXPECT_EQ(rig.ctx->history.size(), tasks) << "no new task may be chosen in the endgame";
	const auto& log = rig.mock->log;
	ASSERT_GT(log.size(), log0);
	const std::vector<std::string> after(log.begin() + long(log0), log.end());
	// First the release, then the retreat drive, then the motors stop for good
	ASSERT_GE(after.size(), 3u);
	EXPECT_EQ(after[0], "startMech:RELEASE_ALL");
	EXPECT_EQ(after[1], "startPath");
	EXPECT_EQ(after.back(), "stopMotion");
	EXPECT_EQ(std::count(after.begin(), after.end(), "stopMotion"), 1) << "HoldUntilBuzzer stops the motors once";
	EXPECT_EQ(std::count(after.begin(), after.end(), "startMech:PICK"), 0);
	EXPECT_EQ(rig.mock->truth.br.n_carry, 0);
	EXPECT_EQ(rig.ctx->world.br.n_carry, 0);
	EXPECT_TRUE(rig.ctx->endgame_done);
	EXPECT_DOUBLE_EQ(rig.ctx->world.t, rig.ctx->world.t_end);
	// Retreated at least 0.35 m away from the tower
	const br::Pose2 p = rig.mock->pose();
	EXPECT_GT(std::hypot(p.x - 2.72, p.y + 2.72), std::hypot(2.55 - 2.72, -2.05 + 2.72) + 0.3);
	// Still running (HoldUntilBuzzer) and nothing more happens.
	const size_t n = rig.mock->log.size();
	for(int i = 0; i < 100; ++i) EXPECT_EQ(rig.step(), BT::NodeStatus::RUNNING);
	EXPECT_EQ(rig.mock->log.size(), n);
	EXPECT_DOUBLE_EQ(rig.ctx->world.t, rig.ctx->world.t_end);
	// Tower untouched.
	EXPECT_EQ(br::findSpot(rig.mock->truth, "L1_own_S")->height, 2);
}

TEST(Endgame, HaltsARunningTaskAndHoldsWhenNothingIsCarried){
	Rig rig;
	rig.press();
	ASSERT_TRUE(runUntil(rig, 5.0, [&] { return rig.mock->motionStatus() == OpStatus::Running; }));
	const int stops = rig.mock->n_stop_motion;
	rig.mock->setTime(rig.mock->now() + 174.0); // match time ~ 174: endgame margin 6 s
	rig.step();
	EXPECT_GT(rig.mock->n_stop_motion, stops) << "the running NavigateToPoi is halted";
	rig.run(5.0);
	EXPECT_TRUE(rig.ctx->endgame_done);
	EXPECT_EQ(rig.mock->log.back(), "stopMotion");
	EXPECT_NE(rig.mock->motionStatus(), OpStatus::Running);
}

TEST(Endgame, DoesNotStartEarly){
	Rig rig;
	rig.press();
	rig.run(0.2);
	rig.mock->setTime(160.0); // before the park window (12 s) and the endgame (174 s)
	rig.run(0.2);
	EXPECT_FALSE(rig.ctx->endgame_done);
	EXPECT_FALSE(rig.mock->logHas("startMech:RELEASE_ALL"));
	EXPECT_GE(rig.ctx->history.size(), 1u); // the work loop ran
}

TEST(Retry, ReinitialisesAtTheRetryZoneKeepsTheWorldAndTheClock){
	Rig rig;
	rig.press();
	rig.run(40.0);
	ASSERT_TRUE(rig.ctx->world.br.entered_L1_once);
	const double t_before = rig.ctx->world.t;
	const double t0 = rig.ctx->t0;
	const auto spots_before = rig.ctx->world.spots;
	EXPECT_EQ(rig.mock->n_reinit, 1);

	// Referee retry: freeze, robot on the L1 retry zone, start pressed with is_retry
	rig.mock->frozen_flag = true;
	rig.run(2.0);
	rig.mock->setPose(rig.ctx->spec.poi("L1_retry").pose);
	rig.press(2, true);
	rig.mock->frozen_flag = false;
	rig.run(1.0);

	EXPECT_EQ(rig.mock->n_reinit, 2);
	EXPECT_GT(rig.ctx->world.t, t_before) << "the match clock keeps running across retries";
	EXPECT_EQ(rig.ctx->t0, t0) << "t0 is set once";
	EXPECT_EQ(rig.ctx->world.br.tier, br::Tier::L1);
	for(size_t i = 0; i < spots_before.size(); ++i) EXPECT_EQ(rig.ctx->world.spots[i].height, spots_before[i].height);
	rig.run(30.0);
	EXPECT_TRUE(rig.mock->violations.empty());
	EXPECT_TRUE(rig.ctx->violations.empty());
	EXPECT_EQ(rig.mock->n_reinit, 2);
}

TEST(Nodes, MechActionRefusesIllegalGoalsAndNeverCallsTheBackend){
	Rig rig;
	setScenario(rig, br::Tier::L1, {2.55, -2.05, 0}, "", {}, {}); // carrying nothing
	const std::string xml = R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">
		<MechAction op="PLACE" spot="L1_own_S"/></BehaviorTree></root>)";
	BT::Tree t = rig.factory.createTreeFromText(xml);
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::FAILURE);
	EXPECT_EQ(rig.mock->n_start_mech, 0);
	ASSERT_EQ(rig.ctx->violations.size(), 1u);
	EXPECT_NE(rig.ctx->violations[0].find("Place"), std::string::npos);

	// Sky on an L2 spot while on L1 is refused too, and so is a third block
	setScenario(rig, br::Tier::L1, {2.55, -2.05, 0}, "L2_NE", {br::BlockType::Earth, br::BlockType::Earth}, {br::BlockType::Sky});
	BT::Tree t2 = rig.factory.createTreeFromText(R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">
		<MechAction op="PLACE" spot="L2_NE"/></BehaviorTree></root>)");
	EXPECT_EQ(t2.tickOnce(), BT::NodeStatus::FAILURE);
	setScenario(rig, br::Tier::L1, {3.1, -1.3, 0}, "", {}, {br::BlockType::Earth, br::BlockType::Earth});
	BT::Tree t3 = rig.factory.createTreeFromText(R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">
		<MechAction op="PICK" n_earth="1"/></BehaviorTree></root>)");
	EXPECT_EQ(t3.tickOnce(), BT::NodeStatus::FAILURE);
	EXPECT_EQ(rig.mock->n_start_mech, 0);
	EXPECT_EQ(rig.ctx->violations.size(), 3u);
}

TEST(Nodes, NavigateToUnknownPoiFailsWithoutMoving){
	Rig rig;
	BT::Tree t = rig.factory.createTreeFromText(R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">
		<NavigateToPoi poi="no_such_place"/></BehaviorTree></root>)");
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::FAILURE);
	EXPECT_EQ(rig.mock->n_start_path, 0);
}

TEST(Nodes, ClimbTierConfirmFailsWhenZDisagreesInZMode){
	br_bt::BrParams zp;
	zp.tier_from_z = true; // old mode, the event mode is in test_tier_events.cpp
	Rig rig("lookahead", br::Team::Blue, zp);
	setScenario(rig, br::Tier::L2, {0.8, 0.8, 0}, "", {}, {});
	rig.mock->truth.br.tier = br::Tier::L1; // z is 0.6 but the tree believes L2 (0.9)
	BT::Tree t = rig.factory.createTreeFromText(R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">
		<ConfirmTier tier="L2" timeout_s="1"/></BehaviorTree></root>)");
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
	rig.mock->setTime(rig.mock->now() + 1.5);
	EXPECT_EQ(t.tickOnce(), BT::NodeStatus::FAILURE);
	rig.mock->truth.br.tier = br::Tier::L2;
	BT::Tree t2 = rig.factory.createTreeFromText(R"(<root BTCPP_format="4" main_tree_to_execute="T"><BehaviorTree ID="T">
		<ConfirmTier tier="L2" timeout_s="1"/></BehaviorTree></root>)");
	EXPECT_EQ(t2.tickOnce(), BT::NodeStatus::SUCCESS);
}
