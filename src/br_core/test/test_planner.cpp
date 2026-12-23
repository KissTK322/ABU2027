// BR core task planner tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>

#include "planner_fixture.hpp"

using namespace br;
using namespace brtest;

namespace {
constexpr BlockType E = BlockType::Earth;
constexpr BlockType S = BlockType::Sky;
} // namespace

// (1) Ground at t = 0 -> EnterL1
TEST(Planner, GroundStartEntersL1){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	const Decision d = p.decide(f.world());
	EXPECT_EQ(d.action.type, ActionType::EnterL1) << d.why;
}

// (2) On L1 carrying E, E with an empty own spot 1.6 m away -> Place on that spot
TEST(Planner, CarryingEarthPlacesOnNearEmptyOwnSpot){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({2.72, -1.12, 0.0}); // 1.6 m north of L1_own_S
	w.t = 40;
	carry(w, {E, E});
	const Decision d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::Place) << d.why;
	EXPECT_EQ(d.action.poi, "L1_own_S") << d.why;
}

// (3) Tower at height 2 on L1_own_S, carrying S -> Place there (finish), not on a new
// spot
TEST(Planner, FinishesTowerWithSky){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({2.72, -1.5, 0.0});
	w.t = 60;
	build(w, "L1_own_S", {E, E});
	carry(w, {S});
	Decision d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::Place) << d.why;
	EXPECT_EQ(d.action.poi, "L1_own_S") << d.why;

	// Carrying Earth + Sky: still finish the tower with the Sky rather than start a new one.
	WorldState w2 = f.onL1({2.72, 0.0, 0.0});
	w2.t = 60;
	build(w2, "L1_own_S", {E, E});
	carry(w2, {E, S});
	d = p.decide(w2);
	EXPECT_EQ(d.action.type, ActionType::Place) << d.why;
	EXPECT_EQ(d.action.poi, "L1_own_S") << d.why;
}

// (4) Mandate met, nothing carried, 70 s left -> GetMustika
TEST(Planner, MandateMetFetchesMustika){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({3.0, -1.3, 0.0});
	w.t = 110;
	w.mandate_met = true;
	w.mustika = MustikaState::AtTransfer;
	const Decision d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::GetMustika) << d.why;
}

// (5) 4 s left while carrying -> Park
TEST(Planner, EndgameParks){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({2.72, -2.0, 0.0});
	w.t = 176;
	carry(w, {E, E});
	const Decision d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::Park) << d.why;
}

// (6) On L2, nothing carried, Mustika done: climb down only if the plan still scores
TEST(Planner, NoClimbWithoutPoints){
	Fixture f;
	WorldState w = f.world();
	w.br.tier = Tier::L2;
	w.br.pose = {0.0, -0.75, 0.0};
	w.mandate_met = true;
	w.mustika = MustikaState::Enshrined;
	w.transfer.earth = 0;
	w.transfer.sky = 0;

	// time left for pick and place
	w.t = 100;
	const Decision early = TaskPlanner(f.params, f.model).decide(w);
	EXPECT_EQ(early.action.type, ActionType::ClimbDown) << early.why;
	EXPECT_GT(early.value, 0.0) << early.why;

	// late the climb fits but wins nothing, so stay
	for(double t = 150; t < 174; t += 0.25){
		w.t = t;
		const Decision d = TaskPlanner(f.params, f.model).decide(w);
		if(d.action.type == ActionType::ClimbDown){
			EXPECT_GT(d.value, 0.0) << "t " << t << ": " << d.why;
		}
	}
}

// (6) every returned action passes checkLegal, over a full simulated match, every
// strategy
TEST(Planner, EveryActionLegalOverRollout){
	for(const char* strat : {"greedy", "lookahead", "script", "script+greedy"}){
		PlannerParams pp = l2Params();
		pp.strategy = strat;
		pp.script = {act(ActionType::EnterL1), act(ActionType::GoPick, "", 2, 0), act(ActionType::Place, "L1_own_S")};
		Fixture f(pp);
		TaskPlanner p(f.params, f.model);
		WorldState w = f.world();
		w.transfer.earth = 4;
		w.transfer.sky = 2;
		int steps = 0, places = 0;
		while(w.t < w.t_end && steps++ < 200){
			const Decision d = p.decide(w);
			const Legality l = checkLegal(w, d.action, f.model.rules());
			ASSERT_TRUE(l.ok) << strat << " t=" << w.t << " " << d.why << " : " << l.reason;
			if(std::getenv("PLAN_TRACE")) std::printf("%s t=%.1f %s\n", strat, w.t, d.why.c_str());
			if(d.action.type == ActionType::Park) break;
			if(d.action.type == ActionType::Place) ++places;
			const double dur = std::max(f.model.expectedDuration(w, d.action), 0.5);
			WorldState nx = f.model.applyAssumedSuccess(w, d.action);
			if(nx.t <= w.t) nx.t = w.t + dur;
			w = nx;
			p.actionFinished(true);
		}
		EXPECT_GT(places, 0) << strat;
		EXPECT_GT(scoreFor(w, Team::Blue).total(), 0) << strat;
	}
}

TEST(Planner, LegalOnAssortedWorlds){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	for(int tier = 0; tier < 3; ++tier)
		for(int carryN = 0; carryN <= 2; ++carryN)
			for(double t : {0.0, 60.0, 120.0, 150.0, 165.0, 172.0, 178.0}){
				WorldState w = f.world();
				w.t = t;
				w.br.tier = Tier(tier);
				w.br.pose = tier == 0 ? Pose2{5.15, -5.15, 0} : tier == 1 ? Pose2{3.0, -1.3, 0} : Pose2{1.0, 0, 0};
				w.transfer.earth = 2;
				w.transfer.sky = 1;
				if(carryN >= 1) addCarry(w.br, E);
				if(carryN >= 2) addCarry(w.br, S);
				build(w, "L1_own_N", {E});
				const Decision d = p.decide(w);
				const Legality l = checkLegal(w, d.action, f.model.rules());
				EXPECT_TRUE(l.ok) << "tier=" << tier << " carry=" << carryN << " t=" << t << " " << d.why << " : " << l.reason;
			}
}

// (7) timing: decide() < 2 ms for D = 3, B = 8 (Release)
TEST(Planner, DecideIsFast){
	Fixture f;
	f.params.depth = 3;
	f.params.beam = 8;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({3.0, -1.3, 0.0});
	w.t = 50;
	w.transfer.earth = 3;
	w.transfer.sky = 2;
	carry(w, {E});
	build(w, "L1_own_N", {E});
	build(w, "L1_sh_S", {E, E});
	(void)p.decide(w); // warm up
	const int N = 200;
	double worst = 0;
	const auto t0 = std::chrono::steady_clock::now();
	for(int i = 0; i < N; ++i){
		const auto a = std::chrono::steady_clock::now();
		(void)p.decide(w);
		const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
		worst = std::max(worst, ms);
	}
	const double mean = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / N;
	std::printf("decide(): mean %.3f ms, worst %.3f ms, nodes %d\n", mean, worst, p.decide(w).nodes);
#ifdef NDEBUG
	EXPECT_LT(mean, 2.0);
#else
	EXPECT_LT(mean, 20.0); // unoptimised build: only a sanity bound
#endif
}

TEST(Planner, Deterministic){
	Fixture f;
	TaskPlanner a(f.params, f.model), b(f.params, f.model);
	WorldState w = f.onL1({3.0, -1.3, 0.0});
	w.t = 30;
	w.transfer.earth = 2;
	carry(w, {E});
	const Decision x = a.decide(w), y = b.decide(w), z = a.decide(w);
	EXPECT_EQ(x.why, y.why);
	EXPECT_EQ(x.why, z.why);
}

TEST(Planner, ScriptStrategyFollowsScript){
	PlannerParams pp = l2Params();
	pp.strategy = "script";
	pp.script = {act(ActionType::EnterL1), act(ActionType::GoPick, "", 2, 0), act(ActionType::Place, "L1_own_S")};
	Fixture f(pp);
	TaskPlanner p(f.params, f.model);
	WorldState w = f.world();
	w.transfer.earth = 2;
	EXPECT_EQ(p.decide(w).action.type, ActionType::EnterL1);
	p.actionFinished(true);
	w = f.model.applyAssumedSuccess(w, p.params().script[0]);
	Decision d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::GoPick);
	p.actionFinished(true);
	w = f.model.applyAssumedSuccess(w, d.action);
	d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::Place);
	EXPECT_EQ(d.action.poi, "L1_own_S");
	p.actionFinished(true);
	// exhausted with blocks in hand -> Park
	EXPECT_EQ(p.decide(w).action.type, ActionType::Park);
}

TEST(Planner, ScriptGreedyFallsBackToSearch){
	PlannerParams pp = l2Params();
	pp.strategy = "script+greedy";
	pp.script = {act(ActionType::EnterL1)};
	Fixture f(pp);
	TaskPlanner p(f.params, f.model);
	WorldState w = f.world();
	EXPECT_EQ(p.decide(w).action.type, ActionType::EnterL1);
	p.actionFinished(true);
	w = f.model.applyAssumedSuccess(w, act(ActionType::EnterL1));
	const Decision d = p.decide(w);
	EXPECT_NE(d.why.find("script done"), std::string::npos) << d.why;
	EXPECT_EQ(d.action.type, ActionType::GoPick) << d.why;
}

TEST(Planner, ParamsYamlLoads){
	const PlannerParams p = loadPlannerParams(std::string(BR_CORE_SOURCE_DIR) + "/config/planner.yaml");
	EXPECT_EQ(p.strategy, "lookahead");
	EXPECT_EQ(p.depth, 3);
	EXPECT_EQ(p.beam, 8);
	EXPECT_DOUBLE_EQ(p.timing.climb_up_s, 6.0);
}

// Margin: with one spare tower required, two own towers are not enough for GetMustika
TEST(Planner, MandateMarginBlocksMustikaCall){
	Fixture f;
	f.params.mandate_margin_towers = 1;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({3.0, -1.3, 0.0});
	w.t = 110;
	w.mustika = MustikaState::AtTransfer;
	build(w, "L1_own_S", {E, E, S});
	build(w, "L1_sh_S", {E, E, S});
	updateMandate(w, f.model.rules());
	EXPECT_TRUE(w.mandate_met);
	EXPECT_FALSE(p.mandateSafe(w));
	EXPECT_NE(p.decide(w).action.type, ActionType::GetMustika);
	build(w, "L1_own_N", {E, E, S});
	EXPECT_TRUE(p.mandateSafe(w));
}

// Shared-last: the Sky of a shared tower waits while no exclusive tower is complete
TEST(Planner, SharedSkyWaitsForExclusiveTower){
	Fixture f;
	TaskPlanner p(f.params, f.model);
	WorldState w = f.onL1({2.72, -0.5, 0.0});
	w.t = 60;
	build(w, "L1_sh_S", {E, E});
	carry(w, {S});
	const Decision d = p.decide(w);
	EXPECT_FALSE(d.action.type == ActionType::Place && d.action.poi == "L1_sh_S") << d.why;
}

// max_tier L1: the planner plays ground and L1 only, in every strategy
TEST(PlannerMaxTier, L1NeverClimbsOrCallsMustika){
	for(const char* strat : {"greedy", "lookahead"}){
		PlannerParams pp;
		pp.strategy = strat;
		Fixture f(pp);
		ASSERT_EQ(f.model.rules().max_tier, Tier::L1);
		TaskPlanner p(f.params, f.model);
		WorldState w = f.world();
		w.transfer.earth = 6;
		w.transfer.sky = 6;
		int placed = 0;
		for(int i = 0; i < 60 && w.t_end - w.t > 8.0; ++i){
			const Decision d = p.decide(w);
			ASSERT_TRUE(checkLegal(w, d.action, f.model.rules()).ok) << d.why;
			EXPECT_NE(d.action.type, ActionType::ClimbUp) << d.why;
			EXPECT_NE(d.action.type, ActionType::GetMustika) << d.why;
			EXPECT_NE(d.action.type, ActionType::Enshrine) << d.why;
			if(d.action.type == ActionType::Place){
				EXPECT_EQ(findSpot(w, d.action.poi)->tier, Tier::L1) << d.why;
				++placed;
			}
			if(d.action.type == ActionType::Park) break;
			w = f.model.applyAssumedSuccess(w, d.action);
			w.transfer.earth = 6;
			w.transfer.sky = 6;
		}
		EXPECT_GT(placed, 3);
		EXPECT_EQ(w.br.tier, Tier::L1);
	}
}

TEST(PlannerMaxTier, L1CandidatesAndHeuristic){
	PlannerParams l1;
	Fixture a(l1);
	Fixture b; // default fixture is L2
	WorldState wa = a.onL1();
	WorldState wb = b.onL1();
	for(const Action& x : a.model.candidates(wa)){
		EXPECT_NE(x.type, ActionType::ClimbUp);
		EXPECT_NE(x.type, ActionType::GetMustika);
	}
	bool climb = false;
	for(const Action& x : b.model.candidates(wb)) climb = climb || x.type == ActionType::ClimbUp;
	EXPECT_TRUE(climb);
	// mandate met, Mustika free: L2 mode values it, L1 mode does not
	for(WorldState* w : {&wa, &wb}){
		for(const char* id : {"L1_own_S", "L1_own_N"}){
			if(findSpot(*w, id)) build(*w, id, {BlockType::Earth, BlockType::Earth, BlockType::Sky});
		}
		w->mandate_met = true;
	}
	EXPECT_GT(TaskPlanner(b.params, b.model).leafHeuristic(wb), 100.0);
	EXPECT_LT(TaskPlanner(a.params, a.model).leafHeuristic(wa), 100.0);
}

TEST(PlannerMaxTier, YamlKey){
	EXPECT_EQ(loadPlannerParams(std::string(BR_CORE_SOURCE_DIR) + "/config/planner.yaml").max_tier, Tier::L1);
	EXPECT_EQ(PlannerParams{}.max_tier, Tier::L1);
}
