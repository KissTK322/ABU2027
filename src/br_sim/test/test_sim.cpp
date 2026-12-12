// br_sim tests: golden timeline, determinism, zero-noise sanity, violations, SimWorld
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

#include "sim_engine.hpp"

using namespace brsim;

namespace {

ResourceSpec makeSpec(const std::string& scenario_file, const std::string& strategy = "lookahead"){
	ResourceSpec rs;
	rs.field_path = defaultConfigPath("field_2027.yaml");
	rs.grid_path = defaultConfigPath("grid_params.yaml");
	rs.time_path = defaultConfigPath("time_model.yaml");
	rs.planner_path = defaultConfigPath("planner.yaml");
	rs.scenario = loadScenario(std::string(BR_SIM_TEST_DIR) + "/../scenarios/" + scenario_file);
	rs.tm = br::TimeModel::load(rs.time_path);
	rs.planner = br::loadPlannerParams(rs.planner_path);
	rs.planner.strategy = strategy;
	rs.planner.max_tier = br::Tier::L2; // these tests play the full L2 game, L1 tests set it themselves
	return rs;
}

std::string slurp(const std::string& p){
	std::ifstream f(p);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

std::string summaryText(const SimResources& res, int runs, uint64_t seed, int threads){
	McOptions mc;
	mc.runs = runs;
	mc.seed = seed;
	mc.threads = threads;
	const Summary s = summarize(runMonteCarlo(res, mc));
	std::ostringstream o;
	writeSummaryJson(o, SummaryMeta{}, s);
	return o.str();
}
} // namespace

TEST(Sim, GoldenTimelineZeroNoise){
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	rs.scenario.noise.scale = 0.0;
	SimResources res(rs);
	McOptions mc;
	mc.runs = 1;
	mc.seed = 1;
	mc.threads = 1;
	mc.timeline_runs = 1;
	const auto runs = runMonteCarlo(res, mc);
	std::ostringstream o;
	writeTimelineCsv(o, runs, 1);
	EXPECT_EQ(o.str(), slurp(std::string(BR_SIM_TEST_DIR) + "/golden/tr_follow_no_opp_zero_noise_seed1.csv"));
	EXPECT_EQ(runs[0].violations, 0);
}

TEST(Sim, SameSeedSameResultAcrossThreads){
	SimResources res(makeSpec("tr_follow_opp_medium.yaml"));
	const std::string a = summaryText(res, 120, 5, 1);
	EXPECT_EQ(a, summaryText(res, 120, 5, 1));
	EXPECT_EQ(a, summaryText(res, 120, 5, 4));
	EXPECT_NE(a, summaryText(res, 120, 6, 1));
}

TEST(Sim, ZeroNoiseFollowBrSanity){
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	rs.scenario.noise.scale = 0.0;
	SimResources res(rs);
	McOptions mc;
	mc.runs = 20;
	const Summary s = summarize(runMonteCarlo(res, mc));
	EXPECT_GT(s.p_mandate, 0.9);
	EXPECT_GT(s.mean, 300.0);
	EXPECT_EQ(s.violations, 0);
}

TEST(Sim, NoViolationsAllScenariosAndStrategies){
	for(const char* sc : {"tr_follow_no_opp.yaml", "tr_follow_opp_medium.yaml", "tr_script_slow.yaml"})
		for(const char* st : {"greedy", "lookahead", "script+greedy"}){
			SimResources res(makeSpec(sc, st));
			McOptions mc;
			mc.runs = 150;
			const Summary s = summarize(runMonteCarlo(res, mc));
			EXPECT_EQ(s.violations, 0) << sc << " " << st;
		}
}

TEST(Sim, TruthDurationsMatchPlannerAtZeroNoise){
	// One source of timings: with zero noise the ground-truth drive time of EnterL1 equals
	// planner expectedDuration, and Pick/Place handling uses the same TimeModel numbers.
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	rs.scenario.noise.scale = 0.0;
	SimResources res(rs);
	SimWorld sim(res, 1);
	br::Action a;
	a.type = br::ActionType::EnterL1;
	const double expected = res.model->expectedDuration(sim.truth(), a);
	const auto plan = sim.planMacro(a);
	ASSERT_TRUE(plan.ok);
	sim.startMove(plan.move);
	sim.runUntilIdle();
	EXPECT_NEAR(sim.now(), expected, 1e-9);
	EXPECT_EQ(sim.truth().br.tier, br::Tier::L1);
	EXPECT_DOUBLE_EQ(res.timings.pick2_s, res.rs.tm.pick_two_s);
	EXPECT_DOUBLE_EQ(res.timings.place_s_s, res.rs.tm.place_sky_s);
}

TEST(Sim, MechPrimitivesStepwise){
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	rs.scenario.noise.scale = 0.0;
	SimResources res(rs);
	SimWorld sim(res, 1);
	// Place without a carried block is refused at once, not a crash.
	br::Action enter;
	enter.type = br::ActionType::EnterL1;
	sim.startMove(sim.planMacro(enter).move);
	sim.runUntilIdle();
	MechRequest place;
	place.op = MechOp::Place;
	place.spot = "L1_own_S";
	sim.startMech(place);
	EXPECT_EQ(sim.mechStatus(), OpStatus::Failed);
	EXPECT_NE(sim.mechResult().detail.find("illegal"), std::string::npos);
	// Pick 2 Earth: waits for the TR (first delivery at 18 s), then 4 s handling.
	MechRequest pick;
	pick.op = MechOp::Pick;
	pick.n_earth = 2;
	sim.startMech(pick);
	EXPECT_EQ(sim.mechStatus(), OpStatus::Running);
	double t = sim.now();
	while(sim.mechStatus() == OpStatus::Running && t < 60){  // BT style: tick every 50 ms
		t += 0.05;
		sim.advanceTo(t);
	}
	EXPECT_EQ(sim.mechStatus(), OpStatus::Succeeded);
	EXPECT_EQ(sim.truth().br.n_carry, 2);
	EXPECT_GE(sim.idleSeconds(), 0.0);
	// A second Pick while holding 2 blocks is illegal (carry limit) and fails cleanly.
	MechRequest p2;
	p2.op = MechOp::Pick;
	p2.n_earth = 2;
	p2.timeout_s = 0.0;
	sim.startMech(p2);
	EXPECT_EQ(sim.mechStatus(), OpStatus::Failed); // carry limit: illegal while holding 2 blocks
}

TEST(Sim, OpponentTakenSpotIsBlockedNotViolation){
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	rs.scenario.noise.scale = 0.0;
	rs.scenario.rules.a2_stack_on_opponent_earth = false;
	SimResources res(rs);
	SimWorld sim(res, 1);
	br::Spot* s = br::findSpot(sim.mutableTruth(), "L1_sh_S");
	ASSERT_NE(s, nullptr);
	br::pushLayer(*s, br::BlockType::Earth, br::Team::Red);
	sim.mutableTruth().br.tier = br::Tier::L1;
	br::addCarry(sim.mutableTruth().br, br::BlockType::Earth);
	MechRequest place;
	place.op = MechOp::Place;
	place.spot = "L1_sh_S";
	sim.startMech(place);
	EXPECT_EQ(sim.mechStatus(), OpStatus::Failed); // A2: cannot stack on an opponent Earth block
}

TEST(Sim, ScenarioParsingAndSweepKeys){
	const Scenario sc = loadScenario(std::string(BR_SIM_TEST_DIR) + "/../scenarios/tr_script_slow.yaml");
	EXPECT_EQ(sc.tr.mode, "script");
	EXPECT_EQ(sc.tr.deliveries.size(), 6u);
	EXPECT_TRUE(sc.opp.enabled);
	EXPECT_FALSE(sc.br_script.empty());
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	EXPECT_TRUE(setSweepParam(rs, "planner.weights.w_partial", 2.0));
	EXPECT_DOUBLE_EQ(rs.planner.w_partial, 2.0);
	EXPECT_TRUE(setSweepParam(rs, "time.place_scale", 1.5));
	EXPECT_FALSE(setSweepParam(rs, "nope.nothing", 1.0));
}

TEST(Sim, RegressionBaselineLookahead){
	// Baseline: lookahead D=3, planner.yaml, 500 runs, seed 1, rule defaults of 2026-12-10
	// (was 518.9/0.990, 468.9/0.978, 404.8/0.940, 469.1/0.970 before)
	// Tolerance (10 points, 3 % on P(mandate)) only covers libm differences. For a lower
	// mean write a note in docs/strategy_eval.md
	struct Baseline {
		const char* scenario;
		double mean;
		double p_mandate;
	};
	const Baseline base[] = {
		{"tr_follow_no_opp.yaml",    516.2, 0.990},
		{"tr_follow_opp_medium.yaml", 476.8, 0.980},
		{"tr_follow_opp_strong.yaml", 426.8, 0.904},
		{"tr_script_slow.yaml",      474.0, 0.976},
	};
	for(const Baseline& b : base){
		SimResources res(makeSpec(b.scenario, "lookahead"));
		McOptions mc;
		mc.runs = 500;
		mc.seed = 1;
		const Summary s = summarize(runMonteCarlo(res, mc));
		EXPECT_EQ(s.violations, 0) << b.scenario;
		EXPECT_GE(s.mean, b.mean - 10.0) << b.scenario;
		EXPECT_GE(s.p_mandate, b.p_mandate - 0.03) << b.scenario;
	}
}

// max_tier L1: ground and L1 only. Same seeds, TR does not fetch the Mustika
namespace {
ResourceSpec l1Spec(const std::string& scenario_file, const std::string& strategy = "lookahead"){
	ResourceSpec rs = makeSpec(scenario_file, strategy);
	rs.planner.max_tier = br::Tier::L1;
	return rs;
}
} // namespace

TEST(SimL1, GoldenTimelineZeroNoise){
	ResourceSpec rs = l1Spec("tr_follow_no_opp.yaml");
	rs.scenario.noise.scale = 0.0;
	SimResources res(rs);
	McOptions mc;
	mc.runs = 1;
	mc.seed = 1;
	mc.threads = 1;
	mc.timeline_runs = 1;
	const auto runs = runMonteCarlo(res, mc);
	std::ostringstream o;
	writeTimelineCsv(o, runs, 1);
	EXPECT_EQ(o.str(), slurp(std::string(BR_SIM_TEST_DIR) + "/golden/tr_follow_no_opp_zero_noise_seed1_L1.csv"));
	EXPECT_EQ(runs[0].violations, 0);
}

TEST(SimL1, NeverClimbsOrRunsMustikaAndHasNoViolations){
	for(const char* sc : {"tr_follow_no_opp.yaml", "tr_follow_opp_medium.yaml", "tr_script_slow.yaml"})
		for(const char* st : {"greedy", "lookahead", "script+greedy"}){
			SimResources res(l1Spec(sc, st));
			McOptions mc;
			mc.runs = 60;
			mc.timeline_runs = 60;
			const auto rr = runMonteCarlo(res, mc);
			for(const auto& r : rr){
				EXPECT_EQ(r.violations, 0) << sc << " " << st;
				EXPECT_EQ(r.towers_l2, 0) << sc << " " << st;
				EXPECT_EQ(r.mustika, 0) << sc << " " << st;
				EXPECT_FALSE(r.mustika_done) << sc << " " << st;
				for(const auto& row : r.timeline){
					if(row.actor != "BR") continue;
					EXPECT_NE(row.action, "ClimbUp") << sc << " " << st;
					EXPECT_NE(row.action, "GetMustika") << sc << " " << st;
					EXPECT_NE(row.action, "Enshrine") << sc << " " << st;
				}
			}
			EXPECT_GT(summarize(rr).mean, 100.0) << sc << " " << st;
		}
}

TEST(SimL1, L2ModeStillClimbsAndRunsMustika){
	SimResources res(makeSpec("tr_follow_no_opp.yaml"));
	McOptions mc;
	mc.runs = 40;
	mc.timeline_runs = 40;
	const auto rr = runMonteCarlo(res, mc);
	const Summary s = summarize(rr);
	EXPECT_GT(s.p_mustika, 0.8);
	EXPECT_GT(s.towers_l2, 0.0);
	int climbs = 0;
	for(const auto& r : rr)
		for(const auto& row : r.timeline)
			if(row.actor == "BR" && row.action == "ClimbUp") ++climbs;
	EXPECT_GT(climbs, 0);
}

TEST(SimL1, ScenarioKeyAndPlannerYamlDefault){
	const ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml");
	EXPECT_EQ(br::loadPlannerParams(rs.planner_path).max_tier, br::Tier::L1); // yaml default
	ResourceSpec a = l1Spec("tr_follow_no_opp.yaml");
	a.scenario.max_tier = "L2"; // the scenario key wins over the planner value
	SimResources res(a);
	EXPECT_EQ(res.scenario().rules.max_tier, br::Tier::L2);
	EXPECT_EQ(res.rs.planner.max_tier, br::Tier::L2);
	EXPECT_EQ(SimResources(l1Spec("tr_follow_no_opp.yaml")).scenario().rules.max_tier, br::Tier::L1);
}

TEST(SimL1, RegressionBaselineLookahead){
	// Baseline: max_tier L1, lookahead D=3, 500 runs, seed 1 (libm differences only)
	struct Baseline {
		const char* scenario;
		double mean;
	};
	const Baseline base[] = {
		{"tr_follow_no_opp.yaml", 338.0},
		{"tr_follow_opp_medium.yaml", 294.8},
		{"tr_follow_opp_strong.yaml", 256.3},
		{"tr_script_slow.yaml", 303.4},
	};
	for(const Baseline& b : base){
		SimResources res(l1Spec(b.scenario));
		McOptions mc;
		mc.runs = 500;
		mc.seed = 1;
		const Summary s = summarize(runMonteCarlo(res, mc));
		EXPECT_EQ(s.violations, 0) << b.scenario;
		EXPECT_GE(s.mean, b.mean - 10.0) << b.scenario;
	}
}
