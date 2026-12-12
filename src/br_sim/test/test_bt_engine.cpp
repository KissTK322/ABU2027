// BT engine (SimBackend + br_main.xml) against the planner engine tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cstdlib>
#include <sstream>

#include "sim_backend.hpp"

using namespace brsim;

namespace {

ResourceSpec makeSpec(const std::string& scenario_file, const std::string& strategy, double noise_scale){
	ResourceSpec rs;
	rs.field_path = defaultConfigPath("field_2027.yaml");
	rs.grid_path = defaultConfigPath("grid_params.yaml");
	rs.time_path = defaultConfigPath("time_model.yaml");
	rs.planner_path = defaultConfigPath("planner.yaml");
	rs.scenario = loadScenario(std::string(BR_SIM_TEST_DIR) + "/../scenarios/" + scenario_file);
	rs.scenario.noise.scale = noise_scale;
	rs.tm = br::TimeModel::load(rs.time_path);
	rs.planner = br::loadPlannerParams(rs.planner_path);
	rs.planner.strategy = strategy;
	rs.planner.max_tier = br::Tier::L2; // these tests play the full L2 game, L1 tests set it themselves
	return rs;
}

// "Type(poi)" of the BR decisions. Repeated Wait / Park entries are merged (BT waits in
// <= 2 s slices), and ClimbUp + Enshrine after a GetMustika are dropped (the BT
// MustikaRun subtree does grab, climb and enshrine as ONE task).
std::vector<std::string> actionSeq(const RunResult& r){
	std::vector<std::string> v;
	for(const auto& row : r.timeline){
		if(row.actor != "BR") continue;
		std::string s = row.action;
		if(row.action != "Wait" && row.action != "Park") s += "(" + row.poi + ")";
		if((row.action == "ClimbUp" || row.action == "Enshrine") && !v.empty() &&
		   (v.back().rfind("GetMustika", 0) == 0 || v.back().rfind("ClimbUp", 0) == 0))
			continue;
		if((row.action == "Wait" || row.action == "Park") && !v.empty() && v.back() == s) continue;
		v.push_back(s);
	}
	while(!v.empty() && (v.back() == "Wait" || v.back() == "Park")) v.pop_back(); // idle tail: timing dependent
	return v;
}

std::string firstDiff(const std::vector<std::string>& a, const std::vector<std::string>& b){
	std::ostringstream o;
	const size_t n = std::min(a.size(), b.size());
	for(size_t i = 0; i < n; ++i)
		if(a[i] != b[i]){
			o << "first difference at action #" << i << ": planner=" << a[i] << " bt=" << b[i] << "\n  context planner:";
			for(size_t k = i > 3 ? i - 3 : 0; k < std::min(a.size(), i + 4); ++k) o << " " << a[k];
			o << "\n  context bt:     ";
			for(size_t k = i > 3 ? i - 3 : 0; k < std::min(b.size(), i + 4); ++k) o << " " << b[k];
			return o.str();
		}
	o << "common prefix equal; sizes planner=" << a.size() << " bt=" << b.size();
	return o.str();
}
} // namespace

// Zero noise, lookahead: BT engine and planner engine take the same decisions, except in
// the last 14 s (park_window_s + 2 s): BT latency (~1.7 s at t = 165 s) moves Park.
// Greedy is not sequence-equal (tick latency, TR delivery), see GreedyStatisticallyClose
TEST(BtEngine, ZeroNoiseSequenceEqualsPlanner){
	for(const char* strategy : {"lookahead"}){
		ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml", strategy, 0.0);
		SimResources res(rs);
		for(uint64_t s = 1; s <= 3; ++s){
			const uint64_t seed = runSeed(s, 0);
			const RunResult p = runPlannerEngine(res, seed, true);
			const RunResult b = runBtEngine(res, seed, true);
			EXPECT_EQ(b.violations, 0) << (b.violation_msgs.empty() ? "" : b.violation_msgs[0]);
			RunResult pc = p, bc = b;
			const double cut_s = rs.planner.park_window_s + 2.0;
			auto cut = [cut_s](RunResult& r) {
						   while(!r.timeline.empty() && r.timeline.back().t > 180.0 - cut_s) r.timeline.pop_back();
					   };
			cut(pc);
			cut(bc);
			const auto sp = actionSeq(pc), sb = actionSeq(bc);
			EXPECT_EQ(sp, sb) << strategy << " seed " << s << ": " << firstDiff(sp, sb);
		}
	}
}

TEST(BtEngine, NoisyRunsHaveNoViolations){
	for(const char* sc : {"tr_follow_no_opp.yaml", "tr_follow_opp_medium.yaml", "tr_script_slow.yaml"}){
		ResourceSpec rs = makeSpec(sc, "lookahead", 1.0);
		SimResources res(rs);
		for(int i = 0; i < 5; ++i){
			const RunResult b = runBtEngine(res, runSeed(1, i), false);
			EXPECT_EQ(b.violations, 0) << sc << " run " << i << ": " << (b.violation_msgs.empty() ? "" : b.violation_msgs[0]);
			EXPECT_GT(b.score, 0) << sc << " run " << i;
		}
	}
}

// Greedy: not sequence-equal (see above), but the outcome distribution must be close.
TEST(BtEngine, GreedyStatisticallyClose){
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml", "greedy", 1.0);
	SimResources res(rs);
	double sp = 0, sb = 0;
	const int n = 100;
	for(int i = 0; i < n; ++i){
		sp += runPlannerEngine(res, runSeed(5, i), false).score;
		const RunResult b = runBtEngine(res, runSeed(5, i), false);
		EXPECT_EQ(b.violations, 0);
		sb += b.score;
	}
	EXPECT_NEAR(sb / n, sp / n, 0.12 * (sp / n)) << "planner mean " << sp / n << " bt mean " << sb / n;
}

// max_tier L1: the BT engine plays ground and L1 only
TEST(BtEngineL1, NeverClimbsAndSequenceEqualsPlanner){
	ResourceSpec rs = makeSpec("tr_follow_no_opp.yaml", "lookahead", 0.0);
	rs.planner.max_tier = br::Tier::L1;
	SimResources res(rs);
	for(uint64_t s = 1; s <= 3; ++s){
		const uint64_t seed = runSeed(s, 0);
		const RunResult p = runPlannerEngine(res, seed, true);
		const RunResult b = runBtEngine(res, seed, true);
		EXPECT_EQ(b.violations, 0) << (b.violation_msgs.empty() ? "" : b.violation_msgs[0]);
		EXPECT_EQ(b.towers_l2, 0);
		EXPECT_EQ(b.mustika, 0);
		for(const auto& row : b.timeline){
			if(row.actor != "BR") continue;
			EXPECT_NE(row.action, "ClimbUp");
			EXPECT_NE(row.action, "GetMustika");
			EXPECT_NE(row.action, "Enshrine");
		}
		RunResult pc = p, bc = b;
		const double cut_s = rs.planner.park_window_s + 22.0; // the last picks are decided near the end, BT latency moves them
		auto cut = [cut_s](RunResult& r) {
					   while(!r.timeline.empty() && r.timeline.back().t > 180.0 - cut_s) r.timeline.pop_back();
				   };
		cut(pc);
		cut(bc);
		const auto sp = actionSeq(pc), sb = actionSeq(bc);
		EXPECT_EQ(sp, sb) << "seed " << s << ": " << firstDiff(sp, sb);
	}
}
