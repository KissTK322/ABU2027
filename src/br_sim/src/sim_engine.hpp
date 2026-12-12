#ifndef BR_SIM_SIM_ENGINE_HPP
#define BR_SIM_SIM_ENGINE_HPP
// Planner engine (decide, run in SimWorld, observe), Monte Carlo driver, summary stats,
// JSON/CSV writers and the sweep parameter registry (D8.2, D8.3)

#include <functional>
#include <iosfwd>
#include <string>
#include <vector>

#include "sim_world.hpp"

namespace brsim {

struct RunResult {
	int score = 0, transfer = 0, earth = 0, sky = 0, mustika = 0;
	bool mandate = false, mustika_done = false;
	int towers_l1 = 0, towers_l2 = 0;
	int sky_tops = 0;       // complete towers with our colour up (tie-break 2 of the rulebook)
	double idle_s = 0;
	int actions = 0, failures = 0, retries = 0, blocked = 0, violations = 0;
	std::vector<std::string> violation_msgs; // first few
	std::vector<TimelineRow> timeline;      // only when requested
};

// One match with the planner engine. `run_seed` fully determines the match.
RunResult runPlannerEngine(const SimResources& res, uint64_t run_seed, bool want_timeline);

// Per-run seed from the base seed and the run index.
uint64_t runSeed(uint64_t base_seed, int run_index);

struct McOptions {
	int runs = 1000;
	uint64_t seed = 1;
	int threads = 0;      // 0: hardware concurrency (capped at 8); results do not depend on it
	int timeline_runs = 0; // keep the timeline of the first N runs
	// Engine of one run; empty: runPlannerEngine. (The BT engine lives in sim_backend.hpp.)
	std::function<RunResult(const SimResources&, uint64_t, bool)> run_fn;
};
std::vector<RunResult> runMonteCarlo(const SimResources& res, const McOptions& o);

struct Summary {
	int runs = 0;
	double mean = 0, std = 0, min = 0, max = 0, p10 = 0, p50 = 0, p90 = 0;
	double transfer = 0, earth = 0, sky = 0, mustika = 0; // mean breakdown
	double p_mandate = 0, p_mustika = 0, towers_l1 = 0, towers_l2 = 0;
	double sky_tops = 0;
	double idle_mean = 0, actions = 0, failures = 0, retries = 0, blocked = 0;
	std::vector<int> idle_hist; // 5 s bins, the last bin is open ended
	long violations = 0;
	std::vector<std::string> violation_msgs;
};
Summary summarize(const std::vector<RunResult>& r);

struct SummaryMeta {
	std::string scenario, strategy, engine = "planner", team;
	int depth = 0, beam = 0;
	std::string max_tier;
	uint64_t seed = 0;
};
// Deterministic text (fixed precision, no wall-clock values).
void writeSummaryJson(std::ostream& os, const SummaryMeta& m, const Summary& s, int indent = 0);
void writeTimelineCsv(std::ostream& os, const std::vector<RunResult>& runs, int max_runs);

// Sets one sweep parameter by key (planner.*, time.*, tr.*, opp.*, noise.*, rules.*).
// Returns false for an unknown key. Booleans are 0 / 1.
bool setSweepParam(ResourceSpec& rs, const std::string& key, double value);
std::vector<std::string> sweepKeys();
} // namespace brsim

#endif
