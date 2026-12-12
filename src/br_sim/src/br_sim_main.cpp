// BR headless Monte Carlo simulator (planner and BT engines)
// Robot Club KMITL (RB27) BR team
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>

#include "sim_backend.hpp"
#include "sim_engine.hpp"

using namespace brsim;

namespace {

// Thread-safe sum of the BT engine's wall-clock tick statistics.
struct BtAgg {
	std::mutex mu;
	BtEngineStats sum;
	void add(const BtEngineStats& s){
		std::lock_guard<std::mutex> l(mu);
		sum.ticks += s.ticks;
		sum.decisions += s.decisions;
		sum.tick_s += s.tick_s;
		sum.decision_tick_s += s.decision_tick_s;
		sum.max_tick_s = std::max(sum.max_tick_s, s.max_tick_s);
	}
};

const char* kUsage =
	"usage: br_sim --scenario <yaml> [--strategy greedy|lookahead|script|script+greedy] [--depth N] [--beam N] [--max-tier L1|L2]\n"
	"              [--runs N] [--seed S] [--out summary.json] [--timeline runs.csv] [--timeline-runs N] [--scores per_run.csv]\n"
	"              [--sweep key=a:b:step[,key2=v1|v2|v3...]] [--engine planner|bt] [--bt-time table|route] [--bt-block-min-height N] [--threads N] [--quiet]\n"
	"              [--field f.yaml] [--grid-params g.yaml] [--time-model t.yaml] [--planner p.yaml]\n"
	"              [--team blue|red] [--noise-scale X | --zero-noise] [--stairs] [--list-sweep-keys]\n";

struct Axis {
	std::string key;
	std::vector<double> values;
};

std::vector<Axis> parseSweep(const std::string& spec){
	std::vector<Axis> axes;
	std::stringstream ss(spec);
	std::string item;
	while(std::getline(ss, item, ',')){
		if(item.empty()) continue;
		const auto eq = item.find('=');
		if(eq == std::string::npos) throw std::runtime_error("bad --sweep item '" + item + "' (expected key=a:b:step)");
		Axis a;
		a.key = item.substr(0, eq);
		const std::string r = item.substr(eq + 1);
		if(r.find(':') != std::string::npos){
			double lo, hi, st;
			if(std::sscanf(r.c_str(), "%lf:%lf:%lf", &lo, &hi, &st) != 3 || st <= 0 || hi < lo)
				throw std::runtime_error("bad --sweep range '" + r + "' (expected a:b:step with step > 0)");
			const int n = static_cast<int>(std::floor((hi - lo) / st + 1e-9)) + 1;
			for(int i = 0; i < n; ++i) a.values.push_back(lo + i * st);
		}else{
			std::stringstream vs(r);
			std::string v;
			while(std::getline(vs, v, '|')) a.values.push_back(std::stod(v));
		}
		if(a.values.empty()) throw std::runtime_error("empty --sweep axis '" + a.key + "'");
		axes.push_back(a);
	}
	return axes;
}
} // namespace

int main(int argc, char** argv){
	std::string scenario_arg, strategy, out_path, timeline_path, scores_path, sweep, engine = "planner";
	std::string bt_time = "table";
	int bt_block = 4;
	std::string field, grid, time_model, planner_yaml, team_arg, max_tier_arg;
	int runs = 1000, depth = -1, beam = -1, threads = 0, timeline_runs = 1;
	uint64_t seed = 1;
	double noise_scale = -1;
	bool quiet = false, stairs = false;
	try{
		for(int i = 1; i < argc; ++i){
			const std::string a = argv[i];
			auto val = [&]() -> std::string {
						   if(i + 1 >= argc) throw std::runtime_error("missing value for " + a);
						   return argv[++i];
					   };
			if(a == "--scenario") scenario_arg = val();
			else if(a == "--strategy") strategy = val();
			else if(a == "--depth") depth = std::stoi(val());
			else if(a == "--beam") beam = std::stoi(val());
			else if(a == "--max-tier") max_tier_arg = val();
			else if(a == "--runs") runs = std::stoi(val());
			else if(a == "--seed") seed = std::stoull(val());
			else if(a == "--out") out_path = val();
			else if(a == "--timeline") timeline_path = val();
			else if(a == "--timeline-runs") timeline_runs = std::stoi(val());
			else if(a == "--scores") scores_path = val();
			else if(a == "--sweep") sweep = val();
			else if(a == "--engine") engine = val();
			else if(a == "--bt-time") bt_time = val();
			else if(a == "--bt-block-min-height") bt_block = std::stoi(val());
			else if(a == "--threads") threads = std::stoi(val());
			else if(a == "--field") field = val();
			else if(a == "--grid-params") grid = val();
			else if(a == "--time-model") time_model = val();
			else if(a == "--planner") planner_yaml = val();
			else if(a == "--team") team_arg = val();
			else if(a == "--noise-scale") noise_scale = std::stod(val());
			else if(a == "--zero-noise") noise_scale = 0.0;
			else if(a == "--stairs") stairs = true;
			else if(a == "--quiet") quiet = true;
			else if(a == "--list-sweep-keys"){
				for(const auto& k : sweepKeys()) std::cout << k << "\n";
				return 0;
			}else if(a == "--help" || a == "-h"){
				std::cout << kUsage;
				return 0;
			}else{
				throw std::runtime_error("unknown argument '" + a + "'");
			}
		}
		if(scenario_arg.empty()){
			std::cerr << kUsage;
			return 2;
		}
		if(engine != "planner" && engine != "bt"){
			std::cerr << "br_sim: unknown --engine '" << engine << "' (planner|bt)\n";
			return 2;
		}
		if(bt_time != "table" && bt_time != "route") throw std::runtime_error("--bt-time must be table or route");
		if(runs < 1) throw std::runtime_error("--runs must be >= 1");

		ResourceSpec rs;
		rs.field_path = field.empty() ? defaultConfigPath("field_2027.yaml") : field;
		rs.grid_path = grid.empty() ? defaultConfigPath("grid_params.yaml") : grid;
		rs.time_path = time_model.empty() ? defaultConfigPath("time_model.yaml") : time_model;
		rs.planner_path = planner_yaml.empty() ? defaultConfigPath("planner.yaml") : planner_yaml;
		if(rs.field_path.empty() || rs.grid_path.empty() || rs.time_path.empty() || rs.planner_path.empty())
			throw std::runtime_error("cannot locate the br_core config files; pass --field/--grid-params/--time-model/--planner");
		rs.scenario = loadScenario(resolveScenarioPath(scenario_arg));
		if(!team_arg.empty()) rs.scenario.team = br::parseTeam(team_arg);
		if(noise_scale >= 0) rs.scenario.noise.scale = noise_scale;
		rs.tm = br::TimeModel::load(rs.time_path);
		rs.planner = br::loadPlannerParams(rs.planner_path);
		if(!strategy.empty()) rs.planner.strategy = strategy;
		if(depth >= 0) rs.planner.depth = depth;
		if(beam >= 0) rs.planner.beam = beam;
		if(!max_tier_arg.empty()) rs.scenario.max_tier = max_tier_arg; // validated in SimResources
		if(!rs.scenario.max_tier.empty()) rs.planner.max_tier = br::parseMaxTier(rs.scenario.max_tier);
		rs.use_stairs = stairs;

		McOptions mc;
		mc.runs = runs;
		mc.seed = seed;
		mc.threads = threads;
		mc.timeline_runs = timeline_path.empty() ? 0 : timeline_runs;
		BtAgg bt_agg;
		if(engine == "bt")
			mc.run_fn = [&bt_agg, &bt_time, bt_block](const SimResources& r, uint64_t sd, bool tl) {
							BtEngineStats st;
							BtOptions bo;
							bo.table_time = bt_time == "table";
							bo.block_min_height = bt_block;
							RunResult rr = runBtEngine(r, sd, tl, &st, bo);
							bt_agg.add(st);
							return rr;
						};

		const auto wall0 = std::chrono::steady_clock::now();
		std::ostringstream json;
		auto meta_of = [&](const ResourceSpec& r) {
						   SummaryMeta m;
						   m.scenario = r.scenario.name;
						   m.engine = engine;
						   m.strategy = r.planner.strategy;
						   m.team = br::toString(r.scenario.team);
						   m.depth = r.planner.strategy == "greedy" ? 1 : r.planner.depth;
						   m.beam = r.planner.beam;
						   m.max_tier = br::toString(r.planner.max_tier);
						   m.seed = seed;
						   return m;
					   };

		if(sweep.empty()){
			SimResources res(rs);
			const std::vector<RunResult> rr = runMonteCarlo(res, mc);
			const Summary s = summarize(rr);
			writeSummaryJson(json, meta_of(rs), s);
			json << "\n";
			if(!scores_path.empty()){
				std::ofstream f(scores_path);
				if(!f) throw std::runtime_error("cannot write " + scores_path);
				f << "run,seed,score,transfer,earth,sky,mustika,mandate,mustika_done,towers_l1,towers_l2,sky_tops\n";
				for(size_t i = 0; i < rr.size(); ++i){
					const RunResult& r = rr[i];
					f << i << "," << runSeed(seed, static_cast<int>(i)) << "," << r.score << "," << r.transfer << "," << r.earth << "," << r.sky << ","
					  << r.mustika << "," << (r.mandate ? 1 : 0) << "," << (r.mustika_done ? 1 : 0) << "," << r.towers_l1 << "," << r.towers_l2 << "," << r.sky_tops << "\n";
				}
			}
			if(!timeline_path.empty()){
				std::ofstream f(timeline_path);
				if(!f) throw std::runtime_error("cannot write " + timeline_path);
				writeTimelineCsv(f, rr, mc.timeline_runs);
			}
			if(!quiet)
				std::fprintf(stderr, "%s/%s: mean %.1f std %.1f p10/p50/p90 %.0f/%.0f/%.0f P(mandate) %.3f P(mustika) %.3f violations %ld\n",
					rs.scenario.name.c_str(), rs.planner.strategy.c_str(), s.mean, s.std, s.p10, s.p50, s.p90,
					s.p_mandate, s.p_mustika, s.violations);
			if(s.violations > 0)
				for(const auto& m : s.violation_msgs) std::fprintf(stderr, "violation: %s\n", m.c_str());
		}else{
			const std::vector<Axis> axes = parseSweep(sweep);
			for(const auto& a : axes){
				ResourceSpec probe = rs;
				if(!setSweepParam(probe, a.key, a.values.front()))
					throw std::runtime_error("unknown sweep key '" + a.key + "' (see --list-sweep-keys)");
			}
			size_t total = 1;
			for(const auto& a : axes) total *= a.values.size();
			json << "{\n  \"scenario\": \"" << rs.scenario.name << "\",\n  \"sweep\": [\n";
			std::ostringstream table;
			std::ofstream sweep_scores;
			if(!scores_path.empty()){
				sweep_scores.open(scores_path);
				if(!sweep_scores) throw std::runtime_error("cannot write " + scores_path);
				sweep_scores << "point,run,score,mandate,mustika_done\n";
			}
			for(size_t idx = 0; idx < total; ++idx){
				ResourceSpec r = rs;
				size_t rem = idx;
				std::ostringstream params;
				params << "{";
				std::ostringstream row;
				for(size_t k = axes.size(); k-- > 0;){
					const double v = axes[k].values[rem % axes[k].values.size()];
					rem /= axes[k].values.size();
					setSweepParam(r, axes[k].key, v);
				}
				rem = idx;
				std::vector<double> vals(axes.size());
				for(size_t k = axes.size(); k-- > 0;){
					vals[k] = axes[k].values[rem % axes[k].values.size()];
					rem /= axes[k].values.size();
				}
				for(size_t k = 0; k < axes.size(); ++k){
					char b[64];
					std::snprintf(b, sizeof b, "%.6g", vals[k]);
					params << (k ? ", " : "") << "\"" << axes[k].key << "\": " << b;
					row << b << ",";
				}
				params << "}";
				SimResources res(r);
				const std::vector<RunResult> rr = runMonteCarlo(res, mc);
				for(size_t i = 0; sweep_scores.is_open() && i < rr.size(); ++i)
					sweep_scores << idx << "," << i << "," << rr[i].score << "," << (rr[i].mandate ? 1 : 0) << "," << (rr[i].mustika_done ? 1 : 0) << "\n";
				const Summary s = summarize(rr);
				json << "    {\"params\": " << params.str() << ",\n     \"summary\":\n";
				writeSummaryJson(json, meta_of(r), s, 6);
				json << "}" << (idx + 1 < total ? ",\n" : "\n");
				char b[256];
				std::snprintf(b, sizeof b, "%.2f,%.2f,%.1f,%.1f,%.4f,%.4f,%ld\n", s.mean, s.std, s.p10, s.p90, s.p_mandate,
					s.p_mustika, s.violations);
				table << row.str() << b;
			}
			json << "  ]\n}\n";
			std::string hdr;
			for(const auto& a : axes) hdr += a.key + ",";
			std::cout << hdr << "mean,std,p10,p90,p_mandate,p_mustika,violations\n" << table.str();
		}
		if(out_path.empty()){
			if(sweep.empty()) std::cout << json.str();
		}else{
			std::ofstream f(out_path, std::ios::binary);
			if(!f) throw std::runtime_error("cannot write " + out_path);
			f << json.str();
		}
		if(!quiet){
			const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
			std::fprintf(stderr, "br_sim: %d runs in %.2f s\n", runs, secs);
			if(engine == "bt" && bt_agg.sum.ticks > 0)
				std::fprintf(stderr,
					"bt engine: %ld ticks, mean %.1f us/tick (max %.0f us), %ld decision ticks, mean %.1f us per decision tick\n",
					bt_agg.sum.ticks, 1e6 * bt_agg.sum.tick_s / bt_agg.sum.ticks, 1e6 * bt_agg.sum.max_tick_s,
					bt_agg.sum.decisions,
					bt_agg.sum.decisions ? 1e6 * bt_agg.sum.decision_tick_s / bt_agg.sum.decisions : 0.0);
		}
	}catch(const std::exception& e){
		std::cerr << "br_sim: " << e.what() << "\n";
		return 1;
	}
	return 0;
}
