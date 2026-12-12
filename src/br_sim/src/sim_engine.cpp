// BR sim planner engine and Monte Carlo driver
// Robot Club KMITL (RB27) BR team
#include "sim_engine.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <ostream>
#include <thread>

namespace brsim {

using br::BlockType;

uint64_t runSeed(uint64_t base_seed, int run_index){
	return splitmix64(base_seed * 0x9E3779B97F4A7C15ULL + static_cast<uint64_t>(run_index) + 12345);
}

namespace {

void observe(br::WorldState& bel, const SimWorld& sim, const SimResources& res){
	const br::WorldState& tr = sim.truth();
	bel.t = tr.t;
	bel.br = tr.br;                                // own state (localisation, mechanism feedback)
	bel.transfer = tr.transfer;                    // Transfer Area: perfect perception
	bel.tr_delivered = tr.tr_delivered;
	bel.earth_left_storage = tr.earth_left_storage; // own storage is known
	bel.sky_left_shared = std::max(0, 12 - sim.skyDelivered()); // blind to the opponent's takes
	if(tr.mustika == br::MustikaState::AtTransfer || tr.mustika == br::MustikaState::CarriedByBR ||
	   tr.mustika == br::MustikaState::Enshrined)
		bel.mustika = tr.mustika;
	(void)res;
	br::touch(bel);
}

bool sameSpot(const br::Spot& a, const br::Spot& b){
	if(a.height != b.height) return false;
	for(int i = 0; i < a.height; ++i)
		if(a.layer[i].type != b.layer[i].type || a.layer[i].team != b.layer[i].team) return false;
	return true;
}

void csvField(std::ostream& os, const std::string& s){
	if(s.find_first_of(",\"\n") == std::string::npos){
		os << s;
		return;
	}
	os << '"';
	for(char c : s) os << (c == '"' ? "\"\"" : std::string(1, c));
	os << '"';
}

std::string fmt(const char* f, double v){
	char b[64];
	std::snprintf(b, sizeof b, f, v);
	return b;
}
} // namespace

RunResult runPlannerEngine(const SimResources& res, uint64_t run_seed, bool want_timeline){
	SimWorld sim(res, run_seed);
	sim.enableLog(want_timeline);
	const Scenario& sc = res.scenario();
	const br::RuleOptions& rules = sc.rules;
	br::WorldState bel = br::makeInitialWorld(res.spec, sc.team);
	bel.t_end = sc.duration_s;
	bel.br.pose = sim.truth().br.pose;
	br::TaskPlanner planner(res.rs.planner, *res.model);
	RunResult rr;
	double wait_idle = 0;
	bool last_park = false;
	int parks = 0;

	for(int it = 0; it < 5000 && !sim.over(); ++it){
		observe(bel, sim, res);
		const br::Decision d = planner.decide(bel);
		const br::Action a = d.action;
		const double t0 = sim.now();
		// The planner now holds a Park with Wait(hold). After the BR parked twice and holds,
		// nothing more can happen: skip to the end (golden timeline: Park, Wait, Park, end).
		if(d.hold && a.type == br::ActionType::Wait && parks >= 2){
			sim.advanceTo(sim.tEnd());
			break;
		}
		if(a.type == br::ActionType::Park) ++parks;
		if(a.type == br::ActionType::Park && last_park && bel.br.n_carry == 0){
			sim.advanceTo(sim.tEnd());
			break;
		}
		last_park = a.type == br::ActionType::Park;
		bool ok = false, blocked = false, completed = true;

		if(a.type == br::ActionType::Wait){
			sim.advanceTo(t0 + std::max(0.5, a.wait_s));
			wait_idle += sim.now() - t0;
			ok = true;
		}else{
			const br::Legality lg = br::checkLegal(sim.truth(), a, rules);
			const br::Spot* bs = a.type == br::ActionType::Place ? br::findSpot(bel, a.poi) : nullptr;
			const br::Spot* ts = a.type == br::ActionType::Place ? br::findSpot(sim.truth(), a.poi) : nullptr;
			const bool mismatch = bs && ts && !sameSpot(*bs, *ts);
			bool violation = !lg.ok && !mismatch;
			const SimWorld::MacroPlan plan = violation ? SimWorld::MacroPlan{} : sim.planMacro(a);
			if(violation || !plan.ok){
				if(violation){
					++rr.violations;
					if(rr.violation_msgs.size() < 3)
						rr.violation_msgs.push_back(br::describe(a) + " @t=" + fmt("%.1f", t0) + ": " + lg.reason);
				}
				sim.advanceTo(t0 + 1.0); // the planner's pick cannot be executed: lose a second, re-plan
			}else{
				sim.startMove(plan.move);
				sim.runUntilIdle();
				if(!sim.over() || sim.moveStatus() == OpStatus::Succeeded){
					if(a.type == br::ActionType::Place && !br::checkLegal(sim.truth(), a, rules).ok) blocked = true;
					if(blocked){
						if(const br::Spot* t2 = br::findSpot(sim.truth(), a.poi))
							if(br::Spot* b2 = br::findSpot(bel, a.poi)){
								b2->layer = t2->layer;
								b2->height = t2->height;
								b2->contested = true;
								if(b2->failed_attempts < 255) ++b2->failed_attempts;
							}
						++rr.blocked;
					}else if(plan.has_mech){
						sim.startMech(plan.mech);
						sim.runUntilIdle();
						const MechResult& mr = sim.mechResult();
						if(sim.mechStatus() == OpStatus::Running){
							completed = false; // match ended during the operation
						}else{
							ok = mr.success;
							if(!ok && mr.detail.rfind("illegal", 0) == 0){
								++rr.violations;
								if(rr.violation_msgs.size() < 3) rr.violation_msgs.push_back(br::describe(a) + ": " + mr.detail);
							}
							if(!ok) ++rr.failures;
							if(mr.retry) ++rr.retries;
							if(a.type == br::ActionType::Place){
								if(br::Spot* b2 = br::findSpot(bel, a.poi)){
									if(ok){
										br::pushLayer(*b2, br::nextLayerNeeds(*b2), bel.team);
										br::updateMandate(bel, rules);
									}else if(b2->failed_attempts < 255){
										++b2->failed_attempts;
									}
								}
							}
						}
					}else{
						ok = true; // EnterL1: the drive is the whole action
					}
				}else{
					completed = false;
				}
			}
		}
		++rr.actions;
		if(want_timeline && completed)
			sim.log().push_back(TimelineRow{t0, "BR", br::actionTypeName(a.type), a.poi, sim.now() - t0, ok, sim.score()});
		planner.actionFinished(ok);
		if(sim.now() < t0 + 1e-6) sim.advanceTo(t0 + 0.5); // always make progress
	}

	const br::ScoreBreakdown b = sim.breakdown();
	rr.score = b.total();
	rr.transfer = b.transfer;
	rr.earth = b.earth;
	rr.sky = b.sky;
	rr.mustika = b.mustika;
	rr.mandate = sim.truth().mandate_met;
	rr.mustika_done = sim.truth().mustika == br::MustikaState::Enshrined && rr.mandate;
	for(const auto& s : sim.truth().spots)
		if(br::isCompleteTower(s) && s.layer[2].team == sc.team) ++rr.sky_tops;
	for(const auto& s : sim.truth().spots)
		if(br::isMandateTower(s, sc.team, rules)) (s.tier == br::Tier::L2 ? rr.towers_l2 : rr.towers_l1)++;
	rr.idle_s = sim.idleSeconds() + wait_idle;
	if(want_timeline){
		rr.timeline = std::move(sim.log());
		std::stable_sort(rr.timeline.begin(), rr.timeline.end(),
			[](const TimelineRow& x, const TimelineRow& y) { return x.t < y.t; });
	}
	return rr;
}

std::vector<RunResult> runMonteCarlo(const SimResources& res, const McOptions& o){
	std::vector<RunResult> out(static_cast<size_t>(o.runs));
	int nt = o.threads > 0 ? o.threads : static_cast<int>(std::min(8u, std::max(1u, std::thread::hardware_concurrency())));
	nt = std::max(1, std::min(nt, o.runs));
	std::atomic<int> next{0};
	auto worker = [&]() {
					  for(;;){
						  const int i = next.fetch_add(1);
						  if(i >= o.runs) return;
						  out[static_cast<size_t>(i)] = o.run_fn ? o.run_fn(res, runSeed(o.seed, i), i < o.timeline_runs)
						                     : runPlannerEngine(res, runSeed(o.seed, i), i < o.timeline_runs);
					  }
				  };
	if(nt == 1){
		worker();
	}else{
		std::vector<std::thread> th;
		for(int i = 0; i < nt; ++i) th.emplace_back(worker);
		for(auto& t : th) t.join();
	}
	return out;
}

Summary summarize(const std::vector<RunResult>& r){
	Summary s;
	s.runs = static_cast<int>(r.size());
	if(r.empty()) return s;
	std::vector<double> sc;
	s.idle_hist.assign(13, 0);
	for(const auto& x : r){
		sc.push_back(x.score);
		s.mean += x.score;
		s.transfer += x.transfer;
		s.earth += x.earth;
		s.sky += x.sky;
		s.mustika += x.mustika;
		s.p_mandate += x.mandate;
		s.p_mustika += x.mustika_done;
		s.towers_l1 += x.towers_l1;
		s.towers_l2 += x.towers_l2;
		s.sky_tops += x.sky_tops;
		s.idle_mean += x.idle_s;
		s.actions += x.actions;
		s.failures += x.failures;
		s.retries += x.retries;
		s.blocked += x.blocked;
		s.violations += x.violations;
		for(const auto& m : x.violation_msgs)
			if(s.violation_msgs.size() < 5) s.violation_msgs.push_back(m);
		s.idle_hist[static_cast<size_t>(std::min(12, static_cast<int>(x.idle_s / 5.0)))]++;
	}
	const double n = s.runs;
	for(double* p : {&s.mean, &s.transfer, &s.earth, &s.sky, &s.mustika, &s.p_mandate, &s.p_mustika, &s.towers_l1,
	                 &s.towers_l2, &s.sky_tops, &s.idle_mean, &s.actions, &s.failures, &s.retries, &s.blocked})
		*p /= n;
	double v = 0;
	for(double x : sc) v += (x - s.mean) * (x - s.mean);
	s.std = std::sqrt(v / n);
	std::sort(sc.begin(), sc.end());
	s.min = sc.front();
	s.max = sc.back();
	auto pct = [&](double p) {
				   const double pos = p * (sc.size() - 1);
				   const size_t lo = static_cast<size_t>(pos);
				   const size_t hi = std::min(lo + 1, sc.size() - 1);
				   return sc[lo] + (pos - lo) * (sc[hi] - sc[lo]);
			   };
	s.p10 = pct(0.10);
	s.p50 = pct(0.50);
	s.p90 = pct(0.90);
	return s;
}

void writeSummaryJson(std::ostream& os, const SummaryMeta& m, const Summary& s, int indent){
	const std::string p(static_cast<size_t>(indent), ' ');
	auto num = [](double v) { return fmt("%.4f", v); };
	os << p << "{\n";
	os << p << "  \"scenario\": \"" << m.scenario << "\",\n";
	os << p << "  \"strategy\": \"" << m.strategy << "\",\n";
	os << p << "  \"engine\": \"" << m.engine << "\",\n";
	os << p << "  \"team\": \"" << m.team << "\",\n";
	os << p << "  \"max_tier\": \"" << m.max_tier << "\",\n";
	os << p << "  \"depth\": " << m.depth << ",\n";
	os << p << "  \"beam\": " << m.beam << ",\n";
	os << p << "  \"seed\": " << m.seed << ",\n";
	os << p << "  \"runs\": " << s.runs << ",\n";
	os << p << "  \"score\": {\"mean\": " << num(s.mean) << ", \"std\": " << num(s.std) << ", \"min\": " << num(s.min)
	   << ", \"p10\": " << num(s.p10) << ", \"p50\": " << num(s.p50) << ", \"p90\": " << num(s.p90) << ", \"max\": "
	   << num(s.max) << "},\n";
	os << p << "  \"breakdown\": {\"transfer\": " << num(s.transfer) << ", \"earth\": " << num(s.earth) << ", \"sky\": "
	   << num(s.sky) << ", \"mustika\": " << num(s.mustika) << "},\n";
	os << p << "  \"p_mandate\": " << num(s.p_mandate) << ",\n";
	os << p << "  \"p_mustika\": " << num(s.p_mustika) << ",\n";
	os << p << "  \"towers_mean\": {\"L1\": " << num(s.towers_l1) << ", \"L2\": " << num(s.towers_l2) << "},\n";
	os << p << "  \"sky_tops_mean\": " << num(s.sky_tops) << ",\n";
	os << p << "  \"idle_s_mean\": " << num(s.idle_mean) << ",\n";
	os << p << "  \"idle_hist_5s\": [";
	for(size_t i = 0; i < s.idle_hist.size(); ++i) os << (i ? ", " : "") << s.idle_hist[i];
	os << "],\n";
	os << p << "  \"actions_mean\": " << num(s.actions) << ",\n";
	os << p << "  \"failures_mean\": " << num(s.failures) << ",\n";
	os << p << "  \"retries_mean\": " << num(s.retries) << ",\n";
	os << p << "  \"blocked_mean\": " << num(s.blocked) << ",\n";
	os << p << "  \"violations\": " << s.violations << "\n";
	os << p << "}";
}

void writeTimelineCsv(std::ostream& os, const std::vector<RunResult>& runs, int max_runs){
	os << "run,t,actor,action,poi,duration,success,score_after\n";
	for(int i = 0; i < max_runs && i < static_cast<int>(runs.size()); ++i)
		for(const auto& r : runs[static_cast<size_t>(i)].timeline){
			os << i << ',' << fmt("%.3f", r.t) << ',' << r.actor << ',';
			csvField(os, r.action);
			os << ',';
			csvField(os, r.poi);
			os << ',' << fmt("%.3f", r.duration) << ',' << (r.success ? 1 : 0) << ',' << r.score_after << '\n';
		}
}

// ---- sweep registry ---------------------------------------------------------

namespace {
using Setter = std::function<void (ResourceSpec&, double)>;
const std::map<std::string, Setter>& registry(){
	static const std::map<std::string, Setter> m = [] {
													   std::map<std::string, Setter> r;
#define PL(name) r["planner." #name] = [](ResourceSpec& s, double v) { s.planner.name = v; }; \
		r["planner.weights." #name] = r["planner." #name];
													   PL(endgame_margin_s) PL(park_window_s) PL(eps_s) PL(w_partial) PL(w_mandate) PL(p_mustika) PL(p_mustika_held)
													   PL(t_mustika_chain_s) PL(t_mustika_held_s) PL(w_mandate_progress) PL(w_shared_risk) PL(w_carry_hold)
													   PL(w_carry_end) PL(carry_end_window_s)
#undef PL
													   r["planner.depth"] = [](ResourceSpec& s, double v) { s.planner.depth = static_cast<int>(v); };
													   r["planner.beam"] = [](ResourceSpec& s, double v) { s.planner.beam = static_cast<int>(v); };
													   r["planner.shared_tower_last"] = [](ResourceSpec& s, double v) { s.planner.shared_tower_last = v != 0.0; };
													   r["planner.mandate_margin_towers"] = [](ResourceSpec& s, double v) { s.planner.mandate_margin_towers = static_cast<int>(v); };
													   r["planner.mandate_margin_shared"] = [](ResourceSpec& s, double v) { s.planner.mandate_margin_shared = static_cast<int>(v); };
													   for(int k = 0; k < 3; ++k){
														   const auto f = [k](ResourceSpec& s, double v) { s.planner.partial_bonus[k] = v; };
														   r["planner.partial_bonus." + std::to_string(k)] = f;
														   r["planner.weights.partial_bonus." + std::to_string(k)] = f;
													   }
#define TM(name) r["time." #name] = [](ResourceSpec& s, double v) { s.tm.name = v; };
													   TM(v_max_ground) TM(v_max_L1) TM(v_max_L2) TM(v_ramp) TM(a_max) TM(turn_s) TM(settle_s) TM(stairs_climb_s)
													   TM(pick_one_s) TM(pick_two_s) TM(place_earth_layer0_s) TM(place_earth_layer1_s) TM(place_sky_s) TM(l2_extra_s)
													   TM(climb_up_s) TM(climb_down_s) TM(mustika_handover_s) TM(enshrine_s) TM(p_fail_pick) TM(p_fail_place_earth)
													   TM(p_fail_place_sky) TM(p_fail_climb) TM(tr_first_delivery_s) TM(tr_earth_trip_s) TM(tr_sky_trip_s)
#undef TM
													   r["time.place_scale"] = [](ResourceSpec& s, double v) {
																				   s.tm.place_earth_layer0_s *= v;
																				   s.tm.place_earth_layer1_s *= v;
																				   s.tm.place_sky_s *= v;
																			   };
#define TR(name) r["tr." #name] = [](ResourceSpec& s, double v) { s.scenario.tr.name = v; };
													   TR(first_delivery_s) TR(earth_trip_s) TR(sky_trip_s) TR(reaction_s) TR(jitter_s)
#undef TR
													   r["tr.capacity"] = [](ResourceSpec& s, double v) { s.scenario.tr.capacity = static_cast<int>(v); };
													   r["tr.transfer_cap"] = [](ResourceSpec& s, double v) { s.scenario.tr.transfer_cap = static_cast<int>(v); };
#define OP(name) r["opp." #name] = [](ResourceSpec& s, double v) { s.scenario.opp.name = v; };
													   OP(start_s) OP(build_rate) OP(sky_take_rate) OP(flip_rate) OP(l2_weight)
#undef OP
													   r["opp.enabled"] = [](ResourceSpec& s, double v) { s.scenario.opp.enabled = v != 0.0; };
#define NZ(name) r["noise." #name] = [](ResourceSpec& s, double v) { s.scenario.noise.name = v; };
													   NZ(scale) NZ(sigma_travel) NZ(sigma_pick) NZ(sigma_place) NZ(sigma_climb) NZ(sigma_mustika) NZ(sigma_tr)
													   NZ(retry_penalty_s) NZ(p_fail_mustika) NZ(pick_timeout_s)
#undef NZ
													   r["rules.a1"] = [](ResourceSpec& s, double v) { s.scenario.rules.a1_mandate_allows_opponent_earth = v != 0.0; };
													   r["rules.a2"] = [](ResourceSpec& s, double v) { s.scenario.rules.a2_stack_on_opponent_earth = v != 0.0; };
													   r["rules.a3"] = [](ResourceSpec& s, double v) { s.scenario.rules.a3_earth_on_l2_from_l1 = v != 0.0; };
													   r["rules.mandate_requires_own_sky"] = [](ResourceSpec& s, double v) { s.scenario.rules.mandate_requires_own_sky = v != 0.0; };
													   return r;
												   }();
	return m;
}
} // namespace

bool setSweepParam(ResourceSpec& rs, const std::string& key, double value){
	const auto it = registry().find(key);
	if(it == registry().end()) return false;
	it->second(rs, value);
	return true;
}

std::vector<std::string> sweepKeys(){
	std::vector<std::string> k;
	for(const auto& kv : registry()) k.push_back(kv.first);
	return k;
}
} // namespace brsim
