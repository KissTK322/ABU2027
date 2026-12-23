// BR core rate-greedy task planner (D7.2)
// Robot Club KMITL (RB27) BR team
#include "br_core/task_planner.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <sstream>

#include "br_core/scoring.hpp"

namespace br {

// -----------------------------------------------------------------------------
// planner.yaml
// -----------------------------------------------------------------------------
namespace {

template <typename T>
void readKey(const YAML::Node& n, const char* key, T& out, const std::string& path){
	const YAML::Node v = n[key];
	if(!v) return;
	try{
		out = v.as<T>();
	}catch(const YAML::Exception& e){
		throw std::runtime_error("planner yaml: bad value at '" + path + "." + key + "': " + e.what());
	}
}

Action parseAction(const YAML::Node& n, const std::string& path){
	Action a;
	try{
		a.type = parseActionType(n["type"].as<std::string>());
		if(n["poi"]) a.poi = n["poi"].as<std::string>();
		if(n["e"]) a.n_earth = uint8_t(n["e"].as<int>());
		if(n["s"]) a.n_sky = uint8_t(n["s"].as<int>());
		if(n["wait_s"]) a.wait_s = n["wait_s"].as<double>();
	}catch(const std::exception& e){
		throw std::runtime_error("planner yaml: bad script entry at '" + path + "': " + e.what());
	}
	return a;
}
} // namespace

PlannerParams loadPlannerParams(const std::string& path){
	YAML::Node root;
	try{
		root = YAML::LoadFile(path);
	}catch(const YAML::Exception& e){
		throw std::runtime_error("planner yaml: cannot read '" + path + "': " + e.what());
	}
	PlannerParams p;
	const YAML::Node n = root["planner"] ? root["planner"] : root;
	readKey(n, "strategy", p.strategy, "planner");
	std::string max_tier = toString(p.max_tier);
	readKey(n, "max_tier", max_tier, "planner");
	try{
		p.max_tier = parseMaxTier(max_tier);
	}catch(const std::exception& e){
		throw std::runtime_error(std::string("planner yaml: planner.max_tier: ") + e.what());
	}
	readKey(n, "depth", p.depth, "planner");
	readKey(n, "beam", p.beam, "planner");
	readKey(n, "endgame_margin_s", p.endgame_margin_s, "planner");
	readKey(n, "park_window_s", p.park_window_s, "planner");
	readKey(n, "park_hold_s", p.park_hold_s, "planner");
	readKey(n, "park_resume_value", p.park_resume_value, "planner");
	readKey(n, "eps_s", p.eps_s, "planner");
	readKey(n, "w_partial", p.w_partial, "planner");
	if(n["partial_bonus"]){
		const auto v = n["partial_bonus"].as<std::vector<double> >();
		if(v.size() != 3) throw std::runtime_error("planner yaml: planner.partial_bonus needs 3 values");
		for(int i = 0; i < 3; ++i) p.partial_bonus[i] = v[i];
	}
	readKey(n, "w_mandate", p.w_mandate, "planner");
	readKey(n, "p_mustika", p.p_mustika, "planner");
	readKey(n, "p_mustika_held", p.p_mustika_held, "planner");
	readKey(n, "t_mustika_chain_s", p.t_mustika_chain_s, "planner");
	readKey(n, "t_mustika_held_s", p.t_mustika_held_s, "planner");
	readKey(n, "w_mandate_progress", p.w_mandate_progress, "planner");
	readKey(n, "shared_tower_last", p.shared_tower_last, "planner");
	readKey(n, "mandate_margin_towers", p.mandate_margin_towers, "planner");
	readKey(n, "mandate_margin_shared", p.mandate_margin_shared, "planner");
	readKey(n, "w_shared_risk", p.w_shared_risk, "planner");
	readKey(n, "w_carry_hold", p.w_carry_hold, "planner");
	readKey(n, "w_carry_end", p.w_carry_end, "planner");
	readKey(n, "carry_end_window_s", p.carry_end_window_s, "planner");
	readKey(n, "script_retries", p.script_retries, "planner");
	if(n["script"]){
		int i = 0;
		for(const auto& e : n["script"]) p.script.push_back(parseAction(e, "planner.script[" + std::to_string(i++) + "]"));
	}
	if(const YAML::Node t = n["timing"]){
		ActionTimings& x = p.timing;
		const char* P = "planner.timing";
		readKey(t, "v_ground", x.v_ground, P);
		readKey(t, "v_L1", x.v_L1, P);
		readKey(t, "v_L2", x.v_L2, P);
		readKey(t, "pick1_s", x.pick1_s, P);
		readKey(t, "pick2_s", x.pick2_s, P);
		readKey(t, "place_e0_s", x.place_e0_s, P);
		readKey(t, "place_e1_s", x.place_e1_s, P);
		readKey(t, "place_s_s", x.place_s_s, P);
		readKey(t, "place_l2_extra_s", x.place_l2_extra_s, P);
		readKey(t, "climb_up_s", x.climb_up_s, P);
		readKey(t, "climb_down_s", x.climb_down_s, P);
		readKey(t, "mustika_handover_s", x.mustika_handover_s, P);
		readKey(t, "mustika_enshrine_s", x.mustika_enshrine_s, P);
		readKey(t, "mustika_fetch_s", x.mustika_fetch_s, P);
		readKey(t, "mustika_busy_extra_s", x.mustika_busy_extra_s, P);
		readKey(t, "tr_stock_target", x.tr_stock_target, P);
		readKey(t, "park_s", x.park_s, P);
		readKey(t, "tr_first_delivery_s", x.tr_first_delivery_s, P);
		readKey(t, "tr_earth_trip_s", x.tr_earth_trip_s, P);
		readKey(t, "tr_sky_trip_s", x.tr_sky_trip_s, P);
		readKey(t, "max_pick_wait_s", x.max_pick_wait_s, P);
		readKey(t, "p_fail_pick", x.p_fail_pick, P);
		readKey(t, "p_fail_place_e", x.p_fail_place_e, P);
		readKey(t, "p_fail_place_s", x.p_fail_place_s, P);
		readKey(t, "p_fail_climb", x.p_fail_climb, P);
	}
	if(p.strategy != "greedy" && p.strategy != "lookahead" && p.strategy != "script" && p.strategy != "script+greedy")
		throw std::runtime_error("planner yaml: planner.strategy '" + p.strategy +
			"' (expected greedy, lookahead, script or script+greedy)");
	if(p.depth < 1 || p.beam < 1) throw std::runtime_error("planner yaml: planner.depth and planner.beam must be >= 1");
	if(p.mandate_margin_towers < 0 || p.mandate_margin_shared < 0)
		throw std::runtime_error("planner yaml: planner.mandate_margin_* must be >= 0");
	return p;
}

// -----------------------------------------------------------------------------
// planner
// -----------------------------------------------------------------------------
TaskPlanner::TaskPlanner(PlannerParams params, const ActionModel& model) : params_(std::move(params)), model_(model){}

bool TaskPlanner::mandateSafe(const WorldState& w) const {
	const RuleOptions& rules = model_.rules();
	if(!mandateMet(w, w.team, rules)) return false;
	if(params_.mandate_margin_towers == 0 && params_.mandate_margin_shared == 0) return true;
	const MandateCount c = countMandateTowers(w, w.team, rules);
	return c.towers >= 2 + params_.mandate_margin_towers && c.shared >= 1 + params_.mandate_margin_shared;
}

double TaskPlanner::leafHeuristic(const WorldState& w) const {
	const PlannerParams& P = params_;
	const double left = w.t_end - w.t;
	double h = 0.0;
	const bool l2 = model_.rules().l2Allowed();

	for(const auto& s : w.spots){
		if(s.tier == Tier::L2 && !l2) continue;
		if(!s.accessible || s.height < 1 || s.height > 2) continue;
		if(s.layer[0].type != BlockType::Earth || s.layer[0].team != w.team) continue;
		const double need = (3 - s.height) * 4.0 + 4.0; // rough finishing time
		if(left > need + P.endgame_margin_s) h += P.w_partial * P.partial_bonus[s.height];
		if(s.contested) h -= P.w_shared_risk;
	}

	const bool held = w.br.mustika || w.mustika == MustikaState::CarriedByBR;
	const bool mandate_ok = held ? mandateMet(w, w.team, model_.rules()) : mandateSafe(w);
	if(!l2){
		// max_tier L1: the mandate gives no points by itself, no Mustika terms
	}else if(w.mustika != MustikaState::Enshrined && w.mustika != MustikaState::Invalid && mandate_ok){
		const double need = held ? P.t_mustika_held_s : P.t_mustika_chain_s;
		if(left > need) h += P.w_mandate * 250.0 * (held ? P.p_mustika_held : P.p_mustika);
	}else if(!mandate_ok){
		const MandateCount c = countMandateTowers(w, w.team, model_.rules());
		h += P.w_mandate_progress * (std::min(c.towers, 2) * 0.5 + (c.shared >= 1 ? 0.5 : 0.0));
	}

	const double f = P.carry_end_window_s > 0 ? std::clamp(left / P.carry_end_window_s, 0.0, 1.0) : 1.0;
	// A carried Earth is worth holding; a carried Sky only if a tower of ours waits for it.
	bool sky_wanted = false;
	for(const auto& sp : w.spots)
		if(sp.accessible && sp.height == 2 && sp.layer[0].team == w.team && (l2 || sp.tier != Tier::L2)) sky_wanted = true;
	int useful = 0;
	for(uint8_t i = 0; i < w.br.n_carry; ++i)
		if(w.br.carry[i] == BlockType::Earth || sky_wanted) ++useful;
	h += useful * P.w_carry_hold * f - w.br.n_carry * P.w_carry_end * (1.0 - f);
	return h;
}

namespace {

// Opponent cannot reach our exclusive area, so a tower there keeps our colour on top.
// A shared tower can be flipped unseen. If it is the last tower of the mandate, the
// mandate is latched when we place its Sky. So shared Sky waits for an exclusive tower.
bool sharedSkyAllowed(const WorldState& w, const RuleOptions& rules){
	if(w.mandate_met) return true;
	const MandateCount c = countMandateTowers(w, w.team, rules);
	return c.towers - c.shared >= 1;
}

bool completesSharedTower(const WorldState& w, const Action& a){
	if(a.type != ActionType::Place) return false;
	const Spot* s = findSpot(w, a.poi);
	return s && s->shared && nextLayerNeeds(*s) == BlockType::Sky;
}

struct Cand {
	Action a;
	WorldState w;
	double dur = 0;
	double ratio = 0;
	bool shared = false;
};

bool tieLess(const Cand& x, const Cand& y){ // deterministic tie-break (D7.2)
	if(std::fabs(x.dur - y.dur) > 1e-9) return x.dur < y.dur;
	if(x.shared != y.shared) return !x.shared;
	if(x.a.poi != y.a.poi) return x.a.poi < y.a.poi;
	if(x.a.type != y.a.type) return x.a.type < y.a.type;
	if(x.a.n_earth != y.a.n_earth) return x.a.n_earth < y.a.n_earth;
	return x.a.n_sky < y.a.n_sky;
}
} // namespace

struct TaskPlanner::Best {
	bool have = false;
	double value = 0;
	Cand first; // only a, dur, shared used
	std::vector<Action> plan;
	int nodes = 0;
};

Decision TaskPlanner::parkDecision(const WorldState& w, const std::string& why) const {
	Decision d;
	d.action.type = ActionType::Park;
	d.plan = {d.action};
	d.value = 0.0;
	d.why = why + " (t_left=" + std::to_string(w.t_end - w.t) + ", carry=" + std::to_string(int(w.br.n_carry)) + ")";
	return d;
}

Decision TaskPlanner::searchDecision(const WorldState& root, int depth){
	const PlannerParams& P = params_;
	const double t_limit = root.t_end - P.endgame_margin_s;
	const double root_val = scoreFor(root, root.team, model_.rules()).total() + leafHeuristic(root);
	Best best;

	struct Rec {
		const TaskPlanner* self;
		const WorldState& root;
		double root_val, t_limit;
		int beam;
		Best& best;
		std::vector<Action> plan;

		std::vector<Cand> expand(const WorldState& cur) const {
			const PlannerParams& P = self->params_;
			const ActionModel& m = self->model_;
			std::vector<Action> acts = m.candidates(cur);
			if(m.rules().l2Allowed() && P.shared_tower_last && !sharedSkyAllowed(cur, m.rules())) // only the mandate needs it
				acts.erase(std::remove_if(acts.begin(), acts.end(),
					[&cur](const Action& x) { return completesSharedTower(cur, x); }), acts.end());
			if(!self->mandateSafe(cur)) // no Mustika call without the spare towers
				acts.erase(std::remove_if(acts.begin(), acts.end(),
					[](const Action& x) { return x.type == ActionType::GetMustika; }), acts.end());
			if(cur.t_end - cur.t <= P.park_window_s){
				Action pk;
				pk.type = ActionType::Park;
				acts.push_back(pk);
			}
			std::vector<Cand> out;
			const double v0 = scoreFor(cur, cur.team, m.rules()).total() + self->leafHeuristic(cur);
			for(const Action& a : acts){
				Cand c;
				c.a = a;
				c.dur = m.expectedDuration(cur, a);
				if(c.dur < 0) continue;
				if(a.type != ActionType::Park && cur.t + c.dur > t_limit) continue;
				c.w = m.applyAssumedSuccess(cur, a);
				const Spot* s = a.type == ActionType::Place ? findSpot(cur, a.poi) : nullptr;
				c.shared = s && s->shared;
				const double v = scoreFor(c.w, c.w.team, m.rules()).total() + self->leafHeuristic(c.w);
				c.ratio = (v - v0) / std::max(c.dur, 1e-3);
				out.push_back(std::move(c));
			}
			std::stable_sort(out.begin(), out.end(), [](const Cand& x, const Cand& y) {
					if(std::fabs(x.ratio - y.ratio) > 1e-9) return x.ratio > y.ratio;
					return tieLess(x, y);
				});
			if(int(out.size()) > beam) out.resize(beam);
			return out;
		}

		void run(const WorldState& cur, int depth_left, double p_acc, const Cand* first){
			std::vector<Cand> kids = expand(cur);
			for(Cand& c : kids){
				++best.nodes;
				plan.push_back(c.a);
				const Cand& f = first ? *first : c;
				const double p = p_acc * self->model_.successProbability(cur, c.a);
				const double gain = scoreFor(c.w, c.w.team, self->model_.rules()).total() + self->leafHeuristic(c.w) - root_val;
				const double value = gain / (c.w.t - root.t + self->params_.eps_s) * p;
				bool take = !best.have || value > best.value + 1e-9;
				if(!take && best.have && std::fabs(value - best.value) <= 1e-9) take = tieLess(f, best.first);
				if(take){
					best.have = true;
					best.value = value;
					best.first.a = f.a;
					best.first.dur = f.dur;
					best.first.shared = f.shared;
					best.plan = plan;
				}
				if(depth_left > 1 && c.a.type != ActionType::Park) run(c.w, depth_left - 1, p, &f);
				plan.pop_back();
			}
		}
	};

	Rec rec{this, root, root_val, t_limit, P.beam, best, {}};
	rec.run(root, depth, 1.0, nullptr);

	Decision d;
	d.nodes = best.nodes;
	if(!best.have){
		if(root.t_end - root.t <= P.park_window_s || root.br.n_carry > 0){
			d = parkDecision(root, "no feasible action");
		}else{
			d.action.type = ActionType::Wait;
			d.action.wait_s = 1.0;
			d.plan = {d.action};
			d.why = "no feasible action: wait";
		}
		return d;
	}
	// A climb that wins no points is not worth it. Depth 1 cannot see past the climb
	const ActionType first = best.plan.front().type;
	const bool idle_climb = depth > 1 && best.value < 1e-9 && (first == ActionType::ClimbUp || first == ActionType::ClimbDown);
	if(best.value < -1e-9 || idle_climb){  // nothing productive left: stand down
		d = parkDecision(root, "no sequence with positive value");
		d.nodes = best.nodes;
		return d;
	}
	d.action = best.plan.front();
	d.plan = best.plan;
	d.value = best.value;
	std::ostringstream os;
	os << P.strategy << " d=" << depth << ": " << describe(d.action) << " v=" << best.value << " plan=[";
	for(size_t i = 0; i < d.plan.size(); ++i) os << (i ? " " : "") << describe(d.plan[i]);
	os << "] nodes=" << best.nodes;
	d.why = os.str();
	return d;
}

Decision TaskPlanner::scriptDecision(const WorldState& w, bool fallback_greedy){
	while(script_idx_ < params_.script.size()){
		const Action& a = params_.script[script_idx_];
		const bool ok = checkLegal(w, a, model_.rules()).ok && model_.expectedDuration(w, a) >= 0 &&
		                w.t + model_.expectedDuration(w, a) <= w.t_end - params_.endgame_margin_s;
		if(ok){
			Decision d;
			d.action = a;
			d.plan = {a};
			d.why = "script[" + std::to_string(script_idx_) + "]: " + describe(a);
			return d;
		}
		++script_idx_; // skip an action that is illegal or no longer fits
		script_fails_ = 0;
	}
	if(fallback_greedy){
		Decision d = searchDecision(w, 1);
		d.why = "script done -> " + d.why;
		return d;
	}
	if(w.t_end - w.t <= params_.park_window_s || w.br.n_carry > 0) return parkDecision(w, "script exhausted");
	Decision d;
	d.action.type = ActionType::Wait;
	d.action.wait_s = 1.0;
	d.plan = {d.action};
	d.why = "script exhausted: wait";
	return d;
}

void TaskPlanner::actionFinished(bool success){
	if(success){
		++script_idx_;
		script_fails_ = 0;
	}else if(++script_fails_ > params_.script_retries){
		++script_idx_;
		script_fails_ = 0;
	}
}

Decision TaskPlanner::decideInner(const WorldState& w){
	if(w.t_end - w.t <= params_.endgame_margin_s) return parkDecision(w, "endgame");
	const std::string& s = params_.strategy;
	if(s == "script") return scriptDecision(w, false);
	if(s == "script+greedy") return scriptDecision(w, true);
	const int depth = (s == "greedy") ? 1 : std::max(1, params_.depth);
	return searchDecision(w, depth);
}

Decision TaskPlanner::decide(const WorldState& w){
	if(holding_ && w.t < hold_t0_) holding_ = false; // time went backwards (new match / reset)
	if(holding_ && w.t >= hold_until_) holding_ = false;
	Decision d = decideInner(w);
	const bool stand_down = d.action.type == ActionType::Park || (holding_ && d.value <= params_.park_resume_value);
	if(!stand_down){
		holding_ = false;
		d.duration_s = d.action.type == ActionType::Wait ? std::max(0.0, d.action.wait_s) : std::max(0.0, model_.expectedDuration(w, d.action));
		return d;
	}
	if(holding_){  // keep standing down: Wait out the rest of the hold instead of re-issuing Park every tick
		Decision h;
		h.action.type = ActionType::Wait;
		h.action.wait_s = std::max(0.0, hold_until_ - w.t);
		h.plan = {h.action};
		h.duration_s = h.action.wait_s;
		h.hold = true;
		h.nodes = d.nodes;
		h.why = "hold after park until t=" + std::to_string(hold_until_) + " (" + d.why + ")";
		return h;
	}
	// First Park of a stand-down: hold park_hold_s, or to the end of the match in endgame
	// (a hold that ends inside the endgame margin is stretched to the end)
	double hold = std::max(params_.park_hold_s, 0.0);
	if(w.t + hold + params_.endgame_margin_s >= w.t_end) hold = std::max(0.0, w.t_end - w.t);
	holding_ = hold > 0.0;
	hold_t0_ = w.t;
	hold_until_ = w.t + hold;
	d.action.type = ActionType::Park;
	d.duration_s = model_.expectedDuration(w, d.action);
	if(d.duration_s < 0) d.duration_s = model_.timings().park_s;
	return d;
}
} // namespace br
