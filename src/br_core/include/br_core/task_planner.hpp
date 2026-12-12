#ifndef BR_CORE_TASK_PLANNER_HPP
#define BR_CORE_TASK_PLANNER_HPP
// rate-greedy receding-horizon planner (D7.2).

#include <string>
#include <vector>

#include "br_core/action_model.hpp"

namespace br {

struct PlannerParams {
	// Highest tier the BR plays, L1 or L2. The one setting (copied to RuleOptions).
	// L1: no climb, no L2 spots, no Mustika, no mandate or L2 heuristic terms.
	Tier max_tier = Tier::L1;
	std::string strategy = "lookahead"; // greedy | lookahead | script | script+greedy
	int depth = 3;                     // D (lookahead); greedy always uses 1
	int beam = 8;                      // B
	double endgame_margin_s = 6.0;     // every step must end before t_end - margin
	double park_window_s = 12.0;       // Park is offered as a candidate when this little time is left
	double park_hold_s = 5.0;          // after a Park decision (not in the endgame) the planner answers Wait for this long
	double park_resume_value = 0.05;   // hysteresis: leave the hold only for a plan worth more than this (points/s)
	double eps_s = 1.0;                // eps in V = gain / (dt + eps)
	// leaf heuristic H(s)
	double w_partial = 1.0;            // scales partial_bonus (started towers that can still be finished)
	double partial_bonus[3] = {0.0, 5.0, 15.0}; // by tower height 0, 1, 2 (points)
	double w_mandate = 1.0;            // * 250 * P_mustika
	double p_mustika = 0.5;            // P(Mustika scored | mandate met, enough time, not held)
	double p_mustika_held = 0.9;       // same while the BR holds the Mustika
	double t_mustika_chain_s = 45.0;   // time needed from "nothing held" (fetch + handover + climb + enshrine)
	double t_mustika_held_s = 20.0;    // time needed once held
	double w_mandate_progress = 10.0;  // (towers/2 capped + 0.5 if a shared tower) while mandate unmet
	// BR cannot see flips of its Sky tops on shared spots. Rules against illegal GetMustika:
	// shared_tower_last: finish an exclusive tower before the Sky of a shared one
	// margin: GetMustika needs 2 + margin_towers own towers, 1 + margin_shared shared
	bool shared_tower_last = true;
	int mandate_margin_towers = 0;
	int mandate_margin_shared = 0;
	double w_shared_risk = 5.0;        // per started own tower on a contested spot
	double w_carry_hold = 4.0;         // per block carried while time remains (potential value)
	double w_carry_end = 8.0;          // per block carried near the end (scores nothing)
	double carry_end_window_s = 25.0;
	// script strategies
	std::vector<Action> script;
	int script_retries = 2;            // failed attempts before a scripted action is skipped
	ActionTimings timing;
};

// Loads planner.yaml (all keys optional, defaults above). Throws std::runtime_error
// with the key path on a type or schema error.
PlannerParams loadPlannerParams(const std::string& path);

struct Decision {
	Action action;
	double value = 0.0;         // points per second (times success probability)
	std::vector<Action> plan;   // best sequence, plan[0] == action
	std::string why;
	int nodes = 0;              // expanded search nodes (diagnostics)
	double duration_s = 0.0;    // expected duration of `action` (Wait: wait_s; Park: park_s on the first Park, then
	                            // Wait until the hold ends / the match ends)
	bool hold = false;          // true while the planner holds a previous Park decision (action is Wait)
};

class TaskPlanner {
	public:
	TaskPlanner(PlannerParams params, const ActionModel& model);

	// Same world gives the same decision. Script strategies keep a cursor, see
	// actionFinished().
	Decision decide(const WorldState& w);

	// Script strategies: tell the result of the last action. Success moves the cursor;
	// failure retries up to `script_retries` times, then skips.
	void actionFinished(bool success);
	void reset(){ script_idx_ = 0; script_fails_ = 0; holding_ = false; hold_until_ = 0.0; hold_t0_ = 0.0; }
	size_t scriptIndex() const { return script_idx_; }

	// Heuristic H(s) (exposed for tests/tuning).
	double leafHeuristic(const WorldState& w) const;
	// Mandate met in the belief and with the margins above (gate for GetMustika).
	bool mandateSafe(const WorldState& w) const;
	const PlannerParams& params() const { return params_; }

	private:
	struct Best;
	Decision decideInner(const WorldState& w);
	Decision searchDecision(const WorldState& w, int depth);
	Decision scriptDecision(const WorldState& w, bool fallback_greedy);
	Decision parkDecision(const WorldState& w, const std::string& why) const;

	PlannerParams params_;
	const ActionModel& model_;
	size_t script_idx_ = 0;
	int script_fails_ = 0;
	bool holding_ = false; // Park hysteresis: a Park was returned and its hold has not expired
	double hold_until_ = 0.0, hold_t0_ = 0.0;
};
} // namespace br

#endif
