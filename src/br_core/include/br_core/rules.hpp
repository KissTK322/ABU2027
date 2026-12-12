#ifndef BR_CORE_RULES_HPP
#define BR_CORE_RULES_HPP
// rule flags, mandate and legality checks (D4.3, D11, RS section 3).

#include <string>

#include "br_core/types.hpp"
#include "br_core/world_state.hpp"

namespace br {

// Rule options of D11. Defaults follow Rulebook V1.1 (docs/rule_questions.md).
// A3: text is silent, so we follow the field spec (`earth_from: [L1, L2]` on L2 spots).
struct RuleOptions {
	// A1: a tower with opponent Earth below our Sky still counts for us. Rulebook V1.1 3.5.7
	bool a1_mandate_allows_opponent_earth = true;
	// A2: BR may stack on opponent Earth, in shared areas only. Rulebook V1.1 8.4
	bool a2_stack_on_opponent_earth = true;
	// A3: Earth on an L2 spot while the BR is on L1. Rulebook V1.1 3.5.4 is silent, we keep
	// true. (Sky on L2 always needs br.tier == L2.)
	bool a3_earth_on_l2_from_l1 = true;
	// A tower counts only while our colour faces up on its Sky. Rulebook V1.1 3.5.7
	bool mandate_requires_own_sky = true;
	int carry_limit_br = 2; // RS 3.4
	// Highest tier the BR plays. L1: no ClimbUp, no Place on L2, no GetMustika, no Enshrine
	// (the Mustika goes on the Central Pillar on L2). L2: all. planner.yaml sets it.
	Tier max_tier = Tier::L1;
	bool l2Allowed() const { return max_tier == Tier::L2; }
};

struct Legality {
	bool ok = true;
	std::string reason; // empty when ok
	explicit operator bool() const { return ok; }
};

// "L1" or "L2" (also l1, l2). Throws std::runtime_error on anything else.
Tier parseMaxTier(const std::string& s);

// True if `s` is a complete tower that counts for `team` under the options.
bool isMandateTower(const Spot& s, Team team, const RuleOptions& opt = {});

// Number of mandate towers of `team`, and how many of them are on shared spots.
struct MandateCount {
	int towers = 0;
	int shared = 0;
};
MandateCount countMandateTowers(const WorldState& w, Team team, const RuleOptions& opt = {});

// Sanctuary Mandate (RS 3.3.4): >= 2 complete towers, one of them on a shared spot.
// Once `w.mandate_met` is latched it stays true for `w.team`.
bool mandateMet(const WorldState& w, Team team, const RuleOptions& opt = {});

// Checks the mandate on the current spots and latches `w.mandate_met`. Returns the
// latch; bumps `w.version` when the latch flips.
bool updateMandate(WorldState& w, const RuleOptions& opt = {});

// Is a macro action legal now (D4.3)? Pure. The simulator calls it on every action.
// Checks (max_tier L1 also rejects ClimbUp, Place on L2, GetMustika, Enshrine):
// carry limit, layer order E, E, S, Sky on L2 needs L2, spot accessible,
// Place needs a tier, opponent Earth (A2), Earth on L2 from L1 (A3), Mustika after it.
Legality checkLegal(const WorldState& w, const Action& a, const RuleOptions& opt = {});
} // namespace br

#endif
