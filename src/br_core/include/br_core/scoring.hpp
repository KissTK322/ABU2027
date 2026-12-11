#ifndef BR_CORE_SCORING_HPP
#define BR_CORE_SCORING_HPP
// match score from the world state (RS section 3.2, D4.3).

#include "br_core/rules.hpp"
#include "br_core/world_state.hpp"

namespace br {

struct ScoreBreakdown {
	int transfer = 0; // 5 per block delivered into the Transfer Area (own team only)
	int earth = 0;   // 10/20 (L1), 20/40 (L2) per Earth layer placed by the team
	int sky = 0;     // 40 (L1) / 80 (L2) for a Sky on top with the team's colour up
	int mustika = 0; // 250 if enshrined and the mandate is met
	int total() const { return transfer + earth + sky + mustika; }
};

// Score of `team` in the world. Only layers in the right order (E, E, S from bottom)
// count. Transfer and Mustika points are known only for `w.team` (0 for the opponent).
ScoreBreakdown scoreFor(const WorldState& w, Team team, const RuleOptions& opt = {});
} // namespace br

#endif
