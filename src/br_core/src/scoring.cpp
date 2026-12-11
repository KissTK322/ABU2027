// BR core match score
// Robot Club KMITL (RB27) BR team
#include "br_core/scoring.hpp"

namespace br {

ScoreBreakdown scoreFor(const WorldState& w, Team team, const RuleOptions& opt){
	ScoreBreakdown sb;
	if(team == w.team){
		sb.transfer = 5 * w.tr_delivered;
		if(w.mustika == MustikaState::Enshrined && mandateMet(w, team, opt)) sb.mustika = 250;
	}
	for(const auto& s : w.spots){
		const bool l2 = (s.tier == Tier::L2);
		// Walk the layers from the bottom. First layer out of order, and all above it, is void.
		for(uint8_t i = 0; i < s.height && i < 3; ++i){
			const LayerBlock& lb = s.layer[i];
			const BlockType expect = (i < 2) ? BlockType::Earth : BlockType::Sky;
			if(lb.type != expect) break;
			if(lb.team != team) continue;
			if(expect == BlockType::Earth) sb.earth += (i == 0 ? 10 : 20) * (l2 ? 2 : 1);
			else sb.sky += l2 ? 80 : 40;
		}
	}
	return sb;
}
} // namespace br
