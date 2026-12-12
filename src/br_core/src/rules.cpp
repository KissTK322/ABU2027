// BR core rule flags, mandate and legality checks
// Robot Club KMITL (RB27) BR team
#include "br_core/rules.hpp"

#include <stdexcept>

namespace br {

Tier parseMaxTier(const std::string& s){
	if(s == "L1" || s == "l1") return Tier::L1;
	if(s == "L2" || s == "l2") return Tier::L2;
	throw std::runtime_error("max_tier must be L1 or L2, got '" + s + "'");
}

bool isMandateTower(const Spot& s, Team team, const RuleOptions& opt){
	if(!isCompleteTower(s)) return false;
	if(!opt.a1_mandate_allows_opponent_earth){
		if(s.layer[0].team != team || s.layer[1].team != team) return false;
	}
	if(opt.mandate_requires_own_sky && s.layer[2].team != team) return false;
	return true;
}

MandateCount countMandateTowers(const WorldState& w, Team team, const RuleOptions& opt){
	MandateCount c;
	for(const auto& s : w.spots){
		if(!isMandateTower(s, team, opt)) continue;
		++c.towers;
		if(s.shared) ++c.shared;
	}
	return c;
}

bool mandateMet(const WorldState& w, Team team, const RuleOptions& opt){
	if(team == w.team && w.mandate_met) return true;
	const MandateCount c = countMandateTowers(w, team, opt);
	return c.towers >= 2 && c.shared >= 1;
}

bool updateMandate(WorldState& w, const RuleOptions& opt){
	if(!w.mandate_met && mandateMet(w, w.team, opt)){
		w.mandate_met = true;
		touch(w);
	}
	return w.mandate_met;
}

namespace {

Legality no(const std::string& why){ return Legality{false, why}; }

bool holdsMustika(const WorldState& w){ return w.br.mustika || w.mustika == MustikaState::CarriedByBR; }
} // namespace

Legality checkLegal(const WorldState& w, const Action& a, const RuleOptions& opt){
	switch(a.type){
		case ActionType::EnterL1:
			if(w.br.tier != Tier::Ground) return no("EnterL1: BR is not on the ground");
			return {};

		case ActionType::GoPick: {
			if(holdsMustika(w)) return no("GoPick: BR holds the Mustika (cannot carry a block)");
			const int want = a.n_earth + a.n_sky;
			if(want <= 0) return no("GoPick: nothing requested");
			if(w.br.n_carry + want > opt.carry_limit_br)
				return no("GoPick: carry limit " + std::to_string(opt.carry_limit_br) + " exceeded");
			return {};
		}

		case ActionType::Place: {
			if(holdsMustika(w)) return no("Place: BR holds the Mustika");
			if(w.br.tier == Tier::Ground) return no("Place: BR is on the ground (no Building Spot there)");
			const Spot* s = findSpot(w, a.poi);
			if(!s) return no("Place: unknown spot '" + a.poi + "'");
			if(!s->accessible) return no("Place: spot '" + a.poi + "' is not accessible (opponent exclusive)");
			if(s->tier == Tier::L2 && !opt.l2Allowed()) return no("Place: spot '" + a.poi + "' is on L2 (max_tier is L1)");
			const BlockType need = nextLayerNeeds(*s);
			if(need == BlockType::None) return no("Place: tower on '" + a.poi + "' is already complete");
			if(!carries(w.br, need))
				return no(std::string("Place: layer ") + std::to_string(s->height) + " needs " + toString(need) +
					" but the BR does not carry one (sequence E, E, S)");
			if(need == BlockType::Sky && s->tier == Tier::L2 && w.br.tier != Tier::L2)
				return no("Place: Sky on an L2 spot needs the BR on L2 (RS 3.3.6)");
			if(need == BlockType::Earth && s->tier == Tier::L2 && w.br.tier != Tier::L2 &&
			   !opt.a3_earth_on_l2_from_l1)
				return no("Place: Earth on an L2 spot from L1 is not allowed (A3)");
			// opponent Earth is stackable only in a shared area, and only with A2
			if(!opt.a2_stack_on_opponent_earth || !s->shared){
				for(uint8_t i = 0; i < s->height; ++i)
					if(s->layer[i].type == BlockType::Earth && s->layer[i].team != w.team)
						return no("Place: spot '" + a.poi + "' holds an opponent Earth block (A2)");
			}
			return {};
		}

		case ActionType::ClimbUp:
			if(!opt.l2Allowed()) return no("ClimbUp: max_tier is L1 (no L2)");
			if(w.br.tier != Tier::L1) return no("ClimbUp: BR is not on L1");
			return {};
		case ActionType::ClimbDown:
			if(w.br.tier != Tier::L2) return no("ClimbDown: BR is not on L2");
			return {};

		case ActionType::GetMustika:
			if(!opt.l2Allowed()) return no("GetMustika: max_tier is L1 (the Mustika needs L2)");
			if(!mandateMet(w, w.team, opt)) return no("GetMustika: Sanctuary Mandate not met");
			if(w.br.n_carry != 0) return no("GetMustika: BR carries a block");
			if(holdsMustika(w)) return no("GetMustika: BR already holds the Mustika");
			if(w.mustika == MustikaState::Enshrined || w.mustika == MustikaState::Invalid)
				return no("GetMustika: no Mustika available (enshrined or invalid)");
			return {};

		case ActionType::Enshrine:
			if(!opt.l2Allowed()) return no("Enshrine: max_tier is L1 (the Central Pillar is on L2)");
			if(!holdsMustika(w)) return no("Enshrine: BR does not hold the Mustika");
			if(w.br.tier != Tier::L2) return no("Enshrine: the Central Pillar is on L2");
			return {};

		case ActionType::Wait:
		case ActionType::Park:
			return {};
	}
	return no("unknown action");
}
} // namespace br
