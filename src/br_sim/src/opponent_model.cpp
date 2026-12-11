// BR sim opponent alliance model
// Robot Club KMITL (RB27) BR team
#include "opponent_model.hpp"

#include <vector>

namespace brsim {

OpponentModel::OpponentModel(const OppCfg& cfg, br::Team ours, uint64_t seed) : cfg_(cfg), ours_(ours), rng_(seed){
	if(cfg_.enabled) schedule(cfg_.start_s);
}

void OpponentModel::schedule(double from){
	const double rate = cfg_.build_rate + cfg_.sky_take_rate + cfg_.flip_rate;
	const double dt = rng_.expo(rate);
	next_t_ = std::isfinite(dt) ? from + dt : INFINITY;
}

std::string OpponentModel::fire(br::WorldState& w){
	const double now = next_t_;
	const double rate = cfg_.build_rate + cfg_.sky_take_rate + cfg_.flip_rate;
	const double pick = rng_.u() * rate;
	const br::Team opp = br::opponentOf(ours_);
	std::string what;
	if(pick < cfg_.build_rate){
		std::vector<br::Spot*> el;
		std::vector<double> wt;
		double tot = 0;
		for(auto& s : w.spots){
			if(!s.shared || s.height >= 3) continue;
			if(s.height > 0 && s.layer[0].team != opp) continue; // never overlay our Earth
			el.push_back(&s);
			wt.push_back(s.tier == br::Tier::L2 ? cfg_.l2_weight : 1.0);
			tot += wt.back();
		}
		if(!el.empty() && tot > 0){
			double x = rng_.u() * tot;
			size_t k = 0;
			while(k + 1 < el.size() && x >= wt[k]) x -= wt[k++];
			br::Spot& s = *el[k];
			const br::BlockType need = br::nextLayerNeeds(s);
			if(need == br::BlockType::Sky && w.sky_left_shared <= 0){
				what = "";
			}else{
				if(need == br::BlockType::Sky) --w.sky_left_shared;
				br::pushLayer(s, need, opp);
				br::touch(w);
				what = std::string("build(") + s.id + "," + br::toString(need) + ")";
			}
		}
	}else if(pick < cfg_.build_rate + cfg_.sky_take_rate){
		if(w.sky_left_shared > 0){
			--w.sky_left_shared;
			what = "take_sky";
		}
	}else{
		std::vector<br::Spot*> el;
		for(auto& s : w.spots)
			if(s.shared && s.height == 3 && s.layer[2].type == br::BlockType::Sky && s.layer[2].team == ours_) el.push_back(&s);
		if(!el.empty()){
			br::Spot& s = *el[static_cast<size_t>(rng_.index(static_cast<int>(el.size())))];
			s.layer[2].team = opp;
			br::touch(w);
			what = "flip(" + s.id + ")";
		}
	}
	schedule(now);
	return what;
}
} // namespace brsim
