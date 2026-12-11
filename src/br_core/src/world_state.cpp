// BR core world state helpers
// Robot Club KMITL (RB27) BR team
#include "br_core/world_state.hpp"

#include <stdexcept>

namespace br {

WorldState makeInitialWorld(std::vector<Spot> spots, Team team){
	WorldState w;
	w.team = team;
	w.spots = std::move(spots);
	return w;
}

WorldState makeInitialWorld(const FieldSpec& spec, Team team){
	if(spec.team() != team)
		throw std::invalid_argument("makeInitialWorld: FieldSpec was loaded for the other team");
	std::vector<Spot> spots;
	for(const auto& p : spec.allPois()){
		if(p.type != "building_spot") continue;
		Spot s;
		s.id = p.id;
		s.tier = p.tier;
		s.shared = p.shared;
		s.accessible = p.accessible;
		s.centre = p.pose;
		spots.push_back(std::move(s));
	}
	WorldState w = makeInitialWorld(std::move(spots), team);
	for(const auto& p : spec.allPois()){
		if(p.type == "start_zone"){
			w.br.pose = p.pose;
			break;
		}
	}
	return w;
}

Spot* findSpot(WorldState& w, const std::string& id){
	for(auto& s : w.spots)
		if(s.id == id) return &s;
	return nullptr;
}

const Spot* findSpot(const WorldState& w, const std::string& id){
	for(const auto& s : w.spots)
		if(s.id == id) return &s;
	return nullptr;
}

bool carries(const BrState& br, BlockType b){
	for(uint8_t i = 0; i < br.n_carry; ++i)
		if(br.carry[i] == b) return true;
	return false;
}

bool addCarry(BrState& br, BlockType b){
	if(b == BlockType::None || br.n_carry >= br.carry.size()) return false;
	br.carry[br.n_carry++] = b;
	return true;
}

bool removeCarry(BrState& br, BlockType b){
	for(uint8_t i = 0; i < br.n_carry; ++i){
		if(br.carry[i] != b) continue;
		for(uint8_t k = i; k + 1 < br.n_carry; ++k) br.carry[k] = br.carry[k + 1];
		br.carry[--br.n_carry] = BlockType::None;
		return true;
	}
	return false;
}

BlockType nextLayerNeeds(const Spot& s){
	if(s.height < 2) return BlockType::Earth;
	if(s.height == 2) return BlockType::Sky;
	return BlockType::None;
}

bool pushLayer(Spot& s, BlockType type, Team team){
	if(type == BlockType::None || nextLayerNeeds(s) != type) return false;
	s.layer[s.height] = LayerBlock{type, team};
	s.top_colour = TopColour::Unknown;
	++s.height;
	return true;
}

bool isCompleteTower(const Spot& s){
	return s.height == 3 && s.layer[0].type == BlockType::Earth && s.layer[1].type == BlockType::Earth &&
	       s.layer[2].type == BlockType::Sky;
}

bool setTopColour(Spot& s, TopColour c){
	if(c == TopColour::Unknown || s.height != 3 || s.layer[2].type != BlockType::Sky) return false;
	const Team seen = c == TopColour::Red ? Team::Red : Team::Blue;
	const bool bChanged = s.top_colour != c || s.layer[2].team != seen;
	s.top_colour = c;
	s.layer[2].team = seen;
	return bChanged;
}
} // namespace br
