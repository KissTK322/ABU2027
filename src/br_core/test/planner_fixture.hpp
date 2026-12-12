#ifndef BR_CORE_PLANNER_FIXTURE_HPP
#define BR_CORE_PLANNER_FIXTURE_HPP
// Planner test fixture: matrix time table over the field POIs, helpers for hand-made
// worlds

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "br_core/action_model.hpp"
#include "br_core/field_spec.hpp"
#include "br_core/scoring.hpp"
#include "br_core/task_planner.hpp"

namespace brtest {

using namespace br;

// Dense symmetric matrix over the field POIs. Same tier = straight line at tier speed.
// Ground <-> L1 = line to ramp mouth + fixed ramp leg. L1 <-> L2 = line to the climb
// station + climb time + line on L2. Fake climb stations are not nodes (has() is false).
class MatrixTimeTable : public ITimeTable {
	public:
	explicit MatrixTimeTable(const std::vector<PoiRef>& pois){
		std::vector<const PoiRef*> nodes;
		for(const auto& p : pois)
			if(p.type != "climb_station" && p.accessible) nodes.push_back(&p);
		for(const auto* a : nodes)
			for(const auto* b : nodes) m_[a->id][b->id] = compute(*a, *b);
	}
	double time(const std::string& a, const std::string& b) const override {
		auto ia = m_.find(a);
		if(ia == m_.end()) return -1.0;
		auto ib = ia->second.find(b);
		return ib == ia->second.end() ? -1.0 : ib->second;
	}
	bool has(const std::string& id) const override { return m_.count(id) > 0; }

	private:
	static double d(const Pose2& a, const Pose2& b){ return std::hypot(a.x - b.x, a.y - b.y); }
	static double v(Tier t){ return t == Tier::Ground ? 1.5 : t == Tier::L1 ? 1.2 : 0.6; }
	static double compute(const PoiRef& a, const PoiRef& b){
		if(a.id == b.id) return 0.0;
		if(a.tier == b.tier) return d(a.pose, b.pose) / v(a.tier) + 0.5;
		const Pose2 ramp_mouth{4.75, 3.2, 0}, l1_entry{3.5, -1.1, 0}, station{1.95, 0, 0}, landing{1.05, 0, 0};
		if(a.tier > b.tier) return compute(b, a); // symmetric
		if(a.tier == Tier::Ground && b.tier == Tier::L1)
			return d(a.pose, ramp_mouth) / 1.5 + 4.3 / 0.8 + d(l1_entry, b.pose) / 1.2 + 0.5;
		if(a.tier == Tier::L1 && b.tier == Tier::L2)
			return d(a.pose, station) / 1.2 + 6.0 + d(landing, b.pose) / 0.6 + 0.5;
		// ground -> L2: via L1
		return compute(a, PoiRef{"transfer", "", Tier::L1, {3.5, -1.3, 0}, false, true}) + 20.0;
	}
	std::map<std::string, std::map<std::string, double> > m_;
};

inline PlannerParams l2Params(){
	PlannerParams p;
	p.max_tier = Tier::L2; // the existing tests play the full L2 game
	return p;
}

inline RuleOptions rulesFor(const PlannerParams& p){
	RuleOptions r;
	r.max_tier = p.max_tier;
	return r;
}

struct Fixture {
	FieldSpec spec;
	std::vector<PoiRef> pois;
	MatrixTimeTable table;
	PlannerParams params;
	ActionModel model;
	Fixture()
		: spec(FieldSpec::load(std::string(BR_CORE_SOURCE_DIR) + "/config/field_2027.yaml", Team::Blue)),
		pois(poiRefsFromField(spec)),
		table(pois),
		params(l2Params()),
		model(params.timing, table, pois, rulesFor(params)){}
	explicit Fixture(const PlannerParams& p)
		: spec(FieldSpec::load(std::string(BR_CORE_SOURCE_DIR) + "/config/field_2027.yaml", Team::Blue)),
		pois(poiRefsFromField(spec)),
		table(pois),
		params(p),
		model(params.timing, table, pois, rulesFor(params)){}

	WorldState world() const {
		WorldState w = makeInitialWorld(spec, Team::Blue);
		w.br.pose = spec.poi("start_B").pose;
		return w;
	}
	WorldState onL1(Pose2 at = {3.0, -1.3, 0.0}) const {
		WorldState w = world();
		w.br.tier = Tier::L1;
		w.br.entered_L1_once = true;
		w.br.pose = at;
		return w;
	}
};

inline Action act(ActionType t, const std::string& poi = "", int e = 0, int s = 0){
	Action a;
	a.type = t;
	a.poi = poi;
	a.n_earth = uint8_t(e);
	a.n_sky = uint8_t(s);
	return a;
}

inline void carry(WorldState& w, std::initializer_list<BlockType> bs){
	for(BlockType b : bs) addCarry(w.br, b);
}

inline void build(WorldState& w, const std::string& spot, std::initializer_list<BlockType> layers, Team team = Team::Blue){
	Spot* s = findSpot(w, spot);
	for(BlockType b : layers) pushLayer(*s, b, team);
}
} // namespace brtest

#endif
