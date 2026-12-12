// BR core macro-action model (D7.1)
// Robot Club KMITL (RB27) BR team
#include "br_core/action_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace br {

namespace {
constexpr const char* kTransfer = "transfer";
constexpr const char* kCentralPillar = "central_pillar";
constexpr const char* kStationType = "climb_station";
const double kInf = std::numeric_limits<double>::infinity();

double dist(const Pose2& a, const Pose2& b){ return std::hypot(a.x - b.x, a.y - b.y); }
bool bad(double t){ return !std::isfinite(t) || t < 0.0; }
} // namespace

const char* actionTypeName(ActionType t){
	switch(t){
		case ActionType::EnterL1: return "EnterL1";
		case ActionType::GoPick: return "GoPick";
		case ActionType::Place: return "Place";
		case ActionType::ClimbUp: return "ClimbUp";
		case ActionType::ClimbDown: return "ClimbDown";
		case ActionType::GetMustika: return "GetMustika";
		case ActionType::Enshrine: return "Enshrine";
		case ActionType::Wait: return "Wait";
		case ActionType::Park: return "Park";
	}
	return "?";
}

ActionType parseActionType(const std::string& s){
	static const ActionType all[] = {ActionType::EnterL1,   ActionType::GoPick,    ActionType::Place,
		                             ActionType::ClimbUp,   ActionType::ClimbDown, ActionType::GetMustika,
		                             ActionType::Enshrine,  ActionType::Wait,      ActionType::Park};
	for(ActionType t : all)
		if(s == actionTypeName(t)) return t;
	throw std::runtime_error("unknown action type '" + s + "'");
}

std::string describe(const Action& a){
	std::string s = actionTypeName(a.type);
	switch(a.type){
		case ActionType::GoPick:
			s += "(E" + std::to_string(a.n_earth) + ",S" + std::to_string(a.n_sky) + ")";
			break;
		case ActionType::Place:
			s += "(" + a.poi + ")";
			break;
		case ActionType::Wait:
			s += "(" + std::to_string(a.wait_s) + "s)";
			break;
		default:
			break;
	}
	return s;
}

std::vector<PoiRef> poiRefsFromField(const FieldSpec& spec){
	std::vector<PoiRef> v;
	for(const auto& p : spec.allPois()){
		PoiRef r;
		r.id = p.id;
		r.type = p.type;
		r.tier = p.tier;
		r.pose = p.pose;
		r.shared = p.shared;
		r.accessible = p.accessible;
		v.push_back(std::move(r));
	}
	// Placeholder L1 stations 0.45 m outside the L2 edge (L2 is 3 m square, edge at +-1.5).
	// T4 will replace them with real stations. x sign follows the team's own half.
	const double sx = (spec.team() == Team::Blue) ? 1.0 : -1.0;
	const struct { const char* id; double x, y; } st[] = {{"climb_E", 1.95, 0.0}, {"climb_N", 1.0, 1.95}, {"climb_S", 1.0, -1.95}};
	for(const auto& s : st){
		PoiRef r;
		r.id = s.id;
		r.type = kStationType;
		r.tier = Tier::L1;
		r.pose = Pose2{sx * s.x, s.y, 0.0};
		v.push_back(std::move(r));
	}
	return v;
}

ActionModel::ActionModel(ActionTimings timings, const ITimeTable& table, std::vector<PoiRef> pois, RuleOptions rules)
	: timings_(timings), table_(table), pois_(std::move(pois)), rules_(rules){}

const PoiRef* ActionModel::findPoi(const std::string& id) const {
	for(const auto& p : pois_)
		if(p.id == id) return &p;
	return nullptr;
}

double ActionModel::speed(Tier t) const {
	switch(t){
		case Tier::Ground: return timings_.v_ground;
		case Tier::L1: return timings_.v_L1;
		case Tier::L2: return timings_.v_L2;
	}
	return 1.0;
}

bool ActionModel::reachableNode(const PoiRef& p) const {
	// A table row that is unreachable both ways (all approach cells blocked, or an island)
	// is no good as the BR's "current position": every travel time from it is infinite.
	if(!table_.has(p.id) || p.id == kTransfer || !table_.has(kTransfer)) return true;
	return !bad(table_.time(p.id, kTransfer)) || !bad(table_.time(kTransfer, p.id));
}

const PoiRef* ActionModel::locate(const WorldState& w) const {
	const PoiRef* best = nullptr;
	const PoiRef* best_any = nullptr;
	double bd = kInf, bd_any = kInf;
	for(const auto& p : pois_){
		if(p.tier != w.br.tier || !p.accessible) continue;
		const double d = dist(p.pose, w.br.pose);
		if(d < bd_any - 1e-12){
			bd_any = d;
			best_any = &p;
		}
		if(d < bd - 1e-12 && reachableNode(p)){
			bd = d;
			best = &p;
		}
	}
	return best ? best : best_any; // nearest reachable POI, else the nearest one at all
}

double ActionModel::travelBetween(const PoiRef& from, const std::string& to_id, const PoiRef* to) const {
	if(from.id == to_id) return 0.0;
	if(table_.has(from.id) && table_.has(to_id)) return table_.time(from.id, to_id);
	if(!to) return kInf;
	return dist(from.pose, to->pose) / speed(to->tier);
}

double ActionModel::travel(const WorldState& w, const std::string& to_id) const {
	const PoiRef* to = findPoi(to_id);
	const PoiRef* from = locate(w);
	if(!from) return kInf;
	const double resid = dist(from->pose, w.br.pose) / speed(w.br.tier);
	const double t = travelBetween(*from, to_id, to);
	return bad(t) ? kInf : t + resid;
}

const PoiRef* ActionModel::nearestStation(const WorldState& w) const {
	const PoiRef* best = nullptr;
	double bt = kInf;
	for(const auto& p : pois_){
		if(p.type != kStationType || p.tier != Tier::L1) continue;
		const double t = travel(w, p.id);
		if(t < bt - 1e-12){
			bt = t;
			best = &p;
		}
	}
	return best;
}

double ActionModel::pickWait(const WorldState& w, const Action& a, double arrival_t) const {
	const int me = std::max(0, int(a.n_earth) - int(w.transfer.earth));
	const int ms = std::max(0, int(a.n_sky) - int(w.transfer.sky));
	if(me + ms == 0) return 0.0;
	double wait = me * timings_.tr_earth_trip_s + ms * timings_.tr_sky_trip_s;
	if(w.tr_delivered == 0 && w.transfer.earth == 0 && w.transfer.sky == 0)
		wait = std::max(wait, timings_.tr_first_delivery_s - arrival_t);
	return std::max(0.0, wait);
}

int ActionModel::trQueue(const WorldState& w) const {
	if(w.tr_queue >= 0) return w.tr_queue;
	// Not reported: the TR keeps the Transfer Area stocked to tr_stock_target while storage
	// lasts. Short stock = TR is on a trip, so the Mustika fetch is slower.
	if(w.earth_left_storage + w.sky_left_shared <= 0) return 0;
	return std::max(0, timings_.tr_stock_target - (int(w.transfer.earth) + int(w.transfer.sky)));
}

double ActionModel::mustikaFetch(const WorldState& w) const {
	const int q = trQueue(w);
	if(q <= 0) return timings_.mustika_fetch_s;
	const double trip = 0.5 * (timings_.tr_earth_trip_s + timings_.tr_sky_trip_s);
	return timings_.mustika_fetch_s + timings_.mustika_busy_extra_s + q * trip;
}

double ActionModel::placeTime(const WorldState& /*w*/, const Spot& s) const {
	double t = s.height == 0 ? timings_.place_e0_s : s.height == 1 ? timings_.place_e1_s : timings_.place_s_s;
	if(s.tier == Tier::L2) t += timings_.place_l2_extra_s;
	return t;
}

double ActionModel::expectedDuration(const WorldState& w, const Action& a) const {
	switch(a.type){
		case ActionType::EnterL1: {
			const double t = travel(w, kTransfer);
			return bad(t) ? -1.0 : t;
		}
		case ActionType::GoPick: {
			const double tr = travel(w, kTransfer);
			if(bad(tr)) return -1.0;
			const double handling = (a.n_earth + a.n_sky) >= 2 ? timings_.pick2_s : timings_.pick1_s;
			return tr + pickWait(w, a, w.t + tr) + handling;
		}
		case ActionType::Place: {
			const Spot* s = findSpot(w, a.poi);
			if(!s) return -1.0;
			const double tr = travel(w, a.poi);
			return bad(tr) ? -1.0 : tr + placeTime(w, *s);
		}
		case ActionType::ClimbUp: {
			const PoiRef* st = nearestStation(w);
			if(!st) return -1.0;
			return travel(w, st->id) + timings_.climb_up_s;
		}
		case ActionType::ClimbDown: {
			const PoiRef* st = nullptr;
			double bd = kInf;
			for(const auto& p : pois_){
				if(p.type != kStationType || p.tier != Tier::L1) continue;
				const double d = dist(p.pose, w.br.pose);
				if(d < bd - 1e-12){
					bd = d; st = &p;
				}
			}
			if(!st) return -1.0;
			return bd / speed(Tier::L2) + timings_.climb_down_s;
		}
		case ActionType::GetMustika: {
			const double tr = travel(w, kTransfer);
			if(bad(tr)) return -1.0;
			return tr + timings_.mustika_handover_s + (w.mustika == MustikaState::OnPillar ? mustikaFetch(w) : 0.0);
		}
		case ActionType::Enshrine: {
			const double tr = travel(w, kCentralPillar);
			return bad(tr) ? -1.0 : tr + timings_.mustika_enshrine_s;
		}
		case ActionType::Wait:
			return std::max(0.0, a.wait_s);
		case ActionType::Park:
			return timings_.park_s;
	}
	return -1.0;
}

double ActionModel::successProbability(const WorldState& w, const Action& a) const {
	switch(a.type){
		case ActionType::GoPick: return 1.0 - timings_.p_fail_pick;
		case ActionType::Place: {
			const Spot* s = findSpot(w, a.poi);
			const bool sky = s && nextLayerNeeds(*s) == BlockType::Sky;
			return 1.0 - (sky ? timings_.p_fail_place_s : timings_.p_fail_place_e);
		}
		case ActionType::ClimbUp:
		case ActionType::ClimbDown: return 1.0 - timings_.p_fail_climb;
		default: return 1.0;
	}
}

WorldState ActionModel::applyAssumedFailure(WorldState w, const Action& a) const {
	const double d = expectedDuration(w, a);
	if(d > 0) w.t += d;
	switch(a.type){
		case ActionType::Place: {
			// Conservative: the block is lost (dropped) and the spot's failure counter grows.
			if(Spot* s = findSpot(w, a.poi)){
				removeCarry(w.br, nextLayerNeeds(*s));
				if(s->failed_attempts < 255) ++s->failed_attempts;
			}
			break;
		}
		default:
			break; // pick: nothing taken; climb: stays on its tier; others: nothing changes
	}
	touch(w);
	return w;
}

WorldState ActionModel::applyAssumedSuccess(WorldState w, const Action& a) const {
	const double d = expectedDuration(w, a);
	const PoiRef* tr = findPoi(kTransfer);
	if(d > 0) w.t += d;
	switch(a.type){
		case ActionType::EnterL1:
			w.br.tier = Tier::L1;
			w.br.entered_L1_once = true;
			if(tr) w.br.pose = tr->pose;
			break;
		case ActionType::GoPick: {
			for(uint8_t i = 0; i < a.n_earth; ++i){
				if(w.transfer.earth > 0) --w.transfer.earth;
				else if(w.earth_left_storage > 0){
					--w.earth_left_storage;
					++w.tr_delivered; // the TR had to deliver it: 5 transfer points
				}
				addCarry(w.br, BlockType::Earth);
			}
			for(uint8_t i = 0; i < a.n_sky; ++i){
				if(w.transfer.sky > 0) --w.transfer.sky;
				else if(w.sky_left_shared > 0){
					--w.sky_left_shared;
					++w.tr_delivered;
				}
				addCarry(w.br, BlockType::Sky);
			}
			if(tr) w.br.pose = tr->pose;
			break;
		}
		case ActionType::Place: {
			Spot* s = findSpot(w, a.poi);
			if(s){
				const BlockType need = nextLayerNeeds(*s);
				if(removeCarry(w.br, need)) pushLayer(*s, need, w.team);
				w.br.pose = s->centre;
				updateMandate(w, rules_);
			}
			break;
		}
		case ActionType::ClimbUp: {
			if(const PoiRef* st = nearestStation(w)){
				const double n = std::hypot(st->pose.x, st->pose.y);
				const double k = n > 1e-9 ? std::max(0.0, n - 0.9) / n : 0.0; // 0.9 m inward
				w.br.pose = Pose2{st->pose.x * k, st->pose.y * k, st->pose.yaw};
			}
			w.br.tier = Tier::L2;
			break;
		}
		case ActionType::ClimbDown: {
			const PoiRef* st = nullptr;
			double bd = kInf;
			for(const auto& p : pois_){
				if(p.type != kStationType || p.tier != Tier::L1) continue;
				const double dd = dist(p.pose, w.br.pose);
				if(dd < bd - 1e-12){
					bd = dd; st = &p;
				}
			}
			if(st) w.br.pose = st->pose;
			w.br.tier = Tier::L1;
			break;
		}
		case ActionType::GetMustika:
			w.br.mustika = true;
			w.mustika = MustikaState::CarriedByBR;
			if(tr) w.br.pose = tr->pose;
			break;
		case ActionType::Enshrine:
			w.br.mustika = false;
			w.mustika = MustikaState::Enshrined;
			if(const PoiRef* cp = findPoi(kCentralPillar)) w.br.pose = cp->pose;
			break;
		case ActionType::Wait:
			w.t += 0; // time advanced above
			break;
		case ActionType::Park:
			for(auto& c : w.br.carry) c = BlockType::None;
			w.br.n_carry = 0;
			break;
	}
	touch(w);
	return w;
}

std::vector<Action> ActionModel::candidates(const WorldState& w) const {
	std::vector<Action> out;
	auto add = [&](const Action& a) {
				   if(!checkLegal(w, a, rules_).ok) return;
				   if(expectedDuration(w, a) < 0) return;
				   out.push_back(a);
			   };

	if(w.br.tier == Tier::Ground){
		Action a;
		a.type = ActionType::EnterL1;
		a.poi = kTransfer;
		add(a);
		return out;
	}

	if(w.br.tier == Tier::L1){
		const int free_slots = 2 - w.br.n_carry;
		for(int e = 0; e <= free_slots; ++e){
			for(int s = 0; s + e <= free_slots; ++s){
				if(e + s == 0) continue;
				if(e > w.transfer.earth + w.earth_left_storage || s > w.transfer.sky + w.sky_left_shared) continue;
				Action a;
				a.type = ActionType::GoPick;
				a.poi = kTransfer;
				a.n_earth = uint8_t(e);
				a.n_sky = uint8_t(s);
				if(!checkLegal(w, a, rules_).ok) continue;
				const double d = expectedDuration(w, a);
				if(d < 0) continue;
				const double base = d - pickWait(w, a, w.t + travel(w, kTransfer));
				if(d - base > timings_.max_pick_wait_s) continue;
				out.push_back(a);
			}
		}
		if(rules_.l2Allowed()){
			Action a;
			a.type = ActionType::GetMustika;
			a.poi = kTransfer;
			add(a);
		}
	}

	// Place on a spot of the BR's own tier (reaching over from L1 to L2 is not generated).
	for(const auto& s : w.spots){
		if(s.tier != w.br.tier) continue;
		if(s.tier == Tier::L2 && !rules_.l2Allowed()) continue;
		Action a;
		a.type = ActionType::Place;
		a.poi = s.id;
		add(a);
	}

	if(w.br.tier == Tier::L1){
		if(rules_.l2Allowed()){
			Action a;
			a.type = ActionType::ClimbUp;
			add(a);
		}
	}else if(w.br.tier == Tier::L2){
		Action a;
		a.type = ActionType::ClimbDown;
		add(a);
		Action e;
		e.type = ActionType::Enshrine;
		e.poi = kCentralPillar;
		add(e);
	}
	return out;
}
} // namespace br

namespace br {

ActionTimings deriveTimings(const TimeModel& tm, const ActionTimings& base){
	ActionTimings t = base; // mustika_fetch_s, park_s, max_pick_wait_s, tr_* queue params stay from planner.yaml
	t.v_ground = tm.v_max_ground;
	t.v_L1 = tm.v_max_L1;
	t.v_L2 = tm.v_max_L2;
	t.pick1_s = tm.pick_one_s;
	t.pick2_s = tm.pick_two_s;
	t.place_e0_s = tm.place_earth_layer0_s;
	t.place_e1_s = tm.place_earth_layer1_s;
	t.place_s_s = tm.place_sky_s;
	t.place_l2_extra_s = tm.l2_extra_s;
	t.climb_up_s = tm.climb_up_s;
	t.climb_down_s = tm.climb_down_s;
	t.mustika_handover_s = tm.mustika_handover_s;
	t.mustika_enshrine_s = tm.enshrine_s;
	t.tr_first_delivery_s = tm.tr_first_delivery_s;
	t.tr_earth_trip_s = tm.tr_earth_trip_s;
	t.tr_sky_trip_s = tm.tr_sky_trip_s;
	t.p_fail_pick = tm.p_fail_pick;
	t.p_fail_place_e = tm.p_fail_place_earth;
	t.p_fail_place_s = tm.p_fail_place_sky;
	t.p_fail_climb = tm.p_fail_climb;
	return t;
}
} // namespace br
