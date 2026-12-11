#ifndef BR_CORE_ACTION_MODEL_HPP
#define BR_CORE_ACTION_MODEL_HPP
// Macro-action model for the planner and the simulator (D7.1)
// Travel times (s) between two POI ids come from an ITimeTable (PoiTimeTable)

#include <limits>
#include <string>
#include <vector>

#include "br_core/field_spec.hpp"
#include "br_core/rules.hpp"
#include "br_core/time_model.hpp"
#include "br_core/types.hpp"
#include "br_core/world_state.hpp"

namespace br {

// Small travel time interface (PoiTimeTable uses it). time() < 0 or +inf = unreachable.
// Ids that has() rejects (like synthetic climb stations) get a straight-line guess
class ITimeTable {
	public:
	virtual ~ITimeTable() = default;
	virtual double time(const std::string& from_poi, const std::string& to_poi) const = 0;
	virtual bool has(const std::string& /*poi*/) const { return true; }
};

// Handling times and fail chances (D8.4). Loaded by T7 from planner.yaml (`timing:`).
// T5's time_model.yaml may replace these values later.
struct ActionTimings {
	double v_ground = 1.5, v_L1 = 1.2, v_L2 = 0.6; // straight-line fallback speeds (m/s)
	double pick1_s = 2.5, pick2_s = 4.0;
	double place_e0_s = 3.0, place_e1_s = 3.5, place_s_s = 4.0, place_l2_extra_s = 1.0;
	double climb_up_s = 6.0, climb_down_s = 4.0;
	double mustika_handover_s = 3.0, mustika_enshrine_s = 5.0;
	double mustika_fetch_s = 25.0; // TR fetch time when the Mustika is still on its pillar and the TR is idle
	// Busy TR (queue > 0): queue = tr_queue, else tr_stock_target - Transfer stock
	// fetch = mustika_fetch_s + mustika_busy_extra_s + queue * mean(tr trip s)
	double mustika_busy_extra_s = 45.0;
	int tr_stock_target = 2;
	double park_s = 4.0;
	// TR delivery expectations used when the Transfer Area lacks the requested blocks
	double tr_first_delivery_s = 18.0, tr_earth_trip_s = 14.0, tr_sky_trip_s = 16.0;
	double max_pick_wait_s = 40.0; // GoPick candidates needing a longer expected wait are dropped
	// failure probabilities
	double p_fail_pick = 0.03, p_fail_place_e = 0.05, p_fail_place_s = 0.08, p_fail_climb = 0.05;
};

// Copy TimeModel values (config/time_model.yaml) into `base`, like brsim::deriveTimings.
// Kept: mustika_fetch_s, mustika_busy_extra_s, tr_stock_target, park_s, max_pick_wait_s
ActionTimings deriveTimings(const TimeModel& tm, const ActionTimings& base = {});

// A named place the BR can be at: used to locate the BR and to find POI poses.
struct PoiRef {
	std::string id, type; // type: building_spot, transfer_area, start_zone, pillar, climb_station, ...
	Tier tier = Tier::Ground;
	Pose2 pose;
	bool shared = false;
	bool accessible = true;
};

// POIs of a field spec plus fake L1 climb stations (climb_E, climb_N, climb_S).
// They are placeholders until T4 makes real ones. Own half of L1.
std::vector<PoiRef> poiRefsFromField(const FieldSpec& spec);

const char* actionTypeName(ActionType t);
ActionType parseActionType(const std::string& s); // throws std::runtime_error
std::string describe(const Action& a); // e.g. "Place(L1_own_S)"

class ActionModel {
	public:
	ActionModel(ActionTimings timings, const ITimeTable& table, std::vector<PoiRef> pois, RuleOptions rules = {});

	// Seconds: travel (table) + handling (+ expected TR wait). Negative if the action cannot
	// run (unreachable target, unknown spot, nothing to climb).
	double expectedDuration(const WorldState& w, const Action& a) const;
	// Probability the action succeeds (from the timings).
	double successProbability(const WorldState& w, const Action& a) const;
	WorldState applyAssumedSuccess(WorldState w, const Action& a) const; // advances w.t too
	WorldState applyAssumedFailure(WorldState w, const Action& a) const; // time spent, block lost on a failed place
	// Legal (checkLegal) and runnable next actions, same order every time.
	// Park is not included (the planner adds it near the end).
	std::vector<Action> candidates(const WorldState& w) const;

	const ActionTimings& timings() const { return timings_; }
	const RuleOptions& rules() const { return rules_; }
	const PoiRef* findPoi(const std::string& id) const;
	// The POI the BR is considered to be at: nearest accessible POI on its tier.
	const PoiRef* locate(const WorldState& w) const;

	private:
	double speed(Tier t) const;
	double travel(const WorldState& w, const std::string& to_id) const;
	double travelBetween(const PoiRef& from, const std::string& to_id, const PoiRef* to) const;
	const PoiRef* nearestStation(const WorldState& w) const;
	bool reachableNode(const PoiRef& p) const;
	int trQueue(const WorldState& w) const;
	double mustikaFetch(const WorldState& w) const;
	double pickWait(const WorldState& w, const Action& a, double arrival_t) const;
	double placeTime(const WorldState& w, const Spot& s) const;

	ActionTimings timings_;
	const ITimeTable& table_;
	std::vector<PoiRef> pois_;
	RuleOptions rules_;
};
} // namespace br

#endif
