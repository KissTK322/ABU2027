#ifndef BR_SIM_TR_MODEL_HPP
#define BR_SIM_TR_MODEL_HPP
// Manual Throwing Robot (TR) feeding the Transfer Area (D8.1)
// script: fixed deliveries from the scenario. follow_br: brings what the BR needs next.
// A trip takes first_delivery / earth_trip / sky_trip times a lognormal factor.
// After the mandate it fetches the Mustika (reaction_s, mustika_fetch_s)

#include <deque>
#include <string>

#include "br_core/action_model.hpp"
#include "br_core/world_state.hpp"
#include "rng.hpp"
#include "sim_config.hpp"

namespace brsim {

struct BrRequest { // blocks the BR is waiting for at the Transfer Area (not yet in the area)
	int earth = 0, sky = 0;
};

struct TrEventInfo {
	bool fired = false;
	std::string what; // log text, empty for silent wake-ups
	int earth = 0, sky = 0;
};

class TrModel {
	public:
	TrModel(const TrCfg& cfg, const br::ActionTimings& timings, double sigma_tr, uint64_t seed);

	// Time of the next pending event (trip end, scripted delivery or wake-up). +inf if none.
	double nextEventTime() const;
	// Applies every event due at `now` to the truth (deliveries, Mustika arrival).
	TrEventInfo fire(br::WorldState& truth, double now);
	// Lets an idle TR start a new trip (or the Mustika fetch). Call after every state
	// change.
	void poll(br::WorldState& truth, double now, const BrRequest& req);

	private:
	struct Trip {
		double t_end = 0;
		int earth = 0, sky = 0;
		bool mustika = false;
	};
	struct Scripted {
		double t;
		int earth, sky;
	};
	void startBlockTrip(br::WorldState& truth, double now, const BrRequest& req);
	void demand(const br::WorldState& truth, const BrRequest& req, int& e, int& s) const;

	TrCfg cfg_;
	br::ActionTimings tim_;
	double sigma_;
	Rng rng_;
	std::deque<Scripted> script_;
	bool busy_ = false;
	Trip trip_;
	bool first_trip_done_ = false;
	bool must_started_ = false;
	double mandate_t_ = -1.0;
	double wake_ = INFINITY;
};
} // namespace brsim

#endif
