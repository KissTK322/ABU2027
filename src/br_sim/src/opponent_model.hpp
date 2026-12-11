#ifndef BR_SIM_OPPONENT_MODEL_HPP
#define BR_SIM_OPPONENT_MODEL_HPP
// Opponent alliance as a Poisson process of events on the truth (D8.1)
// It builds on shared spots, takes Sky blocks and flips our Sky tops. Never our
// exclusive spots or Earth

#include <string>

#include "br_core/world_state.hpp"
#include "rng.hpp"
#include "sim_config.hpp"

namespace brsim {

class OpponentModel {
	public:
	OpponentModel(const OppCfg& cfg, br::Team ours, uint64_t seed);
	double nextEventTime() const { return next_t_; }
	// Runs the event planned at nextEventTime() and plans the next one.
	// Returns a log text (empty if the event did nothing).
	std::string fire(br::WorldState& truth);

	private:
	void schedule(double from);
	OppCfg cfg_;
	br::Team ours_;
	Rng rng_;
	double next_t_ = INFINITY;
};
} // namespace brsim

#endif
