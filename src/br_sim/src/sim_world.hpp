#ifndef BR_SIM_SIM_WORLD_HPP
#define BR_SIM_SIM_WORLD_HPP
// Ground-truth discrete-event world of one simulated match (D8.1)
// Owns the true WorldState, virtual clock, TR and opponent models. No planner, no clock.
// Same seed = same match. BR runs by startMove / startMech, advance(dt). See D8.1

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "br_core/action_model.hpp"
#include "br_core/scoring.hpp"
#include "opponent_model.hpp"
#include "rng.hpp"
#include "sim_config.hpp"
#include "tr_model.hpp"

namespace brsim {

enum class OpStatus { Idle, Running, Succeeded, Failed };

enum class MechOp { Pick, Place, ClimbUp, ClimbDown, GetMustika, Enshrine, Park };

struct MoveRequest {
	br::Pose2 target;
	br::Tier tier_after = br::Tier::Ground;
	double nominal_s = 0.0;
};

struct MechRequest {
	MechOp op = MechOp::Park;
	int n_earth = 0, n_sky = 0; // Pick
	std::string spot;           // Place
	double timeout_s = 1e9;     // supply wait limit (Pick, GetMustika)
	bool wait_for_supply = true; // false: Pick fails at once if the blocks are not in the area
	bool set_pose = false;      // climbs: pose of the BR after a successful operation
	br::Pose2 pose_after;
};

struct MechResult {
	bool success = false;
	bool retry = false;   // a dropped Sky forced a retry (BR relocated to the L1 retry zone)
	bool blocked = false; // the spot was taken by the opponent
	std::string detail;
};

struct TimelineRow {
	double t = 0;
	std::string actor, action, poi;
	double duration = 0;
	bool success = true;
	int score_after = 0;
};

class SimWorld {
	public:
	// `seed` is the seed of the run; noise, failure, TR and opponent streams come from it.
	SimWorld(const SimResources& res, uint64_t seed);

	double now() const { return truth_.t; }
	double tEnd() const { return truth_.t_end; }
	bool over() const { return truth_.t >= truth_.t_end - 1e-9; }
	const br::WorldState& truth() const { return truth_; }
	br::WorldState& mutableTruth(){ return truth_; } // tests / scenario setup only
	int score() const { return br::scoreFor(truth_, truth_.team, res_.scenario().rules).total(); }
	br::ScoreBreakdown breakdown() const { return br::scoreFor(truth_, truth_.team, res_.scenario().rules); }
	double idleSeconds() const { return idle_s_; } // BR time spent waiting for supply
	int skyDelivered() const { return sky_delivered_; }

	void startMove(const MoveRequest& r);
	OpStatus moveStatus() const { return move_.status; }
	void cancelMove();
	br::Pose2 brPose() const;
	double moveProgress() const; // part of the drive time that is over, 1 when it does not drive

	void startMech(const MechRequest& r);
	OpStatus mechStatus() const { return mech_.status; }
	const MechResult& mechResult() const { return mech_.result; }
	void cancelMech();

	void advanceTo(double t);
	void advance(double dt){ advanceTo(truth_.t + dt); }
	// Time of the next pending event of any kind (+inf if none), so the caller can skip
	// ahead.
	double nextEventTime() const;
	// Advances until no move/mech primitive is running or the match is over.
	void runUntilIdle();

	// Planning data (no noise) for a macro action on the CURRENT truth, from the same
	// ActionModel/TimeModel as the planner: where the BR ends up and how long the drive is.
	struct MacroPlan {
		bool ok = false;
		MoveRequest move;
		bool has_mech = false;
		MechRequest mech;
	};
	MacroPlan planMacro(const br::Action& a) const;

	void enableLog(bool on){ log_on_ = on; }
	std::vector<TimelineRow>& log(){ return log_; }
	const SimResources& resources() const { return res_; }

	private:
	struct Move {
		OpStatus status = OpStatus::Idle;
		MoveRequest req;
		br::Pose2 from;
		double t0 = 0, t1 = 0;
	};
	struct Mech {
		OpStatus status = OpStatus::Idle;
		MechRequest req;
		MechResult result;
		enum class Phase { Waiting, Handling } phase = Phase::Waiting;
		double t_start = 0, t_end = 0, deadline = INFINITY;
		bool fail = false;
		bool retry = false;
		br::BlockType layer = br::BlockType::None; // Place: the layer the BR started to put down
	};

	bool step();             // process everything due at the current time
	void checkMech();        // Waiting -> Handling transitions
	void beginHandling();
	void finishMech();
	void applyMech(bool success);
	bool supplyReady() const;
	BrRequest brRequest() const;
	br::Action toAction(const MechRequest& r) const;
	void addLog(const char* actor, const std::string& action, const std::string& poi, double dur, bool ok);
	double sigmaFor(MechOp op) const;
	double failProb(MechOp op, br::BlockType layer_block) const;
	double handlingNominal(const MechRequest& r) const;

	const SimResources& res_;
	br::WorldState truth_;
	Rng noise_rng_, fail_rng_;
	TrModel tr_;
	OpponentModel opp_;
	Move move_;
	Mech mech_;
	double idle_s_ = 0;
	int sky_delivered_ = 0;
	bool log_on_ = false;
	std::vector<TimelineRow> log_;
};

const char* mechOpName(MechOp op);
} // namespace brsim

#endif
