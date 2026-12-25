#ifndef BR_SIM_SIM_PLAYER_HPP
#define BR_SIM_SIM_PLAYER_HPP
// One team that plays by itself on a clock from outside (the opponent in Gazebo)
// Same decisions, times and failures as runPlannerEngine, but step by step, with the
// pose of the robot on its path. No sensors, no control: it is cheap

#include <cstdint>
#include <string>
#include <vector>

#include "sim_world.hpp"

namespace brsim {

struct PlayerEvent {
	double t = 0.0;
	std::string text; // "Place(L1_sh_S) ok"
};

class SimPlayer {
	public:
	SimPlayer(const SimResources& res, uint64_t seed);

	// Plays on until the match time t (s). Call it often, it never goes back
	void tick(double t);

	// Pose of the robot now, on the planned path
	br::Pose2 pose() const { return pose_; }
	const br::WorldState& world() const { return sim_.truth(); }
	const std::string& task() const { return task_; }
	int score() const { return sim_.score(); }

	// The other team built on this spot. Only a higher tower is taken over. True: it changed
	bool setSpot(const br::Spot& s);
	// Spot where the other robot works now ("" none), this robot stays away from it
	void setRivalSpot(const std::string& id){ rival_spot_ = id; }

	// What happened since the last call
	std::vector<PlayerEvent> takeEvents();

	private:
	enum class Phase { Idle, Wait, Move, Work };

	void decide();
	void startMove(const br::Action& a, const SimWorld::MacroPlan& plan);
	void startWork();
	void finish(bool ok, const std::string& how);
	bool placeStillFree() const;
	void updatePose(double dt);

	const SimResources& res_;
	SimWorld sim_;
	br::TaskPlanner planner_;
	Phase phase_ = Phase::Idle;
	br::Action action_;
	SimWorld::MacroPlan plan_;
	double wait_until_ = 0.0;
	bool parked_ = false;
	std::string task_ = "start", rival_spot_;
	br::Pose2 pose_;
	std::vector<br::Pose2> path_;
	std::vector<double> way_; // way from the start to each pose of path_ (m)
	std::vector<PlayerEvent> events_;
};
} // namespace brsim

#endif
