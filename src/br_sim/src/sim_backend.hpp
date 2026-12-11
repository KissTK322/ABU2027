#ifndef BR_SIM_SIM_BACKEND_HPP
#define BR_SIM_SIM_BACKEND_HPP
// SimBackend: br_bt::IRobotBackend over a SimWorld, and the BT engine runBtEngine
// startPath -> SimWorld::startMove, startMech -> startMech. Bad requests: violations()
// Scenario: start at t = 0, a dropped Sky presses the retry start (L1_retry) 1 s later

#include <optional>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "sim_engine.hpp"

namespace brsim {

struct BtOptions {
	// Ground-truth drive time of a path. false ("route"): the BT's own est_time_s.
	// true ("table"): PoiTimeTable time from the POI the BR is at to the POI where the path
	// ends (est_time_s if no POIs). Only "table" makes both engines comparable (see recap).
	bool table_time = true;
	int block_min_height = 4; // BrParams.block_min_height: tower height from which a spot blocks its cells (4 = never)
};

class SimBackend : public br_bt::IRobotBackend {
	public:
	SimBackend(const SimResources& res, SimWorld& sim, BtOptions opt = {});

	// Moves the virtual clock by dt and updates the notes (call between two tree ticks).
	void advance(double dt);

	const std::vector<std::string>& violations() const { return violations_; }
	int failures() const { return failures_; }
	int retries() const { return retries_; }
	int blocked() const { return blocked_; }

	// ---- br_bt::IRobotBackend
	double now() override { return sim_.now(); }
	br::Pose2 pose() override { return sim_.brPose(); }
	double poseZ() override;
	bool localizationOk() override { return true; }
	void startPath(const std::vector<br::Pose2>& wps, double est_time_s) override;
	br_bt::OpStatus motionStatus() override { return map(sim_.moveStatus()); }
	void stopMotion() override { sim_.cancelMove(); }
	void startMech(const br_bt::MechGoal& g) override;
	br_bt::OpStatus mechStatus() override { return fake_fail_.empty() ? map(sim_.mechStatus()) : br_bt::OpStatus::Failed; }
	br_bt::MechResult mechResult() override;
	void cancelMech() override { fake_fail_.clear(); observed_.reset(); sim_.cancelMech(); }
	br_bt::StartInfo startInfo() override { return start_; }
	bool frozen() override { return false; }
	br_bt::TransferObs transferObs() override;
	void reinitLocalization(const br::Pose2& p, double z) override;
	br_bt::OpStatus reinitStatus() override { return br_bt::OpStatus::Succeeded; }

	private:
	static br_bt::OpStatus map(OpStatus s){ return static_cast<br_bt::OpStatus>(static_cast<int>(s)); }
	void failNow(const std::string& why, bool violation);
	const br::PoiRef* nearestPoi(const br::Pose2& p, br::Tier tier) const;
	double tableTime(const br::Pose2& target, br::Tier tier_after) const;
	const br::Spot* spotFor(const br_bt::MechGoal& g) const;

	const SimResources& res_;
	SimWorld& sim_;
	BtOptions opt_;
	br_bt::StartInfo start_{};
	double retry_press_at_ = -1;
	OpStatus last_mech_ = OpStatus::Idle;
	std::optional<br::Spot> observed_; // spot seen by a blocked PLACE
	std::string spot_id_;             // spot of the running PLACE
	std::string fake_fail_; // a request rejected by the backend itself
	std::vector<std::string> violations_;
	int failures_ = 0, retries_ = 0, blocked_ = 0;
};

struct BtEngineStats {
	long ticks = 0, decisions = 0;
	double tick_s = 0, decision_tick_s = 0, max_tick_s = 0; // wall seconds (CPU of the BT layer + sim)
};

// One match with the BT in the loop (SimBackend + br_bt tree br_main.xml). Same
// RunResult as runPlannerEngine; timeline has the BR decisions (SelectNextTask).
// `stats` (optional) gets the wall-clock cost of the tree ticks.
RunResult runBtEngine(const SimResources& res, uint64_t run_seed, bool want_timeline, BtEngineStats* stats = nullptr,
		BtOptions opt = {});

// Path of trees/br_main.xml (installed br_bt share dir, then source tree). Empty if
// none.
std::string defaultTreePath();
} // namespace brsim

#endif
