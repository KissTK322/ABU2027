#ifndef BR_BT_CONTEXT_HPP
#define BR_BT_CONTEXT_HPP
// State shared by the BT nodes: world, planner, router. No ROS

#include <memory>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "br_bt/tier_guard.hpp"
#include "br_core/action_model.hpp"
#include "br_core/field_spec.hpp"
#include "br_core/path_planner.hpp"
#include "br_core/rules.hpp"
#include "br_core/task_planner.hpp"
#include "br_core/time_model.hpp"
#include "br_core/world_state.hpp"

namespace br_bt {

struct BrParams {
	double base_link_height = 0.0;   // base_link height above the tier surface (m), for z checks
	double tier_z_tol = 0.12;        // ConfirmTier tolerance (m), D5.4
	// Tier source (D5.4): false = event state (drive, climb, start press), z only warns
	// true = old mode, ConfirmTier and LocalizationOk fail when z disagrees
	bool tier_from_z = false;
	double tier_suspect_window_s = 3.0; // z must disagree this long before localization_suspect is set
	double tier_suspect_margin_m = 0.3; // allowed distance of z - base_link_height to the believed floor
	double tier_confirm_wait_s = 0.5;   // ConfirmTier waits this long for z at most (events mode), then only warns
	double nav_timeout_factor = 3.0; // NavigateToPoi: timeout = factor * est_time + extra
	double nav_timeout_extra_s = 5.0;
	int nav_replans = 1;             // re-plan this many times after a failed motion
	double mech_timeout_s = 20.0;    // MechGoal timeout, the node gives up 2 s later
	double init_loc_timeout_s = 3.0; // InitLocalization (D7.3)
	double wait_task_max_s = 2.0;    // WaitTask waits at most this long before re-planning
	double retreat_distance_m = 0.4; // ReleaseAndRetreat: distance to drive away from the tower
	double retreat_trigger_m = 1.2;  // retreat only if the tower is closer than this
	// Tower height where a spot blocks its cells in the dynamic grid, 4 = never
	// The time table row of the spot gets infinite while the BR stands there
	int block_min_height = 4;
	double release_timeout_s = 6.0;
	double retreat_timeout_s = 10.0;
};

// One planner decision (for logs and tests)
struct TaskRecord {
	double t = 0;
	br::Action action;
	std::string why;
};

struct Event {
	double t = 0;
	std::string what;
};

// Everything the nodes share. Not copyable (the planner holds references into it)
// Single thread: the BT tick thread owns it
class BrContext {
	public:
	BrContext(const br::FieldSpec& spec, const br::GridParams& gp, const br::TimeModel& tm, br::PlannerParams pp,
	          br::RuleOptions rules = {}, BrParams params = {});
	BrContext(const BrContext&) = delete;
	BrContext& operator=(const BrContext&) = delete;

	// pp.max_tier is the one setting, it is copied into rules.max_tier here
	// Load field_2027, grid_params, time_model and planner yaml from config_dir
	// Throws std::runtime_error if a file is bad
	static std::shared_ptr<BrContext> fromConfigDir(const std::string& config_dir, br::Team team, BrParams params = {},
	                                                const std::string& strategy = "", const std::string& max_tier = "");

	br::FieldSpec spec;
	br::MultiTierRouter router;
	std::vector<br::PoiRef> pois;
	br::RuleOptions rules;
	br::ActionModel model;
	br::TaskPlanner planner;
	BrParams params;

	br::WorldState world;
	double tierZ(br::Tier t) const { return router.grid(t).z(); }

	// Match
	double t0 = -1.0;             // backend clock at the first start press, < 0 before
	uint64_t consumed_seq = 0;    // start seq used by WaitForStart
	uint64_t init_seq = 0;        // start seq for which InitLocalization ran
	bool init_done = false;
	bool endgame_done = false;    // ReleaseAndRetreat finished (safe to enter again after a freeze)
	br::Tier active_tier = br::Tier::Ground; // set by ActivateTierGrid
	br::Tier leg_tier = br::Tier::Ground;    // tier at the end of the drive, not the tier state on a ramp
	bool localization_suspect = false;       // z disagrees with the tier state for too long (warning only)
	TierGuard tier_guard;

	// Task
	bool have_task = false;
	bool task_failed = false;     // set by every node that fails or is halted in a task
	bool mech_failed = false;     // the last mechanism goal failed
	br::Action current_action;
	std::vector<TaskRecord> history;
	std::vector<Event> events;    // text trace (warnings, failures)
	std::vector<std::string> violations; // illegal actions the nodes refused
	uint64_t n_replans = 0;

	// Transfer observation (syncWorld)
	double last_obs_stamp = -1.0;
	int last_obs_total = 0;

	void log(const std::string& what){ events.push_back({world.t, what}); }
	// Mark the task as failed and log the reason
	void failTask(const std::string& reason){
		task_failed = true;
		log("FAIL: " + reason);
	}
	// Update the dynamic grid layer (a tower on a spot blocks its cells) on every tier
	// Rebuild the router if something changed
	void syncGrids();
	// The tier state changes here only: an event (drive, climb, start press) or the operator
	// Sets the believed tier, makes its grid the active one and restarts the z check
	// at_start: start or retry press, forces the grid and leaves entered_L1_once alone
	void setTier(IRobotBackend& be, br::Tier t, const std::string& why, bool at_start = false);
	// z sanity check of the tier state, call it often. Never changes the tier
	void checkTierZ(IRobotBackend& be);
	// Match time, 0 before the start
	double matchTime(double backend_now) const { return t0 < 0 ? 0.0 : backend_now - t0; }
};

// Copy the backend measurements into the world (time, pose, Transfer Area)
void syncWorld(BrContext& ctx, IRobotBackend& be);

// Pose of a start zone from the field spec
br::Pose2 zonePose(const BrContext& ctx, int zone);
const char* zoneName(int zone);
} // namespace br_bt

#endif
