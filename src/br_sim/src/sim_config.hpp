#ifndef BR_SIM_SIM_CONFIG_HPP
#define BR_SIM_SIM_CONFIG_HPP
// Scenario description (YAML) and the shared simulation resources
// Timings come from one br::TimeModel (D8.4), noise only in the ground truth (SimWorld)

#include <memory>
#include <string>
#include <vector>

#include "br_core/action_model.hpp"
#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"
#include "br_core/path_planner.hpp"
#include "br_core/task_planner.hpp"
#include "br_core/time_model.hpp"

namespace brsim {

struct TrDelivery {
	double t = 0;
	int earth = 0, sky = 0;
};

// Throwing Robot (manual robot) model.
struct TrCfg {
	std::string mode = "follow_br"; // follow_br | script
	int capacity = 3;               // blocks per trip
	int transfer_cap = 6;           // the TR stops delivering when the Transfer Area holds this many
	double reaction_s = 2.0;        // Mustika fetch starts this long after the mandate is met
	bool fetch_mustika = true;      // set by max_tier: with L1 the TR does not fetch the Mustika
	double jitter_s = 0.0;          // script mode: sd of a normal jitter on every delivery time
	std::vector<TrDelivery> deliveries; // script mode
	// Optional overrides of the TimeModel `tr:` values (< 0: keep). They change the shared
	// TimeModel, so the planner prior changes too. Use script mode to make the TR differ.
	double first_delivery_s = -1, earth_trip_s = -1, sky_trip_s = -1;
};

// Opponent (Poisson events). Rates are events per second.
struct OppCfg {
	bool enabled = false;
	double start_s = 20.0;     // no event before this time
	double build_rate = 0.0;   // adds one layer (E, E, S in order) to a shared spot that is empty or opponent-owned
	double sky_take_rate = 0.0; // removes one Sky block from the shared supply
	double flip_rate = 0.0;    // flips the colour of one of our Sky tops on a shared spot
	double l2_weight = 0.25;   // relative weight of an L2 spot vs an L1 shared spot when building
};

struct NoiseCfg {
	double scale = 1.0; // multiplies every sigma and every failure probability (0 = deterministic)
	bool failures = true;
	double sigma_travel = 0.10, sigma_pick = 0.15, sigma_place = 0.15, sigma_climb = 0.15, sigma_mustika = 0.20,
	       sigma_tr = 0.20;
	double retry_penalty_s = 20.0; // time lost when a dropped Sky forces a retry (RS 3.6)
	double p_fail_mustika = 0.03;  // grab or handover failure (not in TimeModel)
	double pick_timeout_s = 60.0;  // the BR gives up waiting for blocks at the Transfer Area
};

struct Scenario {
	std::string name = "scenario";
	br::Team team = br::Team::Blue;
	double duration_s = 180.0;
	std::string start_zone = "start_B";
	TrCfg tr;
	OppCfg opp;
	NoiseCfg noise;
	br::RuleOptions rules;
	std::string max_tier;           // "" = planner.yaml, L1 | L2 overrides it (--max-tier overrides both)
	std::vector<br::Action> br_script; // used by the script strategies when planner.yaml has no script
};

// Loads a scenario YAML (top key `scenario:`). Throws std::runtime_error with key path.
Scenario loadScenario(const std::string& path);

// Planner timings derived from the single TimeModel (see the file comment).
br::ActionTimings deriveTimings(const br::TimeModel& tm, const br::ActionTimings& base);

struct ResourceSpec {
	std::string field_path, grid_path, time_path, planner_path;
	Scenario scenario;
	br::TimeModel tm;
	br::PlannerParams planner;
	bool use_stairs = false; // EnterL1 via the stairs connector instead of the ramp
};

// Everything immutable that all runs share (safe to use from several threads).
struct SimResources {
	explicit SimResources(ResourceSpec s);
	SimResources(const SimResources&) = delete;
	SimResources& operator=(const SimResources&) = delete;

	ResourceSpec rs;
	br::FieldSpec spec;
	br::GridParams gp;
	br::ActionTimings timings; // derived from rs.tm
	std::unique_ptr<br::MultiTierRouter> router;
	std::vector<br::PoiRef> pois;
	std::unique_ptr<br::ActionModel> model; // used by the planner AND by the ground truth for nominal durations
	const Scenario& scenario() const { return rs.scenario; }
};

// Default config file places (installed br_core share, then source tree). Empty if none.
std::string defaultConfigPath(const std::string& file);
// Resolves a scenario argument: as given, else relative to the br_sim package dir.
std::string resolveScenarioPath(const std::string& arg);
} // namespace brsim

#endif
