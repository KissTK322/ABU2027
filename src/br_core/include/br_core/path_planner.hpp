#ifndef BR_CORE_PATH_PLANNER_HPP
#define BR_CORE_PATH_PLANNER_HPP
// A*, PathBuilder, MultiTierRouter and PoiTimeTable (T5, design D3.4). No ROS.

#include <array>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "br_core/action_model.hpp" // ITimeTable
#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"
#include "br_core/time_model.hpp"
#include "br_core/types.hpp"

namespace br {

// ---- A* ---------------------------------------------------------------------
struct AStarResult {
	bool ok = false;
	std::vector<CellIdx> cells; // start ... goal, 8-connected
	double cost = 0.0;         // path cost: 1 / sqrt(2) per move plus turn penalties
};

// 8-connected A* on free cells (D3.4 point 1): no corner cutting, octile heuristic,
// turn_penalty per 45 degrees. ok=false if start or goal is not free or no path
AStarResult astar(const Grid& g, CellIdx start, CellIdx goal, double turn_penalty = 0.1);

// ---- PathBuilder ------------------------------------------------------------
struct PathParams {
	enum class Mode { CellCentres, StringPulled };
	Mode mode = Mode::CellCentres;
	double turn_penalty = 0.1;               // per 45 degrees
	double snap_radius = Grid::kSnapRadius;  // start/goal cell fallback (m)
	static Mode parseMode(const std::string& s); // "cell_centres" | "string_pulled"; throws std::runtime_error
};

struct PathResult {
	bool ok = false;
	std::string error;
	std::vector<Pose2> poses;  // >= 2 poses when ok: current pose, cell centres, exact goal pose
	std::vector<CellIdx> cells; // A* cells before pruning (diagnostics)
	double length_m = 0.0;
};

// Builds the pose list handed to the iRob trajectory maker (D3.4 points 1-4).
class PathBuilder {
	public:
	explicit PathBuilder(const Grid& g, PathParams p = {}) : g_(&g), p_(p){}
	// Start/goal snap to the nearest free cell within snap_radius. Waypoints: current pose,
	// A* cell centres (collinear ones dropped), exact goal pose (yaw near the start yaw)
	PathResult build(const Pose2& start, const Pose2& goal) const;

	private:
	const Grid* g_;
	PathParams p_;
};

// Drops middle poses that are collinear with their neighbours. Poses in `keep` stay
// (can be empty). Only public for tests.
std::vector<Pose2> dropCollinear(const std::vector<Pose2>& poses, const std::vector<size_t>& keep = {}, double eps = 1e-9);
// Shifts every yaw by a multiple of 2*pi so that consecutive yaws differ by at most pi.
void unwrapYaw(std::vector<Pose2>& poses);
// Ramp rule: poses lo..hi get one yaw, the axis lo -> hi (or its opposite, whichever is
// closer to entry_yaw). Poses before lo and after hi are not changed. Returns the yaw.
double holdYaw(std::vector<Pose2>& poses, size_t lo, size_t hi, double entry_yaw);

// No turn inside `area`: a path that starts inside keeps its first yaw until it is out,
// any other path has its last yaw before it goes in. Adds a pose on the edge
void keepYawInArea(std::vector<Pose2>& poses, const Shape& area);
// Straight run of `run` m before a path goes into `area`, so the robot is in line with
// the opening when it comes to it. No change if that would leave the free cells
void lineUpBeforeArea(std::vector<Pose2>& poses, const Shape& area, const Grid& g, double run = 0.525);

// ---- PoiTimeTable -----------------------------------------------------------
// Travel time matrix between named nodes (D3.4 point 7), read by the planner in O(1)
// Ids: POI ids (best approach pose), "<poi>#<k>" per approach pose,
// "<connector>:from" / ":to", "climb_<E|W|N|S>"
// time(a, a) == 0, unknown or unreachable pairs give kUnreachable (+inf)
class PoiTimeTable : public ITimeTable {
	public:
	static constexpr double kUnreachable = std::numeric_limits<double>::infinity();

	PoiTimeTable() = default;
	// Explicit matrix (row-major, ids.size()^2), row = from, column = to. For tests and
	// stubs.
	PoiTimeTable(std::vector<std::string> ids, std::vector<double> matrix);

	double time(const std::string& from, const std::string& to) const override;
	bool has(const std::string& id) const override { return index_.count(id) != 0; }

	const std::vector<std::string>& ids() const { return ids_; }
	int indexOf(const std::string& id) const; // -1 if unknown
	double time(int from, int to) const { return m_[static_cast<size_t>(from) * ids_.size() + static_cast<size_t>(to)]; }
	size_t size() const { return ids_.size(); }

	private:
	std::vector<std::string> ids_;
	std::unordered_map<std::string, int> index_;
	std::vector<double> m_;
};

// ---- MultiTierRouter --------------------------------------------------------
struct RouteLeg {
	enum class Kind { Drive, Mech };
	Kind kind = Kind::Drive;
	Tier tier = Tier::Ground;    // tier at the start of the leg
	Tier end_tier = Tier::Ground; // tier at its end (differs from `tier` for a drive leg over a ramp)
	std::vector<Pose2> poses;    // Drive: waypoints for the tracker (>= 2, first = start pose)
	std::string action;          // Mech: climb_up, climb_down, climb_stairs
	std::string connector;       // Mech: connector id (generated stations: "climb_L2_E0")
	Pose2 from, to;              // Mech: pose on `tier` before and pose on `end_tier` after
	double time_s = 0.0;
};

struct Route {
	bool ok = false;
	std::string error;
	std::vector<RouteLeg> legs; // [Drive, Mech, Drive, ...]; a drive connector is merged into the adjacent drive legs
	double time_s = 0.0;
};

struct RouterOptions {
	// Connector ids that are not used (no graph edge, no table entry). Default: ramp for
	// EnterL1 ("ramp or stairs as configured", D7.1), stairs are off. Use {} to allow both.
	std::vector<std::string> disabled_connectors{"stairs_up"};
};

class MultiTierRouter {
	public:
	// Takes the prebuilt grids (indexed by Tier), builds the node graph and the time table.
	MultiTierRouter(const FieldSpec& spec, std::array<Grid, 3> grids, TimeModel tm, PathParams pp = {}, RouterOptions opt = {});
	// Builds the three grids of the spec's team first.
	static MultiTierRouter make(const FieldSpec& spec, const GridParams& gp, const TimeModel& tm, PathParams pp = {},
	                            RouterOptions opt = {});

	const Grid& grid(Tier t) const { return grids_[static_cast<size_t>(t)]; }
	// Replaces a tier grid (for example after setSpotBlocked), rebuilds the graph and table.
	void setGrid(Tier t, Grid g);
	// Rebuilds the node graph and the PoiTimeTable from the grids.
	// Call it after you change a grid through the non-const accessor.
	void rebuild();
	Grid& mutableGrid(Tier t){ return grids_[static_cast<size_t>(t)]; }

	const PoiTimeTable& table() const { return table_; }
	const TimeModel& timeModel() const { return tm_; }

	// Route from a pose on from_tier to a POI. Also takes connector ends and "climb_E|W|N|S"
	// (drive legs only). approach_index -1 = best time. ok=false if unknown or no connection
	Route route(Tier from_tier, const Pose2& from, const std::string& poi, int approach_index = -1) const;
	// Route to an explicit pose on `to_tier`.
	Route route(Tier from_tier, const Pose2& from, Tier to_tier, const Pose2& goal) const;

	private:
	struct Node {
		std::string label; // unique
		std::string poi; // owning POI id, empty for connector endpoints
		int approach = -1; // approach index, -1 for the POI pose itself or connector endpoints
		Tier tier = Tier::Ground;
		Pose2 pose;
		CellIdx cell{-1, -1};
	};
	struct Edge {
		enum class Kind { Intra, Drive, Mech };
		int to = 0;
		double time = 0.0;
		Kind kind = Kind::Intra;
		int connector = -1; // index into conns_ (Drive/Mech)
		bool reversed = false;
	};
	struct Conn { // one connector instance (a drive connector or a single mech station)
		std::string id, action;
		bool drive = false;
		Tier from_tier = Tier::Ground, to_tier = Tier::L1;
		std::vector<Pose2> waypoints; // drive: field-spec waypoints (from -> to)
		bool hold_yaw = false;        // drive: yaw fixed on the last segment (waypoints n-2 .. n-1)
		Pose2 from_pose, to_pose;
		double cost_s = 0.0;
		int from_node = -1, to_node = -1;
	};
	struct Target {
		Tier tier = Tier::L1;
		Pose2 pose;
		CellIdx cell{-1, -1};
	};

	void buildNodes();
	void buildGraph();
	void buildTable();
	Route routeToTargets(Tier from_tier, const Pose2& from, const std::vector<Target>& targets) const;

	FieldSpec spec_;
	std::array<Grid, 3> grids_;
	TimeModel tm_;
	PathParams pp_;
	RouterOptions opt_;
	double corner_rad_ = 0.0; // tm_.turn_threshold_deg in radians
	std::vector<Node> nodes_;
	std::vector<std::vector<Edge> > adj_;
	std::vector<Conn> conns_;
	PoiTimeTable table_;
};
} // namespace br

#endif
