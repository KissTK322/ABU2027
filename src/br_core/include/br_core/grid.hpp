#ifndef BR_CORE_GRID_HPP
#define BR_CORE_GRID_HPP
// Per-tier grids built from the field spec (D3.2, D3.3). No ROS

#include <array>
#include <string>
#include <vector>

#include "br_core/field_spec.hpp"
#include "br_core/types.hpp"

namespace br {

// Grid generation parameters (config/grid_params.yaml). Origins and sizes are for Blue.
// Grid::build mirrors them for Red (origin.x -> -(origin.x + nx * resolution)).
struct GridParams {
	struct TierDims {
		Vec2 origin; // lower-left corner of cell (0,0), Blue
		int nx = 0, ny = 0;
	};
	double resolution = 0.25;
	double robot_radius = 0.30;
	double safety_margin = 0.05;
	std::array<TierDims, 3> tiers{}; // indexed by Tier

	// Defaults of D3.2 (0.25 m, 0.30 m, 0.05 m; ground 44x44, L1 28x24, L2 12x12).
	static GridParams defaults();
	// Throws std::runtime_error (with the key path) on a schema error or an unreadable file.
	static GridParams load(const std::string& path);
	double footprintRadius() const { return robot_radius + safety_margin; }
};

// An approach pose of a POI, with the free cell the planner drives to first.
struct GridApproach {
	Pose2 pose;
	CellIdx cell{-1, -1}; // nearest traversable cell, (-1,-1) if none within the snap radius
	bool valid = true;   // the exact pose passes the footprint rule (false: placeholder needs fixing)
};

struct GridPoi {
	std::string id, type;
	Pose2 pose;
	CellIdx cell{-1, -1};
	bool shared = false, accessible = true;
	std::vector<GridApproach> approach;
};

// A connector endpoint on this tier (climb station, stairs foot, ramp end).
struct GridConnector {
	std::string id, kind /* "drive" | "mech" */, action;
	CellIdx from_cell{-1, -1};
	Pose2 from_pose;
	Tier to_tier = Tier::L1;
	Pose2 to_pose;
	double cost_s = 0.0;
};

// One tier grid (D3.2). Chars: x forbidden, # obstacle, T Transfer, S Building Spot,
// R start/retry zone, C climb, P approach cell, . free. Row 0 = lowest y.
// Cell (i,j) centre = (ox + (i + 0.5) res, oy + (j + 0.5) res).
class Grid {
	public:
	static constexpr double kSnapRadius = 0.5; // D3.4 start-cell fallback (m)

	// Builds the grid of `tier` for the team the spec was loaded for.
	static Grid build(const FieldSpec& spec, const GridParams& params, Tier tier);

	// ---- metadata
	Tier tier() const { return tier_; }
	Team team() const { return team_; }
	double z() const { return z_; }
	double resolution() const { return res_; }
	Vec2 origin() const { return origin_; }
	int nx() const { return nx_; }
	int ny() const { return ny_; }
	double robotRadius() const { return robot_radius_; }
	double safetyMargin() const { return safety_margin_; }
	double spotSize() const { return spot_size_; }
	const std::string& fieldSha1() const { return sha1_; }
	const std::vector<GridPoi>& pois() const { return pois_; }
	const std::vector<GridConnector>& connectors() const { return connectors_; }
	const GridPoi* findPoi(const std::string& id) const;

	// ---- cells
	bool inBounds(int i, int j) const { return i >= 0 && j >= 0 && i < nx_ && j < ny_; }
	bool inBounds(CellIdx c) const { return inBounds(c.i, c.j); }
	int cellId(int i, int j) const { return j * nx_ + i; }
	Vec2 centre(int i, int j) const { return {origin_.x + (i + 0.5) * res_, origin_.y + (j + 0.5) * res_}; }
	Vec2 centre(CellIdx c) const { return centre(c.i, c.j); }
	// Cell containing the point (may be out of bounds; check inBounds).
	CellIdx cellOf(Vec2 p) const;
	// Current char (static layer plus dynamic blocking); 'x' outside the grid.
	char at(int i, int j) const { return inBounds(i, j) ? rows_[static_cast<size_t>(j)][static_cast<size_t>(i)] : 'x'; }
	char at(CellIdx c) const { return at(c.i, c.j); }
	static bool isTraversable(char c){ return c == '.' || c == 'T' || c == 'R' || c == 'C' || c == 'P'; }
	bool traversable(int i, int j) const { return isTraversable(at(i, j)); }
	bool traversable(CellIdx c) const { return traversable(c.i, c.j); }
	size_t countTraversable() const;
	size_t count(char ch) const;
	// Free cell with the centre nearest to p within max_dist. Ties: own side of the team,
	// then lowest j. (-1,-1) if none. If the cell of p is free, return it.
	CellIdx nearestTraversable(Vec2 p, double max_dist = kSnapRadius) const;
	// Rows with the current dynamic layer applied; row 0 = lowest y.
	const std::vector<std::string>& rows() const { return rows_; }
	// The static rows (what the YAML stores).
	const std::vector<std::string>& baseRows() const { return base_rows_; }
	// rows() as text, highest y first (so that it reads like a plan view), one line per row.
	std::string ascii() const;

	// ---- dynamic layer (D3.2): a Building Spot with a tower becomes '#' (inflated by robot
	// radius). Returns false if `spot_id` is not a building spot of this tier.
	bool setSpotBlocked(const std::string& spot_id, bool blocked);
	bool spotBlocked(const std::string& spot_id) const;
	const std::vector<std::string>& blockedSpots() const { return blocked_; }
	// Inflation radius (m) of a tower on `spot_id`: min(robot radius + safety margin,
	// distance from the nearest approach cell centre on this tier to the spot), >= 0.
	// Approach cells stay free. 'S' cells of the spot always become '#'.
	double towerInflation(const std::string& spot_id) const;

	// ---- build from stored parts (grid YAML reader, tests). Redoes the dynamic layer.
	struct Parts {
		Tier tier = Tier::L1;
		Team team = Team::Blue;
		double z = 0.0, resolution = 0.25;
		Vec2 origin;
		int nx = 0, ny = 0;
		double robot_radius = 0.30, safety_margin = 0.05, spot_size = 0.5;
		std::string field_spec_sha1;
		std::vector<std::string> rows;
		std::vector<GridPoi> pois;
		std::vector<GridConnector> connectors;
		std::vector<std::string> blocked_spots;
	};
	static Grid fromParts(Parts parts); // throws std::runtime_error if rows do not match nx x ny

	private:
	void rebuildDynamic();

	Tier tier_ = Tier::L1;
	Team team_ = Team::Blue;
	double z_ = 0.0, res_ = 0.25;
	Vec2 origin_;
	int nx_ = 0, ny_ = 0;
	double robot_radius_ = 0.30, safety_margin_ = 0.05, spot_size_ = 0.5;
	std::string sha1_;
	std::vector<std::string> base_rows_, rows_;
	std::vector<GridPoi> pois_;
	std::vector<GridConnector> connectors_;
	std::vector<std::string> blocked_;
};

// ---- grid YAML (D3.3) -------------------------------------------------------
std::string gridToYaml(const Grid& g);
Grid gridFromYaml(const std::string& yaml_text); // throws std::runtime_error with the key path
void saveGridYaml(const Grid& g, const std::string& path);
Grid loadGridYaml(const std::string& path);
// Writes a binary PGM (row 0 of the image = highest y; free 254, all else 0)
// and a Nav2-style map YAML with the same name next to it.
void saveGridPgm(const Grid& g, const std::string& pgm_path);
} // namespace br

#endif
