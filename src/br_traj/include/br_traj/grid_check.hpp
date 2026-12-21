#ifndef BR_TRAJ_GRID_CHECK_HPP
#define BR_TRAJ_GRID_CHECK_HPP

#include <vector>

#include "br_traj/interpolate.hpp"

namespace br_traj{

// One tier grid as the path check sees it (copy of the planner's OccupancyGrid, no ROS)
struct TierMap{
	double ox = 0.0;	// lower left corner of cell (0, 0)
	double oy = 0.0;
	double res = 0.25;
	int nx = 0;
	int ny = 0;
	std::vector<char> blocked;	// row 0 = lowest y, 1 = not free

	bool inBounds(int i, int j) const { return i >= 0 && j >= 0 && i < nx && j < ny; }
	// Out of the grid counts as blocked
	bool freeCell(int i, int j) const { return inBounds(i, j) && !blocked[static_cast<size_t>(j * nx + i)]; }
	bool freeAt(double x, double y) const;
};

// Distance from (x, y) to the nearest blocked cell centre (outside = blocked), max `cap`
double clearanceAt(const TierMap& m, double x, double y, double cap);

// Smoothing may move a point only as far as the grid allows. Point i of `smooth` is kept
// when, in a tier grid where raw[i] is free, it is in a free cell and its clearance is
// at least min(clearance of raw[i], radius). Else the raw point is used. `taper` samples
// before and after a replaced run blend raw to smooth (no step). Same length needed.
// `replaced` gets the number of points that are not fully smoothed.
std::vector<Waypoint> guardSmoothed(
	const std::vector<Waypoint>& raw,
	const std::vector<Waypoint>& smooth,
	const std::vector<TierMap>& maps,
	double radius,
	int taper = 10,
	int* replaced = nullptr
);

}

#endif // BR_TRAJ_GRID_CHECK_HPP
