#ifndef BR_TRAJ_INTERPOLATE_HPP
#define BR_TRAJ_INTERPOLATE_HPP

#include <vector>

namespace br_traj{

struct Waypoint{
	double x;
	double y;
	double yaw;
};

// Same as numpy.unwrap (period 2*pi)
std::vector<double> unwrapYaw(const std::vector<double>& yaw);

// Curvature corrected moving average on x/y, yaw is copied. Output length = input length
std::vector<Waypoint> ccmaSmooth(const std::vector<Waypoint>& pts, int w_ma, int w_cc);

// Straight line between waypoints, round(dist * ppm) + 2 points per segment, optional
// CCMA. dedupe: a point equal (x, y) to the one before is dropped, so a joint waypoint
// appears once (a zero step gives the tracker atan2(0, 0)). First and last point stay.
std::vector<Waypoint> interpolate(
	const std::vector<Waypoint>& wps,
	double ppm = 20.0,
	bool smooth = true,
	int w_ma = 300,
	int w_cc = 3,
	bool dedupe = true
);

}

#endif // BR_TRAJ_INTERPOLATE_HPP
