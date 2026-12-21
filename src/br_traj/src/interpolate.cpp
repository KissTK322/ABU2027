// BR trajectory maker math, waypoint interpolation and CCMA style smoothing
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <vector>

#include "br_traj/interpolate.hpp"

namespace br_traj{

std::vector<double> unwrapYaw(const std::vector<double>& yaw){
	std::vector<double> out(yaw);
	double offset = 0.0;
	for(size_t i = 1; i < yaw.size(); i++){
		double dd = yaw[i] - yaw[i - 1];
		double ddmod = std::fmod(dd + M_PI, 2.0 * M_PI);
		if(ddmod < 0.0)
			ddmod += 2.0 * M_PI;
		ddmod -= M_PI;
		if(ddmod == -M_PI && dd > 0.0)
			ddmod = M_PI;
		// jumps smaller than pi are left alone (numpy.unwrap)
		if(std::fabs(dd) >= M_PI)
			offset += ddmod - dd;
		out[i] = yaw[i] + offset;
	}
	return out;
}

// Binomial (pascal) kernel of 2*w+1 taps, sums to 1
static std::vector<double> pascalKernel(int w){
	std::vector<double> kernel(2 * w + 1);
	double sum = 0.0;
	for(int k = -w; k <= w; k++){
		double lg = std::lgamma(2.0 * w + 1.0) - std::lgamma(w + k + 1.0) - std::lgamma(w - k + 1.0);
		kernel[k + w] = std::exp(lg - 2.0 * w * std::log(2.0));
		sum += kernel[k + w];
	}
	for(double& c : kernel)
		c /= sum;
	return kernel;
}

std::vector<Waypoint> ccmaSmooth(const std::vector<Waypoint>& pts, int w_ma, int w_cc){
	const int n = static_cast<int>(pts.size());
	if(n < 3 || w_ma < 1)
		return pts;

	// 1. Moving average, the ends are padded with the first and last point
	const std::vector<double> kernel = pascalKernel(w_ma);
	std::vector<Waypoint> ma(pts);
	for(int i = 0; i < n; i++){
		double sx = 0.0;
		double sy = 0.0;
		for(int k = -w_ma; k <= w_ma; k++){
			const int j = std::min(std::max(i + k, 0), n - 1);
			sx += kernel[k + w_ma] * pts[j].x;
			sy += kernel[k + w_ma] * pts[j].y;
		}
		ma[i].x = sx;
		ma[i].y = sy;
	}

	// 2. Curvature fix. The MA pulls a turn inward by cos(d/2)^(2*w_ma) (d = turn angle per
	// sample). Push the point back out along the normal, at most as far as the MA moved it
	std::vector<Waypoint> out(ma);
	const int span = std::max(w_cc, 1);
	for(int i = span; i < n - span; i++){
		const double ax = ma[i].x - ma[i - span].x;
		const double ay = ma[i].y - ma[i - span].y;
		const double bx = ma[i + span].x - ma[i].x;
		const double by = ma[i + span].y - ma[i].y;
		const double la = std::hypot(ax, ay);
		const double lb = std::hypot(bx, by);
		if(la < 1e-9 || lb < 1e-9)
			continue;
		const double turn = std::atan2(ax * by - ay * bx, ax * bx + ay * by);
		if(std::fabs(turn) < 1e-6)
			continue;
		const double shrink = std::pow(std::cos(std::fabs(turn) / span / 2.0), 2.0 * w_ma);
		const double radius = 0.5 * (la + lb) / (2.0 * std::sin(std::fabs(turn) / 2.0));
		double push = radius * (1.0 / std::max(shrink, 1e-3) - 1.0);

		// normal pointing away from the turn center
		double nx = (turn > 0.0) ? ay + by : -(ay + by);
		double ny = (turn > 0.0) ? -(ax + bx) : (ax + bx);
		const double ln = std::hypot(nx, ny);
		if(ln < 1e-9)
			continue;
		nx /= ln;
		ny /= ln;

		const double moved = std::hypot(pts[i].x - ma[i].x, pts[i].y - ma[i].y);
		push = std::min(push, moved);
		out[i].x = ma[i].x + push * nx;
		out[i].y = ma[i].y + push * ny;
	}
	return out;
}

// numpy.linspace(a, b, count)
static double linspaceAt(double a, double b, size_t count, size_t i){
	if(i + 1 == count)
		return b;
	return a + static_cast<double>(i) * ((b - a) / static_cast<double>(count - 1));
}

std::vector<Waypoint> interpolate(const std::vector<Waypoint>& wps, double ppm, bool smooth, int w_ma, int w_cc, bool dedupe){
	if(wps.size() < 2){
		std::vector<Waypoint> single;
		for(const Waypoint& wp : wps)
			single.push_back(wp);
		return single;
	}

	std::vector<double> yawList;
	for(const Waypoint& wp : wps)
		yawList.push_back(wp.yaw);
	const std::vector<double> yaws = unwrapYaw(yawList);

	std::vector<Waypoint> out;
	for(size_t i = 0; i + 1 < wps.size(); i++){
		// std::nearbyint rounds half to even like python round()
		const long n = std::max(0L, static_cast<long>(std::nearbyint(std::hypot(wps[i + 1].x - wps[i].x, wps[i + 1].y - wps[i].y) * ppm)));
		const size_t count = static_cast<size_t>(n) + 2;
		for(size_t k = 0; k < count; k++){
			Waypoint p;
			p.x = linspaceAt(wps[i].x, wps[i + 1].x, count, k);
			p.y = linspaceAt(wps[i].y, wps[i + 1].y, count, k);
			p.yaw = linspaceAt(yaws[i], yaws[i + 1], count, k);
			if(dedupe && !out.empty() && out.back().x == p.x && out.back().y == p.y){
				// the last point keeps its own yaw
				if(i + 2 == wps.size() && k + 1 == count)
					out.back().yaw = p.yaw;
				continue;
			}
			out.push_back(p);
		}
	}

	if(smooth){
		out = ccmaSmooth(out, w_ma, w_cc);
		// first and last point stay on the waypoints
		out.front().x = wps.front().x;
		out.front().y = wps.front().y;
		out.back().x = wps.back().x;
		out.back().y = wps.back().y;
	}
	return out;
}

}
