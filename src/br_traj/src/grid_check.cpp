// BR trajectory maker, check of a smoothed path against the tier grids
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <vector>

#include "br_traj/grid_check.hpp"

namespace br_traj{

bool TierMap::freeAt(double x, double y) const {
	return freeCell(static_cast<int>(std::floor((x - ox) / res)), static_cast<int>(std::floor((y - oy) / res)));
}

double clearanceAt(const TierMap& m, double x, double y, double cap){
	const int ci = static_cast<int>(std::floor((x - m.ox) / m.res));
	const int cj = static_cast<int>(std::floor((y - m.oy) / m.res));
	const int reach = static_cast<int>(std::ceil(cap / m.res)) + 1;
	double best = cap;
	for(int j = cj - reach; j <= cj + reach; j++)
		for(int i = ci - reach; i <= ci + reach; i++){
			if(m.freeCell(i, j))
				continue;
			const double d = std::hypot(m.ox + (i + 0.5) * m.res - x, m.oy + (j + 0.5) * m.res - y);
			best = std::min(best, d);
		}
	return best;
}

// Point q may replace the raw point r when one grid that has r free also accepts q
static bool pointOk(const std::vector<TierMap>& maps, const Waypoint& r, const Waypoint& q, double radius){
	for(const TierMap& m : maps){
		if(!m.freeAt(r.x, r.y))
			continue;
		if(!m.freeAt(q.x, q.y))
			continue;
		const double need = std::min(clearanceAt(m, r.x, r.y, radius), radius);
		if(clearanceAt(m, q.x, q.y, radius) + 1e-9 >= need)
			return true;
	}
	return false;
}

std::vector<Waypoint> guardSmoothed(const std::vector<Waypoint>& raw, const std::vector<Waypoint>& smooth,
	const std::vector<TierMap>& maps, double radius, int taper, int* replaced){
	const size_t n = raw.size();
	if(smooth.size() != n){
		if(replaced)
			*replaced = static_cast<int>(n);
		return raw;
	}

	// weight 1 = smoothed point, 0 = raw point
	std::vector<double> w(n, 1.0);
	std::vector<bool> bad(n, false);
	for(size_t i = 0; i < n; i++)
		// a point that did not move needs no check
		bad[i] = std::hypot(smooth[i].x - raw[i].x, smooth[i].y - raw[i].y) > 1e-12 && !pointOk(maps, raw[i], smooth[i], radius);

	std::vector<Waypoint> out(n);
	// Taper, then check the blended points too. A blended point that fails becomes raw and
	// the taper is made again, so the loop ends after at most n rounds
	for(size_t round = 0; round <= n; round++){
		std::vector<double> dist(n, 1e9);
		for(size_t i = 0; i < n; i++)
			if(bad[i])
				dist[i] = 0.0;
		for(size_t i = 1; i < n; i++)
			dist[i] = std::min(dist[i], dist[i - 1] + 1.0);
		for(size_t i = n - 1; i-- > 0;)
			dist[i] = std::min(dist[i], dist[i + 1] + 1.0);
		bool again = false;
		for(size_t i = 0; i < n; i++){
			w[i] = (taper > 0) ? std::min(1.0, dist[i] / taper) : (bad[i] ? 0.0 : 1.0);
			out[i] = raw[i];
			out[i].x = raw[i].x + w[i] * (smooth[i].x - raw[i].x);
			out[i].y = raw[i].y + w[i] * (smooth[i].y - raw[i].y);
			if(w[i] > 0.0 && w[i] < 1.0 && !pointOk(maps, raw[i], out[i], radius)){
				bad[i] = true;
				again = true;
			}
		}
		if(!again)
			break;
	}

	if(replaced){
		int count = 0;
		for(size_t i = 0; i < n; i++)
			if(w[i] < 1.0)
				count++;
		*replaced = count;
	}
	return out;
}

}
