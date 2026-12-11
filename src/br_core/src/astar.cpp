// BR core 8-connected A* with turn penalty (D3.4 point 1)
// Robot Club KMITL (RB27) BR team
#include <algorithm>
#include <cmath>
#include <queue>

#include "br_core/path_planner.hpp"

namespace br {

namespace {
constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
constexpr double kSqrt2 = 1.4142135623730951;

double octile(int dx, int dy){
	dx = std::abs(dx);
	dy = std::abs(dy);
	return (std::max(dx, dy) - std::min(dx, dy)) + kSqrt2 * std::min(dx, dy);
}

struct QItem {
	double f, h;
	int state;
	bool operator>(const QItem& o) const {
		if(f != o.f) return f > o.f;
		if(h != o.h) return h > o.h;
		return state > o.state;
	}
};
} // namespace

AStarResult astar(const Grid& g, CellIdx start, CellIdx goal, double turn_penalty){
	AStarResult res;
	if(!g.traversable(start) || !g.traversable(goal)) return res;
	const int nx = g.nx(), ny = g.ny();
	const int n_states = nx * ny * 9; // (cell, incoming direction 0..7 or 8 = none)
	std::vector<double> gc(static_cast<size_t>(n_states), std::numeric_limits<double>::infinity());
	std::vector<int> parent(static_cast<size_t>(n_states), -1);
	std::vector<char> closed(static_cast<size_t>(n_states), 0);
	auto state = [&](int i, int j, int d) { return (j * nx + i) * 9 + d; };

	std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem> > open;
	const int s0 = state(start.i, start.j, 8);
	gc[static_cast<size_t>(s0)] = 0.0;
	open.push({octile(goal.i - start.i, goal.j - start.j), octile(goal.i - start.i, goal.j - start.j), s0});
	int goal_state = -1;
	while(!open.empty()){
		const QItem it = open.top();
		open.pop();
		if(closed[static_cast<size_t>(it.state)]) continue;
		closed[static_cast<size_t>(it.state)] = 1;
		const int cell = it.state / 9, dir = it.state % 9;
		const int ci = cell % nx, cj = cell / nx;
		if(ci == goal.i && cj == goal.j){
			goal_state = it.state;
			break;
		}
		for(int d = 0; d < 8; ++d){
			const int ni = ci + kDx[d], nj = cj + kDy[d];
			if(!g.traversable(ni, nj)) continue;
			const bool diag = (kDx[d] != 0 && kDy[d] != 0);
			if(diag && !(g.traversable(ci + kDx[d], cj) && g.traversable(ci, cj + kDy[d]))) continue; // no corner cutting
			double step = diag ? kSqrt2 : 1.0;
			if(dir < 8 && turn_penalty > 0.0){
				const int diff = std::abs(d - dir);
				step += turn_penalty * std::min(diff, 8 - diff);
			}
			const int ns = state(ni, nj, d);
			const double ng = gc[static_cast<size_t>(it.state)] + step;
			if(ng < gc[static_cast<size_t>(ns)] - 1e-12){
				gc[static_cast<size_t>(ns)] = ng;
				parent[static_cast<size_t>(ns)] = it.state;
				const double h = octile(goal.i - ni, goal.j - nj);
				open.push({ng + h, h, ns});
			}
		}
	}
	if(goal_state < 0) return res;
	res.ok = true;
	res.cost = gc[static_cast<size_t>(goal_state)];
	for(int s = goal_state; s >= 0; s = parent[static_cast<size_t>(s)]){
		const int cell = s / 9;
		res.cells.push_back({cell % nx, cell / nx});
	}
	std::reverse(res.cells.begin(), res.cells.end());
	return res;
}
} // namespace br
