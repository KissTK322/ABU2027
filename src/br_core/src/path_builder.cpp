// BR core cell-centre path builder (D3.4 points 2-4)
// Robot Club KMITL (RB27) BR team
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "br_core/path_planner.hpp"

namespace br {

PathParams::Mode PathParams::parseMode(const std::string& s){
	if(s == "cell_centres") return Mode::CellCentres;
	if(s == "string_pulled") return Mode::StringPulled;
	throw std::runtime_error("unknown path_mode '" + s + "' (expected cell_centres or string_pulled)");
}

std::vector<Pose2> dropCollinear(const std::vector<Pose2>& p, const std::vector<size_t>& keep, double eps){
	if(p.size() < 3) return p;
	std::vector<Pose2> out;
	out.push_back(p.front());
	for(size_t k = 1; k + 1 < p.size(); ++k){
		const Pose2& a = out.back();
		const Pose2& b = p[k];
		const Pose2& c = p[k + 1];
		const double abx = b.x - a.x, aby = b.y - a.y, bcx = c.x - b.x, bcy = c.y - b.y;
		const double cross = abx * bcy - aby * bcx;
		const double dot = abx * bcx + aby * bcy;
		const bool protect = std::find(keep.begin(), keep.end(), k) != keep.end();
		const bool collinear = std::fabs(cross) <= eps && dot > 0.0;
		if(!collinear || protect) out.push_back(b);
	}
	out.push_back(p.back());
	return out;
}

void unwrapYaw(std::vector<Pose2>& poses){
	for(size_t k = 1; k < poses.size(); ++k){
		double d = poses[k].yaw - poses[k - 1].yaw;
		d = std::fmod(d, 2.0 * kPi);
		if(d > kPi) d -= 2.0 * kPi;
		if(d < -kPi) d += 2.0 * kPi;
		poses[k].yaw = poses[k - 1].yaw + d;
	}
}

double holdYaw(std::vector<Pose2>& poses, size_t lo, size_t hi, double entry_yaw){
	if(lo >= hi || hi >= poses.size()) return entry_yaw;
	const double axis = std::atan2(poses[hi].y - poses[lo].y, poses[hi].x - poses[lo].x);
	const double other = axis + kPi;
	const double yaw = std::fabs(wrapAngle(axis - entry_yaw)) <= std::fabs(wrapAngle(other - entry_yaw)) ? axis : other;
	for(size_t k = lo; k <= hi; ++k) poses[k].yaw = yaw;
	return yaw;
}

void keepYawInArea(std::vector<Pose2>& poses, const Shape& area){
	if(poses.size() < 2) return;
	auto inside = [&](double x, double y) { return pointInShape({x, y}, area); };
	const bool leaves = inside(poses.front().x, poses.front().y);
	if(leaves && inside(poses.back().x, poses.back().y)) return; // a short move inside, as before
	// First segment that crosses the edge
	for(size_t k = 0; k + 1 < poses.size(); ++k){
		const Pose2 a = poses[k], b = poses[k + 1];
		const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 0.02)));
		for(int s = 1; s <= n; ++s){
			const double u = static_cast<double>(s) / n;
			const Pose2 q{a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), leaves ? poses.front().yaw : poses.back().yaw};
			if(inside(q.x, q.y) == leaves) continue;
			if(leaves)
				for(size_t i = 1; i <= k; ++i) poses[i].yaw = q.yaw;
			if(s < n) poses.insert(poses.begin() + static_cast<long>(k) + 1, q);
			else poses[k + 1].yaw = q.yaw;
			return;
		}
	}
}

namespace {
// True if the straight segment between two cell centres only touches free cells
// (sampled).
bool lineClear(const Grid& g, Vec2 a, Vec2 b){
	const double d = std::hypot(b.x - a.x, b.y - a.y);
	const int n = std::max(1, static_cast<int>(std::ceil(d / (g.resolution() * 0.25))));
	for(int k = 0; k <= n; ++k){
		const double t = static_cast<double>(k) / n;
		const CellIdx c = g.cellOf({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
		if(!g.traversable(c)) return false;
	}
	return true;
}
} // namespace

void lineUpBeforeArea(std::vector<Pose2>& poses, const Shape& area, const Grid& g, double run){
	auto inside = [&](const Pose2& p) { return pointInShape({p.x, p.y}, area); };
	if(poses.size() < 3 || inside(poses.front())) return;
	size_t in = 1;
	while(in < poses.size() && !inside(poses[in])) ++in;
	if(in + 1 >= poses.size()) return;
	const Pose2 &e = poses[in], &n = poses[in + 1];
	const double len = std::hypot(n.x - e.x, n.y - e.y);
	if(len < 1e-6) return;
	const double ux = (n.x - e.x) / len, uy = (n.y - e.y) / len;
	const Pose2 a{e.x - run * ux, e.y - run * uy, e.yaw};
	if(!lineClear(g, {a.x, a.y}, {e.x, e.y})) return;
	// Last pose that stays: not too close to the area, with a free way to `a`
	auto stays = [&](const Pose2& p) {
					 return std::hypot(p.x - e.x, p.y - e.y) >= run && lineClear(g, {p.x, p.y}, {a.x, a.y});
				 };
	size_t from = in - 1;
	while(from > 0 && !stays(poses[from])) --from;
	if(!stays(poses[from])) return;
	poses.erase(poses.begin() + static_cast<long>(from) + 1, poses.begin() + static_cast<long>(in));
	if(std::hypot(poses[from].x - a.x, poses[from].y - a.y) > 0.05) poses.insert(poses.begin() + static_cast<long>(from) + 1, a);
}

PathResult PathBuilder::build(const Pose2& start, const Pose2& goal) const {
	PathResult r;
	const Grid& g = *g_;
	const CellIdx sc = g.nearestTraversable({start.x, start.y}, p_.snap_radius);
	if(sc.i < 0){
		r.error = "start pose (" + std::to_string(start.x) + ", " + std::to_string(start.y) + ") has no traversable cell within " +
		          std::to_string(p_.snap_radius) + " m on tier " + toString(g.tier());
		return r;
	}
	const CellIdx gc = g.nearestTraversable({goal.x, goal.y}, p_.snap_radius);
	if(gc.i < 0){
		r.error = "goal pose (" + std::to_string(goal.x) + ", " + std::to_string(goal.y) + ") has no traversable cell within " +
		          std::to_string(p_.snap_radius) + " m on tier " + toString(g.tier());
		return r;
	}
	const AStarResult a = astar(g, sc, gc, p_.turn_penalty);
	if(!a.ok){
		r.error = std::string("no path on tier ") + toString(g.tier()) + " between cells (" + std::to_string(sc.i) + "," +
		          std::to_string(sc.j) + ") and (" + std::to_string(gc.i) + "," + std::to_string(gc.j) + ")";
		return r;
	}
	r.cells = a.cells;

	std::vector<CellIdx> cells = a.cells;
	if(p_.mode == PathParams::Mode::StringPulled && cells.size() > 2){
		std::vector<CellIdx> pulled{cells.front()};
		size_t anchor = 0;
		while(anchor + 1 < cells.size()){
			size_t far = anchor + 1;
			for(size_t j = cells.size() - 1; j > anchor + 1; --j)
				if(lineClear(g, g.centre(cells[anchor]), g.centre(cells[j]))){
					far = j;
					break;
				}
			pulled.push_back(cells[far]);
			anchor = far;
		}
		cells = pulled;
	}

	// Unwrapped goal yaw: within pi of the start yaw, equal to the goal yaw modulo 2*pi.
	const double goal_yaw = start.yaw + wrapAngle(goal.yaw - start.yaw);
	std::vector<Pose2> poses;
	poses.push_back(start);
	auto push = [&](Pose2 q) {
					if(std::hypot(q.x - poses.back().x, q.y - poses.back().y) < 1e-9) return; // duplicate
					poses.push_back(q);
				};
	// End shortcuts: a start/goal pose inside its own A* cell joins straight to the next
	// centre (no wiggle on short moves). Both cells together are convex, so it stays free.
	auto sameCell = [](CellIdx a, CellIdx b) { return a.i == b.i && a.j == b.j; };
	size_t first = 0, last = cells.size() - 1;
	if(cells.size() >= 2){
		const bool start_inside = sameCell(g.cellOf({start.x, start.y}), cells.front());
		const bool goal_inside = sameCell(g.cellOf({goal.x, goal.y}), cells.back());
		const bool pulled = p_.mode == PathParams::Mode::StringPulled;
		if(start_inside && (!pulled || lineClear(g, {start.x, start.y}, g.centre(cells[1])))) first = 1;
		if(goal_inside && (!pulled || lineClear(g, g.centre(cells[cells.size() - 2]), {goal.x, goal.y}))) last = cells.size() - 2;
	}else if(sameCell(g.cellOf({start.x, start.y}), cells.front()) && sameCell(g.cellOf({goal.x, goal.y}), cells.front())){
		first = 1; // start and goal in one free cell: drive straight (no centre waypoint)
		last = 0;
	}
	for(size_t k = first; k <= last && k < cells.size(); ++k){
		const Vec2 v = g.centre(cells[k]);
		push({v.x, v.y, goal_yaw});
	}
	// The exact goal pose. If it is on the last cell centre, that waypoint is replaced.
	if(poses.size() > 1 && std::hypot(goal.x - poses.back().x, goal.y - poses.back().y) < 1e-9) poses.pop_back();
	poses.push_back({goal.x, goal.y, goal_yaw});
	if(poses.size() < 2) poses.push_back(poses.front());

	poses = dropCollinear(poses);
	unwrapYaw(poses);
	r.poses = std::move(poses);
	for(size_t k = 1; k < r.poses.size(); ++k) r.length_m += std::hypot(r.poses[k].x - r.poses[k - 1].x, r.poses[k].y - r.poses[k - 1].y);
	r.ok = true;
	return r;
}
} // namespace br
