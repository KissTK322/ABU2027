// BR core multi-tier router and PoiTimeTable (D3.4 points 5-7)
// Robot Club KMITL (RB27) BR team
#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <stdexcept>

#include "br_core/path_planner.hpp"

namespace br {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kSqrt2 = 1.4142135623730951;
constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};

bool legalMove(const Grid& g, int ci, int cj, int di, int dj){
	if(!g.traversable(ci + di, cj + dj)) return false;
	if(di != 0 && dj != 0 && !(g.traversable(ci + di, cj) && g.traversable(ci, cj + dj))) return false; // no corner cutting
	return true;
}

// Shortest 8-connected paths (m) from a pose on `g` to each cell centre, plus corners
// (same length: fewer corners). Like PathBuilder: a pose in its own free cell joins any
// legal neighbour centre or its own, a snapped pose joins its centre only
struct PoseFlood {
	std::vector<double> dist;
	std::vector<int> corners;
	std::vector<double> heading; // direction of the last segment into the cell, NaN if none yet
	Pose2 pose;
	CellIdx cell{-1, -1};
	bool inside = false;
};

double angDiff(double a, double b){
	if(std::isnan(a) || std::isnan(b)) return 0.0;
	return std::fabs(wrapAngle(a - b));
}

PoseFlood flood(const Grid& g, const Pose2& pose, CellIdx src, double corner_rad){
	const int nx = g.nx(), ny = g.ny();
	PoseFlood f;
	const size_t N = static_cast<size_t>(nx * ny);
	f.dist.assign(N, kInf);
	f.corners.assign(N, 0);
	f.heading.assign(N, std::nan(""));
	f.pose = pose;
	f.cell = src;
	if(!g.traversable(src)) return f;
	const CellIdx own = g.cellOf({pose.x, pose.y});
	f.inside = own.i == src.i && own.j == src.j;
	struct Item {
		long long key;
		int corners;
		int id;
		bool operator>(const Item& o) const { return key != o.key ? key > o.key : corners > o.corners; }
	};
	std::priority_queue<Item, std::vector<Item>, std::greater<Item> > q;
	auto better = [&](size_t id, double d, int c) { return d < f.dist[id] - 1e-9 || (d < f.dist[id] + 1e-9 && c < f.corners[id]); };
	auto push = [&](size_t id, double d, int c, double h) {
					f.dist[id] = d;
					f.corners[id] = c;
					f.heading[id] = h;
					q.push({std::llround(d * 1e6), c, static_cast<int>(id)});
				};
	auto seed = [&](int i, int j) {
					const Vec2 c = g.centre({i, j});
					const double dx = c.x - pose.x, dy = c.y - pose.y, d = std::hypot(dx, dy);
					const size_t id = static_cast<size_t>(j * nx + i);
					if(better(id, d, 0)) push(id, d, 0, d > 1e-9 ? std::atan2(dy, dx) : std::nan(""));
				};
	seed(src.i, src.j);
	if(f.inside)
		for(int k = 0; k < 8; ++k)
			if(legalMove(g, src.i, src.j, kDx[k], kDy[k])) seed(src.i + kDx[k], src.j + kDy[k]);
	while(!q.empty()){
		const Item it = q.top();
		q.pop();
		const size_t id = static_cast<size_t>(it.id);
		if(it.key != std::llround(f.dist[id] * 1e6) || it.corners != f.corners[id]) continue; // stale
		const double d = f.dist[id];
		const int ci = it.id % nx, cj = it.id / nx;
		for(int k = 0; k < 8; ++k){
			if(!legalMove(g, ci, cj, kDx[k], kDy[k])) continue;
			const int ni = ci + kDx[k], nj = cj + kDy[k];
			const bool diag = kDx[k] != 0 && kDy[k] != 0;
			const double nd = d + (diag ? kSqrt2 : 1.0) * g.resolution();
			const double h = std::atan2(kDy[k], kDx[k]);
			const int nc = f.corners[id] + (angDiff(h, f.heading[id]) > corner_rad ? 1 : 0);
			const size_t nid = static_cast<size_t>(nj * nx + ni);
			if(better(nid, nd, nc)) push(nid, nd, nc, h);
		}
	}
	(void)ny;
	return f;
}

// Drive time (s, no settle) from the flooded pose to `pose` (snapped `cell`), speed v.
// Same TimeModel::legTime as the PathBuilder polyline. +inf if unreachable.
double driveTo(const Grid& g, const PoseFlood& f, const Pose2& pose, CellIdx cell, const TimeModel& tm, double v){
	const int nx = g.nx();
	const double corner_rad = tm.turn_threshold_deg * kPi / 180.0;
	const CellIdx own = g.cellOf({pose.x, pose.y});
	const bool inside = own.i == cell.i && own.j == cell.j;
	if(f.inside && inside){  // one free cell, or two adjacent ones: straight line
		const int di = cell.i - f.cell.i, dj = cell.j - f.cell.j;
		if((di == 0 && dj == 0) || (std::abs(di) <= 1 && std::abs(dj) <= 1 && legalMove(g, f.cell.i, f.cell.j, di, dj)))
			return tm.legTime(std::hypot(pose.x - f.pose.x, pose.y - f.pose.y), 0, v);
	}
	double best = kInf;
	auto at = [&](CellIdx c) {
				  const size_t id = static_cast<size_t>(c.j * nx + c.i);
				  if(!std::isfinite(f.dist[id])) return;
				  const Vec2 ctr = g.centre(c);
				  const double dx = pose.x - ctr.x, dy = pose.y - ctr.y, d = std::hypot(dx, dy);
				  const int corner = d > 1e-9 && angDiff(std::atan2(dy, dx), f.heading[id]) > corner_rad ? 1 : 0;
				  best = std::min(best, tm.legTime(f.dist[id] + d, f.corners[id] + corner, v));
			  };
	at(cell);
	if(inside)
		for(int k = 0; k < 8; ++k)
			if(legalMove(g, cell.i, cell.j, kDx[k], kDy[k])) at({cell.i + kDx[k], cell.j + kDy[k]});
	return best;
}

// "climb_L2_E3:from" on L1 -> 'E' (alias "climb_E" of the table). 0 if not an L1 station
// node.
char climbAliasEdge(const std::string& label){
	const auto pos = label.find("_L2_");
	if(label.rfind("climb", 0) != 0 || pos == std::string::npos || label.size() <= pos + 4 || label.size() < 5 ||
	   label.compare(label.size() - 5, 5, ":from") != 0)
		return 0;
	return label[pos + 4];
}
} // namespace

// -----------------------------------------------------------------------------
// PoiTimeTable

PoiTimeTable::PoiTimeTable(std::vector<std::string> ids, std::vector<double> matrix) : ids_(std::move(ids)), m_(std::move(matrix)){
	if(m_.size() != ids_.size() * ids_.size()) throw std::invalid_argument("PoiTimeTable: matrix size does not match the id count");
	for(size_t k = 0; k < ids_.size(); ++k) index_[ids_[k]] = static_cast<int>(k);
}

int PoiTimeTable::indexOf(const std::string& id) const {
	const auto it = index_.find(id);
	return it == index_.end() ? -1 : it->second;
}

double PoiTimeTable::time(const std::string& from, const std::string& to) const {
	const int a = indexOf(from), b = indexOf(to);
	if(a < 0 || b < 0) return kUnreachable;
	return time(a, b);
}

// -----------------------------------------------------------------------------
// MultiTierRouter: construction

MultiTierRouter::MultiTierRouter(const FieldSpec& spec, std::array<Grid, 3> grids, TimeModel tm, PathParams pp, RouterOptions opt)
	: spec_(spec), grids_(std::move(grids)), tm_(tm), pp_(pp), opt_(std::move(opt)){
	rebuild();
}

MultiTierRouter MultiTierRouter::make(const FieldSpec& spec, const GridParams& gp, const TimeModel& tm, PathParams pp, RouterOptions opt){
	std::array<Grid, 3> grids{Grid::build(spec, gp, Tier::Ground), Grid::build(spec, gp, Tier::L1), Grid::build(spec, gp, Tier::L2)};
	return MultiTierRouter(spec, std::move(grids), tm, pp, std::move(opt));
}

void MultiTierRouter::setGrid(Tier t, Grid g){
	grids_[static_cast<size_t>(t)] = std::move(g);
	rebuild();
}

void MultiTierRouter::rebuild(){
	corner_rad_ = tm_.turn_threshold_deg * kPi / 180.0;
	buildNodes();
	buildGraph();
	buildTable();
}



void MultiTierRouter::buildNodes(){
	nodes_.clear();
	conns_.clear();
	auto disabled = [&](const std::string& id) { return std::find(opt_.disabled_connectors.begin(),
		opt_.disabled_connectors.end(), id) != opt_.disabled_connectors.end(); };
	auto addNode = [&](Node n) {
					   nodes_.push_back(std::move(n));
					   return static_cast<int>(nodes_.size()) - 1;
				   };
	for(const Tier t : {Tier::Ground, Tier::L1, Tier::L2}){
		const Grid& g = grid(t);
		for(const auto& p : g.pois()){
			if(!p.accessible) continue;
			if(p.approach.empty()){
				if(p.cell.i < 0) continue;
				addNode({p.id, p.id, -1, t, p.pose, p.cell});
			}else{
				for(size_t k = 0; k < p.approach.size(); ++k){
					if(p.approach[k].cell.i < 0) continue;
					addNode({p.id + "#" + std::to_string(k), p.id, static_cast<int>(k), t, p.approach[k].pose, p.approach[k].cell});
				}
			}
		}
	}
	for(const Tier t : {Tier::Ground, Tier::L1, Tier::L2}){
		for(const auto& c : grid(t).connectors()){
			if(disabled(c.id) || c.from_cell.i < 0) continue;
			const Grid& dst = grid(c.to_tier);
			const CellIdx to_cell = dst.nearestTraversable({c.to_pose.x, c.to_pose.y}, Grid::kSnapRadius);
			if(to_cell.i < 0) continue;
			Conn k;
			k.id = c.id;
			k.action = c.action;
			k.drive = (c.kind == "drive");
			k.from_tier = t;
			k.to_tier = c.to_tier;
			k.from_pose = c.from_pose;
			k.to_pose = c.to_pose;
			k.cost_s = c.cost_s;
			if(k.drive){
				const ConnectorSpec* cs = nullptr;
				for(const auto& s : spec_.connectors())
					if(s.id == c.id) cs = &s;
				if(!cs || cs->waypoints.size() < 2) continue;
				k.waypoints = cs->waypoints;
				k.hold_yaw = cs->hold_yaw;
			}else if(k.cost_s <= 0.0){
				k.cost_s = (c.action == "climb_stairs") ? tm_.stairs_climb_s : (c.action == "climb_down" ? tm_.climb_down_s : tm_.climb_up_s);
			}
			k.from_node = addNode({c.id + ":from", "", -1, t, c.from_pose, c.from_cell});
			k.to_node = addNode({c.id + ":to", "", -1, c.to_tier, c.to_pose, to_cell});
			conns_.push_back(std::move(k));
		}
	}
}

void MultiTierRouter::buildGraph(){
	adj_.assign(nodes_.size(), {});
	// Intra-tier edges from one flood per node.
	for(size_t a = 0; a < nodes_.size(); ++a){
		const Node& na = nodes_[a];
		const Grid& g = grid(na.tier);
		// Drive edge = TimeModel::legTime of the polyline PathBuilder would build. Tracker
		// settle is not in the edge: paid once per drive leg (see the Mech edge and buildTable).
		const PoseFlood fl = flood(g, na.pose, na.cell, corner_rad_);
		for(size_t b = 0; b < nodes_.size(); ++b){
			if(a == b || nodes_[b].tier != na.tier) continue;
			const double t = driveTo(g, fl, nodes_[b].pose, nodes_[b].cell, tm_, tm_.vMax(na.tier));
			if(!std::isfinite(t)) continue;
			adj_[a].push_back({static_cast<int>(b), t, Edge::Kind::Intra, -1, false});
		}
	}
	for(size_t k = 0; k < conns_.size(); ++k){
		const Conn& c = conns_[k];
		if(c.drive){
			const double t = tm_.driveTime(c.waypoints, tm_.v_ramp);
			adj_[static_cast<size_t>(c.from_node)].push_back({c.to_node, t, Edge::Kind::Drive, static_cast<int>(k), false});
			adj_[static_cast<size_t>(c.to_node)].push_back({c.from_node, t, Edge::Kind::Drive, static_cast<int>(k), true});
		}else{
			// the drive leg that ends at the mechanism settles once before it starts
			adj_[static_cast<size_t>(c.from_node)].push_back({c.to_node, c.cost_s + tm_.settle_s, Edge::Kind::Mech, static_cast<int>(k), false});
		}
	}
}

void MultiTierRouter::buildTable(){
	const size_t n = nodes_.size();
	// all-pairs shortest times between nodes
	std::vector<std::vector<double> > D(n, std::vector<double>(n, kInf));
	using Item = std::pair<double, int>;
	for(size_t s = 0; s < n; ++s){
		std::vector<double>& d = D[s];
		std::vector<char> by_mech(n, 0); // the last edge of the best path is a mechanism leg (no drive leg left to settle)
		std::priority_queue<Item, std::vector<Item>, std::greater<Item> > q;
		d[s] = 0.0;
		q.push({0.0, static_cast<int>(s)});
		while(!q.empty()){
			const auto [dd, u] = q.top();
			q.pop();
			if(dd > d[static_cast<size_t>(u)]) continue;
			for(const Edge& e : adj_[static_cast<size_t>(u)]){
				const double nd = dd + e.time;
				if(nd < d[static_cast<size_t>(e.to)]){
					d[static_cast<size_t>(e.to)] = nd;
					by_mech[static_cast<size_t>(e.to)] = e.kind == Edge::Kind::Mech;
					q.push({nd, e.to});
				}
			}
		}
		// The last drive leg settles once (legs before a mechanism paid it in the Mech edge).
		for(size_t v = 0; v < n; ++v)
			if(v != s && std::isfinite(d[v]) && !by_mech[v]) d[v] += tm_.settle_s;
	}
	// groups: POI id -> its approach nodes; each node label; climb_<edge> aliases
	std::vector<std::string> ids;
	std::vector<std::vector<int> > groups;
	std::map<std::string, size_t> gindex;
	auto addTo = [&](const std::string& id, int node) {
					 auto it = gindex.find(id);
					 if(it == gindex.end()){
						 it = gindex.emplace(id, ids.size()).first;
						 ids.push_back(id);
						 groups.emplace_back();
					 }
					 groups[it->second].push_back(node);
				 };
	for(size_t k = 0; k < n; ++k){
		const Node& nd = nodes_[k];
		if(!nd.poi.empty()){
			addTo(nd.poi, static_cast<int>(k));
			if(nd.approach >= 0) addTo(nd.label, static_cast<int>(k));
		}else{
			addTo(nd.label, static_cast<int>(k));
			// "climb_L2_E3:from" -> alias "climb_E" for the L1-side station nodes
			if(nd.tier == Tier::L1){
				const char e = climbAliasEdge(nd.label);
				if(e) addTo(std::string("climb_") + e, static_cast<int>(k));
			}
		}
	}
	std::vector<double> m(ids.size() * ids.size(), kInf);
	for(size_t a = 0; a < ids.size(); ++a)
		for(size_t b = 0; b < ids.size(); ++b){
			if(a == b){
				m[a * ids.size() + b] = 0.0;
				continue;
			}
			double best = kInf;
			for(int x : groups[a])
				for(int y : groups[b]) best = std::min(best, D[static_cast<size_t>(x)][static_cast<size_t>(y)]);
			m[a * ids.size() + b] = best;
		}
	table_ = PoiTimeTable(std::move(ids), std::move(m));
}

// -----------------------------------------------------------------------------
// Routing

Route MultiTierRouter::route(Tier from_tier, const Pose2& from, const std::string& poi, int approach_index) const {
	std::vector<Target> targets;
	for(const Node& n : nodes_){
		if(n.poi != poi) continue;
		if(approach_index >= 0 && n.approach != approach_index) continue;
		targets.push_back({n.tier, n.pose, n.cell});
	}
	if(targets.empty() && approach_index <= 0){
		// Table ids that are not POIs: a connector end ("climb_L2_E0:from", ":to") or L1 climb
		// alias ("climb_E", "climb_N", ...). Target = connector from_pose (or to_pose), so
		// callers need no special case. The mech leg is not in the route.
		const bool alias = poi.size() == 7 && poi.rfind("climb_", 0) == 0;
		for(const Node& n : nodes_){
			if(!n.poi.empty()) continue;
			if(n.label == poi || (alias && n.tier == Tier::L1 && climbAliasEdge(n.label) == poi[6])) targets.push_back({n.tier, n.pose, n.cell});
		}
	}
	if(targets.empty()){
		Route r;
		r.error = approach_index >= 0 ? "poi '" + poi + "' has no approach pose #" + std::to_string(approach_index)
		                          : "unknown, inaccessible or unreachable-by-grid poi '" + poi + "'";
		return r;
	}
	return routeToTargets(from_tier, from, targets);
}

Route MultiTierRouter::route(Tier from_tier, const Pose2& from, Tier to_tier, const Pose2& goal) const {
	const CellIdx c = grid(to_tier).nearestTraversable({goal.x, goal.y}, pp_.snap_radius);
	if(c.i < 0){
		Route r;
		r.error = "goal pose has no traversable cell on tier " + std::string(toString(to_tier));
		return r;
	}
	return routeToTargets(from_tier, from, {{to_tier, goal, c}});
}

Route MultiTierRouter::routeToTargets(Tier from_tier, const Pose2& from, const std::vector<Target>& targets) const {
	Route res;
	const Grid& sg = grid(from_tier);
	const CellIdx sc = sg.nearestTraversable({from.x, from.y}, pp_.snap_radius);
	if(sc.i < 0){
		res.error = "start pose has no traversable cell on tier " + std::string(toString(from_tier));
		return res;
	}
	const int N = static_cast<int>(nodes_.size());
	const int S = N;                                 // source
	const int total = N + 1 + static_cast<int>(targets.size()); // targets follow
	// Same place: no drive at all (and no settle).
	for(const Target& t : targets)
		if(t.tier == from_tier && std::hypot(t.pose.x - from.x, t.pose.y - from.y) < 1e-6){
			RouteLeg leg;
			leg.kind = RouteLeg::Kind::Drive;
			leg.tier = leg.end_tier = from_tier;
			leg.poses = {from, t.pose};
			unwrapYaw(leg.poses);
			res.legs.push_back(std::move(leg));
			res.ok = true;
			return res;
		}
	const PoseFlood src_flood = flood(sg, from, sc, corner_rad_);
	std::vector<PoseFlood> tflood; // flood from each target pose; symmetric to the node -> target direction
	for(const Target& t : targets) tflood.push_back(flood(grid(t.tier), t.pose, t.cell, corner_rad_));

	struct Prev {
		int from = -1;
		Edge::Kind kind = Edge::Kind::Intra;
		int conn = -1;
		bool reversed = false;
	};
	std::vector<double> dist(static_cast<size_t>(total), kInf);
	std::vector<Prev> prev(static_cast<size_t>(total));
	using Item = std::pair<double, int>;
	std::priority_queue<Item, std::vector<Item>, std::greater<Item> > q;
	dist[static_cast<size_t>(S)] = 0.0;
	q.push({0.0, S});
	auto relax = [&](int u, int v, double w, Edge::Kind kind, int conn, bool rev) {
					 const double nd = dist[static_cast<size_t>(u)] + w;
					 if(nd < dist[static_cast<size_t>(v)] - 1e-12){
						 dist[static_cast<size_t>(v)] = nd;
						 prev[static_cast<size_t>(v)] = {u, kind, conn, rev};
						 q.push({nd, v});
					 }
				 };
	auto tierOf = [&](int u) { return u == S ? from_tier : nodes_[static_cast<size_t>(u)].tier; };
	auto toTargetEdges = [&](int u) { // static node or source -> targets on the same tier
							 for(size_t k = 0; k < targets.size(); ++k){
								 if(targets[k].tier != tierOf(u)) continue;
								 const Grid& g = grid(targets[k].tier);
								 const double len = u == S ? driveTo(g, src_flood, targets[k].pose, targets[k].cell, tm_, tm_.vMax(g.tier()))
								: driveTo(g, tflood[k], nodes_[static_cast<size_t>(u)].pose, nodes_[static_cast<size_t>(u)].cell, tm_,
									 tm_.vMax(g.tier()));
								 if(!std::isfinite(len)) continue;
								 relax(u, N + 1 + static_cast<int>(k), len, Edge::Kind::Intra, -1, false);
							 }
						 };
	while(!q.empty()){
		const auto [d, u] = q.top();
		q.pop();
		if(d > dist[static_cast<size_t>(u)]) continue;
		if(u > S) continue; // targets are sinks
		if(u == S){
			const Grid& g = sg;
			for(int v = 0; v < N; ++v){
				const Node& nv = nodes_[static_cast<size_t>(v)];
				if(nv.tier != from_tier) continue;
				const double len = driveTo(g, src_flood, nv.pose, nv.cell, tm_, tm_.vMax(from_tier));
				if(!std::isfinite(len)) continue;
				relax(S, v, len, Edge::Kind::Intra, -1, false);
			}
		}else{
			for(const Edge& e : adj_[static_cast<size_t>(u)]) relax(u, e.to, e.time, e.kind, e.connector, e.reversed);
		}
		toTargetEdges(u);
	}
	int best = -1;
	for(size_t k = 0; k < targets.size(); ++k){
		const int v = N + 1 + static_cast<int>(k);
		if(std::isfinite(dist[static_cast<size_t>(v)]) && (best < 0
			|| dist[static_cast<size_t>(v)] < dist[static_cast<size_t>(best)] - 1e-12)) best = v;
	}
	if(best < 0){
		res.error = "no route between the tiers (check connectors and grids)";
		return res;
	}

	// Reconstruct the node path, then turn it into legs.
	std::vector<int> path;
	for(int v = best; v >= 0; v = prev[static_cast<size_t>(v)].from) path.push_back(v);
	std::reverse(path.begin(), path.end());
	auto poseOf = [&](int u) -> Pose2 {
					  if(u == S) return from;
					  if(u > S) return targets[static_cast<size_t>(u - N - 1)].pose;
					  return nodes_[static_cast<size_t>(u)].pose;
				  };

	RouteLeg cur;
	cur.kind = RouteLeg::Kind::Drive;
	cur.tier = from_tier;
	cur.end_tier = from_tier;
	cur.poses.push_back(from);
	auto closeLeg = [&](bool final_leg) -> bool {
						if(cur.poses.size() == 1){
							if(final_leg && !res.legs.empty()) return true; // nothing driven after the last mech leg
							cur.poses.push_back(cur.poses.front()); // >= 2 poses (F3)
						}
						unwrapYaw(cur.poses);
						cur.time_s += tm_.settle_s;
						res.time_s += cur.time_s;
						res.legs.push_back(std::move(cur));
						return true;
					};
	for(size_t i = 1; i < path.size(); ++i){
		const int v = path[i];
		const Prev& pe = prev[static_cast<size_t>(v)];
		if(pe.kind == Edge::Kind::Intra){
			const Tier t = cur.end_tier;
			PathResult seg = PathBuilder(grid(t), pp_).build(cur.poses.back(), poseOf(v));
			if(!seg.ok){
				res = Route{};
				res.error = seg.error;
				return res;
			}
			cur.time_s += tm_.driveTime(seg.poses, tm_.vMax(t));
			for(const AreaSpec& a : spec_.areas()){
				if(!a.no_turn || a.tier != t) continue;
				keepYawInArea(seg.poses, a.shape);
				lineUpBeforeArea(seg.poses, a.shape, grid(t));
			}
			cur.poses.insert(cur.poses.end(), seg.poses.begin() + 1, seg.poses.end());
		}else if(pe.kind == Edge::Kind::Drive){
			const Conn& c = conns_[static_cast<size_t>(pe.conn)];
			std::vector<Pose2> w = c.waypoints;
			if(pe.reversed) std::reverse(w.begin(), w.end());
			if(c.hold_yaw && w.size() >= 2){ // ramp: no turn between its bottom and top
				const size_t n = w.size();
				const size_t lo = pe.reversed ? 0 : n - 2;
				holdYaw(w, lo, lo + 1, cur.poses.back().yaw);
				if(lo == 0) cur.poses.back().yaw = w[0].yaw; // the ramp start pose is already in the leg
			}
			cur.time_s += tm_.driveTime(w, tm_.v_ramp);
			cur.poses.insert(cur.poses.end(), w.begin() + 1, w.end());
			cur.end_tier = pe.reversed ? c.from_tier : c.to_tier;
		}else{ // Mech: ends the drive leg
			const Conn& c = conns_[static_cast<size_t>(pe.conn)];
			closeLeg(false);
			RouteLeg m;
			m.kind = RouteLeg::Kind::Mech;
			m.tier = c.from_tier;
			m.end_tier = c.to_tier;
			m.action = c.action;
			m.connector = c.id;
			m.from = c.from_pose;
			m.to = c.to_pose;
			m.time_s = c.cost_s;
			res.time_s += m.time_s;
			res.legs.push_back(m);
			cur = RouteLeg{};
			cur.kind = RouteLeg::Kind::Drive;
			cur.tier = c.to_tier;
			cur.end_tier = c.to_tier;
			cur.poses.push_back(c.to_pose);
		}
	}
	closeLeg(true);
	// No empty drive leg at the end when the route ends with a mech leg (closeLeg skipped
	// it).
	res.ok = true;
	return res;
}
} // namespace br
