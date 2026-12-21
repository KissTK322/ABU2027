// BR core tier grid builder, dynamic layer, climb stations (D3.2)
// Robot Club KMITL (RB27) BR team
#include "br_core/grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "br_core/geometry.hpp"

namespace br {

namespace {

constexpr double kEdge = 1e-9;

std::vector<Shape> areaShapes(const std::vector<AreaSpec>& areas){
	std::vector<Shape> v;
	v.reserve(areas.size());
	for(const auto& a : areas) v.push_back(a.shape);
	return v;
}

bool inAnyShape(Vec2 p, const std::vector<Shape>& shapes){
	for(const auto& s : shapes)
		if(pointInShape(p, s)) return true;
	return false;
}

// Square (axis aligned) of half-extent `half` fully inside the union. Boundary sampled
// every <= 5 mm.
bool squareInUnion(Vec2 c, double half, const std::vector<Shape>& shapes){
	const int n = static_cast<int>(std::ceil(2.0 * half / 0.005));
	for(int k = 0; k <= n; ++k){
		const double t = -half + 2.0 * half * k / n;
		if(!inAnyShape({c.x + t, c.y - half}, shapes) || !inAnyShape({c.x + t, c.y + half}, shapes) ||
		   !inAnyShape({c.x - half, c.y + t}, shapes) || !inAnyShape({c.x + half, c.y + t}, shapes))
			return false;
	}
	return inAnyShape(c, shapes);
}

// Everything the classifier needs about one tier of one team.
struct TierContext {
	Tier tier;
	Shape region;
	std::vector<Shape> areas;
	std::vector<ObstacleSpec> obstacles;
	bool has_window = false; // Transfer Area window (relaxed footprint rule, see classify())
	Vec2 win_min, win_max, transfer_min, transfer_max;
	double fr = 0.35, rr = 0.30;

	static TierContext make(const FieldSpec& spec, const GridParams& gp, Tier t){
		TierContext c;
		c.tier = t;
		c.region = spec.tier(t).region;
		c.areas = areaShapes(spec.areasFor(t));
		c.obstacles = spec.obstaclesFor(t);
		c.fr = gp.footprintRadius();
		c.rr = gp.robot_radius;
		for(const auto& a : spec.areasFor(t)){
			if(a.id == "transfer" && a.shape.kind == Shape::Kind::Rect){
				c.has_window = true;
				c.transfer_min = a.shape.min;
				c.transfer_max = a.shape.max;
				c.win_min = {a.shape.min.x - 0.5, a.shape.min.y - 0.5};
				c.win_max = {a.shape.max.x + 0.5, a.shape.max.y + 0.5};
			}
		}
		return c;
	}

	bool hitsObstacle(Vec2 p) const {
		for(const auto& o : obstacles)
			if(circleOverlapsShape(p, fr, o.shape)) return true;
		return false;
	}

	// First-match classification of D3.2 (steps 1 and 2), no feature tags.
	// Robot is a ~600 mm square, holonomic, so circle robot_radius + safety_margin is safe.
	// In the Transfer Area window, step 1 uses a square of half-extent robot_radius,
	// or no cell of the 1000 mm Transfer Area or its opening would be free
	char classify(Vec2 c) const {
		if(!pointInShape(c, region)) return 'x';
		bool ok = footprintInUnion(c, fr, areas);
		if(!ok && has_window && c.x >= win_min.x && c.x <= win_max.x && c.y >= win_min.y && c.y <= win_max.y)
			ok = squareInUnion(c, rr, areas);
		if(!ok) return 'x';
		return hitsObstacle(c) ? '#' : '.';
	}

	// Exact-pose check for approach poses and stations (circle footprint, no relaxation).
	bool poseValid(Vec2 p) const {
		return pointInShape(p, region) && footprintInUnion(p, fr, areas) && !hitsObstacle(p);
	}
};

bool inSquare(Vec2 p, Vec2 centre, double size){
	const double h = size * 0.5 + kEdge;
	return std::fabs(p.x - centre.x) <= h && std::fabs(p.y - centre.y) <= h;
}

const char* kEdgeName[4] = {"E", "W", "N", "S"};

struct Station {
	std::string suffix;
	Vec2 outer;    // L1 side pose position (offset outside the L2 edge)
	Vec2 inner;    // L2 side pose position (offset inside the L2 edge)
	double yaw_in; // facing into L2
};

// Stations along the four edges of the L2 rectangle (design D3.1 generator L2_edge):
// every `spacing` m, `offset` outside/inside the edge, corners excluded.
std::vector<Station> generateStations(const Shape& l2, double offset, double spacing){
	std::vector<Station> out;
	if(l2.kind != Shape::Kind::Rect || spacing <= 0.0) return out;
	const Vec2 mn = l2.min, mx = l2.max;
	for(int e = 0; e < 4; ++e){
		const bool vertical = (e < 2); // E/W edges run along y
		const double lo = vertical ? mn.y : mn.x, hi = vertical ? mx.y : mx.x;
		for(int k = 0;; ++k){
			const double t = lo + (k + 1) * spacing;
			if(t > hi - spacing * 0.25) break;
			Station s;
			s.suffix = std::string(kEdgeName[e]) + std::to_string(k);
			switch(e){
				case 0: s.outer = {mx.x + offset, t}; s.inner = {mx.x - offset, t}; s.yaw_in = kPi; break;
				case 1: s.outer = {mn.x - offset, t}; s.inner = {mn.x + offset, t}; s.yaw_in = 0.0; break;
				case 2: s.outer = {t, mx.y + offset}; s.inner = {t, mx.y - offset}; s.yaw_in = -kPi / 2; break;
				default: s.outer = {t, mn.y - offset}; s.inner = {t, mn.y + offset}; s.yaw_in = kPi / 2; break;
			}
			out.push_back(s);
		}
	}
	return out;
}
} // namespace

// -----------------------------------------------------------------------------
// GridParams

GridParams GridParams::defaults(){
	GridParams p;
	p.tiers[static_cast<size_t>(Tier::Ground)] = {{-5.5, -5.5}, 44, 44};
	p.tiers[static_cast<size_t>(Tier::L1)] = {{-3.0, -3.0}, 28, 24};
	p.tiers[static_cast<size_t>(Tier::L2)] = {{-1.5, -1.5}, 12, 12};
	return p;
}

// -----------------------------------------------------------------------------
// Grid

CellIdx Grid::cellOf(Vec2 p) const {
	return {static_cast<int>(std::floor((p.x - origin_.x) / res_)), static_cast<int>(std::floor((p.y - origin_.y) / res_))};
}

size_t Grid::count(char ch) const {
	size_t n = 0;
	for(const auto& r : rows_) n += static_cast<size_t>(std::count(r.begin(), r.end(), ch));
	return n;
}

size_t Grid::countTraversable() const {
	size_t n = 0;
	for(const auto& r : rows_)
		for(char c : r) n += isTraversable(c) ? 1 : 0;
	return n;
}

CellIdx Grid::nearestTraversable(Vec2 p, double max_dist) const {
	const CellIdx home = cellOf(p);
	if(inBounds(home) && traversable(home)) return home;
	const int reach = static_cast<int>(std::ceil(max_dist / res_)) + 1;
	CellIdx best{-1, -1};
	double best_d = std::numeric_limits<double>::infinity();
	for(int j = home.j - reach; j <= home.j + reach; ++j)
		for(int i = home.i - reach; i <= home.i + reach; ++i){
			if(!traversable(i, j)) continue;
			const Vec2 c = centre(i, j);
			const double d = std::hypot(c.x - p.x, c.y - p.y);
			if(d > max_dist + kEdge) continue;
			// Ties go to the team's own side (+x Blue, -x Red) so Red mirrors Blue exactly,
			// then to the lowest cell id.
			bool better = d < best_d - 1e-12;
			if(!better && std::fabs(d - best_d) <= 1e-12 && best.i >= 0){
				if(i != best.i) better = (team_ == Team::Blue) ? (i > best.i) : (i < best.i);
				else better = j < best.j;
			}
			if(better){
				best_d = d;
				best = {i, j};
			}
		}
	return best;
}

std::string Grid::ascii() const {
	std::string s;
	for(int j = ny_ - 1; j >= 0; --j){
		s += rows_[static_cast<size_t>(j)];
		s += '\n';
	}
	return s;
}

const GridPoi* Grid::findPoi(const std::string& id) const {
	for(const auto& p : pois_)
		if(p.id == id) return &p;
	return nullptr;
}

bool Grid::spotBlocked(const std::string& spot_id) const {
	return std::find(blocked_.begin(), blocked_.end(), spot_id) != blocked_.end();
}

bool Grid::setSpotBlocked(const std::string& spot_id, bool blocked){
	const GridPoi* p = findPoi(spot_id);
	if(!p || p->type != "building_spot") return false;
	const bool has = spotBlocked(spot_id);
	if(blocked && !has) blocked_.push_back(spot_id);
	if(!blocked && has) blocked_.erase(std::find(blocked_.begin(), blocked_.end(), spot_id));
	rebuildDynamic();
	return true;
}

double Grid::towerInflation(const std::string& spot_id) const {
	const GridPoi* p = findPoi(spot_id);
	const double fr = robot_radius_ + safety_margin_;
	if(!p) return fr;
	const Vec2 mn{p->pose.x - spot_size_ * 0.5, p->pose.y - spot_size_ * 0.5};
	const Vec2 mx{p->pose.x + spot_size_ * 0.5, p->pose.y + spot_size_ * 0.5};
	// The snapped approach cell of every POI of this tier must stay free: the BR stands
	// next to a tower to place on it (D3.5), so inflation never reaches that cell centre.
	double r = fr;
	for(const auto& q : pois_)
		for(const auto& a : q.approach){
			if(a.cell.i < 0) continue;
			r = std::min(r, pointRectDistance(centre(a.cell), mn, mx) - 1e-6);
		}
	return std::max(0.0, r);
}

void Grid::rebuildDynamic(){
	rows_ = base_rows_;
	for(const auto& id : blocked_){
		const GridPoi* p = findPoi(id);
		if(!p) continue;
		// D3.2/D3.5: the tower blocks the spot footprint. Inflation stops where approach poses
		// allow (towerInflation <= robot radius + margin), so approach cells stay reachable.
		const double fr = towerInflation(id);
		const Vec2 mn{p->pose.x - spot_size_ * 0.5, p->pose.y - spot_size_ * 0.5};
		const Vec2 mx{p->pose.x + spot_size_ * 0.5, p->pose.y + spot_size_ * 0.5};
		const int i0 = std::max(0, static_cast<int>(std::floor((mn.x - fr - origin_.x) / res_)));
		const int i1 = std::min(nx_ - 1, static_cast<int>(std::floor((mx.x + fr - origin_.x) / res_)));
		const int j0 = std::max(0, static_cast<int>(std::floor((mn.y - fr - origin_.y) / res_)));
		const int j1 = std::min(ny_ - 1, static_cast<int>(std::floor((mx.y + fr - origin_.y) / res_)));
		for(int j = j0; j <= j1; ++j)
			for(int i = i0; i <= i1; ++i){
				char& ch = rows_[static_cast<size_t>(j)][static_cast<size_t>(i)];
				if(!(isTraversable(ch) || ch == 'S')) continue;
				const double d = pointRectDistance(centre(i, j), mn, mx);
				if(ch == 'S' ? d <= kEdge : d < fr - kEdge) ch = '#';
			}
	}
}

Grid Grid::fromParts(Parts p){
	Grid g;
	if(p.nx <= 0 || p.ny <= 0 || static_cast<int>(p.rows.size()) != p.ny)
		throw std::runtime_error("grid: rows do not match size (expected " + std::to_string(p.ny) + " rows)");
	for(size_t j = 0; j < p.rows.size(); ++j)
		if(static_cast<int>(p.rows[j].size()) != p.nx)
			throw std::runtime_error("grid: row " + std::to_string(j) + " has " + std::to_string(p.rows[j].size()) +
				" chars, expected " + std::to_string(p.nx));
	g.tier_ = p.tier;
	g.team_ = p.team;
	g.z_ = p.z;
	g.res_ = p.resolution;
	g.origin_ = p.origin;
	g.nx_ = p.nx;
	g.ny_ = p.ny;
	g.robot_radius_ = p.robot_radius;
	g.safety_margin_ = p.safety_margin;
	g.spot_size_ = p.spot_size;
	g.sha1_ = std::move(p.field_spec_sha1);
	g.base_rows_ = std::move(p.rows);
	g.pois_ = std::move(p.pois);
	g.connectors_ = std::move(p.connectors);
	g.blocked_ = std::move(p.blocked_spots);
	g.rebuildDynamic();
	return g;
}

Grid Grid::build(const FieldSpec& spec, const GridParams& gp, Tier tier){
	const auto& dims = gp.tiers[static_cast<size_t>(tier)];
	if(dims.nx <= 0 || dims.ny <= 0) throw std::runtime_error("grid params: tier " + std::string(toString(tier)) + " has no size");

	Parts parts;
	parts.tier = tier;
	parts.team = spec.team();
	parts.z = spec.tier(tier).z;
	parts.resolution = gp.resolution;
	parts.nx = dims.nx;
	parts.ny = dims.ny;
	parts.origin = dims.origin;
	if(spec.team() == Team::Red) parts.origin.x = -(dims.origin.x + dims.nx * gp.resolution); // mirrored region
	parts.robot_radius = gp.robot_radius;
	parts.safety_margin = gp.safety_margin;
	try{
		parts.spot_size = spec.constant("spot_size");
	}catch(const std::out_of_range&){
		parts.spot_size = 0.5;
	}
	parts.field_spec_sha1 = spec.sha1();

	const TierContext ctx = TierContext::make(spec, gp, tier);
	double zone_size = 0.7;
	try{
		zone_size = spec.constant("retry_zone_size");
	}catch(const std::out_of_range&){
	}

	// 1 + 2: classification.
	parts.rows.assign(static_cast<size_t>(dims.ny), std::string(static_cast<size_t>(dims.nx), 'x'));
	Grid g; // geometry helper while building
	g.origin_ = parts.origin;
	g.res_ = gp.resolution;
	g.nx_ = dims.nx;
	g.ny_ = dims.ny;
	for(int j = 0; j < dims.ny; ++j)
		for(int i = 0; i < dims.nx; ++i) parts.rows[static_cast<size_t>(j)][static_cast<size_t>(i)] = ctx.classify(g.centre(i, j));

	// 3: feature tags. Start/retry zones and Building Spots are tagged even if the circle
	// footprint rule would forbid the cell (robot is put in the zones by the rules,
	// spots are markers for the dynamic layer).
	const std::vector<PoiSpec> tier_pois = spec.pois(tier);
	for(int j = 0; j < dims.ny; ++j)
		for(int i = 0; i < dims.nx; ++i){
			char& ch = parts.rows[static_cast<size_t>(j)][static_cast<size_t>(i)];
			const Vec2 c = g.centre(i, j);
			if(!pointInShape(c, ctx.region)) continue;
			for(const auto& p : tier_pois){
				if((p.type == "start_zone" || p.type == "retry_zone") && ch != '#' && inSquare(c, {p.pose.x, p.pose.y}, zone_size)) ch = 'R';
			}
			if(ctx.has_window && ch == '.' && c.x >= ctx.transfer_min.x - kEdge && c.x <= ctx.transfer_max.x + kEdge &&
			   c.y >= ctx.transfer_min.y - kEdge && c.y <= ctx.transfer_max.y + kEdge)
				ch = 'T';
			for(const auto& p : tier_pois){
				if(p.type == "building_spot" && p.accessible && inSquare(c, {p.pose.x, p.pose.y}, parts.spot_size)) ch = 'S';
			}
		}
	// Snapping helpers need the finished static rows.
	const Grid built = fromParts(parts);

	auto snap = [&](Vec2 p, double radius) { return built.nearestTraversable(p, radius); };

	// POIs with snapped cells and approach cells.
	for(const auto& p : tier_pois){
		GridPoi gp_;
		gp_.id = p.id;
		gp_.type = p.type;
		gp_.pose = p.pose;
		gp_.shared = p.shared;
		gp_.accessible = p.accessible;
		gp_.cell = snap({p.pose.x, p.pose.y}, 0.75);
		for(const auto& a : p.approach){
			GridApproach ga;
			ga.pose = a;
			ga.cell = snap({a.x, a.y}, Grid::kSnapRadius);
			ga.valid = ctx.poseValid({a.x, a.y});
			gp_.approach.push_back(ga);
		}
		parts.pois.push_back(std::move(gp_));
	}

	// Connector endpoints on this tier, including the generated climb stations.
	for(const auto& c : spec.connectors()){
		if(c.from != tier) continue;
		if(c.kind == ConnectorSpec::Kind::Drive){
			if(c.waypoints.size() < 2) continue;
			GridConnector gc;
			gc.id = c.id;
			gc.kind = "drive";
			gc.from_pose = c.waypoints.front();
			gc.from_cell = snap({gc.from_pose.x, gc.from_pose.y}, Grid::kSnapRadius);
			gc.to_tier = c.to;
			gc.to_pose = c.waypoints.back();
			gc.cost_s = c.cost_s;
			parts.connectors.push_back(gc);
		}else if(c.generator == "L2_edge"){
			const double spacing = c.station_spacing > 0.0 ? c.station_spacing : 0.5;
			const double offset = c.station_offset > 0.0 ? c.station_offset : 0.45;
			for(const auto& s : generateStations(spec.tier(Tier::L2).region, offset, spacing)){
				const bool up = (tier == Tier::L1); // climb_up starts outside the L2 edge, climb_down inside it
				const Vec2 from = up ? s.outer : s.inner, to = up ? s.inner : s.outer;
				const double yaw = up ? s.yaw_in : wrapAngle(s.yaw_in + kPi);
				if(!ctx.poseValid(from)) continue; // exact pose must pass the footprint rule on this tier
				GridConnector gc;
				gc.id = c.id + "_" + s.suffix;
				gc.kind = "mech";
				gc.action = c.action;
				gc.from_pose = {from.x, from.y, yaw};
				gc.from_cell = snap(from, Grid::kSnapRadius);
				if(gc.from_cell.i < 0) continue; // keep only stations that have a free cell nearby
				gc.to_tier = c.to;
				gc.to_pose = {to.x, to.y, yaw};
				gc.cost_s = c.cost_s;
				parts.connectors.push_back(gc);
			}
		}else if(c.has_from_pose && c.has_to_pose){
			GridConnector gc;
			gc.id = c.id;
			gc.kind = "mech";
			gc.action = c.action;
			gc.from_pose = c.from_pose;
			gc.from_cell = snap({c.from_pose.x, c.from_pose.y}, Grid::kSnapRadius);
			gc.to_tier = c.to;
			gc.to_pose = c.to_pose;
			gc.cost_s = c.cost_s;
			parts.connectors.push_back(gc);
		}
	}

	// C and P tags on cells that are otherwise plain free cells.
	auto tag = [&](CellIdx c, char t) {
				   if(c.i < 0) return;
				   char& ch = parts.rows[static_cast<size_t>(c.j)][static_cast<size_t>(c.i)];
				   if(ch == '.') ch = t;
			   };
	for(const auto& p : parts.pois)
		for(const auto& a : p.approach) tag(a.cell, 'P');
	for(const auto& c : parts.connectors)
		if(c.kind == "mech") tag(c.from_cell, 'C');
	// Station cells win over approach cells.
	for(const auto& c : parts.connectors)
		if(c.kind == "mech" && c.from_cell.i >= 0){
			char& ch = parts.rows[static_cast<size_t>(c.from_cell.j)][static_cast<size_t>(c.from_cell.i)];
			if(ch == 'P') ch = 'C';
		}

	return fromParts(std::move(parts));
}
} // namespace br
