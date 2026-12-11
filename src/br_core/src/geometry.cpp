// BR core 2D geometry
// Robot Club KMITL (RB27) BR team
#include "br_core/geometry.hpp"

#include <algorithm>
#include <cmath>

namespace br {

Shape Shape::rect(Vec2 mn, Vec2 mx){
	Shape s;
	s.kind = Kind::Rect;
	s.min = {std::min(mn.x, mx.x), std::min(mn.y, mx.y)};
	s.max = {std::max(mn.x, mx.x), std::max(mn.y, mx.y)};
	return s;
}
Shape Shape::circle(Vec2 centre, double radius){
	Shape s;
	s.kind = Kind::Circle;
	s.c = centre;
	s.r = radius;
	return s;
}
Shape Shape::segment(Vec2 a, Vec2 b, double width){
	Shape s;
	s.kind = Kind::Segment;
	s.a = a;
	s.b = b;
	s.w = width;
	return s;
}
Shape Shape::unionOf(std::vector<Shape> parts){
	Shape s;
	s.kind = Kind::Union;
	s.parts = std::move(parts);
	return s;
}

bool pointInRect(Vec2 p, Vec2 mn, Vec2 mx){
	return p.x >= mn.x - kGeomEps && p.x <= mx.x + kGeomEps && p.y >= mn.y - kGeomEps &&
	       p.y <= mx.y + kGeomEps;
}

bool pointInCircle(Vec2 p, Vec2 c, double r){
	const double dx = p.x - c.x, dy = p.y - c.y;
	return std::sqrt(dx * dx + dy * dy) <= r + kGeomEps;
}

double pointSegmentDistance(Vec2 p, Vec2 a, Vec2 b){
	const double abx = b.x - a.x, aby = b.y - a.y;
	const double len2 = abx * abx + aby * aby;
	double t = 0.0;
	if(len2 > 0.0) t = std::clamp(((p.x - a.x) * abx + (p.y - a.y) * aby) / len2, 0.0, 1.0);
	const double dx = p.x - (a.x + t * abx), dy = p.y - (a.y + t * aby);
	return std::sqrt(dx * dx + dy * dy);
}

double pointRectDistance(Vec2 p, Vec2 mn, Vec2 mx){
	const double dx = std::max({mn.x - p.x, 0.0, p.x - mx.x});
	const double dy = std::max({mn.y - p.y, 0.0, p.y - mx.y});
	return std::sqrt(dx * dx + dy * dy);
}

double distanceToShape(Vec2 p, const Shape& s){
	switch(s.kind){
		case Shape::Kind::Rect: return pointRectDistance(p, s.min, s.max);
		case Shape::Kind::Circle: {
			const double dx = p.x - s.c.x, dy = p.y - s.c.y;
			return std::max(0.0, std::sqrt(dx * dx + dy * dy) - s.r);
		}
		case Shape::Kind::Segment: return std::max(0.0, pointSegmentDistance(p, s.a, s.b) - 0.5 * s.w);
		case Shape::Kind::Union: {
			double d = 1e300;
			for(const auto& part : s.parts) d = std::min(d, distanceToShape(p, part));
			return d;
		}
	}
	return 1e300;
}

bool pointInShape(Vec2 p, const Shape& s){ return distanceToShape(p, s) <= kGeomEps; }

bool circleOverlapsShape(Vec2 c, double radius, const Shape& s){
	return distanceToShape(c, s) < radius - kGeomEps;
}

namespace {

void collectVertices(const Shape& s, std::vector<Vec2>& out){
	if(s.kind == Shape::Kind::Rect){
		out.push_back({s.min.x, s.min.y});
		out.push_back({s.max.x, s.min.y});
		out.push_back({s.max.x, s.max.y});
		out.push_back({s.min.x, s.max.y});
	}else if(s.kind == Shape::Kind::Union){
		for(const auto& p : s.parts) collectVertices(p, out);
	}
}

bool inAny(Vec2 p, const std::vector<Shape>& shapes){
	for(const auto& s : shapes)
		if(pointInShape(p, s)) return true;
	return false;
}
} // namespace

bool footprintInUnion(Vec2 c, double radius, const std::vector<Shape>& shapes){
	if(!inAny(c, shapes)) return false;
	// Boundary samples every 0.5 degree (includes the four axis extremes exactly).
	constexpr int kSamples = 720;
	for(int k = 0; k < kSamples; ++k){
		const double a = 2.0 * kPi * k / kSamples;
		Vec2 p{c.x + radius * std::cos(a), c.y + radius * std::sin(a)};
		if(!inAny(p, shapes)) return false;
	}
	// Inner corners of the union can poke into the disc even if every boundary sample is
	// inside. A vertex inside the disc needs all neighbours inside.
	std::vector<Vec2> verts;
	for(const auto& s : shapes) collectVertices(s, verts);
	constexpr double e = 1e-6;
	for(const auto& v : verts){
		const double dx = v.x - c.x, dy = v.y - c.y;
		if(std::sqrt(dx * dx + dy * dy) >= radius - kGeomEps) continue;
		for(int sx = -1; sx <= 1; ++sx)
			for(int sy = -1; sy <= 1; ++sy){
				if(sx == 0 && sy == 0) continue;
				if(!inAny({v.x + sx * e, v.y + sy * e}, shapes)) return false;
			}
	}
	return true;
}

Shape mirrorShape(const Shape& s){
	Shape m = s;
	switch(s.kind){
		case Shape::Kind::Rect:
			m.min = {-s.max.x, s.min.y};
			m.max = {-s.min.x, s.max.y};
			break;
		case Shape::Kind::Circle: m.c = {-s.c.x, s.c.y}; break;
		case Shape::Kind::Segment:
			m.a = {-s.a.x, s.a.y};
			m.b = {-s.b.x, s.b.y};
			break;
		case Shape::Kind::Union:
			for(auto& p : m.parts) p = mirrorShape(p);
			break;
	}
	return m;
}
} // namespace br
