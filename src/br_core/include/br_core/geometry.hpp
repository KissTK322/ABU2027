#ifndef BR_CORE_GEOMETRY_HPP
#define BR_CORE_GEOMETRY_HPP
// 2D primitives for the field spec and the grid builder (T3).

#include <vector>

#include "br_core/types.hpp"

namespace br {

// A flat shape of the field spec: rect, circle, segment (with width) or a union.
struct Shape {
	enum class Kind { Rect, Circle, Segment, Union };
	Kind kind = Kind::Rect;
	Vec2 min, max;         // Rect
	Vec2 c;                // Circle centre
	double r = 0.0;        // Circle radius
	Vec2 a, b;             // Segment end points
	double w = 0.0;        // Segment full width (metres)
	std::vector<Shape> parts; // Union

	static Shape rect(Vec2 mn, Vec2 mx);
	static Shape circle(Vec2 centre, double radius);
	static Shape segment(Vec2 a, Vec2 b, double width);
	static Shape unionOf(std::vector<Shape> parts);
};

constexpr double kGeomEps = 1e-9;

bool pointInRect(Vec2 p, Vec2 mn, Vec2 mx); // inclusive, eps tolerant
bool pointInCircle(Vec2 p, Vec2 c, double r); // inclusive, eps tolerant
double pointSegmentDistance(Vec2 p, Vec2 a, Vec2 b); // distance to the closed segment
double pointRectDistance(Vec2 p, Vec2 mn, Vec2 mx); // 0 inside

// True if p lies in the shape (a Segment is the stadium of half width w/2).
bool pointInShape(Vec2 p, const Shape& s);
// Distance from p to the shape (0 inside; for a Union the minimum over the parts).
double distanceToShape(Vec2 p, const Shape& s);
// True if the disc (c, radius) overlaps the shape with depth > 0 (touching is not
// overlap).
bool circleOverlapsShape(Vec2 c, double radius, const Shape& s);
// True if the whole disc (c, radius) is inside the union of the shapes (touching is ok).
// Exact for rects and circles, boundary sampled every 0.5 degree.
bool footprintInUnion(Vec2 c, double radius, const std::vector<Shape>& shapes);

// Mirror x -> -x (Red); rect min/max are swapped, segment ends are mirrored.
Shape mirrorShape(const Shape& s);
} // namespace br

#endif
