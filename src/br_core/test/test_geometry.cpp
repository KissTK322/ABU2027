// BR core geometry tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cmath>

#include "br_core/geometry.hpp"

using namespace br;

TEST(Geometry, PointInRectCircle){
	EXPECT_TRUE(pointInRect({1, 1}, {0, 0}, {2, 2}));
	EXPECT_TRUE(pointInRect({2, 2}, {0, 0}, {2, 2})); // boundary inclusive
	EXPECT_FALSE(pointInRect({2.01, 1}, {0, 0}, {2, 2}));
	EXPECT_TRUE(pointInCircle({0.1, 0}, {0, 0}, 0.1));
	EXPECT_FALSE(pointInCircle({0.11, 0}, {0, 0}, 0.1));
}

TEST(Geometry, SegmentDistance){
	EXPECT_NEAR(pointSegmentDistance({0.5, 1.0}, {0, 0}, {1, 0}), 1.0, 1e-12); // perpendicular
	EXPECT_NEAR(pointSegmentDistance({2.0, 0.0}, {0, 0}, {1, 0}), 1.0, 1e-12); // beyond the end
	EXPECT_NEAR(pointSegmentDistance({-3.0, 4.0}, {0, 0}, {1, 0}), 5.0, 1e-12); // beyond the start
	EXPECT_NEAR(pointSegmentDistance({3.0, 4.0}, {0, 0}, {0, 0}), 5.0, 1e-12); // degenerate
}

TEST(Geometry, CircleOverlap){
	const Shape pillar = Shape::circle({0, 0}, 0.135);
	EXPECT_TRUE(circleOverlapsShape({0.5, 0}, 0.40, pillar));  // 0.5 < 0.535
	EXPECT_FALSE(circleOverlapsShape({0.625, 0}, 0.40, pillar)); // 0.625 > 0.535
	const Shape wall = Shape::segment({0, 0}, {0, 1}, 0.03);
	EXPECT_TRUE(circleOverlapsShape({0.3, 0.5}, 0.4, wall));
	EXPECT_FALSE(circleOverlapsShape({0.5, 0.5}, 0.4, wall));
	const Shape rect = Shape::rect({-1.5, -1.5}, {1.5, 1.5});
	EXPECT_TRUE(circleOverlapsShape({1.875, 0.125}, 0.4, rect)); // 0.375 < 0.4
	EXPECT_FALSE(circleOverlapsShape({2.125, 0.125}, 0.4, rect)); // 0.625
	EXPECT_FALSE(circleOverlapsShape({1.9, 0.0}, 0.4, rect));    // tangent: touching is not overlap
}

TEST(Geometry, FootprintInUnion){
	const std::vector<Shape> l1 = {Shape::rect({0, -3}, {3, 3}), Shape::rect({3, -1.8}, {4, -0.8})};
	EXPECT_TRUE(footprintInUnion({2.375, 0.125}, 0.4, l1));
	EXPECT_FALSE(footprintInUnion({2.625, 0.125}, 0.4, l1)); // 3.025 > 3
	EXPECT_TRUE(footprintInUnion({2.6, 0.0}, 0.4, l1));       // exactly tangent to x = 3
	// On the Transfer Area: inside the union (the notch corners are 0.5 away).
	EXPECT_TRUE(footprintInUnion({3.375, -1.3}, 0.4, l1));
	// Near the re-entrant corner (3, -0.8): the disc leaves the union through the notch.
	EXPECT_FALSE(footprintInUnion({2.75, -0.55}, 0.4, l1));
	EXPECT_FALSE(footprintInUnion({3.375, -0.9}, 0.4, l1));  // crosses y = -0.8 edge of the transfer rect
	EXPECT_FALSE(footprintInUnion({-0.2, 0.0}, 0.4, l1));
}

TEST(Geometry, UnionShape){
	const Shape u = Shape::unionOf({Shape::rect({0, 0}, {1, 1}), Shape::circle({3, 0}, 0.5)});
	EXPECT_TRUE(pointInShape({0.5, 0.5}, u));
	EXPECT_TRUE(pointInShape({3.4, 0}, u));
	EXPECT_FALSE(pointInShape({2, 0}, u));
	EXPECT_NEAR(distanceToShape({2, 0}, u), 0.5, 1e-12); // rect 1.0, circle 0.5
}

TEST(Types, WrapAngle){
	EXPECT_NEAR(wrapAngle(kPi), kPi, 1e-15);
	EXPECT_NEAR(wrapAngle(-kPi), kPi, 1e-12);
	EXPECT_NEAR(wrapAngle(3.0 * kPi / 2.0), -kPi / 2.0, 1e-12);
	EXPECT_NEAR(wrapAngle(kPi - (-kPi / 2.0)), -kPi / 2.0, 1e-12);
	EXPECT_DOUBLE_EQ(wrapAngle(1.0), 1.0);
}
