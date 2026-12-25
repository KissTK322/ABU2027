// Camera gate, on only near a complete tower
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include "camera_gate.hpp"

using br_autonomy::CameraGate;

// Robot on L1 at the origin, looks along +x, one tower
static br::WorldState world(double x, double y, uint8_t height){
	br::WorldState w;
	w.br.tier = br::Tier::L1;
	br::Spot s;
	s.id = "a";
	s.centre = br::Pose2{x, y, 0.0};
	s.height = height;
	s.layer[0].type = s.layer[1].type = br::BlockType::Earth;
	if(height == 3) s.layer[2].type = br::BlockType::Sky;
	w.spots.push_back(s);
	return w;
}

TEST(CameraGate, OnOnlyNearACompleteTower){
	CameraGate g;
	EXPECT_FALSE(g.update(world(3.0, 0.0, 3), nullptr, false, 1.0));	// too far
	EXPECT_FALSE(g.update(world(-0.7, 0.0, 3), nullptr, false, 1.0));	// behind
	EXPECT_FALSE(g.update(world(0.7, 0.0, 2), nullptr, false, 1.0));	// not complete
	EXPECT_TRUE(g.update(world(0.7, 0.17, 3), nullptr, false, 1.0));
	EXPECT_EQ(g.spot(), "a");
}

TEST(CameraGate, OnWhileTheSkyBlockIsPlaced){
	CameraGate g;
	br::Action a;
	a.type = br::ActionType::Place;
	a.poi = "b";
	br::WorldState w = world(0.7, 0.0, 2);
	w.br.carry[0] = br::BlockType::Sky;
	w.br.n_carry = 1;
	EXPECT_FALSE(g.update(w, &a, false, 1.0));
	a.poi = "a";
	EXPECT_TRUE(g.update(w, &a, false, 1.0));
	EXPECT_FALSE(CameraGate().update(world(0.7, 0.0, 2), &a, false, 1.0));	// no Sky block on the robot
	w.spots[0].height = 1;
	EXPECT_FALSE(CameraGate().update(w, &a, false, 1.0));
}

TEST(CameraGate, HoldsThenOffAndOffWhenFrozen){
	CameraGate g;
	EXPECT_TRUE(g.update(world(0.7, 0.0, 3), nullptr, false, 1.0));
	EXPECT_TRUE(g.update(world(3.0, 0.0, 3), nullptr, false, 1.9));
	EXPECT_FALSE(g.update(world(3.0, 0.0, 3), nullptr, false, 2.1));
	EXPECT_FALSE(g.update(world(0.7, 0.0, 3), nullptr, true, 2.2));
}

TEST(CameraGate, OffAfterTheColourIsReadThenLooksAgain){
	CameraGate g;
	const br::WorldState w = world(0.7, 0.0, 3);
	EXPECT_TRUE(g.update(w, nullptr, false, 1.0));
	g.seen("a", 1.2);
	EXPECT_FALSE(g.update(w, nullptr, false, 2.3));
	EXPECT_FALSE(g.update(w, nullptr, false, 6.1));
	EXPECT_TRUE(g.update(w, nullptr, false, 6.3));
}

TEST(CameraGate, OtherTierIsNoReason){
	br::WorldState w = world(0.7, 0.0, 3);
	w.br.tier = br::Tier::Ground;
	EXPECT_FALSE(CameraGate().update(w, nullptr, false, 1.0));
}
