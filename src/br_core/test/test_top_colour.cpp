// Sky top colour from the camera on a spot (the default must change nothing)
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include "br_core/world_state.hpp"

using namespace br;

static Spot tower(){
	Spot s;
	s.id = "L1_own_S";
	pushLayer(s, BlockType::Earth, Team::Blue);
	pushLayer(s, BlockType::Earth, Team::Blue);
	pushLayer(s, BlockType::Sky, Team::Blue);
	return s;
}

TEST(TopColour, DefaultIsUnknownAndKeepsTheAssumedColour){
	const Spot s = tower();
	EXPECT_EQ(s.top_colour, TopColour::Unknown);
	EXPECT_EQ(s.layer[2].team, Team::Blue);
}

TEST(TopColour, FlipChangesTheSkyTeam){
	Spot s = tower();
	EXPECT_TRUE(setTopColour(s, TopColour::Red));
	EXPECT_EQ(s.layer[2].team, Team::Red);
	EXPECT_EQ(s.top_colour, TopColour::Red);
	// same again, nothing new
	EXPECT_FALSE(setTopColour(s, TopColour::Red));
}

TEST(TopColour, UnknownAndIncompleteTowersAreIgnored){
	Spot s = tower();
	EXPECT_FALSE(setTopColour(s, TopColour::Unknown));
	EXPECT_EQ(s.layer[2].team, Team::Blue);
	Spot t;
	pushLayer(t, BlockType::Earth, Team::Blue);
	EXPECT_FALSE(setTopColour(t, TopColour::Red));
	EXPECT_EQ(t.top_colour, TopColour::Unknown);
}

TEST(TopColour, SeenColourMatchingTheAssumedOneIsNotAChange){
	Spot s = tower();
	EXPECT_TRUE(setTopColour(s, TopColour::Blue)); // first time we know it
	EXPECT_EQ(s.top_colour, TopColour::Blue);
	EXPECT_FALSE(setTopColour(s, TopColour::Blue));
}
