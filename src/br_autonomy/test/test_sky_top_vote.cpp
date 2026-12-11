// Sky top vote over the last N camera frames
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include "sky_top_vote.hpp"

using br_autonomy::SkyTopVote;
using br::TopColour;

TEST(SkyTopVote, NeverFromOneFrame){
	SkyTopVote v(5, 0.6f);
	for(int i = 0; i < 4; i++) EXPECT_EQ(v.add("a", 1, 0.9f), TopColour::Unknown);
	EXPECT_EQ(v.add("a", 1, 0.9f), TopColour::Red);
}

TEST(SkyTopVote, OneBadFrameDoesNotFlip){
	SkyTopVote v(5, 0.6f);
	for(int i = 0; i < 5; i++) v.add("a", 2, 0.9f);
	EXPECT_EQ(v.add("a", 1, 0.95f), TopColour::Blue);
	EXPECT_EQ(v.add("a", 1, 0.95f), TopColour::Blue);
	// third red frame in the window is the majority
	EXPECT_EQ(v.add("a", 1, 0.95f), TopColour::Red);
}

TEST(SkyTopVote, LowConfidenceCountsAsUnknown){
	SkyTopVote v(5, 0.6f);
	for(int i = 0; i < 5; i++) EXPECT_EQ(v.add("a", 1, 0.5f), TopColour::Unknown);
}

TEST(SkyTopVote, SpotsAreSeparate){
	SkyTopVote v(3, 0.6f);
	for(int i = 0; i < 3; i++) v.add("a", 1, 0.9f);
	for(int i = 0; i < 2; i++) EXPECT_EQ(v.add("b", 2, 0.9f), TopColour::Unknown);
	EXPECT_EQ(v.add("b", 2, 0.9f), TopColour::Blue);
}
