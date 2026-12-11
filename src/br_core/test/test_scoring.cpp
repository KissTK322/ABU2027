// BR core scoring tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include "br_core/field_spec.hpp"
#include "br_core/rules.hpp"
#include "br_core/scoring.hpp"
#include "br_core/world_state.hpp"

using namespace br;

namespace {

Spot mkSpot(const std::string& id, Tier tier, bool shared, bool accessible = true){
	Spot s;
	s.id = id;
	s.tier = tier;
	s.shared = shared;
	s.accessible = accessible;
	return s;
}

WorldState world10(Team team = Team::Blue){
	std::vector<Spot> v = {mkSpot("L1_own_S", Tier::L1, false), mkSpot("L1_own_N", Tier::L1, false),
		                   mkSpot("L1_opp_S", Tier::L1, false, false), mkSpot("L1_opp_N", Tier::L1, false, false),
		                   mkSpot("L1_sh_S", Tier::L1, true), mkSpot("L1_sh_N", Tier::L1, true),
		                   mkSpot("L2_NE", Tier::L2, true), mkSpot("L2_NW", Tier::L2, true),
		                   mkSpot("L2_SW", Tier::L2, true), mkSpot("L2_SE", Tier::L2, true)};
	return makeInitialWorld(v, team);
}

void build(WorldState& w, const std::string& id, Team earth_team, Team sky_up){
	Spot* s = findSpot(w, id);
	ASSERT_NE(s, nullptr);
	ASSERT_TRUE(pushLayer(*s, BlockType::Earth, earth_team));
	ASSERT_TRUE(pushLayer(*s, BlockType::Earth, earth_team));
	ASSERT_TRUE(pushLayer(*s, BlockType::Sky, sky_up));
}
} // namespace

TEST(Scoring, EmptyWorldIsZero){
	const WorldState w = world10();
	EXPECT_EQ(w.spots.size(), 10u);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 0);
	EXPECT_EQ(scoreFor(w, Team::Red).total(), 0);
}

TEST(Scoring, CompleteTowerL1Is70L2Is140){
	WorldState w = world10();
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 70);
	EXPECT_EQ(scoreFor(w, Team::Blue).earth, 30);
	EXPECT_EQ(scoreFor(w, Team::Blue).sky, 40);
	build(w, "L2_NE", Team::Blue, Team::Blue);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 70 + 140);
	EXPECT_EQ(scoreFor(w, Team::Red).total(), 0);
}

TEST(Scoring, PartialTowers){
	WorldState w = world10();
	Spot* a = findSpot(w, "L1_own_S");
	ASSERT_TRUE(pushLayer(*a, BlockType::Earth, Team::Blue));
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 10);
	ASSERT_TRUE(pushLayer(*a, BlockType::Earth, Team::Blue));
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 30);
	Spot* b = findSpot(w, "L2_SW");
	ASSERT_TRUE(pushLayer(*b, BlockType::Earth, Team::Blue));
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 30 + 20);
	ASSERT_TRUE(pushLayer(*b, BlockType::Earth, Team::Blue));
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 30 + 60);
}

TEST(Scoring, EarthOnWrongLayerIsRejected){
	WorldState w = world10();
	Spot* s = findSpot(w, "L1_own_S");
	EXPECT_FALSE(pushLayer(*s, BlockType::Sky, Team::Blue)); // Sky first
	EXPECT_EQ(s->height, 0);
	ASSERT_TRUE(pushLayer(*s, BlockType::Earth, Team::Blue));
	ASSERT_TRUE(pushLayer(*s, BlockType::Earth, Team::Blue));
	EXPECT_FALSE(pushLayer(*s, BlockType::Earth, Team::Blue)); // third Earth
	EXPECT_EQ(s->height, 2);
	ASSERT_TRUE(pushLayer(*s, BlockType::Sky, Team::Blue));
	EXPECT_FALSE(pushLayer(*s, BlockType::Earth, Team::Blue)); // anything on a complete tower
	EXPECT_EQ(s->height, 3);
	// An out-of-sequence stack that was forced into the data scores nothing above the break.
	Spot bad = mkSpot("bad", Tier::L1, false);
	bad.layer[0] = {BlockType::Sky, Team::Blue};
	bad.layer[1] = {BlockType::Earth, Team::Blue};
	bad.height = 2;
	WorldState w2 = makeInitialWorld({bad}, Team::Blue);
	EXPECT_EQ(scoreFor(w2, Team::Blue).total(), 0);
}

TEST(Scoring, SkyWithOpponentColourUp){
	WorldState w = world10();
	build(w, "L1_sh_S", Team::Blue, Team::Red);
	EXPECT_EQ(scoreFor(w, Team::Blue).sky, 0);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 30);
	EXPECT_EQ(scoreFor(w, Team::Red).total(), 40); // flipping steals the Sky points only
	build(w, "L2_NW", Team::Blue, Team::Red);
	EXPECT_EQ(scoreFor(w, Team::Red).total(), 40 + 80);
}

TEST(Scoring, TransferPointsCounted){
	WorldState w = world10();
	w.tr_delivered = 3;
	EXPECT_EQ(scoreFor(w, Team::Blue).transfer, 15);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 15);
	EXPECT_EQ(scoreFor(w, Team::Red).transfer, 0); // opponent deliveries are not observable
	build(w, "L1_own_N", Team::Blue, Team::Blue);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 15 + 70);
}

TEST(Scoring, MustikaNeedsEnshrineAndMandate){
	WorldState w = world10();
	w.mustika = MustikaState::Enshrined;
	EXPECT_EQ(scoreFor(w, Team::Blue).mustika, 0); // mandate not met
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	build(w, "L1_sh_N", Team::Blue, Team::Blue);
	ASSERT_TRUE(mandateMet(w, Team::Blue));
	EXPECT_EQ(scoreFor(w, Team::Blue).mustika, 250);
	EXPECT_EQ(scoreFor(w, Team::Blue).total(), 140 + 250);
	w.mustika = MustikaState::CarriedByBR;
	EXPECT_EQ(scoreFor(w, Team::Blue).mustika, 0);
}

TEST(Scoring, MustikaStaysScoredAfterLatchedMandate){
	WorldState w = world10();
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	build(w, "L1_sh_N", Team::Blue, Team::Blue);
	EXPECT_TRUE(updateMandate(w));
	w.mustika = MustikaState::Enshrined;
	// A tower is flipped/destroyed later: the mandate stays met (RS 3.6.2).
	findSpot(w, "L1_own_S")->height = 0;
	EXPECT_EQ(scoreFor(w, Team::Blue).mustika, 250);
}

TEST(Mandate, NeedsTwoCompleteTowersWithOneShared){
	WorldState w = world10();
	EXPECT_FALSE(mandateMet(w, Team::Blue));
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	EXPECT_FALSE(mandateMet(w, Team::Blue)); // one tower
	build(w, "L1_own_N", Team::Blue, Team::Blue);
	EXPECT_FALSE(mandateMet(w, Team::Blue)); // two towers, none shared
	build(w, "L2_SE", Team::Blue, Team::Blue);
	EXPECT_TRUE(mandateMet(w, Team::Blue)); // L2 spots are shared
}

TEST(Mandate, IncompleteTowerDoesNotCount){
	WorldState w = world10();
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	Spot* sh = findSpot(w, "L1_sh_S");
	pushLayer(*sh, BlockType::Earth, Team::Blue);
	pushLayer(*sh, BlockType::Earth, Team::Blue);
	EXPECT_FALSE(mandateMet(w, Team::Blue));
	pushLayer(*sh, BlockType::Sky, Team::Blue);
	EXPECT_TRUE(mandateMet(w, Team::Blue));
}

TEST(Mandate, LatchedOnceMet){
	WorldState w = world10();
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	build(w, "L1_sh_N", Team::Blue, Team::Blue);
	EXPECT_FALSE(w.mandate_met);
	const uint32_t v0 = w.version;
	EXPECT_TRUE(updateMandate(w));
	EXPECT_TRUE(w.mandate_met);
	EXPECT_GT(w.version, v0);
	// Destroy both towers: still met.
	for(auto& s : w.spots) s.height = 0;
	EXPECT_TRUE(mandateMet(w, Team::Blue));
	EXPECT_TRUE(updateMandate(w));
}

TEST(Mandate, OpponentEarthOptionA1){
	WorldState w = world10();
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	build(w, "L1_sh_N", Team::Red, Team::Blue); // opponent Earth layers, our Sky on top
	EXPECT_TRUE(mandateMet(w, Team::Blue)); // default: opponent Earth below is fine
	RuleOptions opt;
	opt.a1_mandate_allows_opponent_earth = false;
	EXPECT_FALSE(mandateMet(w, Team::Blue, opt));
}

TEST(Mandate, SkyColourOption){
	WorldState w = world10();
	build(w, "L1_own_S", Team::Blue, Team::Blue);
	build(w, "L1_sh_N", Team::Blue, Team::Red); // flipped Sky
	EXPECT_FALSE(mandateMet(w, Team::Blue)); // default: own colour must face up
	RuleOptions opt;
	opt.mandate_requires_own_sky = false;
	EXPECT_TRUE(mandateMet(w, Team::Blue, opt));
}

TEST(WorldState, CarryHelpers){
	BrState br;
	EXPECT_TRUE(addCarry(br, BlockType::Earth));
	EXPECT_TRUE(addCarry(br, BlockType::Sky));
	EXPECT_FALSE(addCarry(br, BlockType::Earth)); // limit 2
	EXPECT_FALSE(addCarry(br, BlockType::None));
	EXPECT_TRUE(carries(br, BlockType::Sky));
	EXPECT_TRUE(removeCarry(br, BlockType::Earth));
	EXPECT_EQ(br.n_carry, 1);
	EXPECT_EQ(br.carry[0], BlockType::Sky);
	EXPECT_FALSE(removeCarry(br, BlockType::Earth));
}

TEST(WorldState, InitialWorldFromFieldSpec){
	const std::string field = std::string(BR_CORE_SOURCE_DIR) + "/config/field_2027.yaml";
	for(Team t : {Team::Blue, Team::Red}){
		const FieldSpec fs = FieldSpec::load(field, t);
		const WorldState w = makeInitialWorld(fs, t);
		EXPECT_EQ(w.team, t);
		ASSERT_EQ(w.spots.size(), 10u);
		int l1 = 0, l2 = 0, shared = 0, inaccessible = 0;
		for(const auto& s : w.spots){
			(s.tier == Tier::L1 ? l1 : l2)++;
			shared += s.shared;
			inaccessible += !s.accessible;
			EXPECT_EQ(s.height, 0);
		}
		EXPECT_EQ(l1, 6);
		EXPECT_EQ(l2, 4);
		EXPECT_EQ(shared, 6);
		EXPECT_EQ(inaccessible, 2);
		EXPECT_FALSE(findSpot(w, "L1_opp_S")->accessible);
		EXPECT_GT(findSpot(w, "L1_own_S")->centre.x * (t == Team::Blue ? 1 : -1), 0);
	}
	EXPECT_THROW(makeInitialWorld(FieldSpec::load(field, Team::Blue), Team::Red), std::invalid_argument);
}
