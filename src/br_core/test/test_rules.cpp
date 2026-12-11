// BR core rule legality tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include "br_core/rules.hpp"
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

WorldState base(){
	std::vector<Spot> v = {mkSpot("own", Tier::L1, false), mkSpot("opp", Tier::L1, false, false),
		                   mkSpot("sh", Tier::L1, true), mkSpot("L2a", Tier::L2, true)};
	WorldState w = makeInitialWorld(v, Team::Blue);
	w.br.tier = Tier::L1;
	return w;
}

Action place(const std::string& id){
	Action a;
	a.type = ActionType::Place;
	a.poi = id;
	return a;
}

Action pick(int e, int s){
	Action a;
	a.type = ActionType::GoPick;
	a.poi = "transfer";
	a.n_earth = static_cast<uint8_t>(e);
	a.n_sky = static_cast<uint8_t>(s);
	return a;
}

Action simple(ActionType t){
	Action a;
	a.type = t;
	return a;
}
} // namespace

TEST(RulesCarry, ThirdBlockRejected){
	WorldState w = base();
	EXPECT_TRUE(checkLegal(w, pick(2, 0)).ok);
	EXPECT_TRUE(checkLegal(w, pick(1, 1)).ok);
	EXPECT_FALSE(checkLegal(w, pick(2, 1)).ok);
	addCarry(w.br, BlockType::Earth);
	EXPECT_TRUE(checkLegal(w, pick(1, 0)).ok);
	const Legality l = checkLegal(w, pick(1, 1));
	EXPECT_FALSE(l.ok);
	EXPECT_NE(l.reason.find("carry limit"), std::string::npos) << l.reason;
	addCarry(w.br, BlockType::Earth);
	EXPECT_FALSE(checkLegal(w, pick(0, 1)).ok);
}

TEST(RulesCarry, NoBlockWhileHoldingMustika){
	WorldState w = base();
	w.br.mustika = true;
	w.mustika = MustikaState::CarriedByBR;
	EXPECT_FALSE(checkLegal(w, pick(1, 0)).ok);
	addCarry(w.br, BlockType::Earth);
	EXPECT_FALSE(checkLegal(w, place("own")).ok);
	// Flag-only variants are both honoured.
	WorldState w2 = base();
	w2.mustika = MustikaState::CarriedByBR;
	EXPECT_FALSE(checkLegal(w2, pick(1, 0)).ok);
}

TEST(RulesPlace, LayerOrder){
	WorldState w = base();
	addCarry(w.br, BlockType::Sky);
	EXPECT_FALSE(checkLegal(w, place("own")).ok); // Sky on an empty spot
	removeCarry(w.br, BlockType::Sky);
	addCarry(w.br, BlockType::Earth);
	EXPECT_TRUE(checkLegal(w, place("own")).ok);
	Spot* s = findSpot(w, "own");
	pushLayer(*s, BlockType::Earth, Team::Blue);
	pushLayer(*s, BlockType::Earth, Team::Blue);
	EXPECT_FALSE(checkLegal(w, place("own")).ok); // third layer needs Sky, carrying Earth
	addCarry(w.br, BlockType::Sky);
	EXPECT_TRUE(checkLegal(w, place("own")).ok);
	pushLayer(*s, BlockType::Sky, Team::Blue);
	EXPECT_FALSE(checkLegal(w, place("own")).ok); // complete tower
}

TEST(RulesPlace, SkyOnL2NeedsBrOnL2){
	WorldState w = base();
	Spot* s = findSpot(w, "L2a");
	pushLayer(*s, BlockType::Earth, Team::Blue);
	pushLayer(*s, BlockType::Earth, Team::Blue);
	addCarry(w.br, BlockType::Sky);
	w.br.tier = Tier::L1;
	const Legality l = checkLegal(w, place("L2a"));
	EXPECT_FALSE(l.ok);
	EXPECT_NE(l.reason.find("L2"), std::string::npos);
	w.br.tier = Tier::L2;
	EXPECT_TRUE(checkLegal(w, place("L2a")).ok);
}

TEST(RulesPlace, EarthOnL2FromL1IsOptionA3){
	WorldState w = base();
	addCarry(w.br, BlockType::Earth);
	EXPECT_TRUE(checkLegal(w, place("L2a")).ok);
	RuleOptions opt;
	opt.a3_earth_on_l2_from_l1 = false;
	EXPECT_FALSE(checkLegal(w, place("L2a"), opt).ok);
	w.br.tier = Tier::L2;
	EXPECT_TRUE(checkLegal(w, place("L2a"), opt).ok);
}

TEST(RulesPlace, InaccessibleSpotRejected){
	WorldState w = base();
	addCarry(w.br, BlockType::Earth);
	const Legality l = checkLegal(w, place("opp"));
	EXPECT_FALSE(l.ok);
	EXPECT_NE(l.reason.find("accessible"), std::string::npos);
	EXPECT_FALSE(checkLegal(w, place("nonexistent")).ok);
}

TEST(RulesPlace, OpponentEarthOptionA2){
	WorldState w = base();
	addCarry(w.br, BlockType::Earth);
	pushLayer(*findSpot(w, "sh"), BlockType::Earth, Team::Red);
	EXPECT_TRUE(checkLegal(w, place("sh")).ok); // default: allowed in a shared area
	RuleOptions opt;
	opt.a2_stack_on_opponent_earth = false;
	EXPECT_FALSE(checkLegal(w, place("sh"), opt).ok);
}

TEST(RulesPlace, OpponentEarthOnlyInSharedAreas){
	WorldState w = base();
	addCarry(w.br, BlockType::Earth);
	pushLayer(*findSpot(w, "own"), BlockType::Earth, Team::Red);
	EXPECT_FALSE(checkLegal(w, place("own")).ok);
}

TEST(RulesPlace, NotFromGround){
	WorldState w = base();
	w.br.tier = Tier::Ground;
	addCarry(w.br, BlockType::Earth);
	EXPECT_FALSE(checkLegal(w, place("own")).ok);
}

TEST(RulesMustika, GetMustikaOnlyAfterMandate){
	WorldState w = base();
	EXPECT_FALSE(checkLegal(w, simple(ActionType::GetMustika)).ok);
	w.mandate_met = true;
	EXPECT_TRUE(checkLegal(w, simple(ActionType::GetMustika)).ok);
	addCarry(w.br, BlockType::Earth);
	EXPECT_FALSE(checkLegal(w, simple(ActionType::GetMustika)).ok); // carrying a block
	removeCarry(w.br, BlockType::Earth);
	w.mustika = MustikaState::Enshrined;
	EXPECT_FALSE(checkLegal(w, simple(ActionType::GetMustika)).ok);
}

TEST(RulesMustika, GetMustikaFromBuiltTowers){
	WorldState w = base();
	for(const char* id : {"own", "sh"}){
		Spot* s = findSpot(w, id);
		pushLayer(*s, BlockType::Earth, Team::Blue);
		pushLayer(*s, BlockType::Earth, Team::Blue);
		pushLayer(*s, BlockType::Sky, Team::Blue);
	}
	EXPECT_TRUE(checkLegal(w, simple(ActionType::GetMustika)).ok); // derived from the towers
}

TEST(RulesMustika, Enshrine){
	WorldState w = base();
	EXPECT_FALSE(checkLegal(w, simple(ActionType::Enshrine)).ok);
	w.br.mustika = true;
	EXPECT_FALSE(checkLegal(w, simple(ActionType::Enshrine)).ok); // on L1
	w.br.tier = Tier::L2;
	EXPECT_TRUE(checkLegal(w, simple(ActionType::Enshrine)).ok);
}

TEST(RulesTier, ClimbAndEnter){
	WorldState w = base();
	EXPECT_TRUE(checkLegal(w, simple(ActionType::ClimbUp)).ok);
	EXPECT_FALSE(checkLegal(w, simple(ActionType::ClimbDown)).ok);
	EXPECT_FALSE(checkLegal(w, simple(ActionType::EnterL1)).ok);
	w.br.tier = Tier::Ground;
	EXPECT_TRUE(checkLegal(w, simple(ActionType::EnterL1)).ok);
	EXPECT_FALSE(checkLegal(w, simple(ActionType::ClimbUp)).ok);
	EXPECT_TRUE(checkLegal(w, simple(ActionType::Wait)).ok);
	EXPECT_TRUE(checkLegal(w, simple(ActionType::Park)).ok);
}
