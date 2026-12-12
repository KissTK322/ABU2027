// BR core regression tests: tower layer, climb routes, TR delivery, Mustika fetch, Park,
// timings
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "br_core/action_model.hpp"
#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"
#include "br_core/path_planner.hpp"
#include "br_core/scoring.hpp"
#include "br_core/task_planner.hpp"
#include "br_core/time_model.hpp"
#include "br_core/world_state.hpp"

using namespace br;

namespace {
const std::string kSrc = BR_CORE_SOURCE_DIR;
constexpr BlockType E = BlockType::Earth;

RuleOptions l2Rules(){
	RuleOptions r;
	r.max_tier = Tier::L2;
	return r;
}

PlannerParams l2Planner(){
	PlannerParams p = loadPlannerParams(kSrc + "/config/planner.yaml");
	p.max_tier = Tier::L2; // these tests play the L2 game
	return p;
}

struct Rig {
	FieldSpec spec = FieldSpec::load(kSrc + "/config/field_2027.yaml", Team::Blue);
	GridParams gp = GridParams::load(kSrc + "/config/grid_params.yaml");
	TimeModel tm = TimeModel::load(kSrc + "/config/time_model.yaml");
	MultiTierRouter router = MultiTierRouter::make(spec, gp, tm);
	PlannerParams pp = l2Planner();
	ActionModel model{pp.timing, router.table(), poiRefsFromField(spec), l2Rules()};

	WorldState onL1() const {
		WorldState w = makeInitialWorld(spec, Team::Blue);
		w.br.tier = Tier::L1;
		w.br.entered_L1_once = true;
		w.br.pose = {3.0, -1.3, 0.0};
		return w;
	}
	// What br_bt::syncGrids does with block_min_height = `h`.
	void syncBlocked(const WorldState& w, int h){
		for(const auto& s : w.spots) router.mutableGrid(s.tier).setSpotBlocked(s.id, s.height >= h);
		router.rebuild();
	}
};

void pile(WorldState& w, const std::string& id, int n){
	Spot* s = findSpot(w, id);
	for(int i = 0; i < n; ++i) pushLayer(*s, i < 2 ? E : BlockType::Sky, Team::Blue);
}
} // namespace

// ---- 1) dynamic layer -------------------------------------------------------
TEST(DynamicLayer, TowerBlocksFootprintButKeepsApproachCells){
	Rig r;
	for(Tier tier : {Tier::L1, Tier::L2}){
		Grid g = r.router.grid(tier);
		for(const auto& p : g.pois()){
			if(p.type == "building_spot"){
				ASSERT_TRUE(g.setSpotBlocked(p.id, true)); // every spot at once
			}
		}
		for(const auto& p : g.pois()){
			if(p.type == "building_spot" && p.accessible){
				const CellIdx c = g.cellOf({p.pose.x, p.pose.y});
				EXPECT_EQ(g.at(c), '#') << p.id << " footprint must be blocked";
				EXPECT_EQ(g.at(g.cellOf({p.pose.x + 0.1, p.pose.y + 0.1})), '#') << p.id;
			}
			if(!p.accessible) continue;
			for(const auto& a : p.approach){
				ASSERT_GE(a.cell.i, 0) << p.id;
				EXPECT_TRUE(g.traversable(a.cell)) << p.id << " approach cell (" << a.cell.i << "," << a.cell.j << ") was inflated away";
			}
		}
	}
}

TEST(DynamicLayer, TableStaysFiniteWithEveryTowerBlocked){
	Rig r;
	WorldState w = r.onL1();
	for(auto& s : w.spots) pile(w, s.id, 1); // height >= 1 everywhere
	r.syncBlocked(w, 1);
	const PoiTimeTable& t = r.router.table();
	for(const auto& s : w.spots){
		if(!s.accessible) continue;
		EXPECT_TRUE(std::isfinite(t.time("transfer", s.id))) << s.id << " unreachable from the Transfer Area";
		EXPECT_TRUE(std::isfinite(t.time(s.id, "transfer"))) << s.id << " unreachable to the Transfer Area";
	}
	// approach poses stay mutually reachable too
	EXPECT_TRUE(std::isfinite(t.time("L1_own_S", "L1_own_N")));
	EXPECT_TRUE(std::isfinite(t.time("L1_sh_S", "L1_sh_N")));
}

TEST(DynamicLayer, PlaceOneBlockThenDecideDoesNotIdle){
	for(const char* spot : {"L1_own_S", "L1_own_N", "L1_sh_S", "L1_sh_N"}){
		Rig r;
		WorldState w = r.onL1();
		w.t = 30;
		addCarry(w.br, E);
		addCarry(w.br, E);
		const Action place{ActionType::Place, spot, 0, 0, 0};
		w = r.model.applyAssumedSuccess(w, place); // BR now stands on the spot
		ASSERT_EQ(findSpot(w, spot)->height, 1) << spot;
		r.syncBlocked(w, 1); // block_min_height = 1
		EXPECT_FALSE(r.model.candidates(w).empty()) << spot;
		TaskPlanner p(r.pp, r.model);
		const Decision d = p.decide(w);
		EXPECT_NE(d.action.type, ActionType::Wait) << spot << ": " << d.why;
		EXPECT_NE(d.action.type, ActionType::Park) << spot << ": " << d.why;
		EXPECT_GT(d.duration_s, 0.0) << spot;
	}
}

TEST(ActionModelLocate, SkipsPoisWithUnreachableTableRows){
	// Hand-made table: "spot" is an island (inf both ways), "transfer" and "other" connect.
	const double inf = PoiTimeTable::kUnreachable;
	const PoiTimeTable t({"transfer", "other", "spot"}, {0, 3, inf, 3, 0, inf, inf, inf, 0});
	std::vector<PoiRef> pois;
	pois.push_back({"transfer", "transfer_area", Tier::L1, {3.5, -1.3, 0}, false, true});
	pois.push_back({"other", "building_spot", Tier::L1, {1.0, 0.0, 0}, false, true});
	pois.push_back({"spot", "building_spot", Tier::L1, {2.0, 0.0, 0}, false, true});
	ActionModel m(ActionTimings{}, t, pois);
	WorldState w;
	w.br.tier = Tier::L1;
	w.br.pose = {2.0, 0.0, 0.0}; // standing exactly on the island
	const PoiRef* at = m.locate(w);
	ASSERT_NE(at, nullptr);
	EXPECT_EQ(at->id, "other");
	// and if nothing is reachable the nearest POI is still returned (never null on the tier)
	const PoiTimeTable t2({"spot", "x"}, {0, inf, inf, 0});
	std::vector<PoiRef> p2{{"spot", "building_spot", Tier::L1, {2.0, 0.0, 0}, false, true}};
	ActionModel m2(ActionTimings{}, t2, p2);
	ASSERT_NE(m2.locate(w), nullptr);
}

// ---- 2) router: synthetic climb ids -----------------------------------------
TEST(RouterSynthetic, RoutesToClimbAliasesAndConnectorEndpoints){
	Rig r;
	const Pose2 from = r.spec.poi("transfer").pose;
	for(const char* id : {"climb_E", "climb_N", "climb_S", "climb_L2_E0:from"}){
		ASSERT_TRUE(r.router.table().has(id)) << id;
		const Route rt = r.router.route(Tier::L1, from, id);
		ASSERT_TRUE(rt.ok) << id << ": " << rt.error;
		ASSERT_FALSE(rt.legs.empty());
		EXPECT_EQ(rt.legs.back().kind, RouteLeg::Kind::Drive);
		// consistent with the table
		EXPECT_GE(rt.time_s, r.router.table().time("transfer", id) - 1e-6) << id; // table = lower bound of the route
	}
	// the alias ends on the from_pose of a real L1 station of that edge
	const Route rt = r.router.route(Tier::L1, from, "climb_E");
	const Pose2 end = rt.legs.back().poses.back();
	bool match = false;
	for(const auto& c : r.router.grid(Tier::L1).connectors())
		if(c.id.rfind("climb_L2_E", 0) == 0 && std::hypot(c.from_pose.x - end.x, c.from_pose.y - end.y) < 1e-6) match = true;
	EXPECT_TRUE(match);
	EXPECT_FALSE(r.router.route(Tier::L1, from, "climb_X").ok);
	EXPECT_FALSE(r.router.route(Tier::L1, from, "nope").ok);
	// existing API unchanged
	EXPECT_TRUE(r.router.route(Tier::L1, from, "L1_own_S").ok);
}

// ---- 3) tr_delivered --------------------------------------------------------
TEST(ActionModelFix, GoPickCountsTrDeliveries){
	Rig r;
	WorldState w = r.onL1();
	w.transfer.earth = 1; // one block already delivered and counted
	const int before = w.tr_delivered;
	Action a{ActionType::GoPick, "transfer", 2, 0, 0}; // one from the Transfer Area, one the TR still has to bring
	const WorldState w2 = r.model.applyAssumedSuccess(w, a);
	EXPECT_EQ(w2.tr_delivered, before + 1);
	EXPECT_EQ(w2.br.n_carry, 2);
	EXPECT_EQ(w2.earth_left_storage, w.earth_left_storage - 1);
	// taking only what already stands at the Transfer Area is not a new delivery
	WorldState w3 = r.onL1();
	w3.transfer.earth = 2;
	EXPECT_EQ(r.model.applyAssumedSuccess(w3, Action{ActionType::GoPick, "transfer", 2, 0, 0}).tr_delivered, w3.tr_delivered);
	// transfer points follow
	EXPECT_EQ(scoreFor(w2, Team::Blue, {}).transfer, 5 * w2.tr_delivered);
}

// ---- 4) busy TR makes the Mustika fetch longer ------------------------------
TEST(ActionModelFix, MustikaFetchGrowsWhenTrIsBusy){
	Rig r;
	WorldState w = r.onL1();
	w.mustika = MustikaState::OnPillar;
	w.mandate_met = true;
	w.transfer.earth = 2; // stock at target: TR idle
	const Action g{ActionType::GetMustika, "transfer", 0, 0, 0};
	const double idle = r.model.expectedDuration(w, g);
	w.transfer.earth = 0; // empty stock: TR is busy refilling
	const double busy = r.model.expectedDuration(w, g);
	EXPECT_GT(busy, idle + 60.0);
	EXPECT_GT(busy - r.pp.timing.mustika_handover_s, 90.0); // ~100 s fetch like the sim run (119 s observed)
	// explicit queue overrides the derivation; queue 0 = idle
	w.tr_queue = 0;
	EXPECT_NEAR(r.model.expectedDuration(w, g), idle, 1e-9);
	w.tr_queue = 4;
	EXPECT_GT(r.model.expectedDuration(w, g), busy);
	// not on the pillar any more: no fetch at all
	w.mustika = MustikaState::AtTransfer;
	EXPECT_LT(r.model.expectedDuration(w, g), idle);
	// planner.yaml carries the new keys
	EXPECT_DOUBLE_EQ(r.pp.timing.mustika_busy_extra_s, 45.0);
	EXPECT_EQ(r.pp.timing.tr_stock_target, 2);
}

TEST(ActionModelFix, DecideStaysFast){
	Rig r;
	TaskPlanner p(r.pp, r.model);
	WorldState w = r.onL1();
	w.t = 40;
	w.transfer.earth = 3;
	w.transfer.sky = 1;
	pile(w, "L1_own_S", 2);
	pile(w, "L1_own_N", 1);
	double best = 1e9;
	for(int k = 0; k < 20; ++k){
		const auto t0 = std::chrono::steady_clock::now();
		p.decide(w);
		best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
	}
	std::printf("decide(): %.3f ms\n", best);
#ifdef NDEBUG
	EXPECT_LT(best, 2.0);
#endif
}

// ---- 5) Park hysteresis -----------------------------------------------------
TEST(PlannerHold, ParksOnceThenWaitsWithDuration){
	Rig r;
	TaskPlanner p(r.pp, r.model);
	WorldState w = r.onL1();
	w.t = 172; // endgame (t_end 180, margin 6 -> endgame from 174); stand-down first through "nothing positive"
	addCarry(w.br, E);
	Decision d = p.decide(w);
	ASSERT_EQ(d.action.type, ActionType::Park) << d.why;
	EXPECT_GT(d.duration_s, 0.0);
	EXPECT_FALSE(d.hold);
	// the following ticks do not re-issue Park
	for(double t : {172.5, 173.0, 175.0, 178.0}){
		w.t = t;
		d = p.decide(w);
		EXPECT_EQ(d.action.type, ActionType::Wait) << "t=" << t << " " << d.why;
		EXPECT_TRUE(d.hold);
		EXPECT_GE(d.duration_s, 0.0);
	}
	w.t = 175.0;
	d = p.decide(w);
	EXPECT_LE(d.duration_s, 180.0 - 175.0 + 1e-9); // hold runs at most to the end of the match for a late Park
	p.reset();
	w.t = 172;
	EXPECT_EQ(p.decide(w).action.type, ActionType::Park);
}

TEST(PlannerHold, MidMatchStandDownExpiresAndResumes){
	Rig r;
	r.pp.park_hold_s = 5.0;
	TaskPlanner p(r.pp, r.model);
	WorldState w = r.onL1();
	w.t = 100;
	// everything is done: all own spots complete, Transfer Area empty, storage empty
	w.earth_left_storage = 0;
	w.sky_left_shared = 0;
	w.mustika = MustikaState::Enshrined;
	for(const char* id : {"L1_own_S", "L1_own_N"}) pile(w, id, 3);
	addCarry(w.br, E);
	Decision d = p.decide(w);
	if(d.action.type != ActionType::Park) GTEST_SKIP() << "planner still finds work: " << d.why;
	w.t = 101;
	d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::Wait);
	EXPECT_NEAR(d.duration_s, 4.0, 1e-9);
	w.t = 106; // hold expired: back to the normal decision (Park again is allowed, once)
	d = p.decide(w);
	EXPECT_EQ(d.action.type, ActionType::Park);
}

// ---- deriveTimings ----------------------------------------------------------
TEST(DeriveTimings, CopiesTimeModelKeepsBase){
	TimeModel tm = TimeModel::defaults();
	tm.v_max_ground = 2.0;
	tm.pick_one_s = 1.0;
	tm.climb_up_s = 7.0;
	tm.tr_earth_trip_s = 20.0;
	tm.p_fail_place_sky = 0.5;
	ActionTimings base;
	base.mustika_fetch_s = 77.0;
	base.park_s = 9.0;
	base.max_pick_wait_s = 11.0;
	base.mustika_busy_extra_s = 33.0;
	base.tr_stock_target = 5;
	const ActionTimings t = deriveTimings(tm, base);
	EXPECT_DOUBLE_EQ(t.v_ground, 2.0);
	EXPECT_DOUBLE_EQ(t.pick1_s, 1.0);
	EXPECT_DOUBLE_EQ(t.climb_up_s, 7.0);
	EXPECT_DOUBLE_EQ(t.tr_earth_trip_s, 20.0);
	EXPECT_DOUBLE_EQ(t.p_fail_place_s, 0.5);
	EXPECT_DOUBLE_EQ(t.mustika_enshrine_s, tm.enshrine_s);
	EXPECT_DOUBLE_EQ(t.place_l2_extra_s, tm.l2_extra_s);
	EXPECT_DOUBLE_EQ(t.mustika_fetch_s, 77.0);
	EXPECT_DOUBLE_EQ(t.park_s, 9.0);
	EXPECT_DOUBLE_EQ(t.max_pick_wait_s, 11.0);
	EXPECT_DOUBLE_EQ(t.mustika_busy_extra_s, 33.0);
	EXPECT_EQ(t.tr_stock_target, 5);
}
