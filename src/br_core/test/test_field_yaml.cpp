// BR core data checks for field_2027.yaml and grid_params.yaml
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

static const std::string sConfig = std::string(BR_CORE_SOURCE_DIR) + "/config";

// RS section 5 (rulebook_summary.md), Blue side, metres. Spot centres, zones, pillars.
static const std::map<std::string, std::pair<double, double> > mapRs5 = {
	{"start_A", {4.35, -5.15}},
	{"start_B", {5.15, -5.15}},
	{"transfer", {3.5, -1.3}},
	{"L1_retry", {1.85, 2.62}},
	{"L1_own_S", {2.72, -2.72}},
	{"L1_own_N", {2.72, 2.72}},
	{"L1_opp_S", {-2.72, -2.72}},
	{"L1_opp_N", {-2.72, 2.72}},
	{"L1_sh_S", {0.0, -2.72}},
	{"L1_sh_N", {0.0, 2.72}},
	{"L2_NE", {1.25, 1.25}},
	{"L2_NW", {-1.25, 1.25}},
	{"L2_SW", {-1.25, -1.25}},
	{"L2_SE", {1.25, -1.25}},
	{"central_pillar", {0.0, 0.0}},
	{"mustika_pillar", {0.0, 4.25}}
};

// Entries the Appendix V1.1 findings table confirms (docs/appendix_findings.md section
// 3)
static const std::set<std::pair<std::string, std::string> > setAppendixConfirmed = {
	{"tier", "L1"}, {"tier", "L2"},
	{"area", "transfer"}, {"area", "transfer_gate"}, {"area", "L1_shared_S"}, {"area", "L1_shared_N"}, {"area", "L2_all"}
};

// Not in the findings table (legality rules, mechanism-dependent or design values)
static const std::set<std::pair<std::string, std::string> > setNeverVerified = {
	{"area", "own_L1"}, {"area", "own_ground"},
	{"connector", "ramp_up"}, {"connector", "stairs_up"}, {"connector", "climb_L2"}, {"connector", "descend_L2"}
};

struct tEntry {
	std::string kind;
	std::string id;
	YAML::Node node;
};

static YAML::Node loadSpec(){
	return YAML::LoadFile(sConfig + "/field_2027.yaml")["field_spec"];
}

static std::vector<tEntry> allEntries(const YAML::Node& spec){
	std::vector<tEntry> out;
	for(const auto& t : spec["tiers"])
		out.push_back({"tier", t.first.as<std::string>(), t.second});
	for(const auto& a : spec["areas"])
		out.push_back({"area", a.first.as<std::string>(), a.second});
	for(const auto& o : spec["obstacles"])
		out.push_back({"obstacle", o["id"].as<std::string>(), o});
	for(const auto& p : spec["pois"])
		out.push_back({"poi", p["id"].as<std::string>(), p});
	for(const auto& c : spec["connectors"])
		out.push_back({"connector", c["id"].as<std::string>(), c});
	if(spec["constants"]){
		for(const auto& c : spec["constants"])
			out.push_back({"constant", c.first.as<std::string>(), c.second});
	}
	return out;
}

static YAML::Node findById(const YAML::Node& list, const std::string& id){
	for(const auto& e : list)
		if(e["id"].as<std::string>() == id)
			return e;
	ADD_FAILURE() << "no entry with id " << id;
	return YAML::Node();
}

static bool inShape(double x, double y, const YAML::Node& s){
	const std::string type = s["type"].as<std::string>();
	if(type == "rect")
		return s["min"][0].as<double>() - 1e-9 <= x && x <= s["max"][0].as<double>() + 1e-9
		       && s["min"][1].as<double>() - 1e-9 <= y && y <= s["max"][1].as<double>() + 1e-9;
	if(type == "circle")
		return std::hypot(x - s["c"][0].as<double>(), y - s["c"][1].as<double>()) <= s["r"].as<double>() + 1e-9;
	if(type == "union"){
		for(const auto& q : s["parts"])
			if(inShape(x, y, q))
				return true;
		return false;
	}
	ADD_FAILURE() << "unsupported shape in region: " << type;
	return false;
}

// Mirror x -> -x of a rect, returns {xmin, xmax}
static std::pair<double, double> mirrorX(const YAML::Node& r){
	return {-r["max"][0].as<double>(), -r["min"][0].as<double>()};
}

static std::string where(const tEntry& e){
	return e.kind + ":" + e.id;
}

// (a)
TEST(FieldYaml, ParsesWithRequiredSections){
	const YAML::Node spec = loadSpec();
	for(const char* key : {"tiers", "areas", "obstacles", "pois", "connectors", "constants"})
		EXPECT_TRUE(spec[key]) << key;
	std::set<std::string> tiers;
	for(const auto& t : spec["tiers"])
		tiers.insert(t.first.as<std::string>());
	EXPECT_EQ(tiers, (std::set<std::string>{"ground", "L1", "L2"}));
	EXPECT_EQ(spec["frame_id"].as<std::string>(), "map");
}

TEST(FieldYaml, GridParamsParse){
	const YAML::Node g = YAML::LoadFile(sConfig + "/grid_params.yaml")["grid_params"];
	EXPECT_DOUBLE_EQ(g["resolution"].as<double>(), 0.25);
	EXPECT_DOUBLE_EQ(g["robot_radius"].as<double>(), 0.30); // placeholder, 0.60 m square (legal start size is 0.70 m), see test_footprint
	EXPECT_DOUBLE_EQ(g["safety_margin"].as<double>(), 0.05);

	const std::map<std::string, std::pair<int, int> > sizes = {{"ground", {44, 44}}, {"L1", {28, 24}}, {"L2", {12, 12}}};
	const std::map<std::string, std::pair<double, double> > origins = {{"ground", {-5.5, -5.5}}, {"L1", {-3.0, -3.0}}, {"L2", {-1.5, -1.5}}};
	EXPECT_EQ(g["tiers"].size(), sizes.size());
	for(const auto& t : sizes){
		const YAML::Node n = g["tiers"][t.first];
		ASSERT_TRUE(n) << t.first;
		EXPECT_EQ(n["size"][0].as<int>(), t.second.first) << t.first;
		EXPECT_EQ(n["size"][1].as<int>(), t.second.second) << t.first;
		EXPECT_DOUBLE_EQ(n["origin"][0].as<double>(), origins.at(t.first).first) << t.first;
		EXPECT_DOUBLE_EQ(n["origin"][1].as<double>(), origins.at(t.first).second) << t.first;
	}
}

TEST(FieldYaml, EveryEntryHasSrcAndVerified){
	for(const auto& e : allEntries(loadSpec())){
		ASSERT_TRUE(e.node["src"]) << where(e) << " lacks src";
		EXPECT_FALSE(e.node["src"].as<std::string>().empty()) << where(e) << " lacks src";
		ASSERT_TRUE(e.node["verified"]) << where(e) << " lacks verified";
		EXPECT_NO_THROW(e.node["verified"].as<bool>()) << where(e);
	}
}

TEST(FieldYaml, VerifiedOnlyForRulebookTextOrAppendix){
	const std::vector<tEntry> entries = allEntries(loadSpec());
	for(const auto& e : entries){
		const std::string src = e.node["src"].as<std::string>();
		const bool bVerified = e.node["verified"].as<bool>();
		if(bVerified){
			EXPECT_TRUE(src == "R" || src == "R/appendix") << where(e) << " is verified but src=" << src;
		}
		if(src == "R/appendix"){
			EXPECT_TRUE(bVerified) << where(e);
		}
		if(setNeverVerified.count({e.kind, e.id})){
			EXPECT_FALSE(bVerified) << where(e) << " must stay unverified";
		}
		// Positions only from the community repo (src G, F, D) are never verified
		if(src == "G" || src == "F" || src == "D"){
			EXPECT_FALSE(bVerified) << where(e);
		}
	}
	for(const auto& key : setAppendixConfirmed){
		const auto it = std::find_if(entries.begin(), entries.end(), [&](const tEntry& e){
			return e.kind == key.first && e.id == key.second;
		});
		ASSERT_NE(it, entries.end()) << key.first << ":" << key.second;
		EXPECT_TRUE(it->node["verified"].as<bool>()) << key.first << ":" << key.second;
	}
}

TEST(FieldYaml, MechanismDependentApproachPosesNotVerified){
	for(const auto& p : loadSpec()["pois"]){
		if(p["approach"] && p["approach"].size() > 0){
			ASSERT_TRUE(p["approach_verified"]) << p["id"].as<std::string>();
			EXPECT_FALSE(p["approach_verified"].as<bool>()) << p["id"].as<std::string>();
		}
	}
}

// Appendix Fig 3.1/3.3: 6000 is to the OUTER barrier face, floor 5940, spots flush to
// inner face
TEST(FieldYaml, L1FloorIsInsideThe30mmBarrier){
	const YAML::Node spec = loadSpec();
	const YAML::Node part = spec["tiers"]["L1"]["region"]["parts"][0];
	EXPECT_DOUBLE_EQ(part["min"][0].as<double>(), -2.97);
	EXPECT_DOUBLE_EQ(part["min"][1].as<double>(), -2.97);
	EXPECT_DOUBLE_EQ(part["max"][0].as<double>(), 2.97);
	EXPECT_DOUBLE_EQ(part["max"][1].as<double>(), 2.97);
	EXPECT_DOUBLE_EQ(spec["constants"]["l1_floor_size"]["value"].as<double>(), 5.94);

	for(const char* pid : {"L1_own_S", "L1_own_N", "L1_opp_S", "L1_opp_N"}){
		const YAML::Node pose = findById(spec["pois"], pid)["pose"];
		EXPECT_NEAR(std::fabs(pose[0].as<double>()) + 0.25, 2.97, 1e-9) << pid;
		EXPECT_NEAR(std::fabs(pose[1].as<double>()) + 0.25, 2.97, 1e-9) << pid;
	}
	for(const char* pid : {"L1_sh_S", "L1_sh_N"}){
		const YAML::Node pose = findById(spec["pois"], pid)["pose"];
		EXPECT_NEAR(std::fabs(pose[1].as<double>()) + 0.25, 2.97, 1e-9) << pid;
	}
	// The barrier opening at the Transfer Area is part of the L1 region
	EXPECT_TRUE(inShape(2.985, -1.3, spec["tiers"]["L1"]["region"]));
}

// (b)
TEST(FieldYaml, PoiIdsUniqueAndComplete){
	const YAML::Node spec = loadSpec();
	std::set<std::string> ids;
	size_t nPois = 0;
	for(const auto& p : spec["pois"]){
		ids.insert(p["id"].as<std::string>());
		nPois++;
	}
	EXPECT_EQ(ids.size(), nPois);
	for(const auto& r : mapRs5)
		EXPECT_TRUE(ids.count(r.first)) << r.first;

	int nSpots = 0, nL2 = 0, nShared = 0, nStart = 0;
	std::vector<std::string> notAccessible;
	for(const auto& p : spec["pois"]){
		const std::string type = p["type"].as<std::string>();
		if(type == "start_zone")
			nStart++;
		if(type != "building_spot")
			continue;
		nSpots++;
		if(p["tier"].as<std::string>() == "L2")
			nL2++;
		if(p["shared"].as<bool>())
			nShared++;
		if(p["accessible"] && !p["accessible"].as<bool>())
			notAccessible.push_back(p["id"].as<std::string>());
	}
	std::sort(notAccessible.begin(), notAccessible.end());
	EXPECT_EQ(nSpots, 10);
	EXPECT_EQ(nL2, 4);
	EXPECT_EQ(nShared, 6);
	EXPECT_EQ(notAccessible, (std::vector<std::string>{"L1_opp_N", "L1_opp_S"}));
	EXPECT_EQ(nStart, 2);
}

TEST(FieldYaml, ReferencesToExistingTiers){
	const YAML::Node spec = loadSpec();
	std::set<std::string> tiers;
	for(const auto& t : spec["tiers"])
		tiers.insert(t.first.as<std::string>());

	for(const auto& e : allEntries(spec)){
		if(e.kind == "connector"){
			EXPECT_TRUE(tiers.count(e.node["from"].as<std::string>()) && tiers.count(e.node["to"].as<std::string>())) << e.id;
		}else if(e.kind == "area" || e.kind == "obstacle" || e.kind == "poi"){
			EXPECT_TRUE(tiers.count(e.node["tier"].as<std::string>())) << where(e);
		}
		if(e.kind == "poi"){
			for(const char* key : {"place_from", "earth_from"}){
				if(!e.node[key])
					continue;
				for(const auto& t : e.node[key])
					EXPECT_TRUE(tiers.count(t.as<std::string>())) << e.id;
			}
		}
	}

	std::set<std::string> ids;
	for(const auto& c : spec["connectors"])
		ids.insert(c["id"].as<std::string>());
	for(const char* id : {"ramp_up", "stairs_up", "climb_L2", "descend_L2"})
		EXPECT_TRUE(ids.count(id)) << id;

	const YAML::Node ramp = findById(spec["connectors"], "ramp_up");
	EXPECT_EQ(ramp["kind"].as<std::string>(), "drive");
	EXPECT_GE(ramp["waypoints"].size(), 2u);
	for(const auto& c : spec["connectors"]){
		if(c["kind"].as<std::string>() == "mech"){
			EXPECT_GT(c["cost_s"].as<double>(), 0.0) << c["id"].as<std::string>();
		}
	}
}

// (c) spot centres match RS section 5 within 1 mm
TEST(FieldYaml, CentresMatchRulebookSection5){
	const YAML::Node spec = loadSpec();
	for(const auto& r : mapRs5){
		const YAML::Node pose = findById(spec["pois"], r.first)["pose"];
		EXPECT_LE(std::fabs(pose[0].as<double>() - r.second.first), 1e-3) << r.first;
		EXPECT_LE(std::fabs(pose[1].as<double>() - r.second.second), 1e-3) << r.first;
	}
}

// (d)
TEST(FieldYaml, PoisInsideTheirTierRegion){
	const YAML::Node spec = loadSpec();
	for(const auto& p : spec["pois"]){
		const std::string tier = p["tier"].as<std::string>();
		EXPECT_TRUE(inShape(p["pose"][0].as<double>(), p["pose"][1].as<double>(), spec["tiers"][tier]["region"]))
		    << p["id"].as<std::string>() << " outside tier " << tier;
	}
}

TEST(FieldYaml, ApproachPosesInsideTierRegion){
	const YAML::Node spec = loadSpec();
	for(const auto& p : spec["pois"]){
		if(!p["approach"])
			continue;
		for(const auto& a : p["approach"]){
			ASSERT_EQ(a.size(), 3u) << p["id"].as<std::string>();
			EXPECT_TRUE(inShape(a[0].as<double>(), a[1].as<double>(), spec["tiers"][p["tier"].as<std::string>()]["region"]))
			    << p["id"].as<std::string>();
		}
	}
}

TEST(FieldYaml, TierGeometry){
	const YAML::Node t = loadSpec()["tiers"];
	EXPECT_DOUBLE_EQ(t["ground"]["z"].as<double>(), 0.0);
	EXPECT_DOUBLE_EQ(t["L1"]["z"].as<double>(), 0.6);
	EXPECT_DOUBLE_EQ(t["L2"]["z"].as<double>(), 0.9);
	EXPECT_DOUBLE_EQ(t["ground"]["region"]["min"][0].as<double>(), -5.5);
	EXPECT_DOUBLE_EQ(t["ground"]["region"]["min"][1].as<double>(), -5.5);
	EXPECT_DOUBLE_EQ(t["ground"]["region"]["max"][0].as<double>(), 5.5);
	EXPECT_DOUBLE_EQ(t["ground"]["region"]["max"][1].as<double>(), 5.5);
	EXPECT_DOUBLE_EQ(t["L2"]["region"]["min"][0].as<double>(), -1.5);
	EXPECT_DOUBLE_EQ(t["L2"]["region"]["min"][1].as<double>(), -1.5);
	EXPECT_DOUBLE_EQ(t["L2"]["region"]["max"][0].as<double>(), 1.5);
	EXPECT_DOUBLE_EQ(t["L2"]["region"]["max"][1].as<double>(), 1.5);
	EXPECT_TRUE(inShape(3.5, -1.3, t["L1"]["region"])); // Transfer Area is part of the L1 region
	EXPECT_FALSE(inShape(3.5, 0.0, t["L1"]["region"])); // but the ramp column is not
}

// (e)
TEST(FieldYaml, MirroredTransferAreaXRange){
	const YAML::Node spec = loadSpec();
	const auto m = mirrorX(spec["areas"]["transfer"]);
	EXPECT_LE(-4.0 - 1e-9, m.first);
	EXPECT_LE(m.first, m.second);
	EXPECT_LE(m.second, -3.0 + 1e-9);
	EXPECT_NEAR(m.first, -4.0, 1e-9);
	EXPECT_NEAR(m.second, -3.0, 1e-9);

	// And the Transfer Area part of the L1 region
	const YAML::Node parts = spec["tiers"]["L1"]["region"]["parts"];
	int iPart = -1;
	for(size_t i = 0; i < parts.size(); i++){
		if(parts[i]["min"][0].as<double>() == 3.0)
			iPart = static_cast<int>(i);
	}
	ASSERT_GE(iPart, 0);
	const auto m2 = mirrorX(parts[iPart]);
	EXPECT_DOUBLE_EQ(m2.first, -4.0);
	EXPECT_DOUBLE_EQ(m2.second, -3.0);

	// The mirrored transfer POI sits inside it
	const double x = findById(spec["pois"], "transfer")["pose"][0].as<double>();
	EXPECT_LE(m.first, -x);
	EXPECT_LE(-x, m.second);
}

TEST(FieldYaml, YawMirrorFormulaClosesOnItself){
	for(const auto& p : loadSpec()["pois"]){
		const double yaw = p["pose"][2].as<double>();
		const double twice = M_PI - (M_PI - yaw);
		EXPECT_LT(std::fabs(twice - yaw), 1e-12) << p["id"].as<std::string>();
	}
}

TEST(FieldYaml, PrintUnverifiedItems){
	std::vector<std::string> unverified, verified;
	for(const auto& e : allEntries(loadSpec())){
		if(e.node["verified"].as<bool>())
			verified.push_back(where(e));
		else
			unverified.push_back(where(e) + " (src " + e.node["src"].as<std::string>() + ")");
	}
	std::printf("\n--- field_2027.yaml: %zu unverified entries, %zu verified ---\n", unverified.size(), verified.size());
	for(const auto& u : unverified)
		std::printf("UNVERIFIED %s\n", u.c_str());
	std::printf("verified (rulebook text or Appendix V1.1):");
	for(const auto& v : verified)
		std::printf(" %s", v.c_str());
	std::printf("\n");
	// The Appendix is not available, so something must remain unverified
	EXPECT_FALSE(unverified.empty());
}
