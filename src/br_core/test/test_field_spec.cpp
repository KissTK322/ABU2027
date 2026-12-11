// BR core field spec tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "br_core/field_spec.hpp"
#include "br_core/geometry.hpp"

using namespace br;

namespace {
const std::string kSrc = BR_CORE_SOURCE_DIR;
const std::string kFixture = kSrc + "/test/fixtures/field_min.yaml";
const std::string kField = kSrc + "/config/field_2027.yaml";

std::string writeTemp(const std::string& name, const std::string& content){
	const std::string p = ::testing::TempDir() + name;
	FILE* f = std::fopen(p.c_str(), "w");
	std::fputs(content.c_str(), f);
	std::fclose(f);
	return p;
}

std::string loadError(const std::string& path){
	try{
		FieldSpec::load(path, Team::Blue);
	}catch(const std::runtime_error& e){
		return e.what();
	}
	return "";
}
} // namespace

TEST(FieldSpecLoad, BlueIsUnchanged){
	const FieldSpec fs = FieldSpec::load(kFixture, Team::Blue);
	EXPECT_EQ(fs.team(), Team::Blue);
	const auto& poi = fs.poi("spot_own");
	EXPECT_DOUBLE_EQ(poi.pose.x, 2.5);
	EXPECT_DOUBLE_EQ(poi.pose.y, -2.5);
	ASSERT_EQ(poi.approach.size(), 2u);
	EXPECT_DOUBLE_EQ(poi.approach[0].yaw, -1.5);
	EXPECT_EQ(fs.areasFor(Tier::L1).size(), 3u);
	EXPECT_EQ(fs.obstaclesFor(Tier::L1).size(), 2u);
	EXPECT_EQ(fs.pois(Tier::L1).size(), 4u);
	EXPECT_EQ(fs.connectors().size(), 3u);
	EXPECT_DOUBLE_EQ(fs.constant("spot_size"), 0.5);
	EXPECT_TRUE(fs.tier(Tier::Ground).prov.verified);
	EXPECT_FALSE(fs.tier(Tier::L1).prov.verified);
	EXPECT_DOUBLE_EQ(fs.tier(Tier::L1).z, 0.6);
}

TEST(FieldSpecMirror, RectsSwapMinMax){
	const FieldSpec red = FieldSpec::load(kFixture, Team::Red);
	const AreaSpec* transfer = nullptr;
	for(const auto& a : red.areasFor(Tier::L1))
		if(a.id == "transfer") transfer = &a;
	ASSERT_NE(transfer, nullptr);
	EXPECT_DOUBLE_EQ(transfer->shape.min.x, -4.0);
	EXPECT_DOUBLE_EQ(transfer->shape.max.x, -3.0);
	EXPECT_DOUBLE_EQ(transfer->shape.min.y, -1.8);
	EXPECT_DOUBLE_EQ(transfer->shape.max.y, -0.8);
	EXPECT_LE(transfer->shape.min.x, transfer->shape.max.x);
	// Tier region is a union: the Transfer Area part moves to x in [-4, -3].
	const Shape& region = red.tier(Tier::L1).region;
	ASSERT_EQ(region.kind, Shape::Kind::Union);
	EXPECT_TRUE(pointInShape({-3.5, -1.3}, region));
	EXPECT_FALSE(pointInShape({3.5, -1.3}, region));
}

TEST(FieldSpecMirror, CirclesAndSegments){
	const FieldSpec red = FieldSpec::load(kFixture, Team::Red);
	const auto l2 = red.obstaclesFor(Tier::L2);
	ASSERT_EQ(l2.size(), 1u);
	EXPECT_EQ(l2[0].shape.kind, Shape::Kind::Circle);
	EXPECT_DOUBLE_EQ(l2[0].shape.c.x, -0.5);
	EXPECT_DOUBLE_EQ(l2[0].shape.c.y, 0.25);
	EXPECT_DOUBLE_EQ(l2[0].shape.r, 0.135);
	const auto l1 = red.obstaclesFor(Tier::L1);
	for(const auto& o : l1){
		if(o.id == "wall"){
			EXPECT_DOUBLE_EQ(o.shape.a.x, 0.0); // -0.0 == 0.0
			EXPECT_DOUBLE_EQ(o.shape.b.y, 2.2);
		}else if(o.id == "block"){
			EXPECT_DOUBLE_EQ(o.shape.min.x, -1.0);
			EXPECT_DOUBLE_EQ(o.shape.max.x, 1.5);
		}
	}
}

TEST(FieldSpecMirror, PosesAndYaw){
	const FieldSpec blue = FieldSpec::load(kFixture, Team::Blue);
	const FieldSpec red = FieldSpec::load(kFixture, Team::Red);
	for(const auto& pb : blue.allPois()){
		const PoiSpec& pr = red.poi(pb.id);
		EXPECT_DOUBLE_EQ(pr.pose.x, -pb.pose.x) << pb.id;
		EXPECT_DOUBLE_EQ(pr.pose.y, pb.pose.y) << pb.id;
		EXPECT_NEAR(std::cos(pr.pose.yaw), std::cos(kPi - pb.pose.yaw), 1e-12) << pb.id;
		EXPECT_NEAR(std::sin(pr.pose.yaw), std::sin(kPi - pb.pose.yaw), 1e-12) << pb.id;
		EXPECT_GT(pr.pose.yaw, -kPi - 1e-12);
		EXPECT_LE(pr.pose.yaw, kPi + 1e-12);
		ASSERT_EQ(pr.approach.size(), pb.approach.size());
		for(size_t i = 0; i < pb.approach.size(); ++i){
			EXPECT_DOUBLE_EQ(pr.approach[i].x, -pb.approach[i].x);
			EXPECT_NEAR(wrapAngle(pr.approach[i].yaw - (kPi - pb.approach[i].yaw)), 0.0, 1e-12);
		}
	}
	// Concrete: facing +x (yaw 0) becomes facing -x (pi); facing +y (pi/2) stays +y.
	EXPECT_NEAR(red.poi("transfer").pose.yaw, kPi, 1e-12);
	EXPECT_NEAR(red.poi("transfer").approach[0].yaw, kPi, 1e-12);
	EXPECT_NEAR(red.poi("start_A").pose.yaw, wrapAngle(kPi - 1.5), 1e-12);
	EXPECT_DOUBLE_EQ(red.poi("transfer").pose.x, -3.5);
	// Opponent flag and shared flag are not mirrored, only geometry.
	EXPECT_FALSE(red.poi("spot_opp").accessible);
	EXPECT_TRUE(red.poi("spot_sh").shared);
	// Connectors.
	const auto& cons = red.connectors();
	ASSERT_EQ(cons.size(), 3u);
	EXPECT_DOUBLE_EQ(cons[0].waypoints[0].x, -4.5);
	EXPECT_DOUBLE_EQ(cons[2].to_pose.x, -3.5);
	EXPECT_DOUBLE_EQ(cons[1].station_offset, 0.45);
}

TEST(FieldSpecMirror, MirrorTwiceIsIdentityOnShapes){
	const Shape r = Shape::rect({1, 2}, {3, 5});
	const Shape rr = mirrorShape(mirrorShape(r));
	EXPECT_DOUBLE_EQ(rr.min.x, 1);
	EXPECT_DOUBLE_EQ(rr.max.x, 3);
}

TEST(FieldSpecErrors, MissingKeyThrowsWithKeyPath){
	const std::string yaml =
		"field_spec:\n"
		"  tiers:\n"
		"    ground: {z: 0.0, region: {type: rect, min: [0, 0], max: [1, 1]}}\n"
		"    L1: {z: 0.6, region: {type: rect, min: [0, 0], max: [1, 1]}}\n"
		"    L2: {z: 0.9, region: {type: rect, min: [0, 0], max: [1, 1]}}\n"
		"  areas: {}\n"
		"  obstacles: []\n"
		"  pois:\n"
		"    - {id: a, type: x, tier: L1}\n" // pose missing
		"  connectors: []\n";
	const std::string msg = loadError(writeTemp("missing_pose.yaml", yaml));
	EXPECT_NE(msg.find("pose"), std::string::npos) << msg;
	EXPECT_NE(msg.find("pois[0]"), std::string::npos) << msg;
}

TEST(FieldSpecErrors, MissingSectionAndTier){
	std::string msg = loadError(writeTemp("empty.yaml", "field_spec:\n  tiers: {}\n"));
	EXPECT_NE(msg.find("ground"), std::string::npos) << msg;
	msg = loadError(writeTemp("nofield.yaml", "other: 1\n"));
	EXPECT_NE(msg.find("field_spec"), std::string::npos) << msg;
	msg = loadError(kSrc + "/test/fixtures/does_not_exist.yaml");
	EXPECT_NE(msg.find("cannot open"), std::string::npos) << msg;
}

TEST(FieldSpecErrors, BadValuesNameTheKey){
	const std::string head =
		"field_spec:\n"
		"  tiers:\n"
		"    ground: {z: 0.0, region: {type: rect, min: [0, 0], max: [1, 1]}}\n"
		"    L1: {z: 0.6, region: {type: rect, min: [0, 0], max: [1, 1]}}\n"
		"    L2: {z: 0.9, region: {type: rect, min: [0, 0], max: [1, 1]}}\n"
		"  areas: {}\n"
		"  obstacles: []\n"
		"  connectors: []\n";
	std::string msg = loadError(writeTemp("badtier.yaml", head + "  pois:\n    - {id: a, type: x, tier: L9, pose: [0, 0, 0]}\n"));
	EXPECT_NE(msg.find("pois[0].tier"), std::string::npos) << msg;
	msg = loadError(writeTemp("badpose.yaml", head + "  pois:\n    - {id: a, type: x, tier: L1, pose: [0, 0]}\n"));
	EXPECT_NE(msg.find("pois[0].pose"), std::string::npos) << msg;
	msg = loadError(writeTemp("dup.yaml",
		head + "  pois:\n    - {id: a, type: x, tier: L1, pose: [0, 0, 0]}\n    - {id: a, type: x, tier: L1, pose: [0, 0, 0]}\n"));
	EXPECT_NE(msg.find("duplicate"), std::string::npos) << msg;
	msg = loadError(writeTemp("badshape.yaml", "field_spec:\n  tiers:\n    ground: {z: 0, region: {type: hexagon}}\n"));
	EXPECT_NE(msg.find("tiers.ground.region.type"), std::string::npos) << msg;
}

TEST(FieldSpecSha1, KnownVectors){
	EXPECT_EQ(sha1Hex(""), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
	EXPECT_EQ(sha1Hex("abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
	EXPECT_EQ(sha1Hex("The quick brown fox jumps over the lazy dog"), "2fd4e1c67a2d28fced849ee1bb76e7391b93eb12");
	EXPECT_EQ(sha1Hex(std::string(1000, 'a')), "291e9a6c66994949b57ba5e650361e98fc36b1ba");
}

TEST(FieldSpecSha1, StableAndTeamIndependent){
	const FieldSpec a = FieldSpec::load(kFixture, Team::Blue);
	const FieldSpec b = FieldSpec::load(kFixture, Team::Blue);
	const FieldSpec r = FieldSpec::load(kFixture, Team::Red);
	EXPECT_EQ(a.sha1().size(), 40u);
	EXPECT_EQ(a.sha1(), b.sha1());
	EXPECT_EQ(a.sha1(), r.sha1());
	EXPECT_NE(a.sha1(), sha1Hex("different"));
}

TEST(FieldSpecReal, Field2027LoadsForBothTeams){
	const FieldSpec blue = FieldSpec::load(kField, Team::Blue);
	const FieldSpec red = FieldSpec::load(kField, Team::Red);
	EXPECT_EQ(blue.sha1(), red.sha1());
	EXPECT_EQ(blue.allPois().size(), red.allPois().size());
	// Transfer Area: Blue x in [3,4], Red x in [-4,-3].
	EXPECT_TRUE(pointInShape({3.5, -1.3}, blue.tier(Tier::L1).region));
	EXPECT_TRUE(pointInShape({-3.5, -1.3}, red.tier(Tier::L1).region));
	EXPECT_FALSE(pointInShape({-3.5, -1.3}, blue.tier(Tier::L1).region));
	EXPECT_NEAR(red.poi("transfer").pose.x, -3.5, 1e-12);
	EXPECT_NEAR(red.poi("L1_own_S").pose.x, -2.72, 1e-12);
	EXPECT_NEAR(red.poi("L1_opp_S").pose.x, 2.72, 1e-12);
	EXPECT_FALSE(blue.poi("L1_opp_S").accessible);
	// Ramp waypoints are mirrored.
	for(const auto& c : red.connectors())
		if(c.id == "ramp_up"){
			EXPECT_NEAR(c.waypoints[0].x, -4.75, 1e-12);
		}
	EXPECT_FALSE(blue.unverifiedItems().empty());
	EXPECT_DOUBLE_EQ(blue.constant("spot_size"), 0.5);
}
