// Diamond Hall generator tests: counts, field position presets, errors
// Robot Club KMITL (RB27) BR team

#include <unistd.h>
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <string>

// our headers
#include "br_gz/br_gz_hall.hpp"

static const std::string sYaml = std::string(BR_GZ_SOURCE_DIR) + "/config/hall_diamond.yaml";
static const std::string sYamlNoceil = std::string(BR_GZ_SOURCE_DIR) + "/config/hall_diamond_noceil.yaml";

static int count(const std::string &text, const std::string &what){
	int n = 0;
	for(size_t pos = text.find(what); pos != std::string::npos; pos = text.find(what, pos + 1)){
		n++;
	}
	return n;
}

TEST(Hall, CentreHasEverything){
	tHallStat st;
	const std::string model = br_gz_hallModel(sYaml, "centre", &st);
	EXPECT_EQ(st.i32People, 20);
	EXPECT_EQ(st.i32PeopleSkipped, 0);
	EXPECT_EQ(st.i32Tables, 2);
	EXPECT_EQ(st.i32Columns, 0);
	EXPECT_GT(st.i32TrussBars, 4);
	EXPECT_GT(st.i32Lights, 4);
	EXPECT_EQ(count(model, "name=\"person_"), 20);
	EXPECT_EQ(count(model, "name=\"barrier_"), 0);
	EXPECT_EQ(count(model, "name=\"stage\""), 1);
	// the hall is shifted opposite to the field position, the field stays at the origin
	EXPECT_NE(model.find("<pose>0 0 0 0 0 0</pose>"), std::string::npos);
}

TEST(Hall, ColumnsAndBarrierCanBeSwitchedOn){
	std::ifstream in(sYaml);
	std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	for(const char *key : {"columns:\n  enabled: false", "barrier:\n  enabled: false"}){
		const size_t at = text.find(key);
		ASSERT_NE(at, std::string::npos) << key;
		text.replace(at, std::string(key).size() - 5, std::string(key).substr(0, std::string(key).size() - 5) + "true");
	}
	const std::string tmp = "/tmp/br_gz_hall_test_" + std::to_string(::getpid()) + ".yaml";
	std::ofstream(tmp) << text;
	tHallStat st;
	const std::string model = br_gz_hallModel(tmp, "centre", &st);
	std::remove(tmp.c_str());
	EXPECT_GT(st.i32Columns, 10);
	EXPECT_EQ(count(model, "name=\"barrier_"), 4);
	// no column within 3 m of the field wall (field half 5.6 m)
	EXPECT_EQ(count(model, "name=\"column_0\""), 1);
}

TEST(Hall, NoCeilYamlHasNoTrussAndTheCeilingIsHigh){
	tHallStat st;
	const std::string model = br_gz_hallModel(sYamlNoceil, "centre", &st);
	EXPECT_EQ(st.i32TrussBars, 0);
	EXPECT_EQ(st.i32Lights, 0);
	EXPECT_EQ(st.i32People, 20);
	// ceiling box at z 25.1 (ceiling 25 m + 0.1), the 7 m one would be at 7.1
	EXPECT_NE(model.find("<pose>0 0 25.1 0 0 0</pose>"), std::string::npos);
	EXPECT_EQ(model.find("<pose>0 0 7.1 0 0 0</pose>"), std::string::npos);
}

TEST(Hall, PresetsMoveTheHallNotTheField){
	tHallStat st;
	const std::string model = br_gz_hallModel(sYaml, "near_stage", &st);
	EXPECT_DOUBLE_EQ(st.f64FieldX, -9.4);
	EXPECT_NE(model.find("<pose>9.4 0 0 0 0 0</pose>"), std::string::npos);
	for(const char *name : {"centre", "near_stage", "near_wall", "corner"}){
		tHallStat s;
		br_gz_hallModel(sYaml, name, &s);
		// nobody on the stage or outside the hall, all 20 are placed or counted as left out
		EXPECT_EQ(s.i32People + s.i32PeopleSkipped, 20) << name;
		EXPECT_GE(s.i32People, 10) << name;
	}
}

TEST(Hall, UnknownFieldPosAndMissingFileThrow){
	EXPECT_THROW(br_gz_hallModel(sYaml, "moon"), std::runtime_error);
	EXPECT_THROW(br_gz_hallModel("/no/such/hall.yaml", "centre"), std::runtime_error);
}

TEST(Hall, WorldKeepsTheFieldWorld){
	const std::string field = "<sdf><world name=\"abu_2027\"><model name=\"x\"/></world></sdf>\n";
	const std::string world = br_gz_hallWorld(field, br_gz_hallModel(sYaml, "corner"));
	const std::string head = field.substr(0, field.find("</world>"));
	EXPECT_EQ(world.compare(0, head.size(), head), 0);
	EXPECT_EQ(count(world, "</world>"), 1);
	EXPECT_LT(world.find("diamond_hall"), world.find("</world>"));
	EXPECT_THROW(br_gz_hallWorld("<sdf></sdf>", "m"), std::runtime_error);
}

int main(int argc, char** argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
