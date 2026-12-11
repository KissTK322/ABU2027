// BR web app tests: field JSON equals the br_core grids
// Robot Club KMITL (RB27) BR team

#include <string>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_field.hpp"

using json = nlohmann::json;

static void web_checkTeam(const std::string &team){
	WebField field(BR_CORE_CONFIG_DIR, team);
	const json j = json::parse(field.web_json());
	ASSERT_EQ(j["tiers"].size(), 3u);

	const br::FieldSpec spec = br::FieldSpec::load(std::string(BR_CORE_CONFIG_DIR) + "/field_2027.yaml", br::parseTeam(team));
	const br::GridParams gp = br::GridParams::load(std::string(BR_CORE_CONFIG_DIR) + "/grid_params.yaml");
	for(int t = 0; t < 3; t++){
		const json &tj = j["tiers"][static_cast<size_t>(t)];
		const br::Grid g = br::Grid::build(spec, gp, static_cast<br::Tier>(t));
		EXPECT_EQ(tj["tier"].get<int>(), t);
		EXPECT_EQ(tj["nx"].get<int>(), g.nx());
		EXPECT_EQ(tj["ny"].get<int>(), g.ny());
		EXPECT_DOUBLE_EQ(tj["z"].get<double>(), g.z());
		EXPECT_DOUBLE_EQ(tj["ox"].get<double>(), g.origin().x);
		EXPECT_DOUBLE_EQ(tj["oy"].get<double>(), g.origin().y);
		EXPECT_DOUBLE_EQ(tj["res"].get<double>(), g.resolution());
		const std::string cells = tj["cells"].get<std::string>();
		ASSERT_EQ(cells.size(), static_cast<size_t>(tj["nx"].get<int>() * tj["ny"].get<int>()));
		for(char c : cells){
			EXPECT_NE(std::string("x#TSRCP.").find(c), std::string::npos) << "bad cell char " << c;
		}
		// row-major, row 0 = lowest y, same as the grid
		for(int jj = 0; jj < g.ny(); jj++){
			for(int i = 0; i < g.nx(); i++){
				ASSERT_EQ(cells[static_cast<size_t>(jj * g.nx() + i)], g.at(i, jj));
			}
		}
	}
	EXPECT_GT(j["spots"].size(), 0u);
	EXPECT_GT(j["pois"].size(), 0u);
	double x, y, yaw;
	EXPECT_TRUE(field.web_poiPose("start_B", x, y, yaw));
	EXPECT_FALSE(field.web_poiPose("nope", x, y, yaw));
}

TEST(WebField, BlueGridsMatchBrCore){
	web_checkTeam("blue");
}

TEST(WebField, RedGridsMatchBrCore){
	web_checkTeam("red");
}
