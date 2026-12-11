// BR web app field data (tier grids from br_core, sent once to the Match page)
// Robot Club KMITL (RB27) BR team

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_field.hpp"

using json = nlohmann::json;

static br::FieldSpec web_loadSpec(const std::string &dir, const std::string &team){
	return br::FieldSpec::load(dir + "/field_2027.yaml", br::parseTeam(team));
}

static br::Grid web_buildTier(const br::FieldSpec &spec, const br::GridParams &gp, br::Tier tier){
	return br::Grid::build(spec, gp, tier);
}

WebField::WebField(const std::string &configDir, const std::string &team)
	: spec(web_loadSpec(configDir, team)), params(br::GridParams::load(configDir + "/grid_params.yaml")),
	grids{
		web_buildTier(spec, params, br::Tier::Ground),
		web_buildTier(spec, params, br::Tier::L1),
		web_buildTier(spec, params, br::Tier::L2)
	}{
	json j;
	j["team"] = team;
	j["tiers"] = json::array();
	for(int t = 0; t < 3; t++){
		const br::Grid &g = grids[t];
		std::string cells;
		cells.reserve(static_cast<size_t>(g.nx() * g.ny()));
		for(const auto &row : g.rows()){
			cells += row;
		}
		j["tiers"].push_back({
			{"tier", t},
			{"name", br::toString(g.tier())},
			{"z", g.z()},
			{"res", g.resolution()},
			{"ox", g.origin().x},
			{"oy", g.origin().y},
			{"nx", g.nx()},
			{"ny", g.ny()},
			{"cells", cells}
		});
	}
	j["pois"] = json::array();
	j["spots"] = json::array();
	for(const auto &p : spec.allPois()){
		json one = {{"id", p.id}, {"type", p.type}, {"x", p.pose.x}, {"y", p.pose.y}, {"yaw", p.pose.yaw},
			{"tier", static_cast<int>(p.tier)}};
		j["pois"].push_back(one);
		if(p.type == "building_spot"){
			j["spots"].push_back({{"id", p.id}, {"x", p.pose.x}, {"y", p.pose.y}, {"tier", static_cast<int>(p.tier)},
				{"shared", p.shared}});
		}
	}
	j["spot_size"] = grids[0].spotSize();
	sJson = j.dump();
}

const std::string &WebField::web_json() const{
	return sJson;
}

double WebField::web_tierZ(int tier) const{
	return grids[tier < 0 ? 0 : (tier > 2 ? 2 : tier)].z();
}

const br::Grid &WebField::web_grid(int tier) const{
	return grids[tier < 0 ? 0 : (tier > 2 ? 2 : tier)];
}

bool WebField::web_poiPose(const std::string &id, double &x, double &y, double &yaw) const{
	const br::PoiSpec *p = spec.findPoi(id);
	if(!p){
		return false;
	}
	x = p->pose.x;
	y = p->pose.y;
	yaw = p->pose.yaw;
	return true;
}
