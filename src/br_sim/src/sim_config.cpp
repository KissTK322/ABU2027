// BR sim scenario loader
// Robot Club KMITL (RB27) BR team
#include "sim_config.hpp"

#include <sys/stat.h>

#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace brsim {

namespace {

bool fileExists(const std::string& p){
	struct stat st;
	return ::stat(p.c_str(), &st) == 0;
}

template <typename T>
void rd(const YAML::Node& n, const char* key, T& out, const std::string& path){
	const YAML::Node v = n[key];
	if(!v) return;
	try{
		out = v.as<T>();
	}catch(const std::exception& e){
		throw std::runtime_error("scenario yaml: bad value at '" + path + "." + key + "': " + e.what());
	}
}

br::Action parseScriptAction(const YAML::Node& e, const std::string& path){
	br::Action a;
	try{
		a.type = br::parseActionType(e["type"].as<std::string>());
		if(e["poi"]) a.poi = e["poi"].as<std::string>();
		if(e["e"]) a.n_earth = static_cast<uint8_t>(e["e"].as<int>());
		if(e["s"]) a.n_sky = static_cast<uint8_t>(e["s"].as<int>());
		if(e["wait_s"]) a.wait_s = e["wait_s"].as<double>();
	}catch(const std::exception& ex){
		throw std::runtime_error("scenario yaml: bad script entry at '" + path + "': " + ex.what());
	}
	return a;
}
} // namespace

Scenario loadScenario(const std::string& path){
	YAML::Node root;
	try{
		root = YAML::LoadFile(path);
	}catch(const std::exception& e){
		throw std::runtime_error("cannot read scenario '" + path + "': " + e.what());
	}
	const YAML::Node n = root["scenario"];
	if(!n) throw std::runtime_error("scenario yaml '" + path + "': missing top key 'scenario'");
	Scenario s;
	rd(n, "name", s.name, "scenario");
	if(n["team"]) s.team = br::parseTeam(n["team"].as<std::string>());
	rd(n, "duration_s", s.duration_s, "scenario");
	rd(n, "start_zone", s.start_zone, "scenario");
	if(const YAML::Node t = n["tr"]){
		rd(t, "mode", s.tr.mode, "scenario.tr");
		rd(t, "capacity", s.tr.capacity, "scenario.tr");
		rd(t, "transfer_cap", s.tr.transfer_cap, "scenario.tr");
		rd(t, "reaction_s", s.tr.reaction_s, "scenario.tr");
		rd(t, "jitter_s", s.tr.jitter_s, "scenario.tr");
		rd(t, "first_delivery_s", s.tr.first_delivery_s, "scenario.tr");
		rd(t, "earth_trip_s", s.tr.earth_trip_s, "scenario.tr");
		rd(t, "sky_trip_s", s.tr.sky_trip_s, "scenario.tr");
		if(t["deliveries"]){
			for(const auto& d : t["deliveries"]){
				TrDelivery x;
				rd(d, "t", x.t, "scenario.tr.deliveries");
				rd(d, "e", x.earth, "scenario.tr.deliveries");
				rd(d, "s", x.sky, "scenario.tr.deliveries");
				s.tr.deliveries.push_back(x);
			}
		}
	}
	if(s.tr.mode != "follow_br" && s.tr.mode != "script")
		throw std::runtime_error("scenario yaml: scenario.tr.mode must be follow_br or script, got '" + s.tr.mode + "'");
	if(const YAML::Node o = n["opponent"]){
		rd(o, "enabled", s.opp.enabled, "scenario.opponent");
		rd(o, "start_s", s.opp.start_s, "scenario.opponent");
		rd(o, "build_rate", s.opp.build_rate, "scenario.opponent");
		rd(o, "sky_take_rate", s.opp.sky_take_rate, "scenario.opponent");
		rd(o, "flip_rate", s.opp.flip_rate, "scenario.opponent");
		rd(o, "l2_weight", s.opp.l2_weight, "scenario.opponent");
	}
	if(const YAML::Node z = n["noise"]){
		rd(z, "scale", s.noise.scale, "scenario.noise");
		rd(z, "failures", s.noise.failures, "scenario.noise");
		rd(z, "sigma_travel", s.noise.sigma_travel, "scenario.noise");
		rd(z, "sigma_pick", s.noise.sigma_pick, "scenario.noise");
		rd(z, "sigma_place", s.noise.sigma_place, "scenario.noise");
		rd(z, "sigma_climb", s.noise.sigma_climb, "scenario.noise");
		rd(z, "sigma_mustika", s.noise.sigma_mustika, "scenario.noise");
		rd(z, "sigma_tr", s.noise.sigma_tr, "scenario.noise");
		rd(z, "retry_penalty_s", s.noise.retry_penalty_s, "scenario.noise");
		rd(z, "p_fail_mustika", s.noise.p_fail_mustika, "scenario.noise");
		rd(z, "pick_timeout_s", s.noise.pick_timeout_s, "scenario.noise");
	}
	rd(n, "max_tier", s.max_tier, "scenario");
	if(!s.max_tier.empty()) br::parseMaxTier(s.max_tier); // throws on a bad value
	if(const YAML::Node r = n["rules"]){
		rd(r, "a1_mandate_allows_opponent_earth", s.rules.a1_mandate_allows_opponent_earth, "scenario.rules");
		rd(r, "a2_stack_on_opponent_earth", s.rules.a2_stack_on_opponent_earth, "scenario.rules");
		rd(r, "a3_earth_on_l2_from_l1", s.rules.a3_earth_on_l2_from_l1, "scenario.rules");
		rd(r, "mandate_requires_own_sky", s.rules.mandate_requires_own_sky, "scenario.rules");
	}
	if(n["br_script"]){
		int i = 0;
		for(const auto& e : n["br_script"])
			s.br_script.push_back(parseScriptAction(e, "scenario.br_script[" + std::to_string(i++) + "]"));
	}
	return s;
}

br::ActionTimings deriveTimings(const br::TimeModel& tm, const br::ActionTimings& base){
	br::ActionTimings t = base; // mustika_fetch_s, park_s, max_pick_wait_s stay from planner.yaml
	t.v_ground = tm.v_max_ground;
	t.v_L1 = tm.v_max_L1;
	t.v_L2 = tm.v_max_L2;
	t.pick1_s = tm.pick_one_s;
	t.pick2_s = tm.pick_two_s;
	t.place_e0_s = tm.place_earth_layer0_s;
	t.place_e1_s = tm.place_earth_layer1_s;
	t.place_s_s = tm.place_sky_s;
	t.place_l2_extra_s = tm.l2_extra_s;
	t.climb_up_s = tm.climb_up_s;
	t.climb_down_s = tm.climb_down_s;
	t.mustika_handover_s = tm.mustika_handover_s;
	t.mustika_enshrine_s = tm.enshrine_s;
	t.tr_first_delivery_s = tm.tr_first_delivery_s;
	t.tr_earth_trip_s = tm.tr_earth_trip_s;
	t.tr_sky_trip_s = tm.tr_sky_trip_s;
	t.p_fail_pick = tm.p_fail_pick;
	t.p_fail_place_e = tm.p_fail_place_earth;
	t.p_fail_place_s = tm.p_fail_place_sky;
	t.p_fail_climb = tm.p_fail_climb;
	return t;
}

SimResources::SimResources(ResourceSpec s)
	: rs(std::move(s)),
	spec(br::FieldSpec::load(rs.field_path, rs.scenario.team)),
	gp(br::GridParams::load(rs.grid_path)){
	if(!rs.scenario.max_tier.empty()) rs.planner.max_tier = br::parseMaxTier(rs.scenario.max_tier);
	rs.scenario.rules.max_tier = rs.planner.max_tier; // planner params are the one source
	const TrCfg& tr = rs.scenario.tr;
	if(tr.first_delivery_s >= 0) rs.tm.tr_first_delivery_s = tr.first_delivery_s;
	if(tr.earth_trip_s >= 0) rs.tm.tr_earth_trip_s = tr.earth_trip_s;
	if(tr.sky_trip_s >= 0) rs.tm.tr_sky_trip_s = tr.sky_trip_s;
	timings = brsim::deriveTimings(rs.tm, rs.planner.timing); // qualified: br_core now has br::deriveTimings too
	rs.planner.timing = timings;
	br::RouterOptions ro;
	if(rs.use_stairs) ro.disabled_connectors = {"ramp_up"};
	router = std::make_unique<br::MultiTierRouter>(br::MultiTierRouter::make(spec, gp, rs.tm, br::PathParams{}, ro));
	pois = br::poiRefsFromField(spec);
	model = std::make_unique<br::ActionModel>(timings, router->table(), pois, rs.scenario.rules);
	if(rs.planner.script.empty()) rs.planner.script = rs.scenario.br_script;
}

std::string defaultConfigPath(const std::string& file){
	for(const char* dir : {BR_CORE_SHARE_CONFIG, BR_CORE_SRC_CONFIG}){
		const std::string p = std::string(dir) + "/" + file;
		if(fileExists(p)) return p;
	}
	return "";
}

std::string resolveScenarioPath(const std::string& arg){
	if(fileExists(arg)) return arg;
	const std::string p = std::string(BR_SIM_SOURCE_DIR) + "/" + arg;
	if(fileExists(p)) return p;
	const std::string q = std::string(BR_SIM_SOURCE_DIR) + "/scenarios/" + arg;
	if(fileExists(q)) return q;
	return arg;
}
} // namespace brsim
