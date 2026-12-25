// BR web app JSON API (config, status, profiles, stop, preflight)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <vector>

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_api.hpp"
#include "br_web/web_files.hpp"
#include "br_web/web_replay.hpp"
#include "br_web/web_sim.hpp"

using json = nlohmann::json;

std::string web_queryParam(const std::string &query, const std::string &key){
	size_t pos = 0;
	while(pos <= query.size()){
		size_t amp = query.find('&', pos);
		std::string item = query.substr(pos, amp == std::string::npos ? std::string::npos : amp - pos);
		size_t eq = item.find('=');
		std::string k = item.substr(0, eq);
		if(k == key){
			bool ok = false;
			std::string v = (eq == std::string::npos) ? "" : web_urlDecode(item.substr(eq + 1), ok);
			return ok ? v : "";
		}
		if(amp == std::string::npos){
			break;
		}
		pos = amp + 1;
	}
	return "";
}

WebApi::WebApi(const tWebConfig &config, WebAuth &a, WebProfiles &p, WebHealth &h, tWebHooks hk)
	: cfg(config), auth(a), profiles(p), health(h), hooks(hk){
}

tWebResponse WebApi::reply(int status, const std::string &body) const{
	tWebResponse r;
	r.i32Status = status;
	r.sBody = body;
	return r;
}

tWebResponse WebApi::error(int status, const std::string &what) const{
	return reply(status, json{{"error", what}}.dump());
}

bool WebApi::web_estop() const{
	if(hooks.getEstop){
		return hooks.getEstop();
	}
	return bLocalEstop;
}

bool WebApi::web_authorize(const tWebRequest &req, std::string &why){
	std::string pin = req.sPinHeader;
	if(pin.empty()){
		pin = web_queryParam(req.sQuery, "pin");
	}
	return auth.web_check(req.sIp, pin, why);
}

// Gazebo environment of the next start: env, field position and the map of that pair
static json web_simEnvJson(const tWebConfig &cfg, const WebProfiles &profiles){
	const std::string map = profiles.web_simMapPath();
	json maps = json::array();
	for(const auto &p : cfg.vProfiles){
		if(p.bNeedsMap){
			const std::string own = profiles.web_simMapPath(p.sMapPrefix);
			maps.push_back({{"title", p.sTitle}, {"map", own}, {"exists", std::filesystem::exists(own)}});
		}
	}
	return {
		{"env", profiles.web_simEnv()},
		{"field_pos", profiles.web_simFieldPos()},
		{"envs", json::array({"field", "diamond_hall", "diamond_hall_noceil"})},
		{"field_positions", cfg.vSimFieldPos},
		{"map", map},
		{"map_exists", std::filesystem::exists(map)},
		{"maps", maps}
	};
}

std::string WebApi::configJson() const{
	json j;
	j["http_port"] = cfg.i32HttpPort;
	j["match_mode"] = cfg.bMatchMode;
	j["team"] = cfg.sTeam;
	j["max_tier"] = profiles.web_maxTier();
	j["video_port"] = cfg.i32VideoPort;
	j["sim_env"] = web_simEnvJson(cfg, profiles);
	j["status_period_ms"] = cfg.i32StatusPeriodMs;
	j["drive"] = {{"max_v", cfg.f64DriveMaxV}, {"max_w", cfg.f64DriveMaxW}};
	j["profiles"] = json::array();
	for(const auto &p : profiles.web_list()){
		j["profiles"].push_back({
			{"name", p.sName},
			{"title", p.sTitle},
			{"description", p.sDescription},
			{"hidden", p.bHidden},
			{"requires", p.vRequires},
			{"conflicts", p.vConflicts},
			{"sim", p.bSim},
			{"sim_env", p.bSimEnv},
			{"needs_map", p.bNeedsMap}
		});
	}
	return j.dump();
}

std::string WebApi::web_statusJson(bool topics){
	const tWebHealth h = health.web_snapshot();
	json j;
	j["time"] = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
	j["cpu_percent"] = h.f64CpuPercent;
	j["temp_c"] = h.f64TempC < 0.0 ? json(nullptr) : json(h.f64TempC);
	j["mem_percent"] = h.f64MemPercent;
	j["load"] = {h.f64Load[0], h.f64Load[1], h.f64Load[2]};
	j["web_cpu_percent"] = h.f64WebCpuPercent;
	j["estop"] = web_estop();
	j["profiles"] = json::object();
	for(const auto &p : profiles.web_list()){
		const tWebProfileInfo info = profiles.web_info(p.sName);
		json one = {{"state", info.sState}};
		one["pid"] = info.i64Pid > 0 ? json(info.i64Pid) : json(nullptr);
		one["since"] = info.f64Since;
		one["exit_code"] = info.i32ExitCode >= 0 ? json(info.i32ExitCode) : json(nullptr);
		j["profiles"][p.sName] = one;
	}
	if(topics){
		j["topics"] = hooks.topicRates ? json::parse(hooks.topicRates(), nullptr, false) : json::object();
	}
	return j.dump();
}

std::string WebApi::preflightJson(){
	json out = json::array();
	auto add = [&out](const std::string &id, const std::string &title, const std::string &state,
			const std::string &detail, const std::string &hint){
		out.push_back({{"id", id}, {"title", title}, {"state", state}, {"detail", detail}, {"hint", hint}});
	};
	const bool stop = web_estop();
	add("estop", "Web STOP released", stop ? "bad" : "ok", stop ? "STOP is on" : "released", stop ? "Press RELEASE in the top bar" : "");

	for(const auto &p : profiles.web_list()){
		if(!p.bRequiredForReady){
			continue;
		}
		const tWebProfileInfo info = profiles.web_info(p.sName);
		const bool up = info.sState == "running";
		add("profile_" + p.sName, p.sTitle + " running", up ? "ok" : "bad", info.sState,
			up ? "" : "Launch page: start " + p.sTitle);
	}

	if(hooks.getRosState){
		const tWebRosState ros = hooks.getRosState();
		if(ros.f64TfAge < 0.0){
			add("tf", "TF map to base_link", "bad", "no transform", "Start the Robot profile and localization");
		}else{
			add("tf", "TF map to base_link", ros.bTfFresh ? "ok" : "bad", std::to_string(static_cast<int>(ros.f64TfAge * 1000.0)) + " ms old",
				ros.bTfFresh ? "" : "TF is stale, check localization");
			if(field){
				add("tier", "Tier from z", ros.bTierOk ? "ok" : "bad", "z " + std::to_string(ros.f64Z).substr(0, 5) + " m",
					ros.bTierOk ? "" : "z does not match a tier plus base_link_height");
			}
		}
		const bool worldUp = ros.bHaveWorld && ros.f64WorldAge < 3.0;
		add("world", "/br/world alive", worldUp ? "ok" : "bad", ros.bHaveWorld ? std::to_string(static_cast<int>(ros.f64WorldAge * 10.0) / 10.0).substr(0, 4) + " s old" : "none yet",
			worldUp ? "" : "Start the Robot profile (br_autonomy_node)");
		double zx = 0.0, zy = 0.0, zyaw = 0.0;
		if(field && ros.f64TfAge >= 0.0 && ros.f64MatchTime <= 0.0 && field->web_poiPose(cfg.sZone, zx, zy, zyaw)){
			const double dist = std::hypot(ros.f64X - zx, ros.f64Y - zy);
			double dyaw = std::fmod(ros.f64Yaw - zyaw, 2.0 * M_PI);
			if(dyaw > M_PI){
				dyaw -= 2.0 * M_PI;
			}else if(dyaw < -M_PI){
				dyaw += 2.0 * M_PI;
			}
			const bool inZone = dist < 0.05 && std::fabs(dyaw) < 5.0 * M_PI / 180.0;
			add("zone", "At start zone " + cfg.sZone, inZone ? "ok" : "warn",
				std::to_string(static_cast<int>(dist * 100.0 + 0.5)) + " cm, " + std::to_string(static_cast<int>(std::fabs(dyaw) * 180.0 / M_PI + 0.5)) + " deg off",
				inZone ? "" : "Place the robot in the start zone");
		}
	}
	if(profiles.web_known("localization")){
		const bool up = profiles.web_isRunning("localization");
		add("localization", "Localization running", up ? "ok" : "warn", up ? "running" : "not running",
			up ? "" : "Launch page: start Localization");
	}

	const tWebHealth h = health.web_snapshot();
	if(h.f64TempC < 0.0){
		add("temp", "Temperature", "warn", "no sensor", "");
	}else{
		const std::string state = h.f64TempC >= 80.0 ? "bad" : (h.f64TempC >= 70.0 ? "warn" : "ok");
		add("temp", "Temperature", state, std::to_string(static_cast<int>(h.f64TempC + 0.5)) + " C",
			state == "ok" ? "" : "Check the fan and the airflow");
	}
	const std::string cpuState = h.f64CpuPercent >= 95.0 ? "bad" : (h.f64CpuPercent >= 85.0 ? "warn" : "ok");
	add("cpu", "CPU load", cpuState, std::to_string(static_cast<int>(h.f64CpuPercent + 0.5)) + " %",
		cpuState == "ok" ? "" : "Stop modes you do not need on the Launch page");
	return out.dump();
}

tWebResponse WebApi::web_handle(const tWebRequest &req){
	// parts after /api/
	std::vector<std::string> parts;
	{
		size_t pos = 5;		// "/api/"
		while(pos < req.sPath.size()){
			size_t slash = req.sPath.find('/', pos);
			std::string seg = req.sPath.substr(pos, slash == std::string::npos ? std::string::npos : slash - pos);
			if(!seg.empty()){
				parts.push_back(seg);
			}
			if(slash == std::string::npos){
				break;
			}
			pos = slash + 1;
		}
	}
	if(parts.size() == 1 && parts[0] == "ping"){
		return reply(200, "{\"ok\":true}");
	}
	std::string why;
	if(!web_authorize(req, why)){
		return error(401, why);
	}
	const bool get = req.sMethod == "GET";
	const bool post = req.sMethod == "POST";

	if(parts.size() >= 2 && parts[0] == "sim"){
		if(sim == nullptr){
			return error(503, "simulation is not available");
		}
		return sim->web_handle(req, parts);
	}
	if(parts.size() >= 2 && parts[0] == "replay"){
		if(replay == nullptr){
			return error(503, "replay is not available");
		}
		return replay->web_handle(req, parts);
	}
	if(get && parts.size() == 1 && parts[0] == "world"){
		const std::string text = hooks.worldJson ? hooks.worldJson() : "";
		if(text.empty()){
			return error(404, "no world yet");
		}
		return reply(200, text);
	}
	if(get && parts.size() == 1 && parts[0] == "field"){
		if(!field){
			return error(503, "field data is not available");
		}
		return reply(200, field->web_json());
	}
	if(post && parts.size() == 2 && parts[0] == "match" && (parts[1] == "start" || parts[1] == "freeze")){
		json body = json::parse(req.sBody.empty() ? "{}" : req.sBody, nullptr, false);
		if(body.is_discarded() || !body.is_object()){
			return error(400, "bad json");
		}
		if(parts[1] == "freeze"){
			if(!body.contains("active") || !body["active"].is_boolean()){
				return error(400, "active must be true or false");
			}
			const bool active = body["active"].get<bool>();
			if(!active && web_estop()){
				return error(409, "web STOP is latched");
			}
			if(!hooks.matchFreeze){
				return error(503, "ROS is not available");
			}
			hooks.matchFreeze(active);
			return reply(200, json{{"ok", true}, {"freeze", active}}.dump());
		}
		const std::string team = body.value("team", cfg.sTeam);
		if(team != "blue" && team != "red"){
			return error(400, "team must be blue or red");
		}
		int zone = -1;
		if(body.contains("zone") && body["zone"].is_number_integer()){
			zone = body["zone"].get<int>();
		}else if(body.contains("zone") && body["zone"].is_string()){
			const std::string z = body["zone"].get<std::string>();
			zone = z == "start_A" ? 0 : (z == "start_B" ? 1 : (z == "L1_retry" ? 2 : -1));
		}
		if(zone < 0 || zone > 2){
			return error(400, "zone must be start_A, start_B or L1_retry");
		}
		const bool retry = body.value("is_retry", false);
		if(!hooks.matchStart){
			return error(503, "ROS is not available");
		}
		hooks.matchStart(team == "blue", zone, retry);
		return reply(200, json{{"ok", true}, {"team", team}, {"zone", zone}, {"is_retry", retry}}.dump());
	}
	if(post && parts.size() == 2 && parts[0] == "world" && parts[1] == "fact"){
		if(cfg.bMatchMode){
			return error(409, "match_mode is on, world facts are refused");
		}
		json body = json::parse(req.sBody.empty() ? "{}" : req.sBody, nullptr, false);
		if(body.is_discarded() || !body.is_object() || !body.contains("fact_yaml") || !body["fact_yaml"].is_string()){
			return error(400, "fact_yaml (string) is needed");
		}
		if(!hooks.setFact){
			return error(503, "ROS is not available");
		}
		std::string detail;
		const int status = hooks.setFact(body["fact_yaml"].get<std::string>(), detail);
		if(status != 200){
			return error(status, detail);
		}
		return reply(200, json{{"ok", true}, {"detail", detail}}.dump());
	}
	if(post && parts.size() == 2 && parts[0] == "config" && parts[1] == "max_tier"){
		// the tier the robot plays, used at the next start of the Fake, Robot and Gazebo modes
		json body = json::parse(req.sBody.empty() ? "{}" : req.sBody, nullptr, false);
		if(body.is_discarded() || !body.is_object() || !body.contains("max_tier") || !body["max_tier"].is_string()){
			return error(400, "max_tier (string L1 or L2) is needed");
		}
		if(!profiles.web_setMaxTier(body["max_tier"].get<std::string>())){
			return error(400, "max_tier must be L1 or L2");
		}
		return reply(200, json{{"ok", true}, {"max_tier", profiles.web_maxTier()}, {"applies_to", "next start"}}.dump());
	}
	if(post && parts.size() == 2 && parts[0] == "config" && parts[1] == "sim_env"){
		// Gazebo environment and field position, used at the next start of a Gazebo mode
		json body = json::parse(req.sBody.empty() ? "{}" : req.sBody, nullptr, false);
		if(body.is_discarded() || !body.is_object()){
			return error(400, "bad json");
		}
		const json &have = body;
		const std::string env = have.contains("env") && have["env"].is_string() ? have["env"].get<std::string>() : profiles.web_simEnv();
		const std::string pos = have.contains("field_pos") && have["field_pos"].is_string() ? have["field_pos"].get<std::string>() : profiles.web_simFieldPos();
		if(!profiles.web_setSimEnv(env, pos)){
			return error(400, "env must be field, diamond_hall or diamond_hall_noceil and field_pos one of the sim_field_positions of web.yaml");
		}
		json out = web_simEnvJson(cfg, profiles);
		out["ok"] = true;
		out["applies_to"] = "next start";
		return reply(200, out.dump());
	}
	if(get && parts.size() == 1 && parts[0] == "config"){
		return reply(200, configJson());
	}
	if(get && parts.size() == 1 && parts[0] == "status"){
		return reply(200, web_statusJson(web_queryParam(req.sQuery, "topics") == "1"));
	}
	if(get && parts.size() == 1 && parts[0] == "preflight"){
		return reply(200, preflightJson());
	}
	if(get && parts.size() == 3 && parts[0] == "profiles" && parts[2] == "log"){
		if(!profiles.web_known(parts[1])){
			return error(404, "no such profile");
		}
		int lines = 200;
		const std::string q = web_queryParam(req.sQuery, "lines");
		if(!q.empty()){
			lines = std::atoi(q.c_str());
		}
		lines = std::max(1, std::min(lines, 2000));
		return reply(200, json{{"log", profiles.web_tail(parts[1], lines)}}.dump());
	}
	if(post && parts.size() == 3 && parts[0] == "profiles" && (parts[2] == "start" || parts[2] == "stop")){
		if(!profiles.web_known(parts[1])){
			return error(404, "no such profile");
		}
		if(parts[2] == "stop"){
			profiles.web_stop(parts[1]);
			return reply(200, "{\"ok\":true}");
		}
		std::string err;
		if(!profiles.web_start(parts[1], err)){
			return error(409, err);
		}
		return reply(200, "{\"ok\":true}");
	}
	if(post && parts.size() == 1 && parts[0] == "stop_all"){
		profiles.web_stopAll();
		return reply(200, "{\"ok\":true}");
	}
	if(post && parts.size() == 1 && parts[0] == "estop"){
		bool active = true;
		if(!req.sBody.empty()){
			json body = json::parse(req.sBody, nullptr, false);
			if(body.is_discarded() || !body.is_object()){
				return error(400, "bad json");
			}
			if(body.contains("active")){
				if(!body["active"].is_boolean()){
					return error(400, "active must be true or false");
				}
				active = body["active"].get<bool>();
			}
		}
		if(hooks.setEstop){
			hooks.setEstop(active);
		}else{
			bLocalEstop = active;
		}
		return reply(200, json{{"ok", true}, {"estop", web_estop()}}.dump());
	}
	return error(404, "not found");
}

bool WebApi::web_drive(double vx, double vy, double wz, std::string &why){
	if(web_estop()){
		why = "web STOP is latched";
		return false;
	}
	if(!hooks.drive){
		why = "ROS is not available";
		return false;
	}
	return hooks.drive(vx, vy, wz, why);
}

void WebApi::web_driveStop(){
	if(hooks.driveStop){
		hooks.driveStop();
	}
}
