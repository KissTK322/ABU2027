// BR web app config loader
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

// yaml-cpp
#include <yaml-cpp/yaml.h>

// our headers
#include "br_web/web_config.hpp"

std::string web_expandHome(const std::string &path){
	if(path.size() >= 1 && path[0] == '~' && (path.size() == 1 || path[1] == '/')){
		const char *home = std::getenv("HOME");
		return std::string(home ? home : "") + path.substr(1);
	}
	return path;
}

static std::vector<std::string> web_readList(const YAML::Node &node){
	std::vector<std::string> out;
	if(node && node.IsSequence()){
		for(const auto &item : node){
			out.push_back(item.as<std::string>());
		}
	}
	return out;
}

tWebConfig web_loadConfig(const std::string &path){
	YAML::Node root;
	try{
		root = YAML::LoadFile(path);
	}catch(const std::exception &e){
		throw std::runtime_error("Could not read config " + path + ": " + e.what());
	}
	tWebConfig cfg;
	try{
		cfg.sPin = root["pin"].as<std::string>(cfg.sPin);
		cfg.i32HttpPort = root["http_port"].as<int>(cfg.i32HttpPort);
		cfg.sBind = root["bind"].as<std::string>(cfg.sBind);
		cfg.sLogDir = web_expandHome(root["log_dir"].as<std::string>("~/.ros/br_web"));
		cfg.sBagsDir = web_expandHome(root["bags_dir"].as<std::string>("~/bags"));
		cfg.sWebDir = web_expandHome(root["web_dir"].as<std::string>(""));
		cfg.i32Nice = root["nice"].as<int>(cfg.i32Nice);
		cfg.bMatchMode = root["match_mode"].as<bool>(cfg.bMatchMode);
		cfg.sTeam = root["team"].as<std::string>(cfg.sTeam);
		cfg.sMaxTier = root["max_tier"].as<std::string>(cfg.sMaxTier);
		if(cfg.sMaxTier != "L1" && cfg.sMaxTier != "L2"){
			throw std::runtime_error("max_tier must be L1 or L2, got " + cfg.sMaxTier);
		}
		cfg.sSimEnv = root["sim_env"].as<std::string>(cfg.sSimEnv);
		cfg.sSimFieldPos = root["sim_field_pos"].as<std::string>(cfg.sSimFieldPos);
		if(root["sim_field_positions"]){
			cfg.vSimFieldPos = web_readList(root["sim_field_positions"]);
		}
		cfg.sSimMapsDir = web_expandHome(root["sim_maps_dir"].as<std::string>(cfg.sSimMapsDir));
		cfg.sSimMapField = root["sim_map_field"].as<std::string>(cfg.sSimMapField);
		cfg.sSimMapHall = root["sim_map_hall"].as<std::string>(cfg.sSimMapHall);
		cfg.sSimMapHallNoceil = root["sim_map_hall_noceil"].as<std::string>(cfg.sSimMapHallNoceil);
		if(cfg.sSimEnv != "field" && cfg.sSimEnv != "diamond_hall" && cfg.sSimEnv != "diamond_hall_noceil"){
			throw std::runtime_error("sim_env must be field, diamond_hall or diamond_hall_noceil, got " + cfg.sSimEnv);
		}
		if(std::find(cfg.vSimFieldPos.begin(), cfg.vSimFieldPos.end(), cfg.sSimFieldPos) == cfg.vSimFieldPos.end()){
			throw std::runtime_error("sim_field_pos " + cfg.sSimFieldPos + " is not in sim_field_positions");
		}
		cfg.f64RequiresDelay = root["requires_delay"].as<double>(cfg.f64RequiresDelay);
		cfg.f64TermAfter = root["term_after"].as<double>(cfg.f64TermAfter);
		cfg.f64KillAfter = root["kill_after"].as<double>(cfg.f64KillAfter);
		cfg.i32StatusPeriodMs = root["status_period_ms"].as<int>(cfg.i32StatusPeriodMs);
		cfg.i32MaxWsClients = root["max_ws_clients"].as<int>(cfg.i32MaxWsClients);
		cfg.i32VideoPort = root["video_port"].as<int>(cfg.i32VideoPort);
		cfg.sSimDir = web_expandHome(root["sim_dir"].as<std::string>("~/.ros/br_web/sim"));
		cfg.i32SimThreads = root["sim_threads"].as<int>(cfg.i32SimThreads);
		cfg.sSimBin = web_expandHome(root["sim_bin"].as<std::string>(""));
		cfg.sSimScenarioDir = web_expandHome(root["sim_scenarios"].as<std::string>(""));
		const YAML::Node drive = root["drive"];
		if(drive && drive.IsMap()){
			cfg.f64DriveMaxV = drive["max_v"].as<double>(cfg.f64DriveMaxV);
			cfg.f64DriveMaxW = drive["max_w"].as<double>(cfg.f64DriveMaxW);
			cfg.i32DeadmanMs = drive["deadman_ms"].as<int>(cfg.i32DeadmanMs);
		}
		cfg.sReplayBin = web_expandHome(root["replay_bin"].as<std::string>(""));
		cfg.f64BaseLinkHeight = root["base_link_height"].as<double>(cfg.f64BaseLinkHeight);
		cfg.sZone = root["zone"].as<std::string>(cfg.sZone);
		cfg.sCoreConfigDir = web_expandHome(root["core_config_dir"].as<std::string>(""));
		cfg.vRateTopics = web_readList(root["topics"]);

		// top level strings can be used as {name} in profile commands
		for(const auto &kv : root){
			if(kv.second.IsScalar()){
				cfg.mSubst[kv.first.as<std::string>()] = web_expandHome(kv.second.as<std::string>());
			}
		}

		const YAML::Node profiles = root["profiles"];
		if(profiles && profiles.IsMap()){
			for(const auto &kv : profiles){
				tWebProfile p;
				p.sName = kv.first.as<std::string>();
				const YAML::Node &spec = kv.second;
				p.sTitle = spec["title"].as<std::string>(p.sName);
				p.sDescription = spec["description"].as<std::string>("");
				p.sCommand = spec["command"].as<std::string>("");
				p.vRequires = web_readList(spec["requires"]);
				p.vConflicts = web_readList(spec["conflicts"]);
				p.bAutostart = spec["autostart"].as<bool>(false);
				p.bHidden = spec["hidden"].as<bool>(false);
				p.bRequiredForReady = spec["required_for_ready"].as<bool>(false);
				p.bSim = spec["sim"].as<bool>(false);
				p.bSimEnv = spec["sim_env"].as<bool>(false);
				p.bNeedsMap = spec["needs_map"].as<bool>(false);
				p.sMapPrefix = spec["map_prefix"].as<std::string>("");
				if(p.sCommand.empty()){
					throw std::runtime_error("profile " + p.sName + " has no command");
				}
				cfg.vProfiles.push_back(p);
			}
		}
	}catch(const YAML::Exception &e){
		throw std::runtime_error(std::string("Bad config ") + path + ": " + e.what());
	}
	return cfg;
}
