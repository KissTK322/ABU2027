// BR web app main: config, nice, ROS thread, profiles and the HTTP server
// Robot Club KMITL (RB27) BR team

#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>

#include <sys/resource.h>

// ROS2 RCLCPP
#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

// our headers
#include "br_web/web_api.hpp"
#include "br_web/web_auth.hpp"
#include "br_web/web_config.hpp"
#include "br_web/web_field.hpp"
#include "br_web/web_forkserver.hpp"
#include "br_web/web_health.hpp"
#include "br_web/web_profiles.hpp"
#include "br_web/web_replay.hpp"
#include "br_web/web_ros.hpp"
#include "br_web/web_server.hpp"
#include "br_web/web_sim.hpp"

int main(int argc, char **argv){
	// --config FILE, anything after --ros-args belongs to rclcpp
	std::string shareDir = ament_index_cpp::get_package_share_directory("br_web");
	std::string configPath = shareDir + "/config/web.yaml";
	for(int i = 1; i < argc; i++){
		if(std::strcmp(argv[i], "--ros-args") == 0){
			break;
		}
		if(std::strcmp(argv[i], "--config") == 0 && i + 1 < argc){
			configPath = argv[++i];
		}
	}

	tWebConfig cfg;
	try{
		cfg = web_loadConfig(configPath);
	}catch(const std::exception &e){
		std::cerr << e.what() << std::endl;
		return 1;
	}
	std::string webDir = cfg.sWebDir.empty() ? shareDir + "/web" : cfg.sWebDir;

	// the helper that starts the profiles is forked first, it keeps nice 0, no thread yet
	std::unique_ptr<WebForkServer> forkServer(WebForkServer::web_create());
	if(!forkServer){
		std::cerr << "Could not start the fork helper, profiles will inherit the nice value" << std::endl;
	}

	// the web app must never take CPU from the robot nodes
	if(setpriority(PRIO_PROCESS, 0, cfg.i32Nice) != 0){
		std::cerr << "Could not set nice " << cfg.i32Nice << std::endl;
	}

	// field grids of the Match page, built once with br_core
	std::string coreDir = cfg.sCoreConfigDir.empty() ? ament_index_cpp::get_package_share_directory("br_core") + "/config" : cfg.sCoreConfigDir;
	std::unique_ptr<WebField> field;
	try{
		field = std::make_unique<WebField>(coreDir, cfg.sTeam);
	}catch(const std::exception &e){
		std::cerr << "Could not build the field grids from " << coreDir << " : " << e.what() << std::endl;
		return 1;
	}

	rclcpp::init(argc, argv);
	auto brWeb = std::make_shared<BrWebNode>(cfg, field.get());

	WebAuth auth(cfg.sPin);
	WebProfiles profiles(cfg, nullptr, forkServer.get());
	WebHealth health;
	tWebHooks hooks;
	hooks.setEstop = [&brWeb](bool active){
		brWeb->web_setEstop(active);
	};
	hooks.getEstop = [&brWeb](){
		return brWeb->web_getEstop();
	};
	hooks.getRosState = [&brWeb](){
		return brWeb->web_rosState();
	};
	hooks.worldJson = [&brWeb](){
		return brWeb->web_worldJson();
	};
	hooks.topicRates = [&brWeb](){
		return brWeb->web_topicRatesJson();
	};
	hooks.matchStart = [&brWeb](bool blue, int zone, bool isRetry){
		brWeb->web_matchStart(blue, zone, isRetry);
	};
	hooks.matchFreeze = [&brWeb](bool active){
		brWeb->web_matchFreeze(active);
	};
	hooks.setFact = [&brWeb](const std::string &yaml, std::string &detail){
		return brWeb->web_setFact(yaml, detail);
	};
	hooks.drive = [&brWeb](double vx, double vy, double wz, std::string &why){
		return brWeb->web_drive(vx, vy, wz, why);
	};
	hooks.driveStop = [&brWeb](){
		brWeb->web_driveStop();
	};
	WebApi api(cfg, auth, profiles, health, hooks);
	WebSim sim(cfg);
	api.web_setSim(&sim);
	WebReplay replay(cfg, &profiles);
	api.web_setReplay(&replay);
	api.web_setField(field.get());
	WebServer server(cfg, api, profiles, webDir);
	brWeb->web_connect(
		[&server](const std::string &stream, const std::string &json){
			server.web_push(stream, json);
		},
		[&server](const std::string &stream){
			return server.web_subscribers(stream);
		}
	);
	server.web_onSubscribers([&brWeb](const std::string &stream, int count){
		brWeb->web_subsChanged(stream, count);
	});

	std::string err;
	if(!server.web_listen(err)){
		RCLCPP_ERROR(brWeb->get_logger(), "%s", err.c_str());
		rclcpp::shutdown();
		return 1;
	}
	RCLCPP_INFO(brWeb->get_logger(), "Serving %s on port %u", webDir.c_str(), server.web_port());
	WebRosThread rosThread(brWeb);

	server.web_catchSignals();

	profiles.web_autostart();
	server.web_run();

	RCLCPP_INFO(brWeb->get_logger(), "Stopping profiles");
	profiles.web_shutdown();
	rclcpp::shutdown();
	return 0;
}
