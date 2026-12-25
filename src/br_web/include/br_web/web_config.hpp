#ifndef BR_WEB_CONFIG_HPP
#define BR_WEB_CONFIG_HPP

// BR web app settings read from config/web.yaml
// Robot Club KMITL (RB27) BR team

#include <map>
#include <string>
#include <vector>

// One startable group of nodes (a mode on the Launch page)
struct tWebProfile{
	std::string sName;
	std::string sTitle;
	std::string sDescription;
	std::string sCommand;
	std::vector<std::string> vRequires;
	std::vector<std::string> vConflicts;
	bool bAutostart = false;
	bool bHidden = false;
	bool bRequiredForReady = false;
	bool bSim = false;				// a Gazebo mode, the page ignores the Space STOP key while it runs
	bool bSimEnv = false;			// takes the Gazebo environment: {sim_env_args} and {sim_pbstream} in the command
	bool bNeedsMap = false;			// refuses to start when the map {sim_pbstream} is not there
	std::string sMapPrefix;			// own map names, "abc" = abc.pbstream, abc_hall_centre.pbstream, empty = sim_map_field, sim_map_hall
};

struct tWebConfig{
	std::string sPin = "123456";
	int i32HttpPort = 8080;
	std::string sBind = "0.0.0.0";
	std::string sLogDir;
	std::string sBagsDir;
	std::string sWebDir;				// static files, empty = <share>/br_web/web
	int i32Nice = 10;
	bool bMatchMode = false;
	std::string sTeam = "blue";
	std::string sMaxTier = "L1";			// L1 | L2, {max_tier} in the profile commands (the Launch page changes it for the next start)
	std::string sSimEnv = "field";			// field | diamond_hall, env of the Gazebo modes (the Launch page changes it for the next start)
	std::string sSimFieldPos = "centre";		// field position in the hall, only used with diamond_hall
	std::vector<std::string> vSimFieldPos = {"centre", "near_stage", "near_wall", "corner"};
	std::string sSimMapsDir = "~/br_stack/maps";	// maps of the Gazebo modes, expanded at load
	std::string sSimMapField = "abu2027_sim_3d_U2.pbstream";
	std::string sSimMapHall = "abu2027_sim_3d_hall_{field_pos}.pbstream";
	std::string sSimMapHallNoceil = "abu2027_sim_3d_hall_noceil_{field_pos}.pbstream";
	double f64RequiresDelay = 4.0;		// s to wait after starting a required profile
	double f64TermAfter = 5.0;			// s from SIGINT to SIGTERM
	double f64KillAfter = 10.0;			// s from SIGINT to SIGKILL
	int i32StatusPeriodMs = 1000;		// WebSocket status stream
	int i32MaxWsClients = 4;
	int i32VideoPort = 8081;			// web_video_server MJPEG port, {video_port} in the profile commands, sent to the page
	std::string sSimDir;				// job folders of the Simulation page
	int i32SimThreads = 2;				// --threads of br_sim
	std::string sSimBin;				// empty = br_sim of the install
	std::string sSimScenarioDir;		// empty = br_sim share/scenarios
	double f64DriveMaxV = 0.5;			// drive limits, m/s and rad/s
	double f64DriveMaxW = 1.5;
	int i32DeadmanMs = 300;				// no drive message for this long -> one zero cmd_vel
	std::string sZone = "start_B";		// start zone POI the Ready page compares the pose with
	std::string sCoreConfigDir;			// br_core config for the field grids, empty = <share>/br_core/config
	std::string sReplayBin;				// empty = br_replay_convert of the install
	double f64BaseLinkHeight = 0.5;		// base_link above the tier surface, the Replay page draws the robot from it
	std::vector<std::string> vRateTopics;	// topics measured for /api/status?topics=1
	std::vector<tWebProfile> vProfiles;
	std::map<std::string, std::string> mSubst;	// {name} fields usable in profile commands
};

// Throws std::runtime_error with a readable message when the file is missing or broken
tWebConfig web_loadConfig(const std::string &path);

// "~/x" -> "$HOME/x"
std::string web_expandHome(const std::string &path);

#endif
