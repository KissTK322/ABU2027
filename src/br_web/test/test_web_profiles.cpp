// BR web app tests: launch profiles with sleep commands
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <set>
#include <thread>

#include <signal.h>
#include <unistd.h>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_api.hpp"
#include "br_web/web_config.hpp"
#include "br_web/web_profiles.hpp"

namespace fs = std::filesystem;

static tWebProfile mk(const std::string &name, const std::string &cmd){
	tWebProfile p;
	p.sName = name;
	p.sTitle = name;
	p.sCommand = cmd;
	return p;
}

class WebProfilesTest : public ::testing::Test{
	protected:
		void SetUp() override{
			logDir = fs::temp_directory_path() / ("br_web_prof_" + std::to_string(::getpid()));
			fs::remove_all(logDir);
			cfg.sLogDir = logDir.string();
			cfg.f64RequiresDelay = 0.0;
			cfg.f64TermAfter = 0.4;
			cfg.f64KillAfter = 1.0;
			tWebProfile a = mk("a", "sleep 30");
			tWebProfile b = mk("b", "sleep 30");
			b.vRequires = {"a"};
			tWebProfile c = mk("c", "sleep 30");
			c.vConflicts = {"a"};
			tWebProfile d = mk("d", "echo one; echo two; echo three; sleep 30");
			tWebProfile e = mk("e", "exit 3");
			tWebProfile f = mk("f", "trap '' INT; sleep 30");
			tWebProfile g = mk("g", "echo {word}; sleep 30");
			g.bAutostart = true;
			cfg.mSubst["word"] = "hello";
			cfg.vProfiles = {a, b, c, d, e, f, g};
			profiles = std::make_unique<WebProfiles>(cfg);
		}
		void TearDown() override{
			profiles.reset();
			fs::remove_all(logDir);
		}
		// tick until cond holds, 5 s at most
		bool waitFor(std::function<bool()> cond){
			for(int i = 0; i < 250; i++){
				profiles->web_tick();
				if(cond()){
					return true;
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(20));
			}
			return false;
		}
		std::string state(const std::string &n){
			return profiles->web_info(n).sState;
		}
		fs::path logDir;
		tWebConfig cfg;
		std::unique_ptr<WebProfiles> profiles;
};

TEST_F(WebProfilesTest, StartAndStop){
	std::string err;
	ASSERT_TRUE(profiles->web_start("a", err)) << err;
	EXPECT_EQ(state("a"), "running");
	const long pid = profiles->web_info("a").i64Pid;
	ASSERT_GT(pid, 0);
	EXPECT_EQ(kill(static_cast<pid_t>(pid), 0), 0);
	EXPECT_GT(profiles->web_info("a").f64Since, 1e9);

	EXPECT_TRUE(profiles->web_stop("a"));
	EXPECT_EQ(state("a"), "stopping");
	ASSERT_TRUE(waitFor([&](){ return state("a") == "stopped"; }));
	EXPECT_NE(kill(static_cast<pid_t>(pid), 0), 0);		// reaped, no zombie left
}

TEST_F(WebProfilesTest, UnknownProfile){
	std::string err;
	EXPECT_FALSE(profiles->web_start("zzz", err));
	EXPECT_EQ(err, "no such profile");
	EXPECT_FALSE(profiles->web_stop("zzz"));
}

TEST_F(WebProfilesTest, RequiresStartsTheOtherFirst){
	std::string err;
	ASSERT_TRUE(profiles->web_start("b", err)) << err;
	ASSERT_TRUE(waitFor([&](){ return state("b") == "running"; }));
	EXPECT_EQ(state("a"), "running");
}

TEST_F(WebProfilesTest, RequiresDelayHoldsTheStart){
	cfg.f64RequiresDelay = 0.5;
	profiles = std::make_unique<WebProfiles>(cfg);
	std::string err;
	ASSERT_TRUE(profiles->web_start("b", err));
	EXPECT_EQ(state("a"), "running");
	EXPECT_EQ(state("b"), "starting");
	ASSERT_TRUE(waitFor([&](){ return state("b") == "running"; }));
}

TEST_F(WebProfilesTest, ConflictIsStoppedFirst){
	std::string err;
	ASSERT_TRUE(profiles->web_start("a", err));
	ASSERT_TRUE(profiles->web_start("c", err));
	EXPECT_EQ(state("c"), "starting");		// waits until a is gone
	ASSERT_TRUE(waitFor([&](){ return state("c") == "running"; }));
	EXPECT_EQ(state("a"), "stopped");
}

TEST_F(WebProfilesTest, StopAllKeepsAutostart){
	std::string err;
	profiles->web_autostart();
	ASSERT_TRUE(profiles->web_start("a", err));
	ASSERT_TRUE(profiles->web_start("d", err));
	EXPECT_EQ(state("g"), "running");
	profiles->web_stopAll();
	ASSERT_TRUE(waitFor([&](){ return state("a") == "stopped" && state("d") == "stopped"; }));
	EXPECT_EQ(state("g"), "running");
}

TEST_F(WebProfilesTest, LogTailAndSubstitution){
	std::string err;
	ASSERT_TRUE(profiles->web_start("d", err));
	ASSERT_TRUE(waitFor([&](){ return profiles->web_tail("d", 10).find("\nthree") != std::string::npos; }));
	EXPECT_EQ(profiles->web_tail("d", 2), "two\nthree");
	const std::string all = profiles->web_tail("d", 10);
	EXPECT_EQ(all.rfind("$ echo one", 0), 0u);		// first line is the command

	profiles->web_autostart();
	ASSERT_TRUE(waitFor([&](){ return profiles->web_tail("g", 10).find("hello") != std::string::npos; }));
	EXPECT_EQ(profiles->web_tail("zzz", 5), "");
}

TEST_F(WebProfilesTest, ExitedStateWithCode){
	std::string err;
	ASSERT_TRUE(profiles->web_start("e", err));
	ASSERT_TRUE(waitFor([&](){ return state("e") == "exited"; }));
	EXPECT_EQ(profiles->web_info("e").i32ExitCode, 3);
	EXPECT_FALSE(profiles->web_active("e"));
	// can be started again
	ASSERT_TRUE(profiles->web_start("e", err));
}

TEST_F(WebProfilesTest, StopEscalatesWhenSigintIsIgnored){
	std::string err;
	ASSERT_TRUE(profiles->web_start("f", err));
	std::this_thread::sleep_for(std::chrono::milliseconds(200));		// let bash set the trap
	profiles->web_stop("f");
	ASSERT_TRUE(waitFor([&](){ return state("f") == "stopped"; }));
}

TEST_F(WebProfilesTest, StartTwiceKeepsTheSameProcess){
	std::string err;
	ASSERT_TRUE(profiles->web_start("a", err));
	const long pid = profiles->web_info("a").i64Pid;
	ASSERT_TRUE(profiles->web_start("a", err));
	EXPECT_EQ(profiles->web_info("a").i64Pid, pid);
}

TEST_F(WebProfilesTest, MaxTierIsSubstitutedAtStartAndChangesForTheNextStart){
	tWebConfig c = cfg;
	c.sMaxTier = "L1";
	c.mSubst["max_tier"] = "L1";
	c.vProfiles = {mk("t", "echo tier={max_tier}; sleep 30")};
	profiles = std::make_unique<WebProfiles>(c);
	EXPECT_EQ(profiles->web_maxTier(), "L1");
	std::string err;
	ASSERT_TRUE(profiles->web_start("t", err));
	ASSERT_TRUE(waitFor([&](){ return profiles->web_tail("t", 10).find("tier=L1") != std::string::npos; }));
	profiles->web_stop("t");
	ASSERT_TRUE(waitFor([&](){ return state("t") == "stopped" || state("t") == "exited"; }));
	EXPECT_FALSE(profiles->web_setMaxTier("L3"));
	EXPECT_EQ(profiles->web_maxTier(), "L1");
	ASSERT_TRUE(profiles->web_setMaxTier("L2"));
	ASSERT_TRUE(profiles->web_start("t", err));
	ASSERT_TRUE(waitFor([&](){ return profiles->web_tail("t", 10).find("tier=L2") != std::string::npos; }));
}

TEST(WebConfigFile, ShippedWebYamlDefaultsToL1AndPassesTheTierToTheAutonomyModes){
	const tWebConfig c = web_loadConfig(std::string(BR_WEB_DIR) + "/../config/web.yaml");
	EXPECT_EQ(c.sMaxTier, "L1");
	int n = 0;
	for(const auto &p : c.vProfiles){
		if(p.sName == "fake" || p.sName == "robot"){
			EXPECT_NE(p.sCommand.find("max_tier:={max_tier}"), std::string::npos) << p.sName;
			++n;
		}
		if(p.sName == "match_gz" || p.sName == "drive_gz" || p.sName == "carto_gz" || p.sName == "drive_gazebo" || p.sName == "carto_gazebo"){
			EXPECT_NE(p.sCommand.find("BR_MAX_TIER={max_tier}"), std::string::npos) << p.sName;
			++n;
		}
	}
	EXPECT_EQ(n, 7);
}

TEST(WebConfigFile, ShippedWebYamlParsesAndEveryProfileHasACommand){
	tWebConfig c;
	ASSERT_NO_THROW(c = web_loadConfig(BR_WEB_CONFIG));
	EXPECT_FALSE(c.vProfiles.empty());
	for(const auto &p : c.vProfiles){
		EXPECT_FALSE(p.sCommand.empty()) << p.sName;
	}
}

TEST(WebConfigFile, SimFlagIsReadFromTheShippedYaml){
	const tWebConfig c = web_loadConfig(BR_WEB_CONFIG);
	const std::set<std::string> sim = {"gazebo", "gazebo3d", "match_gz", "drive_gz", "carto_gz", "map_gz", "gazebo_classic", "drive_gazebo", "carto_gazebo", "map_gazebo"};
	int n = 0;
	for(const auto &p : c.vProfiles){
		EXPECT_EQ(p.bSim, sim.count(p.sName) == 1) << p.sName;
		n += p.bSim ? 1 : 0;
	}
	EXPECT_EQ(n, 10);
}

TEST(WebConfigFile, SimFlagDefaultsToFalseAndIsExposedInTheConfigJson){
	const fs::path f = fs::temp_directory_path() / ("br_web_sim_" + std::to_string(::getpid()) + ".yaml");
	{
		std::ofstream o(f);
		o << "profiles:\n  a:\n    command: sleep 1\n  b:\n    command: sleep 1\n    sim: true\n";
	}
	const tWebConfig c = web_loadConfig(f.string());
	fs::remove(f);
	ASSERT_EQ(c.vProfiles.size(), 2u);
	EXPECT_FALSE(c.vProfiles[0].bSim);
	EXPECT_TRUE(c.vProfiles[1].bSim);

	WebAuth auth(c.sPin);
	WebProfiles profiles(c);
	WebHealth health;
	WebApi api(c, auth, profiles, health);
	tWebRequest req;
	req.sMethod = "GET";
	req.sPath = "/api/config";
	req.sPinHeader = c.sPin;
	const tWebResponse res = api.web_handle(req);
	ASSERT_EQ(res.i32Status, 200);
	const nlohmann::json j = nlohmann::json::parse(res.sBody);
	EXPECT_FALSE(j["profiles"][0]["sim"].get<bool>());
	EXPECT_TRUE(j["profiles"][1]["sim"].get<bool>());
}

TEST_F(WebProfilesTest, SimEnvIsSubstitutedAndTheMapFollowsEnvAndFieldPos){
	tWebConfig c = cfg;
	c.sSimMapsDir = (fs::temp_directory_path() / ("br_web_maps_" + std::to_string(::getpid()))).string();
	fs::create_directories(c.sSimMapsDir);
	c.mSubst["sim_env"] = "field";
	c.vProfiles = {mk("g", "echo [{sim_env_args}] [{sim_pbstream}]; sleep 30")};
	profiles = std::make_unique<WebProfiles>(c);
	EXPECT_EQ(profiles->web_simEnv(), "field");
	EXPECT_EQ(profiles->web_simMapPath(), c.sSimMapsDir + "/abu2027_sim_3d_U2.pbstream");
	EXPECT_FALSE(profiles->web_setSimEnv("moon", "centre"));
	EXPECT_FALSE(profiles->web_setSimEnv("diamond_hall", "roof"));
	EXPECT_EQ(profiles->web_simEnv(), "field");
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall", "near_wall"));
	EXPECT_EQ(profiles->web_simMapPath(), c.sSimMapsDir + "/abu2027_sim_3d_hall_near_wall.pbstream");
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall_noceil", "centre"));
	EXPECT_EQ(profiles->web_simMapPath(), c.sSimMapsDir + "/abu2027_sim_3d_hall_noceil_centre.pbstream");
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall", "near_wall"));
	std::string err;
	ASSERT_TRUE(profiles->web_start("g", err));
	const std::string want = "[env:=diamond_hall field_pos:=near_wall] [" + c.sSimMapsDir + "/abu2027_sim_3d_hall_near_wall.pbstream]";
	ASSERT_TRUE(waitFor([&](){ return profiles->web_tail("g", 10).find(want) != std::string::npos; })) << profiles->web_tail("g", 10);
	fs::remove_all(c.sSimMapsDir);
}

TEST_F(WebProfilesTest, ProfileWithNeedsMapDoesNotStartWithoutTheMapFile){
	tWebConfig c = cfg;
	c.sSimMapsDir = (fs::temp_directory_path() / ("br_web_maps2_" + std::to_string(::getpid()))).string();
	fs::create_directories(c.sSimMapsDir);
	tWebProfile p = mk("m", "sleep 30");
	p.bNeedsMap = true;
	c.vProfiles = {p, mk("other", "sleep 30")};
	profiles = std::make_unique<WebProfiles>(c);
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall", "centre"));
	std::string err;
	EXPECT_FALSE(profiles->web_start("m", err));
	EXPECT_NE(err.find("Map not found"), std::string::npos);
	EXPECT_NE(err.find("abu2027_sim_3d_hall_centre.pbstream"), std::string::npos);
	EXPECT_EQ(state("m"), "stopped");
	EXPECT_TRUE(profiles->web_start("other", err));
	std::ofstream(c.sSimMapsDir + "/abu2027_sim_3d_hall_centre.pbstream") << "x";
	EXPECT_TRUE(profiles->web_start("m", err)) << err;
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall_noceil", "corner"));
	profiles->web_stop("m");
	EXPECT_FALSE(profiles->web_start("m", err));
	EXPECT_NE(err.find("abu2027_sim_3d_hall_noceil_corner.pbstream"), std::string::npos);
	fs::remove_all(c.sSimMapsDir);
}

TEST_F(WebProfilesTest, MapPrefixGivesAProfileItsOwnMaps){
	tWebConfig c = cfg;
	c.sSimMapsDir = (fs::temp_directory_path() / ("br_web_maps3_" + std::to_string(::getpid()))).string();
	fs::create_directories(c.sSimMapsDir);
	tWebProfile p = mk("m", "echo [{sim_pbstream}]; sleep 30");
	p.bNeedsMap = true;
	p.sMapPrefix = "abc";
	c.vProfiles = {p};
	profiles = std::make_unique<WebProfiles>(c);
	EXPECT_EQ(profiles->web_simMapPath("abc"), c.sSimMapsDir + "/abc.pbstream");
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall", "corner"));
	EXPECT_EQ(profiles->web_simMapPath("abc"), c.sSimMapsDir + "/abc_hall_corner.pbstream");
	ASSERT_TRUE(profiles->web_setSimEnv("diamond_hall_noceil", "centre"));
	const std::string map = c.sSimMapsDir + "/abc_hall_noceil_centre.pbstream";
	std::string err;
	EXPECT_FALSE(profiles->web_start("m", err));
	EXPECT_NE(err.find(map), std::string::npos) << err;
	std::ofstream(map) << "x";
	ASSERT_TRUE(profiles->web_start("m", err)) << err;
	ASSERT_TRUE(waitFor([&](){ return profiles->web_tail("m", 10).find("[" + map + "]") != std::string::npos; })) << profiles->web_tail("m", 10);
	fs::remove_all(c.sSimMapsDir);
}

// Two sims at once would fight for the topics
TEST(WebConfigFile, EverySimModeStopsTheOthers){
	const tWebConfig c = web_loadConfig(BR_WEB_CONFIG);
	for(const auto &p : c.vProfiles){
		for(const auto &o : c.vProfiles){
			if(p.bSim && o.bSim && p.sName != o.sName){
				EXPECT_EQ(std::count(p.vConflicts.begin(), p.vConflicts.end(), o.sName), 1) << p.sName << " " << o.sName;
			}
		}
	}
}

TEST(WebConfigFile, ShippedWebYamlHasTheSimEnvProfilesAndTheMapSetting){
	const tWebConfig c = web_loadConfig(BR_WEB_CONFIG);
	EXPECT_EQ(c.sSimEnv, "field");
	EXPECT_EQ(c.sSimFieldPos, "centre");
	EXPECT_EQ(c.vSimFieldPos.size(), 4u);
	const std::set<std::string> env = {"gazebo", "gazebo3d", "drive_gz", "carto_gz", "map_gz", "gazebo_classic", "drive_gazebo", "carto_gazebo", "map_gazebo"};
	for(const auto &p : c.vProfiles){
		EXPECT_EQ(p.bSimEnv, env.count(p.sName) == 1) << p.sName;
		EXPECT_EQ(p.bNeedsMap, p.sName == "carto_gz" || p.sName == "carto_gazebo") << p.sName;
		if(p.bSimEnv){
			EXPECT_NE(p.sCommand.find("{sim_env_args}"), std::string::npos) << p.sName;
		}
		EXPECT_EQ(p.sMapPrefix, p.sName == "carto_gazebo" || p.sName == "map_gazebo" ? "abu2027_gazebo_3d" : "") << p.sName;
		if(p.sName == "carto_gz" || p.sName == "map_gz" || p.sName == "carto_gazebo" || p.sName == "map_gazebo"){
			EXPECT_NE(p.sCommand.find("pbstream:={sim_pbstream}"), std::string::npos) << p.sName;
		}
	}
}

TEST(WebConfigFile, ShippedWebYamlHasTheVideoPortAndTheCameraStreamProfile){
	const tWebConfig c = web_loadConfig(std::string(BR_WEB_DIR) + "/../config/web.yaml");
	EXPECT_EQ(c.i32VideoPort, 8081);
	bool found = false;
	for(const auto &p : c.vProfiles){
		if(p.sName == "video"){
			found = true;
			EXPECT_NE(p.sCommand.find("web_video_server"), std::string::npos);
			EXPECT_NE(p.sCommand.find("port:={video_port}"), std::string::npos);
		}
	}
	EXPECT_TRUE(found);
}
