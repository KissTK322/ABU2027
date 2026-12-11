// BR web app tests: fork helper keeps profiles at nice 0 while the server runs at nice
// 10
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <thread>

#include <sys/resource.h>
#include <unistd.h>

#include <gtest/gtest.h>

// our headers
#include "br_web/web_forkserver.hpp"
#include "br_web/web_profiles.hpp"

namespace fs = std::filesystem;

// field 19 of /proc/<pid>/stat, the fields after the "(comm)" start at 3
static int web_procNice(long pid){
	std::ifstream f("/proc/" + std::to_string(pid) + "/stat");
	std::stringstream ss;
	ss << f.rdbuf();
	const std::string text = ss.str();
	const size_t close = text.rfind(')');
	if(close == std::string::npos){
		return 999;
	}
	std::stringstream rest(text.substr(close + 2));
	std::string tok;
	for(int field = 3; rest >> tok; field++){
		if(field == 19){
			return std::stoi(tok);
		}
	}
	return 999;
}

TEST(WebForkServer, ProfileKeepsNiceZeroWhenServerIsNice10){
	std::unique_ptr<WebForkServer> forkServer(WebForkServer::web_create());		// before the nice change, like main()
	ASSERT_TRUE(forkServer != nullptr);
	ASSERT_EQ(setpriority(PRIO_PROCESS, 0, 10), 0);
	EXPECT_EQ(web_procNice(::getpid()), 10);

	tWebConfig cfg;
	cfg.sLogDir = (fs::temp_directory_path() / ("br_web_fork_" + std::to_string(::getpid()))).string();
	tWebProfile a;
	a.sName = "a";
	a.sTitle = "a";
	a.sCommand = "sleep 30";
	tWebProfile e;
	e.sName = "e";
	e.sTitle = "e";
	e.sCommand = "echo hi; exit 3";
	cfg.vProfiles = {a, e};
	cfg.f64TermAfter = 1.0;
	cfg.f64KillAfter = 2.0;
	WebProfiles profiles(cfg, nullptr, forkServer.get());

	std::string err;
	ASSERT_TRUE(profiles.web_start("a", err)) << err;
	const tWebProfileInfo info = profiles.web_info("a");
	ASSERT_EQ(info.sState, "running");
	ASSERT_GT(info.i64Pid, 0);
	EXPECT_EQ(web_procNice(info.i64Pid), 0);
	EXPECT_EQ(web_procNice(::getpid()), 10);

	// exit code comes back through the helper
	ASSERT_TRUE(profiles.web_start("e", err)) << err;
	for(int i = 0; i < 100 && profiles.web_info("e").sState != "exited"; i++){
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		profiles.web_tick();
	}
	EXPECT_EQ(profiles.web_info("e").sState, "exited");
	EXPECT_EQ(profiles.web_info("e").i32ExitCode, 3);
	EXPECT_NE(profiles.web_tail("e", 5).find("hi"), std::string::npos);

	// stop goes to the process group and the helper reports the end
	profiles.web_stop("a");
	for(int i = 0; i < 100 && profiles.web_info("a").sState != "stopped"; i++){
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		profiles.web_tick();
	}
	EXPECT_EQ(profiles.web_info("a").sState, "stopped");
	std::error_code ec;
	fs::remove_all(cfg.sLogDir, ec);
}
