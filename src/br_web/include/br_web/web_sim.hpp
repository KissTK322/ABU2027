#ifndef BR_WEB_SIM_HPP
#define BR_WEB_SIM_HPP

// br_sim jobs of the Simulation page: one child at a time at nice 19, small queue
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <sys/types.h>

#include "br_web/web_api.hpp"
#include "br_web/web_config.hpp"

#define WEB_SIM_MAX_QUEUE 4			// waiting jobs, the running one is not counted
#define WEB_SIM_MAX_RUNS 2000
#define WEB_SIM_MAX_POINTS 40		// sweep points per job
#define WEB_SIM_KEEP_JOBS 30		// finished jobs kept (and their folders)

struct tWebSimJob{
	int i32Id = 0;
	std::string sState = "queued";		// queued, running, done, failed, stopped
	std::string sScenario;
	std::string sStrategy;
	std::string sEngine;
	std::string sSweep;
	int i32Depth = -1;					// -1 = scenario/planner default
	int i32Runs = 0;
	unsigned long u64Seed = 1;
	int i32Points = 1;
	pid_t pid = -1;
	double f64Submitted = 0.0;			// unix time
	double f64Elapsed = 0.0;
	std::string sError;
	std::string sDir;
	std::chrono::steady_clock::time_point tStart;
	std::chrono::steady_clock::time_point tEnd;
	bool bStopAsked = false;
	bool bKillSent = false;
};

class WebSim{
	public:
		WebSim(const tWebConfig &cfg);
		~WebSim();

		// parts = path pieces after /api/ (parts[0] == "sim")
		tWebResponse web_handle(const tWebRequest &req, const std::vector<std::string> &parts);

		// For the tests: wait until no job is queued or running
		bool web_waitIdle(double seconds);
		const std::string &web_bin() const{
			return sBin;
		}

	private:
		tWebResponse reply(int status, const std::string &body) const;
		tWebResponse error(int status, const std::string &what) const;
		std::string scenariosJson();
		tWebResponse submit(const std::string &body);
		std::string jobJson(const tWebSimJob &j) const;
		std::string jobsJson();
		tWebResponse resultJson(const std::string &id);
		tWebResponse stop(const std::string &body);
		void loop();
		void tick();
		bool spawn(tWebSimJob &j);
		void finish(tWebSimJob &j, int status);
		void saveMeta(const tWebSimJob &j) const;
		void loadOld();
		void trim();
		std::vector<std::string> listScenarios() const;
		bool checkSweep(const std::string &spec, int &points, std::string &err) const;

		tWebConfig cfg;
		std::string sBin;
		std::string sScenarioDir;
		std::string sDir;
		std::set<std::string> sSweepKeys;
		std::map<int, tWebSimJob> mJobs;
		std::deque<int> qWait;
		int i32Running = 0;				// id of the running job, 0 = none
		int i32NextId = 1;
		bool bQuit = false;
		std::mutex mtx;
		std::condition_variable cv;
		std::thread worker;
};

#endif
