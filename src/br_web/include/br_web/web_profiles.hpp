#ifndef BR_WEB_PROFILES_HPP
#define BR_WEB_PROFILES_HPP

// Launch profiles: start/stop groups of nodes in their own process group
// Robot Club KMITL (RB27) BR team

#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <sys/types.h>

#include "br_web/web_config.hpp"
#include "br_web/web_forkserver.hpp"

enum class eWebState{
	Stopped,
	Starting,		// waiting for conflicts to go away / required profiles
	Running,
	Stopping,		// SIGINT sent, waiting for the group to end
	Exited			// ended by itself
};

struct tWebProfileInfo{
	std::string sState;				// stopped, starting, running, stopping, exited
	long i64Pid = -1;
	double f64Since = 0.0;			// unix time of the last start
	int i32ExitCode = -1;			// -1 until the profile ended once
};

class WebProfiles{
	public:
		// fork = helper started before the nice change, null = fork here
		WebProfiles(const tWebConfig &cfg, std::function<double()> clock = nullptr, WebForkServer *fork = nullptr);
		~WebProfiles();

		// Conflicts are stopped first, required profiles are started before this one
		bool web_start(const std::string &name, std::string &err);
		bool web_stop(const std::string &name);
		void web_stopAll();				// everything except autostart profiles
		void web_autostart();
		// Reap children, escalate stops, start waiting profiles. The server calls it every 500
		// ms
		void web_tick();
		// Blocks until every group is gone (tests, program exit)
		void web_shutdown();

		bool web_known(const std::string &name) const;
		bool web_active(const std::string &name) const;		// starting or running
		bool web_isRunning(const std::string &name) const;
		tWebProfileInfo web_info(const std::string &name) const;
		std::string web_tail(const std::string &name, int lines) const;
		const std::vector<tWebProfile> &web_list() const;

		// max_tier L1 or L2 for the next start of a profile, {max_tier} in the commands
		bool web_setMaxTier(const std::string &tier);
		std::string web_maxTier() const;

		// Gazebo environment for the next start of a profile with sim_env:
		// field or diamond_hall and the field position in the hall.
		// {sim_env_args} = "env:=X field_pos:=Y", {sim_pbstream} = map of that pair
		bool web_setSimEnv(const std::string &env, const std::string &fieldPos);
		std::string web_simEnv() const;
		std::string web_simFieldPos() const;
		std::string web_simMapPath(const std::string &prefix = "") const;			// full path of the map of the current pair

	private:
		struct tRun{
			eWebState state = eWebState::Stopped;
			pid_t pid = -1;
			double f64SinceUnix = 0.0;
			double f64StopAt = 0.0;
			double f64ReadyAt = -1.0;	// set once the required profiles run
			bool bFreshDeps = false;
			bool bTermSent = false;
			bool bKillSent = false;
			int i32ExitCode = -1;
		};

		bool spawn(const tWebProfile &p, tRun &run);
		bool groupAlive(pid_t pgid) const;
		void signalGroup(pid_t pgid, int sig) const;
		std::string expand(const std::string &command, const std::string &mapPrefix = "") const;
		const tWebProfile *find(const std::string &name) const;
		bool startInner(const std::string &name, std::string &err, int depth);

		tWebConfig cfg;
		WebForkServer *forkServer;
		std::function<double()> clock;
		std::map<std::string, tRun> mRuns;
		mutable std::mutex mtxTier;
		std::string sMaxTier;
		std::string sSimEnv;
		std::string sSimFieldPos;
};

#endif
