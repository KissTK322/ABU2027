#ifndef BR_WEB_REPLAY_HPP
#define BR_WEB_REPLAY_HPP

// Replay page: list rosbag2 folders, convert one (child at nice 19), serve the JSON
// Robot Club KMITL (RB27) BR team

#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <sys/types.h>

#include "br_web/web_api.hpp"
#include "br_web/web_config.hpp"
#include "br_web/web_profiles.hpp"

struct tWebReplayJob{
	std::string sState = "new";		// new, converting, ready, error
	std::string sError;
	pid_t pid = -1;
};

class WebReplay{
	public:
		// profiles = conversion refused while the "fake" or "robot" profile runs (null = never)
		WebReplay(const tWebConfig &cfg, WebProfiles *profiles = nullptr);
		~WebReplay();

		// parts = path pieces after /api/ (parts[0] == "replay")
		tWebResponse web_handle(const tWebRequest &req, const std::vector<std::string> &parts);

		// For the tests: wait until no conversion runs
		bool web_waitIdle(double seconds);
		const std::string &web_bin() const{
			return sBin;
		}

	private:
		tWebResponse reply(int status, const std::string &body) const;
		tWebResponse error(int status, const std::string &what) const;
		bool okName(const std::string &name) const;
		std::string listJson();
		tWebResponse convert(const std::string &body);
		tWebResponse data(const tWebRequest &req);
		void watch(std::string name, pid_t pid, int fd);
		std::string busyReason() const;

		tWebConfig cfg;
		WebProfiles *profiles;
		std::string sBin;
		std::string sDir;
		std::map<std::string, tWebReplayJob> mJobs;
		std::string sRunning;			// bag being converted, empty = none
		std::mutex mtx;
		std::thread worker;
};

#endif
