#ifndef BR_WEB_FORKSERVER_HPP
#define BR_WEB_FORKSERVER_HPP

// Small helper process forked before the server lowers its nice value, so profiles run
// at nice 0
// Robot Club KMITL (RB27) BR team

#include <map>
#include <mutex>
#include <string>

#include <sys/types.h>

class WebForkServer{
	public:
		// Forks the helper. Call it first in main(), before setpriority and any thread. null on
		// fail
		static WebForkServer *web_create();
		~WebForkServer();

		// The helper does open(log) / fork / setsid / exec bash -c command. Returns pid (=
		// group) or -1
		pid_t web_spawn(const std::string &name, const std::string &command, const std::string &logPath, const std::string &homeDir);
		// 1 = ended (code set), 0 = still running, -1 = unknown pid or the helper is gone
		int web_poll(pid_t pid, int &code);

	private:
		WebForkServer(int fd, pid_t helper);
		void drain(bool wait);
		bool readFull(void *buf, size_t len, bool wait);

		int i32Fd;
		pid_t helperPid;
		bool bHelperGone = false;
		std::map<pid_t, int> mExited;
		std::mutex mtx;
};

#endif
