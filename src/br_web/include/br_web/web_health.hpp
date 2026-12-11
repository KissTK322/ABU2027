#ifndef BR_WEB_HEALTH_HPP
#define BR_WEB_HEALTH_HPP

// Pi health from /proc and /sys: CPU %, memory, temperature, load, own CPU
// Robot Club KMITL (RB27) BR team

#include <functional>
#include <string>

struct tWebCpuTimes{
	unsigned long long u64Idle = 0;		// idle + iowait
	unsigned long long u64Total = 0;
};

struct tWebHealth{
	double f64CpuPercent = 0.0;
	double f64TempC = -1.0;				// -1 = no sensor
	double f64MemPercent = 0.0;
	double f64Load[3] = {0.0, 0.0, 0.0};
	double f64WebCpuPercent = 0.0;		// this process, percent of one core
};

// Parsers take the file text, so the tests feed them fixtures
bool web_parseCpuStat(const std::string &text, tWebCpuTimes &out);
double web_cpuPercent(const tWebCpuTimes &prev, const tWebCpuTimes &cur);
bool web_parseMemInfo(const std::string &text, double &percentUsed);
bool web_parseLoadAvg(const std::string &text, double load[3]);
bool web_parseSelfTicks(const std::string &text, unsigned long long &ticks);		// utime + stime of /proc/self/stat
double web_readMaxTemp(const std::string &thermalDir);						// max of thermal_zone*/temp in degC, -1 if none

class WebHealth{
	public:
		// root is "" on the robot, a fixture folder in the tests
		WebHealth(const std::string &root = "", std::function<double()> clock = nullptr);

		// Cached for 0.5 s so several clients do not shorten the CPU window
		tWebHealth web_snapshot();

	private:
		std::string root;
		std::function<double()> clock;
		tWebCpuTimes prevCpu;
		unsigned long long u64PrevTicks = 0;
		double f64PrevTime = -1.0;
		tWebHealth last;
};

#endif
