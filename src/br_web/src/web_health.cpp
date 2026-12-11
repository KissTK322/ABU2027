// BR web app health readings
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <unistd.h>

// our headers
#include "br_web/web_health.hpp"

static std::string web_readFile(const std::string &path){
	std::ifstream f(path);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

bool web_parseCpuStat(const std::string &text, tWebCpuTimes &out){
	std::istringstream in(text);
	std::string tag;
	in >> tag;
	if(tag != "cpu"){
		return false;
	}
	unsigned long long v[8] = {0, 0, 0, 0, 0, 0, 0, 0};		// user nice system idle iowait irq softirq steal
	for(int i = 0; i < 8; i++){
		if(!(in >> v[i])){
			if(i < 4){
				return false;
			}
			break;
		}
	}
	out.u64Idle = v[3] + v[4];
	out.u64Total = v[0] + v[1] + v[2] + v[3] + v[4] + v[5] + v[6] + v[7];
	return true;
}

double web_cpuPercent(const tWebCpuTimes &prev, const tWebCpuTimes &cur){
	if(cur.u64Total <= prev.u64Total){
		return 0.0;
	}
	const double total = static_cast<double>(cur.u64Total - prev.u64Total);
	const double idle = static_cast<double>(cur.u64Idle - prev.u64Idle);
	return std::clamp(100.0 * (total - idle) / total, 0.0, 100.0);
}

bool web_parseMemInfo(const std::string &text, double &percentUsed){
	std::istringstream in(text);
	std::string line;
	double total = 0.0, avail = -1.0;
	while(std::getline(in, line)){
		std::istringstream ls(line);
		std::string key;
		double kb = 0.0;
		ls >> key >> kb;
		if(key == "MemTotal:"){
			total = kb;
		}else if(key == "MemAvailable:"){
			avail = kb;
		}
	}
	if(total <= 0.0 || avail < 0.0){
		return false;
	}
	percentUsed = 100.0 * (total - avail) / total;
	return true;
}

bool web_parseLoadAvg(const std::string &text, double load[3]){
	std::istringstream in(text);
	return static_cast<bool>(in >> load[0] >> load[1] >> load[2]);
}

bool web_parseSelfTicks(const std::string &text, unsigned long long &ticks){
	// the name in () may hold spaces, fields count from the last ')'
	size_t close = text.rfind(')');
	if(close == std::string::npos){
		return false;
	}
	std::istringstream in(text.substr(close + 1));
	std::string skip;
	for(int i = 0; i < 11; i++){		// state ppid pgrp session tty tpgid flags minflt cminflt majflt cmajflt
		if(!(in >> skip)){
			return false;
		}
	}
	unsigned long long utime = 0, stime = 0;
	if(!(in >> utime >> stime)){
		return false;
	}
	ticks = utime + stime;
	return true;
}

double web_readMaxTemp(const std::string &thermalDir){
	double best = -1.0;
	std::error_code ec;
	for(const auto &entry : std::filesystem::directory_iterator(thermalDir, ec)){
		if(entry.path().filename().string().rfind("thermal_zone", 0) != 0){
			continue;
		}
		std::ifstream f(entry.path() / "temp");
		double milli = 0.0;
		if(f >> milli){
			best = std::max(best, milli / 1000.0);
		}
	}
	return best;
}

WebHealth::WebHealth(const std::string &rootDir, std::function<double()> clk) : root(rootDir), clock(clk){
	if(!clock){
		clock = [](){
			return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
		};
	}
	// the first reading would be the average since boot, so start the window now
	web_parseCpuStat(web_readFile(root + "/proc/stat"), prevCpu);
}

tWebHealth WebHealth::web_snapshot(){
	const double now = clock();
	if(f64PrevTime >= 0.0 && now - f64PrevTime < 0.5){
		return last;
	}
	tWebHealth h = last;

	tWebCpuTimes cpu;
	if(web_parseCpuStat(web_readFile(root + "/proc/stat"), cpu)){
		h.f64CpuPercent = web_cpuPercent(prevCpu, cpu);
		prevCpu = cpu;
	}
	web_parseMemInfo(web_readFile(root + "/proc/meminfo"), h.f64MemPercent);
	web_parseLoadAvg(web_readFile(root + "/proc/loadavg"), h.f64Load);
	h.f64TempC = web_readMaxTemp(root + "/sys/class/thermal");

	unsigned long long ticks = 0;
	if(web_parseSelfTicks(web_readFile("/proc/self/stat"), ticks)){
		if(f64PrevTime >= 0.0 && now > f64PrevTime){
			const double hz = static_cast<double>(sysconf(_SC_CLK_TCK));
			h.f64WebCpuPercent = 100.0 * static_cast<double>(ticks - u64PrevTicks) / hz / (now - f64PrevTime);
		}
		u64PrevTicks = ticks;
	}
	f64PrevTime = now;
	last = h;
	return h;
}
