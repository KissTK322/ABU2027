// BR web app launch profiles (fork + setsid, stop with SIGINT then SIGTERM then SIGKILL)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

// our headers
#include "br_web/web_profiles.hpp"

static const char *web_stateName(eWebState s){
	switch(s){
		case eWebState::Starting: return "starting";
		case eWebState::Running: return "running";
		case eWebState::Stopping: return "stopping";
		case eWebState::Exited: return "exited";
		default: return "stopped";
	}
}

WebProfiles::WebProfiles(const tWebConfig &config, std::function<double()> clk, WebForkServer *fork)
	: cfg(config), forkServer(fork), clock(clk), sMaxTier(config.sMaxTier), sSimEnv(config.sSimEnv), sSimFieldPos(config.sSimFieldPos){
	if(!clock){
		clock = [](){
			return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
		};
	}
	std::error_code ec;
	std::filesystem::create_directories(cfg.sLogDir, ec);
	for(const auto &p : cfg.vProfiles){
		mRuns[p.sName] = tRun();
	}
}

WebProfiles::~WebProfiles(){
	web_shutdown();
}

const std::vector<tWebProfile> &WebProfiles::web_list() const{
	return cfg.vProfiles;
}

const tWebProfile *WebProfiles::find(const std::string &name) const{
	for(const auto &p : cfg.vProfiles){
		if(p.sName == name){
			return &p;
		}
	}
	return nullptr;
}

bool WebProfiles::web_known(const std::string &name) const{
	return find(name) != nullptr;
}

bool WebProfiles::web_active(const std::string &name) const{
	auto it = mRuns.find(name);
	return it != mRuns.end() && (it->second.state == eWebState::Starting || it->second.state == eWebState::Running);
}

bool WebProfiles::web_isRunning(const std::string &name) const{
	auto it = mRuns.find(name);
	return it != mRuns.end() && it->second.state == eWebState::Running;
}

tWebProfileInfo WebProfiles::web_info(const std::string &name) const{
	tWebProfileInfo info;
	auto it = mRuns.find(name);
	if(it == mRuns.end()){
		info.sState = "stopped";
		return info;
	}
	info.sState = web_stateName(it->second.state);
	info.i64Pid = it->second.pid;
	info.f64Since = it->second.f64SinceUnix;
	info.i32ExitCode = it->second.i32ExitCode;
	return info;
}

bool WebProfiles::web_setMaxTier(const std::string &tier){
	if(tier != "L1" && tier != "L2"){
		return false;
	}
	std::lock_guard<std::mutex> lock(mtxTier);
	sMaxTier = tier;
	return true;
}

std::string WebProfiles::web_maxTier() const{
	std::lock_guard<std::mutex> lock(mtxTier);
	return sMaxTier;
}

bool WebProfiles::web_setSimEnv(const std::string &env, const std::string &fieldPos){
	if(env != "field" && env != "diamond_hall" && env != "diamond_hall_noceil"){
		return false;
	}
	if(std::find(cfg.vSimFieldPos.begin(), cfg.vSimFieldPos.end(), fieldPos) == cfg.vSimFieldPos.end()){
		return false;
	}
	std::lock_guard<std::mutex> lock(mtxTier);
	sSimEnv = env;
	sSimFieldPos = fieldPos;
	return true;
}

std::string WebProfiles::web_simEnv() const{
	std::lock_guard<std::mutex> lock(mtxTier);
	return sSimEnv;
}

std::string WebProfiles::web_simFieldPos() const{
	std::lock_guard<std::mutex> lock(mtxTier);
	return sSimFieldPos;
}

std::string WebProfiles::web_simMapPath(const std::string &prefix) const{
	const std::string env = web_simEnv();
	std::string name = env == "diamond_hall" ? cfg.sSimMapHall : env == "diamond_hall_noceil" ? cfg.sSimMapHallNoceil : cfg.sSimMapField;
	if(!prefix.empty()){
		name = prefix + (env == "diamond_hall" ? "_hall_{field_pos}" : env == "diamond_hall_noceil" ? "_hall_noceil_{field_pos}" : "") + ".pbstream";
	}
	const std::string key = "{field_pos}";
	const std::string pos = web_simFieldPos();
	for(size_t at = name.find(key); at != std::string::npos; at = name.find(key, at + pos.size())){
		name.replace(at, key.size(), pos);
	}
	return web_expandHome(cfg.sSimMapsDir) + "/" + name;
}

std::string WebProfiles::expand(const std::string &command, const std::string &mapPrefix) const{
	std::string out = command;
	// runtime values, set by the Launch page (the yaml value is only the first one)
	const std::string env = web_simEnv();
	const std::string fieldPos = web_simFieldPos();
	const std::map<std::string, std::string> runtime = {
		{"max_tier", web_maxTier()},
		{"sim_env", env},
		{"sim_field_pos", fieldPos},
		{"sim_env_args", "env:=" + env + " field_pos:=" + fieldPos},
		{"sim_pbstream", web_simMapPath(mapPrefix)}
	};
	for(const auto &kv : cfg.mSubst){
		if(runtime.count(kv.first)){
			continue;
		}
		const std::string key = "{" + kv.first + "}";
		size_t pos = 0;
		while((pos = out.find(key, pos)) != std::string::npos){
			out.replace(pos, key.size(), kv.second);
			pos += kv.second.size();
		}
	}
	for(const auto &kv : runtime){
		const std::string key = "{" + kv.first + "}";
		size_t pos = 0;
		while((pos = out.find(key, pos)) != std::string::npos){
			out.replace(pos, key.size(), kv.second);
			pos += kv.second.size();
		}
	}
	return out;
}

bool WebProfiles::groupAlive(pid_t pgid) const{
	return kill(-pgid, 0) == 0 || errno == EPERM;
}

void WebProfiles::signalGroup(pid_t pgid, int sig) const{
	kill(-pgid, sig);
}

bool WebProfiles::spawn(const tWebProfile &p, tRun &run){
	const std::string command = expand(p.sCommand, p.sMapPrefix);
	const std::string logPath = cfg.sLogDir + "/" + p.sName + ".log";
	const char *home = std::getenv("HOME");
	const std::string homeDir = home ? home : "/";

	if(forkServer){
		// the helper runs at the normal nice value, whatever the server was lowered to
		pid_t got = forkServer->web_spawn(p.sName, command, logPath, homeDir);
		if(got <= 0){
			return false;
		}
		run.pid = got;
		run.state = eWebState::Running;
		run.f64SinceUnix = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
		run.bTermSent = false;
		run.bKillSent = false;
		run.i32ExitCode = -1;
		run.f64ReadyAt = -1.0;
		return true;
	}

	int logFd = open(logPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
	if(logFd >= 0){
		const std::string head = "$ " + command + "\n";
		if(write(logFd, head.data(), head.size()) < 0){
			// the log line is only for the reader, the start goes on
		}
	}
	// everything the child needs is made before fork, it only uses async-signal-safe calls
	pid_t pid = fork();
	if(pid < 0){
		if(logFd >= 0){
			close(logFd);
		}
		return false;
	}
	if(pid == 0){
		setsid();
		sigset_t none;
		sigemptyset(&none);
		sigprocmask(SIG_SETMASK, &none, nullptr);
		signal(SIGINT, SIG_DFL);
		signal(SIGTERM, SIG_DFL);
		signal(SIGPIPE, SIG_DFL);
		setpriority(PRIO_PROCESS, 0, 0);		// back to nice 0 when RLIMIT_NICE allows it
		int nullFd = open("/dev/null", O_RDONLY);
		if(nullFd >= 0){
			dup2(nullFd, 0);
		}
		if(logFd >= 0){
			dup2(logFd, 1);
			dup2(logFd, 2);
		}
		if(chdir(homeDir.c_str()) != 0){
			// stay where we are
		}
		execl("/bin/bash", "bash", "-c", command.c_str(), static_cast<char *>(nullptr));
		_exit(127);
	}
	if(logFd >= 0){
		close(logFd);
	}
	run.pid = pid;
	run.state = eWebState::Running;
	run.f64SinceUnix = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
	run.bTermSent = false;
	run.bKillSent = false;
	run.i32ExitCode = -1;
	run.f64ReadyAt = -1.0;
	return true;
}

bool WebProfiles::startInner(const std::string &name, std::string &err, int depth){
	const tWebProfile *p = find(name);
	if(!p){
		err = "no such profile";
		return false;
	}
	tRun &run = mRuns[name];
	if(run.state == eWebState::Running || run.state == eWebState::Starting){
		return true;
	}
	if(run.state == eWebState::Stopping){
		err = "profile is stopping";
		return false;
	}
	if(depth > 8){
		err = "requires loop";
		return false;
	}
	for(const auto &other : p->vConflicts){
		if(find(other)){
			web_stop(other);
		}
	}
	run.bFreshDeps = false;
	run.f64ReadyAt = -1.0;
	run.state = eWebState::Starting;
	for(const auto &dep : p->vRequires){
		if(!find(dep)){
			run.state = eWebState::Stopped;
			err = "requires unknown profile " + dep;
			return false;
		}
		if(!web_active(dep)){
			run.bFreshDeps = true;
			if(!startInner(dep, err, depth + 1)){
				run.state = eWebState::Stopped;
				return false;
			}
		}
	}
	return true;
}

bool WebProfiles::web_start(const std::string &name, std::string &err){
	err.clear();
	const tWebProfile *prof = find(name);
	if(prof && prof->bNeedsMap && !std::filesystem::exists(web_simMapPath(prof->sMapPrefix))){
		err = "Map not found: " + web_simMapPath(prof->sMapPrefix) + " (env " + web_simEnv() + (web_simEnv() != "field" ? ", field position " + web_simFieldPos() : "") +
			"). Make it first with Map the field for the same environment.";
		return false;
	}
	if(!startInner(name, err, 0)){
		return false;
	}
	web_tick();
	return true;
}

bool WebProfiles::web_stop(const std::string &name){
	auto it = mRuns.find(name);
	if(it == mRuns.end()){
		return false;
	}
	tRun &run = it->second;
	if(run.state == eWebState::Starting){
		run.state = eWebState::Stopped;
	}else if(run.state == eWebState::Running){
		run.state = eWebState::Stopping;
		run.f64StopAt = clock();
		run.bTermSent = false;
		run.bKillSent = false;
		signalGroup(run.pid, SIGINT);
	}
	return true;
}

void WebProfiles::web_stopAll(){
	for(const auto &p : cfg.vProfiles){
		if(!p.bAutostart){
			web_stop(p.sName);
		}
	}
}

void WebProfiles::web_autostart(){
	for(const auto &p : cfg.vProfiles){
		if(p.bAutostart){
			std::string err;
			web_start(p.sName, err);
		}
	}
}

void WebProfiles::web_tick(){
	const double now = clock();

	// 1. reap and escalate
	for(auto &kv : mRuns){
		tRun &run = kv.second;
		if(run.pid <= 0){
			continue;
		}
		int status = 0;
		bool leaderGone = false;
		if(forkServer){
			int code = 0;
			int ended = forkServer->web_poll(run.pid, code);
			if(ended == 1){
				leaderGone = true;
				run.i32ExitCode = code;
			}else if(ended < 0){
				leaderGone = true;		// helper gone, the group check below still works
			}
		}else{
			pid_t got = waitpid(run.pid, &status, WNOHANG);
			if(got == run.pid){
				leaderGone = true;
				run.i32ExitCode = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
			}else if(got < 0){
				leaderGone = true;		// somebody else reaped it
			}
		}
		if(run.state == eWebState::Running && leaderGone){
			run.state = eWebState::Exited;
			run.pid = -1;
		}else if(run.state == eWebState::Stopping){
			// the leader can end while ros2 launch children are still shutting down
			if(leaderGone && !groupAlive(run.pid)){
				run.state = eWebState::Stopped;
				run.pid = -1;
				continue;
			}
			const double waited = now - run.f64StopAt;
			if(waited >= cfg.f64TermAfter && !run.bTermSent){
				run.bTermSent = true;
				signalGroup(run.pid, SIGTERM);
			}
			if(waited >= cfg.f64KillAfter && !run.bKillSent){
				run.bKillSent = true;
				signalGroup(run.pid, SIGKILL);
			}
		}
	}

	// 2. start the profiles that waited for conflicts or required profiles
	for(const auto &p : cfg.vProfiles){
		tRun &run = mRuns[p.sName];
		if(run.state != eWebState::Starting){
			continue;
		}
		bool wait = false;
		for(const auto &other : p.vConflicts){
			auto it = mRuns.find(other);
			if(it != mRuns.end() && (it->second.state == eWebState::Running || it->second.state == eWebState::Stopping)){
				wait = true;
			}
		}
		for(const auto &dep : p.vRequires){
			if(!web_isRunning(dep)){
				wait = true;
			}
		}
		if(wait){
			run.f64ReadyAt = -1.0;
			continue;
		}
		if(run.f64ReadyAt < 0.0){
			run.f64ReadyAt = now + (run.bFreshDeps ? cfg.f64RequiresDelay : 0.0);
		}
		if(now >= run.f64ReadyAt){
			if(!spawn(p, run)){
				run.state = eWebState::Exited;
				run.i32ExitCode = 127;
			}
		}
	}
}

void WebProfiles::web_shutdown(){
	for(const auto &p : cfg.vProfiles){
		web_stop(p.sName);
	}
	for(int i = 0; i < 400; i++){		// 20 s at most
		web_tick();
		bool busy = false;
		for(const auto &kv : mRuns){
			if(kv.second.pid > 0){
				busy = true;
			}
		}
		if(!busy){
			return;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}
}

std::string WebProfiles::web_tail(const std::string &name, int lines) const{
	if(!find(name)){
		return "";
	}
	std::ifstream f(cfg.sLogDir + "/" + name + ".log", std::ios::binary);
	if(!f){
		return "";
	}
	f.seekg(0, std::ios::end);
	long size = static_cast<long>(f.tellg());
	long start = size > 200000 ? size - 200000 : 0;
	f.seekg(start);
	std::string text(static_cast<size_t>(size - start), '\0');
	f.read(&text[0], static_cast<std::streamsize>(text.size()));
	// last `lines` lines
	size_t end = text.size();
	if(end > 0 && text[end - 1] == '\n'){
		end--;
	}
	size_t pos = end;
	int count = 0;
	while(pos > 0){
		if(text[pos - 1] == '\n'){
			count++;
			if(count >= lines){
				break;
			}
		}
		pos--;
	}
	return text.substr(pos, end - pos);
}
