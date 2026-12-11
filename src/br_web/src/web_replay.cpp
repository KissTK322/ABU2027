// BR web app Replay page API (bag list, conversion child at nice 19, replay JSON)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

// yaml-cpp
#include <yaml-cpp/yaml.h>

// ROS2 RCLCPP
#include "ament_index_cpp/get_package_prefix.hpp"

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_files.hpp"
#include "br_web/web_replay.hpp"

using json = nlohmann::json;
namespace fs = std::filesystem;

#define REPLAY_NICE 19					// the conversion never takes CPU from the robot nodes
#define REPLAY_ERR_MAX 400				// bytes of the converter message kept

WebReplay::WebReplay(const tWebConfig &config, WebProfiles *p) : cfg(config), profiles(p){
	sDir = cfg.sBagsDir.empty() ? web_expandHome("~/bags") : cfg.sBagsDir;
	sBin = cfg.sReplayBin;
	if(sBin.empty()){
		try{
			sBin = ament_index_cpp::get_package_prefix("br_web") + "/lib/br_web/br_replay_convert";
		}catch(const std::exception &){
			// not installed: converting answers 503
		}
	}
}

WebReplay::~WebReplay(){
	{
		std::lock_guard<std::mutex> lock(mtx);
		for(auto &kv : mJobs){
			if(kv.second.sState == "converting" && kv.second.pid > 0){
				kill(-kv.second.pid, SIGKILL);
			}
		}
	}
	if(worker.joinable()){
		worker.join();
	}
}

tWebResponse WebReplay::reply(int status, const std::string &body) const{
	tWebResponse r;
	r.i32Status = status;
	r.sBody = body;
	return r;
}

tWebResponse WebReplay::error(int status, const std::string &what) const{
	return reply(status, json{{"error", what}}.dump());
}

// A bag is one folder name inside bags_dir, no path pieces
bool WebReplay::okName(const std::string &name) const{
	if(name.empty() || name.size() > 128 || name[0] == '.'){
		return false;
	}
	for(char c : name){
		if(!(std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-')){
			return false;
		}
	}
	return true;
}

std::string WebReplay::busyReason() const{
	if(profiles){
		for(const char *n : {"fake", "robot"}){
			if(profiles->web_known(n) && profiles->web_active(n)){
				return std::string("the ") + n + " profile is running, stop it first (the conversion would take CPU from the robot)";
			}
		}
	}
	return "";
}

std::string WebReplay::listJson(){
	json out = json::array();
	std::vector<fs::path> dirs;
	std::error_code ec;
	for(const auto &e : fs::directory_iterator(sDir, ec)){
		if(e.is_directory(ec) && okName(e.path().filename().string())){
			dirs.push_back(e.path());
		}
	}
	std::sort(dirs.begin(), dirs.end());
	std::lock_guard<std::mutex> lock(mtx);
	for(const auto &d : dirs){
		const std::string name = d.filename().string();
		if(!fs::exists(d / "metadata.yaml", ec)){
			continue;		// not a bag folder
		}
		json b = json::object();
		b["name"] = name;
		unsigned long long bytes = 0;
		for(const auto &f : fs::recursive_directory_iterator(d, ec)){
			if(f.is_regular_file(ec)){
				bytes += f.file_size(ec);
			}
		}
		b["size"] = bytes;
		b["size_mb"] = std::round(static_cast<double>(bytes) / 1048576.0 * 10.0) / 10.0;
		b["valid"] = false;
		b["duration"] = 0.0;
		b["start"] = 0.0;
		b["messages"] = 0;
		try{
			const YAML::Node info = YAML::LoadFile((d / "metadata.yaml").string())["rosbag2_bagfile_information"];
			b["duration"] = info["duration"]["nanoseconds"].as<double>() * 1e-9;
			b["start"] = info["starting_time"]["nanoseconds_since_epoch"].as<double>() * 1e-9;
			b["messages"] = info["message_count"].as<unsigned long long>();
			b["valid"] = true;
		}catch(const std::exception &){
			// broken metadata: listed, the conversion will say why it fails
		}
		if(b["start"].get<double>() <= 0.0){
			// no start time in the metadata: the date of the file
			struct stat sb;
			if(stat((d / "metadata.yaml").c_str(), &sb) == 0){
				b["start"] = static_cast<double>(sb.st_mtime);
			}
		}
		const std::string outJson = (fs::path(sDir) / (name + ".replay.json")).string();
		std::string state = "new";
		std::string errText;
		auto it = mJobs.find(name);
		if(it != mJobs.end() && (it->second.sState == "converting" || it->second.sState == "error")){
			state = it->second.sState;
			errText = it->second.sError;
		}else if(fs::exists(outJson, ec)){
			state = "ready";
			b["converted_size"] = fs::file_size(outJson, ec);
		}
		b["state"] = state;
		if(!errText.empty()){
			b["error"] = errText;
		}
		out.push_back(b);
	}
	json j;
	j["bags"] = out;
	j["dir"] = sDir;
	j["blocked"] = busyReason();
	j["converting"] = sRunning;
	return j.dump();
}

tWebResponse WebReplay::convert(const std::string &body){
	json in = json::parse(body.empty() ? "{}" : body, nullptr, false);
	if(in.is_discarded() || !in.is_object() || !in.contains("bag") || !in["bag"].is_string()){
		return error(400, "bag (string) is needed");
	}
	const std::string name = in["bag"].get<std::string>();
	if(!okName(name)){
		return error(400, "bad bag name");
	}
	const fs::path dir = fs::path(sDir) / name;
	std::error_code ec;
	if(!fs::is_directory(dir, ec) || !fs::exists(dir / "metadata.yaml", ec)){
		return error(404, "no such bag");
	}
	const std::string busy = busyReason();
	if(!busy.empty()){
		return error(409, busy);
	}
	if(sBin.empty() || !fs::exists(sBin, ec)){
		return error(503, "br_replay_convert is not installed");
	}
	std::lock_guard<std::mutex> lock(mtx);
	if(!sRunning.empty()){
		return error(409, "another bag is being converted (" + sRunning + ")");
	}
	if(worker.joinable()){
		worker.join();
	}
	const std::string outPath = (fs::path(sDir) / (name + ".replay.json")).string();
	std::vector<std::string> a = {sBin, "--bag", dir.string(), "--out", outPath, "--base-link-height", std::to_string(cfg.f64BaseLinkHeight)};
	std::vector<char *> argv;
	for(auto &s : a){
		argv.push_back(&s[0]);
	}
	argv.push_back(nullptr);
	int fds[2];
	if(pipe(fds) != 0){
		return error(500, "pipe failed");
	}
	// the child only uses async-signal-safe calls
	pid_t pid = fork();
	if(pid < 0){
		close(fds[0]);
		close(fds[1]);
		return error(500, "fork failed");
	}
	if(pid == 0){
		setpgid(0, 0);
		setpriority(PRIO_PROCESS, 0, REPLAY_NICE);
		int nul = open("/dev/null", O_RDWR);
		if(nul >= 0){
			dup2(nul, 0);
			dup2(nul, 1);
		}
		dup2(fds[1], 2);
		close(fds[0]);
		close(fds[1]);
		execv(argv[0], argv.data());
		_exit(127);
	}
	setpgid(pid, pid);
	close(fds[1]);
	tWebReplayJob &j = mJobs[name];
	j.sState = "converting";
	j.sError.clear();
	j.pid = pid;
	sRunning = name;
	worker = std::thread(&WebReplay::watch, this, name, pid, fds[0]);
	return reply(200, json{{"ok", true}, {"bag", name}, {"state", "converting"}}.dump());
}

// Reads the child's message, reaps it, sets the state
void WebReplay::watch(std::string name, pid_t pid, int fd){
	std::string text;
	char buf[256];
	ssize_t n;
	while((n = read(fd, buf, sizeof(buf))) > 0){
		if(text.size() < REPLAY_ERR_MAX){
			text.append(buf, static_cast<size_t>(n));
		}
	}
	close(fd);
	int status = 0;
	waitpid(pid, &status, 0);
	while(!text.empty() && (text.back() == '\n' || text.back() == '\r')){
		text.pop_back();
	}
	if(text.size() > REPLAY_ERR_MAX){
		text.resize(REPLAY_ERR_MAX);
	}
	std::lock_guard<std::mutex> lock(mtx);
	tWebReplayJob &j = mJobs[name];
	j.pid = -1;
	if(WIFEXITED(status) && WEXITSTATUS(status) == 0){
		j.sState = "ready";
		j.sError.clear();
	}else{
		j.sState = "error";
		if(!text.empty()){
			j.sError = text;
		}else if(WIFSIGNALED(status)){
			j.sError = "the converter crashed (signal " + std::to_string(WTERMSIG(status)) + "), the bag looks corrupt";
		}else{
			j.sError = "the converter failed";
		}
		std::error_code ec;
		fs::remove((fs::path(sDir) / (name + ".replay.json")).string() + ".tmp", ec);
	}
	sRunning.clear();
}

tWebResponse WebReplay::data(const tWebRequest &req){
	const std::string name = web_queryParam(req.sQuery, "bag");
	if(!okName(name)){
		return error(400, "bad bag name");
	}
	const std::string plain = (fs::path(sDir) / (name + ".replay.json")).string();
	std::error_code ec;
	if(!fs::is_regular_file(plain, ec)){
		return error(404, "this bag is not converted yet");
	}
	tWebResponse r;
	r.i32Status = 200;
	if(req.sAcceptEncoding.find("gzip") != std::string::npos && fs::is_regular_file(plain + ".gz", ec)
			&& web_readFile(plain + ".gz", r.sBody)){
		r.sEncoding = "gzip";
		return r;
	}
	if(!web_readFile(plain, r.sBody)){
		return error(500, "cannot read the replay file");
	}
	return r;
}

bool WebReplay::web_waitIdle(double seconds){
	const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
	while(std::chrono::steady_clock::now() < until){
		{
			std::lock_guard<std::mutex> lock(mtx);
			if(sRunning.empty()){
				return true;
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}
	return false;
}

tWebResponse WebReplay::web_handle(const tWebRequest &req, const std::vector<std::string> &parts){
	const bool get = req.sMethod == "GET";
	const bool post = req.sMethod == "POST";
	if(get && parts.size() == 2 && parts[1] == "bags"){
		return reply(200, listJson());
	}
	if(post && parts.size() == 2 && parts[1] == "convert"){
		return convert(req.sBody);
	}
	if(get && parts.size() == 2 && parts[1] == "data"){
		return data(req);
	}
	return error(404, "not found");
}
