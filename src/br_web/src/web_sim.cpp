// BR web app simulation jobs (br_sim children at nice 19, one at a time, small queue)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

// ROS2 RCLCPP
#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_sim.hpp"

using json = nlohmann::json;
namespace fs = std::filesystem;

#define SIM_NICE 19					// the sim never takes CPU from the robot nodes
#define SIM_LOOP_TIME_MIL 100		// reap / start period of the worker
#define SIM_KILL_AFTER 2.0			// s from SIGTERM to SIGKILL on stop
#define SIM_MAX_WORK 20000			// runs * sweep points
#define SIM_HIST_BINS 20
#define SIM_MAX_TIMELINE 3000		// rows of run 1 sent to the page

static const char *SIM_STRATEGIES[] = {"script", "script+greedy", "greedy", "lookahead"};
static const char *SIM_ENGINES[] = {"planner", "bt"};

static double web_simUnixNow(){
	return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// Runs argv (no shell), returns the stdout text
static std::string web_simCapture(const std::vector<std::string> &args){
	int fds[2];
	if(args.empty() || pipe(fds) != 0){
		return "";
	}
	std::vector<char *> argv;
	for(const auto &a : args){
		argv.push_back(const_cast<char *>(a.c_str()));
	}
	argv.push_back(nullptr);
	pid_t pid = fork();
	if(pid == 0){
		dup2(fds[1], 1);
		close(fds[0]);
		close(fds[1]);
		int nul = open("/dev/null", O_WRONLY);
		dup2(nul, 2);
		execv(argv[0], argv.data());
		_exit(127);
	}
	close(fds[1]);
	std::string out;
	if(pid > 0){
		char buf[1024];
		ssize_t n;
		while((n = read(fds[0], buf, sizeof(buf))) > 0){
			out.append(buf, static_cast<size_t>(n));
		}
		int status = 0;
		waitpid(pid, &status, 0);
	}
	close(fds[0]);
	return out;
}

static std::string web_simReadFile(const std::string &path){
	std::ifstream f(path, std::ios::binary);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

// Whole string must be a finite number
static bool web_simNumber(const std::string &s, double &v){
	if(s.empty() || s.size() > 24){
		return false;
	}
	char *end = nullptr;
	v = std::strtod(s.c_str(), &end);
	return end == s.c_str() + s.size() && std::isfinite(v) && std::fabs(v) < 1e6;
}

static std::vector<std::string> web_simSplit(const std::string &s, char sep){
	std::vector<std::string> out;
	std::stringstream ss(s);
	std::string item;
	while(std::getline(ss, item, sep)){
		out.push_back(item);
	}
	return out;
}

// One CSV line, quotes allowed (the timeline writes quoted fields)
static std::vector<std::string> web_simCsvLine(const std::string &line){
	std::vector<std::string> out;
	std::string cur;
	bool quoted = false;
	for(size_t i = 0; i < line.size(); i++){
		const char c = line[i];
		if(quoted){
			if(c == '"' && i + 1 < line.size() && line[i + 1] == '"'){
				cur += '"';
				i++;
			}else if(c == '"'){
				quoted = false;
			}else{
				cur += c;
			}
		}else if(c == '"'){
			quoted = true;
		}else if(c == ','){
			out.push_back(cur);
			cur.clear();
		}else if(c != '\r'){
			cur += c;
		}
	}
	out.push_back(cur);
	return out;
}

WebSim::WebSim(const tWebConfig &config) : cfg(config){
	sDir = cfg.sSimDir.empty() ? web_expandHome("~/.ros/br_web/sim") : cfg.sSimDir;
	sBin = cfg.sSimBin;
	sScenarioDir = cfg.sSimScenarioDir;
	try{
		if(sBin.empty()){
			sBin = ament_index_cpp::get_package_prefix("br_sim") + "/lib/br_sim/br_sim";
		}
		if(sScenarioDir.empty()){
			sScenarioDir = ament_index_cpp::get_package_share_directory("br_sim") + "/scenarios";
		}
	}catch(const std::exception &){
		// br_sim not installed: the page shows an empty scenario list
	}
	std::error_code ec;
	fs::create_directories(sDir, ec);
	if(!sBin.empty()){
		for(const auto &k : web_simSplit(web_simCapture({sBin, "--list-sweep-keys"}), '\n')){
			if(!k.empty()){
				sSweepKeys.insert(k);
			}
		}
	}
	loadOld();
	worker = std::thread(&WebSim::loop, this);
}

WebSim::~WebSim(){
	{
		std::lock_guard<std::mutex> lock(mtx);
		bQuit = true;
		for(auto &kv : mJobs){
			if(kv.second.sState == "running" && kv.second.pid > 0){
				kill(-kv.second.pid, SIGKILL);
			}
		}
	}
	cv.notify_all();
	worker.join();
	// reap what was killed
	for(auto &kv : mJobs){
		if(kv.second.sState == "running" && kv.second.pid > 0){
			int status = 0;
			waitpid(kv.second.pid, &status, 0);
		}
	}
}

tWebResponse WebSim::reply(int status, const std::string &body) const{
	tWebResponse r;
	r.i32Status = status;
	r.sBody = body;
	return r;
}

tWebResponse WebSim::error(int status, const std::string &what) const{
	return reply(status, json{{"error", what}}.dump());
}

std::vector<std::string> WebSim::listScenarios() const{
	std::vector<std::string> names;
	std::error_code ec;
	for(const auto &e : fs::directory_iterator(sScenarioDir, ec)){
		if(e.is_regular_file() && e.path().extension() == ".yaml"){
			names.push_back(e.path().stem().string());
		}
	}
	std::sort(names.begin(), names.end());
	return names;
}

std::string WebSim::scenariosJson(){
	json j;
	j["scenarios"] = listScenarios();
	j["strategies"] = std::vector<std::string>(std::begin(SIM_STRATEGIES), std::end(SIM_STRATEGIES));
	j["engines"] = std::vector<std::string>(std::begin(SIM_ENGINES), std::end(SIM_ENGINES));
	j["sweep_keys"] = std::vector<std::string>(sSweepKeys.begin(), sSweepKeys.end());
	j["max_runs"] = WEB_SIM_MAX_RUNS;
	j["max_queue"] = WEB_SIM_MAX_QUEUE;
	j["threads"] = cfg.i32SimThreads;
	return j.dump();
}

// key=a:b:step or key=v1|v2|v3, axes separated by commas (same text br_sim takes)
bool WebSim::checkSweep(const std::string &spec, int &points, std::string &err) const{
	points = 1;
	if(spec.size() > 300){
		err = "sweep is too long";
		return false;
	}
	for(const auto &item : web_simSplit(spec, ',')){
		const size_t eq = item.find('=');
		if(eq == std::string::npos || sSweepKeys.count(item.substr(0, eq)) == 0){
			err = "unknown sweep key (see /api/sim/scenarios)";
			return false;
		}
		const std::string rest = item.substr(eq + 1);
		int n = 0;
		if(rest.find(':') != std::string::npos){
			const auto p = web_simSplit(rest, ':');
			double lo, hi, st;
			if(p.size() != 3 || !web_simNumber(p[0], lo) || !web_simNumber(p[1], hi) || !web_simNumber(p[2], st)
					|| st <= 0.0 || hi < lo){
				err = "bad sweep range, expected key=a:b:step";
				return false;
			}
			n = static_cast<int>(std::floor((hi - lo) / st + 1e-9)) + 1;
		}else{
			for(const auto &v : web_simSplit(rest, '|')){
				double x;
				if(!web_simNumber(v, x)){
					err = "bad sweep value, expected key=v1|v2";
					return false;
				}
				n++;
			}
		}
		if(n < 1 || n > WEB_SIM_MAX_POINTS){
			err = "too many sweep points";
			return false;
		}
		points *= n;
		if(points > WEB_SIM_MAX_POINTS){
			err = "too many sweep points";
			return false;
		}
	}
	return true;
}

tWebResponse WebSim::submit(const std::string &body){
	json b = json::parse(body, nullptr, false);
	if(b.is_discarded() || !b.is_object()){
		return error(400, "bad json");
	}
	tWebSimJob j;

	if(!b.contains("scenario") || !b["scenario"].is_string()){
		return error(400, "scenario missing");
	}
	j.sScenario = b["scenario"].get<std::string>();
	const auto names = listScenarios();
	if(std::find(names.begin(), names.end(), j.sScenario) == names.end()){
		return error(400, "unknown scenario");
	}

	j.sStrategy = "lookahead";
	if(b.contains("strategy")){
		if(!b["strategy"].is_string()){
			return error(400, "strategy must be a string");
		}
		j.sStrategy = b["strategy"].get<std::string>();
	}
	if(std::find(std::begin(SIM_STRATEGIES), std::end(SIM_STRATEGIES), j.sStrategy) == std::end(SIM_STRATEGIES)){
		return error(400, "unknown strategy");
	}

	j.sEngine = "planner";
	if(b.contains("engine")){
		if(!b["engine"].is_string()){
			return error(400, "engine must be a string");
		}
		j.sEngine = b["engine"].get<std::string>();
	}
	if(std::find(std::begin(SIM_ENGINES), std::end(SIM_ENGINES), j.sEngine) == std::end(SIM_ENGINES)){
		return error(400, "unknown engine");
	}

	if(b.contains("depth") && !b["depth"].is_null()){
		if(!b["depth"].is_number_integer() || b["depth"].get<long long>() < 0 || b["depth"].get<long long>() > 8){
			return error(400, "depth must be 0..8");
		}
		j.i32Depth = b["depth"].get<int>();
	}

	j.i32Runs = 100;
	if(b.contains("runs")){
		if(!b["runs"].is_number_integer() || b["runs"].get<long long>() < 1 || b["runs"].get<long long>() > WEB_SIM_MAX_RUNS){
			return error(400, "runs must be 1..2000");
		}
		j.i32Runs = b["runs"].get<int>();
	}

	if(b.contains("seed")){
		if(!b["seed"].is_number_integer() || b["seed"].get<long long>() < 0 || b["seed"].get<long long>() > 4294967295LL){
			return error(400, "seed must be 0..4294967295");
		}
		j.u64Seed = b["seed"].get<unsigned long>();
	}

	if(b.contains("sweep") && !b["sweep"].is_null()){
		if(!b["sweep"].is_string()){
			return error(400, "sweep must be a string");
		}
		j.sSweep = b["sweep"].get<std::string>();
		if(!j.sSweep.empty()){
			std::string err;
			if(!checkSweep(j.sSweep, j.i32Points, err)){
				return error(400, err);
			}
			if(static_cast<long>(j.i32Points) * j.i32Runs > SIM_MAX_WORK){
				return error(400, "runs x sweep points is above " + std::to_string(SIM_MAX_WORK));
			}
		}
	}

	if(sBin.empty() || !fs::exists(sBin)){
		return error(503, "br_sim is not installed");
	}

	std::lock_guard<std::mutex> lock(mtx);
	if(static_cast<int>(qWait.size()) >= WEB_SIM_MAX_QUEUE){
		return error(409, "queue is full");
	}
	j.i32Id = i32NextId++;
	j.sDir = sDir + "/" + std::to_string(j.i32Id);
	std::error_code ec;
	fs::create_directories(j.sDir, ec);
	if(ec){
		return error(500, "cannot create " + j.sDir);
	}
	j.f64Submitted = web_simUnixNow();
	mJobs[j.i32Id] = j;
	qWait.push_back(j.i32Id);
	cv.notify_all();
	return reply(200, json{{"id", j.i32Id}}.dump());
}

std::string WebSim::jobJson(const tWebSimJob &j) const{
	json o;
	o["id"] = j.i32Id;
	o["state"] = j.sState;
	o["scenario"] = j.sScenario;
	o["strategy"] = j.sStrategy;
	o["engine"] = j.sEngine;
	o["depth"] = j.i32Depth >= 0 ? json(j.i32Depth) : json(nullptr);
	o["runs"] = j.i32Runs;
	o["seed"] = j.u64Seed;
	o["sweep"] = j.sSweep;
	o["points"] = j.i32Points;
	o["pid"] = j.pid > 0 ? json(static_cast<long>(j.pid)) : json(nullptr);
	o["submitted"] = j.f64Submitted;
	o["progress"] = nullptr;		// br_sim reports nothing while it runs
	double elapsed = j.f64Elapsed;
	if(j.sState == "running"){
		elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - j.tStart).count();
	}
	o["elapsed"] = elapsed;
	o["error"] = j.sError;
	return o.dump();
}

std::string WebSim::jobsJson(){
	std::lock_guard<std::mutex> lock(mtx);
	json out = json::array();
	for(auto it = mJobs.rbegin(); it != mJobs.rend(); ++it){
		out.push_back(json::parse(jobJson(it->second)));
	}
	return json{{"jobs", out}}.dump();
}

tWebResponse WebSim::resultJson(const std::string &id){
	if(id.empty() || id.size() > 9 || id.find_first_not_of("0123456789") != std::string::npos){
		return error(400, "bad id");
	}
	tWebSimJob j;
	{
		std::lock_guard<std::mutex> lock(mtx);
		auto it = mJobs.find(std::atoi(id.c_str()));
		if(it == mJobs.end()){
			return error(404, "no such job");
		}
		j = it->second;
	}
	if(j.sState != "done"){
		return error(409, "job is " + j.sState);
	}
	json out;
	out["job"] = json::parse(jobJson(j));
	out["summary"] = json::parse(web_simReadFile(j.sDir + "/out.json"), nullptr, false);

	// score histogram (a sweep gets one row of counts per point)
	{
		std::ifstream f(j.sDir + "/scores.csv");
		std::string line;
		std::getline(f, line);
		const bool sweep = !j.sSweep.empty();
		std::vector<std::pair<int, double>> scores;
		while(std::getline(f, line)){
			const auto c = web_simCsvLine(line);
			if(c.size() > 2){
				scores.push_back({sweep ? std::atoi(c[0].c_str()) : 0, std::atof(c[2].c_str())});
			}
		}
		double lo = 0.0, hi = 0.0;
		for(size_t i = 0; i < scores.size(); i++){
			lo = i ? std::min(lo, scores[i].second) : scores[i].second;
			hi = i ? std::max(hi, scores[i].second) : scores[i].second;
		}
		const int rows = sweep ? j.i32Points : 1;
		std::vector<std::vector<int>> counts(static_cast<size_t>(rows), std::vector<int>(SIM_HIST_BINS, 0));
		const double width = (hi - lo) / SIM_HIST_BINS;
		for(const auto &s : scores){
			int bin = width > 0.0 ? static_cast<int>((s.second - lo) / width) : 0;
			bin = std::max(0, std::min(bin, SIM_HIST_BINS - 1));
			if(s.first >= 0 && s.first < rows){
				counts[static_cast<size_t>(s.first)][static_cast<size_t>(bin)]++;
			}
		}
		out["hist"] = {{"min", lo}, {"max", hi}, {"bins", SIM_HIST_BINS}, {"n", scores.size()},
			{"counts", sweep ? json(counts) : json(counts[0])}};
	}

	// timeline of run 1 (single runs only)
	out["timeline"] = json::array();
	{
		std::ifstream f(j.sDir + "/timeline.csv");
		std::string line;
		std::getline(f, line);
		int rows = 0;
		while(std::getline(f, line) && rows < SIM_MAX_TIMELINE){
			const auto c = web_simCsvLine(line);
			if(c.size() < 8){
				continue;
			}
			out["timeline"].push_back({{"run", std::atoi(c[0].c_str())}, {"t", std::atof(c[1].c_str())}, {"actor", c[2]},
				{"action", c[3]}, {"poi", c[4]}, {"duration", std::atof(c[5].c_str())},
				{"success", c[6] == "1"}, {"score_after", std::atoi(c[7].c_str())}});
			rows++;
		}
	}
	return reply(200, out.dump());
}

tWebResponse WebSim::stop(const std::string &body){
	int id = 0;
	if(!body.empty()){
		json b = json::parse(body, nullptr, false);
		if(b.is_discarded() || !b.is_object()){
			return error(400, "bad json");
		}
		if(b.contains("id")){
			if(!b["id"].is_number_integer()){
				return error(400, "id must be a number");
			}
			id = b["id"].get<int>();
		}
	}
	std::lock_guard<std::mutex> lock(mtx);
	if(id == 0){
		id = i32Running;		// no id: the running job
	}
	auto it = mJobs.find(id);
	if(it == mJobs.end()){
		return reply(200, json{{"ok", true}, {"stopped", false}}.dump());
	}
	tWebSimJob &j = it->second;
	if(j.sState == "queued"){
		qWait.erase(std::remove(qWait.begin(), qWait.end(), id), qWait.end());
		j.sState = "stopped";
		saveMeta(j);
	}else if(j.sState == "running" && !j.bStopAsked){
		j.bStopAsked = true;
		j.tEnd = std::chrono::steady_clock::now();		// time of the SIGTERM
		kill(-j.pid, SIGTERM);
	}else{
		return reply(200, json{{"ok", true}, {"stopped", false}}.dump());
	}
	return reply(200, json{{"ok", true}, {"stopped", true}, {"id", id}}.dump());
}

tWebResponse WebSim::web_handle(const tWebRequest &req, const std::vector<std::string> &parts){
	const bool get = req.sMethod == "GET";
	const bool post = req.sMethod == "POST";
	if(get && parts.size() == 2 && parts[1] == "scenarios"){
		return reply(200, scenariosJson());
	}
	if(post && parts.size() == 2 && parts[1] == "run"){
		return submit(req.sBody);
	}
	if(get && parts.size() == 2 && parts[1] == "jobs"){
		return reply(200, jobsJson());
	}
	if(get && parts.size() == 3 && parts[1] == "result"){
		return resultJson(parts[2]);
	}
	if(post && parts.size() == 2 && parts[1] == "stop"){
		return stop(req.sBody);
	}
	return error(404, "not found");
}

// Called with the lock held
bool WebSim::spawn(tWebSimJob &j){
	std::vector<std::string> a = {sBin, "--scenario", sScenarioDir + "/" + j.sScenario + ".yaml", "--strategy", j.sStrategy,
		"--runs", std::to_string(j.i32Runs), "--seed", std::to_string(j.u64Seed), "--engine", j.sEngine,
		"--threads", std::to_string(std::max(1, cfg.i32SimThreads)), "--out", j.sDir + "/out.json",
		"--scores", j.sDir + "/scores.csv"};
	if(j.i32Depth >= 0){
		a.push_back("--depth");
		a.push_back(std::to_string(j.i32Depth));
	}
	if(j.sSweep.empty()){
		a.push_back("--timeline");
		a.push_back(j.sDir + "/timeline.csv");
		a.push_back("--timeline-runs");
		a.push_back("1");
	}else{
		a.push_back("--sweep");
		a.push_back(j.sSweep);
	}
	a.push_back("--quiet");
	std::vector<char *> argv;
	for(auto &s : a){
		argv.push_back(&s[0]);
	}
	argv.push_back(nullptr);
	const std::string logPath = j.sDir + "/log.txt";

	// the child only uses async-signal-safe calls
	pid_t pid = fork();
	if(pid < 0){
		return false;
	}
	if(pid == 0){
		setpgid(0, 0);
		setpriority(PRIO_PROCESS, 0, SIM_NICE);
		int nul = open("/dev/null", O_RDONLY);
		int log = open(logPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if(nul >= 0){
			dup2(nul, 0);
		}
		if(log >= 0){
			dup2(log, 1);
			dup2(log, 2);
		}
		execv(argv[0], argv.data());
		_exit(127);
	}
	setpgid(pid, pid);
	j.pid = pid;
	return true;
}

void WebSim::finish(tWebSimJob &j, int status){
	j.tEnd = std::chrono::steady_clock::now();
	j.f64Elapsed = std::chrono::duration<double>(j.tEnd - j.tStart).count();
	const bool ok = WIFEXITED(status) && WEXITSTATUS(status) == 0 && fs::exists(j.sDir + "/out.json");
	if(j.bStopAsked){
		j.sState = "stopped";
	}else if(ok){
		j.sState = "done";
	}else{
		j.sState = "failed";
		std::string log = web_simReadFile(j.sDir + "/log.txt");
		while(!log.empty() && (log.back() == '\n' || log.back() == ' ')){
			log.pop_back();
		}
		const size_t nl = log.rfind('\n');
		j.sError = nl == std::string::npos ? log : log.substr(nl + 1);
		if(WIFSIGNALED(status)){
			j.sError += " (signal " + std::to_string(WTERMSIG(status)) + ")";
		}
		if(j.sError.empty()){
			j.sError = "br_sim exited with " + std::to_string(WIFEXITED(status) ? WEXITSTATUS(status) : -1);
		}
	}
	j.pid = -1;
	saveMeta(j);
}

void WebSim::saveMeta(const tWebSimJob &j) const{
	std::ofstream f(j.sDir + "/meta.json");
	f << jobJson(j);
}

void WebSim::loadOld(){
	std::error_code ec;
	for(const auto &e : fs::directory_iterator(sDir, ec)){
		const std::string name = e.path().filename().string();
		if(name.empty() || name.size() > 9 || name.find_first_not_of("0123456789") != std::string::npos){
			continue;
		}
		json m = json::parse(web_simReadFile(e.path().string() + "/meta.json"), nullptr, false);
		tWebSimJob j;
		j.i32Id = std::atoi(name.c_str());
		i32NextId = std::max(i32NextId, j.i32Id + 1);
		if(m.is_discarded() || !m.is_object()){
			continue;
		}
		j.sState = m.value("state", "failed");
		if(j.sState == "queued" || j.sState == "running"){
			j.sState = "failed";
			j.sError = "server restarted";
		}
		j.sScenario = m.value("scenario", "");
		j.sStrategy = m.value("strategy", "");
		j.sEngine = m.value("engine", "");
		j.sSweep = m.value("sweep", "");
		j.i32Depth = m.contains("depth") && m["depth"].is_number_integer() ? m["depth"].get<int>() : -1;
		j.i32Runs = m.value("runs", 0);
		j.u64Seed = m.value("seed", 1UL);
		j.i32Points = m.value("points", 1);
		j.f64Submitted = m.value("submitted", 0.0);
		j.f64Elapsed = m.value("elapsed", 0.0);
		if(j.sError.empty()){
			j.sError = m.value("error", "");
		}
		j.sDir = e.path().string();
		mJobs[j.i32Id] = j;
	}
	trim();
}

// Drops the oldest finished jobs and their folders
void WebSim::trim(){
	int finished = 0;
	for(const auto &kv : mJobs){
		if(kv.second.sState != "queued" && kv.second.sState != "running"){
			finished++;
		}
	}
	for(auto it = mJobs.begin(); it != mJobs.end() && finished > WEB_SIM_KEEP_JOBS;){
		if(it->second.sState != "queued" && it->second.sState != "running"){
			std::error_code ec;
			fs::remove_all(it->second.sDir, ec);
			it = mJobs.erase(it);
			finished--;
		}else{
			++it;
		}
	}
}

void WebSim::tick(){
	if(i32Running != 0){
		tWebSimJob &j = mJobs[i32Running];
		int status = 0;
		pid_t got = waitpid(j.pid, &status, WNOHANG);
		if(got == j.pid){
			finish(j, status);
			i32Running = 0;
			trim();
		}else if(got < 0 && errno != EINTR){
			finish(j, 0);
			i32Running = 0;
		}else if(j.bStopAsked && !j.bKillSent
				&& std::chrono::duration<double>(std::chrono::steady_clock::now() - j.tEnd).count() > SIM_KILL_AFTER){
			kill(-j.pid, SIGKILL);
			j.bKillSent = true;
		}
	}
	while(i32Running == 0 && !qWait.empty()){
		const int id = qWait.front();
		qWait.pop_front();
		tWebSimJob &j = mJobs[id];
		j.tStart = std::chrono::steady_clock::now();
		if(spawn(j)){
			j.sState = "running";
			i32Running = id;
		}else{
			j.sState = "failed";
			j.sError = "fork failed";
			saveMeta(j);
		}
	}
}

void WebSim::loop(){
	std::unique_lock<std::mutex> lock(mtx);
	while(!bQuit){
		tick();
		cv.wait_for(lock, std::chrono::milliseconds(SIM_LOOP_TIME_MIL));
	}
}

bool WebSim::web_waitIdle(double seconds){
	const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
	while(std::chrono::steady_clock::now() < until){
		{
			std::lock_guard<std::mutex> lock(mtx);
			if(i32Running == 0 && qWait.empty()){
				return true;
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}
	return false;
}
