// BR web app tests: br_sim jobs (real child processes, queue, stop, input checks)
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>

#include <signal.h>
#include <unistd.h>

#include <gtest/gtest.h>

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_sim.hpp"

using json = nlohmann::json;
namespace fs = std::filesystem;

// big enough to still run when the test stops it
#define LONG_JOB "{\"scenario\":\"tr_follow_no_opp\",\"runs\":1000,\"sweep\":\"noise.scale=0:1:0.1\"}"

class WebSimTest : public ::testing::Test{
	protected:
		void SetUp() override{
			dir = fs::temp_directory_path() / ("br_web_sim_" + std::to_string(::getpid()));
			fs::remove_all(dir);
			cfg.sSimDir = dir.string();
			sim = std::make_unique<WebSim>(cfg);
		}
		void TearDown() override{
			sim.reset();
			fs::remove_all(dir);
		}

		tWebResponse call(const std::string &method, const std::string &path, const std::string &body = ""){
			tWebRequest r;
			r.sMethod = method;
			r.sPath = "/api/" + path;
			r.sBody = body;
			std::vector<std::string> parts;
			size_t pos = 0;
			while(pos < path.size()){
				size_t slash = path.find('/', pos);
				parts.push_back(path.substr(pos, slash == std::string::npos ? std::string::npos : slash - pos));
				if(slash == std::string::npos){
					break;
				}
				pos = slash + 1;
			}
			return sim->web_handle(r, parts);
		}

		int submit(const std::string &body){
			tWebResponse r = call("POST", "sim/run", body);
			EXPECT_EQ(r.i32Status, 200) << r.sBody;
			return r.i32Status == 200 ? json::parse(r.sBody)["id"].get<int>() : 0;
		}

		json job(int id){
			json jobs = json::parse(call("GET", "sim/jobs").sBody)["jobs"];
			for(const auto &j : jobs){
				if(j["id"].get<int>() == id){
					return j;
				}
			}
			return json();
		}

		bool waitState(int id, const std::string &state, double seconds){
			const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
			while(std::chrono::steady_clock::now() < until){
				if(job(id)["state"] == state){
					return true;
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(30));
			}
			return false;
		}

		fs::path dir;
		tWebConfig cfg;
		std::unique_ptr<WebSim> sim;
};

TEST_F(WebSimTest, ThreeRunJobEndToEnd){
	json sc = json::parse(call("GET", "sim/scenarios").sBody);
	ASSERT_FALSE(sc["scenarios"].empty());
	EXPECT_NE(std::find(sc["scenarios"].begin(), sc["scenarios"].end(), "tr_follow_no_opp"), sc["scenarios"].end());
	EXPECT_EQ(sc["strategies"].size(), 4u);
	EXPECT_FALSE(sc["sweep_keys"].empty());

	int id = submit("{\"scenario\":\"tr_follow_no_opp\",\"strategy\":\"lookahead\",\"engine\":\"planner\",\"runs\":3,\"seed\":1}");
	ASSERT_GT(id, 0);
	ASSERT_TRUE(waitState(id, "done", 60.0)) << job(id).dump();

	tWebResponse r = call("GET", "sim/result/" + std::to_string(id));
	ASSERT_EQ(r.i32Status, 200) << r.sBody;
	json res = json::parse(r.sBody);
	EXPECT_EQ(res["summary"]["runs"].get<int>(), 3);
	EXPECT_EQ(res["summary"]["scenario"], "tr_follow_no_opp");
	EXPECT_EQ(res["summary"]["violations"].get<int>(), 0);
	EXPECT_GT(res["summary"]["score"]["mean"].get<double>(), 0.0);
	EXPECT_EQ(res["hist"]["n"].get<int>(), 3);
	int total = 0;
	for(const auto &c : res["hist"]["counts"]){
		total += c.get<int>();
	}
	EXPECT_EQ(total, 3);
	ASSERT_FALSE(res["timeline"].empty());
	EXPECT_EQ(res["timeline"][0]["run"].get<int>(), 0);
	EXPECT_TRUE(res["timeline"][0].contains("action"));
	EXPECT_GT(job(id)["elapsed"].get<double>(), 0.0);
}

TEST_F(WebSimTest, SweepJob){
	int id = submit("{\"scenario\":\"tr_follow_no_opp\",\"runs\":3,\"sweep\":\"planner.depth=1:2:1\"}");
	ASSERT_TRUE(waitState(id, "done", 60.0)) << job(id).dump();
	json res = json::parse(call("GET", "sim/result/" + std::to_string(id)).sBody);
	ASSERT_EQ(res["summary"]["sweep"].size(), 2u);
	EXPECT_EQ(res["summary"]["sweep"][1]["params"]["planner.depth"].get<int>(), 2);
	EXPECT_EQ(res["hist"]["counts"].size(), 2u);
}

TEST_F(WebSimTest, SecondJobQueuesThenRuns){
	int a = submit(LONG_JOB);
	int b = submit("{\"scenario\":\"tr_follow_no_opp\",\"runs\":3}");
	ASSERT_TRUE(waitState(a, "running", 10.0));
	EXPECT_EQ(job(b)["state"], "queued");
	EXPECT_EQ(call("GET", "sim/result/" + std::to_string(b)).i32Status, 409);
	call("POST", "sim/stop");
	EXPECT_TRUE(waitState(a, "stopped", 10.0));
	EXPECT_TRUE(waitState(b, "done", 60.0));
}

TEST_F(WebSimTest, QueueIsLimited){
	int first = submit(LONG_JOB);
	ASSERT_TRUE(waitState(first, "running", 10.0));
	std::vector<int> ids;
	for(int i = 0; i < WEB_SIM_MAX_QUEUE; i++){
		ids.push_back(submit(LONG_JOB));
	}
	EXPECT_EQ(call("POST", "sim/run", LONG_JOB).i32Status, 409);
	// a queued job can be cancelled by id
	call("POST", "sim/stop", "{\"id\":" + std::to_string(ids.back()) + "}");
	EXPECT_EQ(job(ids.back())["state"], "stopped");
	EXPECT_EQ(call("POST", "sim/run", LONG_JOB).i32Status, 200);
	for(int id : ids){
		call("POST", "sim/stop", "{\"id\":" + std::to_string(id) + "}");
	}
	call("POST", "sim/stop");
}

TEST_F(WebSimTest, StopKillsChildNoZombie){
	int id = submit(LONG_JOB);
	ASSERT_TRUE(waitState(id, "running", 10.0));
	long pid = job(id)["pid"].get<long>();
	ASSERT_GT(pid, 1);

	// field 19 of /proc/<pid>/stat is the nice value
	std::ifstream stat("/proc/" + std::to_string(pid) + "/stat");
	std::string all((std::istreambuf_iterator<char>(stat)), std::istreambuf_iterator<char>());
	const size_t close = all.rfind(')');
	ASSERT_NE(close, std::string::npos);
	std::istringstream rest(all.substr(close + 2));
	std::string field;
	for(int i = 3; i <= 19; i++){
		rest >> field;
	}
	EXPECT_EQ(field, "19");

	json r = json::parse(call("POST", "sim/stop").sBody);
	EXPECT_TRUE(r["stopped"].get<bool>());
	ASSERT_TRUE(waitState(id, "stopped", 10.0));
	// reaped: kill(pid, 0) fails with ESRCH, a zombie would still answer
	EXPECT_EQ(kill(static_cast<pid_t>(pid), 0), -1);
	EXPECT_EQ(errno, ESRCH);
	EXPECT_FALSE(json::parse(call("POST", "sim/stop").sBody)["stopped"].get<bool>());
}

TEST_F(WebSimTest, BadInputIsRejected){
	const char *bad[] = {
		"not json",
		"[]",
		"{}",
		"{\"scenario\":\"../tr_follow_no_opp\"}",
		"{\"scenario\":\"../../etc/passwd\"}",
		"{\"scenario\":\"/etc/passwd\"}",
		"{\"scenario\":\"tr_follow_no_opp/../tr_follow_no_opp\"}",
		"{\"scenario\":\"tr_follow_no_opp.yaml\"}",
		"{\"scenario\":\"nope\"}",
		"{\"scenario\":5}",
		"{\"scenario\":\"tr_follow_no_opp\",\"runs\":0}",
		"{\"scenario\":\"tr_follow_no_opp\",\"runs\":2001}",
		"{\"scenario\":\"tr_follow_no_opp\",\"runs\":\"10\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"runs\":1.5}",
		"{\"scenario\":\"tr_follow_no_opp\",\"strategy\":\"greedy; rm -rf /\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"engine\":\"gpu\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"seed\":-1}",
		"{\"scenario\":\"tr_follow_no_opp\",\"depth\":99}",
		"{\"scenario\":\"tr_follow_no_opp\",\"sweep\":\"evil=1:2:1\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"sweep\":\"planner.depth=1:2\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"sweep\":\"planner.depth=1:2:0\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"sweep\":\"planner.depth=a|b\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"sweep\":\"noise.scale=0:100:0.1\"}",
		"{\"scenario\":\"tr_follow_no_opp\",\"runs\":2000,\"sweep\":\"noise.scale=0:1:0.1\"}"
	};
	for(const char *body : bad){
		EXPECT_EQ(call("POST", "sim/run", body).i32Status, 400) << body;
	}
	EXPECT_EQ(call("GET", "sim/result/..").i32Status, 400);
	EXPECT_EQ(call("GET", "sim/result/99").i32Status, 404);
	EXPECT_EQ(call("GET", "sim/nothing").i32Status, 404);
	EXPECT_EQ(call("POST", "sim/stop", "{\"id\":\"x\"}").i32Status, 400);
	EXPECT_TRUE(json::parse(call("GET", "sim/jobs").sBody)["jobs"].empty());
}

TEST_F(WebSimTest, FailedJobShowsError){
	// two threads is fine, a scenario file that is not a scenario makes br_sim exit 1
	fs::path scen = dir / "scen";
	fs::create_directories(scen);
	std::ofstream(scen / "broken.yaml") << "not: [a scenario\n";
	tWebConfig c = cfg;
	c.sSimDir = (dir / "jobs").string();
	c.sSimScenarioDir = scen.string();
	WebSim other(c);
	tWebRequest r;
	r.sMethod = "POST";
	r.sPath = "/api/sim/run";
	r.sBody = "{\"scenario\":\"broken\",\"runs\":3}";
	tWebResponse resp = other.web_handle(r, {"sim", "run"});
	ASSERT_EQ(resp.i32Status, 200) << resp.sBody;
	ASSERT_TRUE(other.web_waitIdle(30.0));
	r.sMethod = "GET";
	r.sBody = "";
	json jobs = json::parse(other.web_handle(r, {"sim", "jobs"}).sBody)["jobs"];
	ASSERT_EQ(jobs.size(), 1u);
	EXPECT_EQ(jobs[0]["state"], "failed");
	EXPECT_FALSE(jobs[0]["error"].get<std::string>().empty());
	EXPECT_EQ(other.web_handle(r, {"sim", "result", "1"}).i32Status, 409);
}
