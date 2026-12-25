// Integration test, runs br_fake.launch.xml as a child process and watches /br
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <dirent.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

// tf2 lib
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// Messages, services
#include <action_msgs/msg/goal_status_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_srvs/srv/trigger.hpp>

// BR messages
#include "br_interfaces/msg/world_state.hpp"
#include "br_interfaces/srv/plan_path.hpp"
#include "br_interfaces/srv/set_world_fact.hpp"

// iRob command message
#include "irob_msgs/msg/irob_cmd_msg.hpp"

// Acceptance: BR reaches the Transfer Area in 60 s of match time and places once
// Poses are well formed, a stale done never completes a goal, plan_path answers
// CPU stays under 3 %, a freeze in the middle of a path stops the robot

using namespace std::chrono_literals;
using WorldState = br_interfaces::msg::WorldState;
using IrobCmdMsg = irob_msgs::msg::IrobCmdMsg;
using PathMsg = nav_msgs::msg::Path;
using GoalStatusArray = action_msgs::msg::GoalStatusArray;
using Trigger = std_srvs::srv::Trigger;

#define TIME_SCALE      4.0
#define LATTICE         0.25
#define STOP_GRACE_SEC  15.0 // ros2 launch needs this long to stop its nodes after SIGINT

// Ramp waypoints of the Blue field spec (drive connector, not cell centres)
static const std::vector<std::pair<double, double> > vRampWps = {{4.75, 3.20}, {3.5, 3.20}, {3.5, -1.10}};

/*
 *
 * Child process: ros2 launch in its own process group
 *
 */

static pid_t pidLaunch = -1;
static std::string sLaunchLog;
static std::string sTrajImpl = "br"; // br or irob, from BR_TEST_TRAJ_IMPL
static std::string sSkipReason;

static void killGroup(int sig){
	if(pidLaunch > 0)
		kill(-pidLaunch, sig);
}

// async-signal-safe: do not leave nodes running when the test dies
static void onFatalSignal(int sig){
	killGroup(SIGKILL);
	signal(sig, SIG_DFL);
	raise(sig);
}

static bool startLaunch(){
	sLaunchLog = ::testing::TempDir() + "br_fake_launch.log";
	const std::vector<std::string> args = {
		"ros2", "launch", "--noninteractive", "br_autonomy", "br_fake.launch.xml",
		"time_scale:=" + std::to_string(TIME_SCALE), "tracker_speed:=1.0", "start_delay:=3.0",
		"team:=blue", "zone:=1", "tracker_start_delay:=0.3", "traj_impl:=" + sTrajImpl
	};
	std::vector<char*> argv;
	for(const auto& a : args)
		argv.push_back(const_cast<char*>(a.c_str()));
	argv.push_back(nullptr);

	pidLaunch = fork();
	if(pidLaunch < 0)
		return false;
	if(pidLaunch == 0){
		setpgid(0, 0);
		prctl(PR_SET_PDEATHSIG, SIGINT);
		const int fdLog = open(sLaunchLog.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
		const int fdNull = open("/dev/null", O_RDONLY);
		dup2(fdNull, 0);
		if(fdLog >= 0){
			dup2(fdLog, 1);
			dup2(fdLog, 2);
		}
		execvp(argv[0], argv.data());
		_exit(127);
	}
	setpgid(pidLaunch, pidLaunch);
	for(int sig : {SIGINT, SIGTERM, SIGHUP, SIGSEGV, SIGABRT})
		signal(sig, onFatalSignal);
	return true;
}

// SIGINT first, SIGKILL after the grace time. True if ros2 launch ended by itself.
static bool stopLaunch(){
	if(pidLaunch <= 0)
		return true;
	killGroup(SIGINT);
	bool bClean = false;
	const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(STOP_GRACE_SEC);
	while(std::chrono::steady_clock::now() < end){
		int status = 0;
		if(waitpid(pidLaunch, &status, WNOHANG) == pidLaunch){
			bClean = true;
			break;
		}
		std::this_thread::sleep_for(50ms);
	}
	killGroup(SIGKILL);
	if(!bClean)
		waitpid(pidLaunch, nullptr, 0);
	pidLaunch = -1;
	return bClean;
}

/*
 *
 * Helpers
 *
 */

static bool onCentre(double v){
	// Cell centres of the ground and L1 grids are one lattice: -5.375 + 0.25 k
	const double k = (v + 5.375) / LATTICE;
	return std::fabs(k - std::round(k)) < 1e-4;
}

static unsigned long cpuTicks(int pid){
	FILE* f = fopen(("/proc/" + std::to_string(pid) + "/stat").c_str(), "r");
	if(!f)
		return 0;
	char buf[1024];
	const size_t n = fread(buf, 1, sizeof(buf) - 1, f);
	fclose(f);
	buf[n] = 0;
	const char* p = strrchr(buf, ')');
	if(!p)
		return 0;
	// fields after comm: state ppid pgrp session tty tpgid flags ... utime stime
	char state;
	unsigned long skip, utime, stime;
	if(sscanf(p + 2, "%c %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu", &state, &skip, &skip, &skip, &skip,
		&skip, &skip, &skip, &skip, &skip, &skip, &utime, &stime) != 13)
		return 0;
	return utime + stime;
}

static int findPid(const std::string& name){
	DIR* d = opendir("/proc");
	if(!d)
		return -1;
	int found = -1;
	while(struct dirent* e = readdir(d)){
		const int pid = atoi(e->d_name);
		if(pid <= 0)
			continue;
		FILE* f = fopen(("/proc/" + std::to_string(pid) + "/cmdline").c_str(), "r");
		if(!f)
			continue;
		char buf[512] = {0};
		const size_t nRead = fread(buf, 1, sizeof(buf) - 1, f);
		fclose(f);
		if(nRead > 0 && std::string(buf).find(name) != std::string::npos){
			found = pid;
			break;
		}
	}
	closedir(d);
	return found;
}

static bool waitFor(std::function<bool()> cond, double timeoutSec){
	const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeoutSec);
	while(std::chrono::steady_clock::now() < end){
		if(cond())
			return true;
		std::this_thread::sleep_for(50ms);
	}
	return cond();
}

struct tPoint{
	double x;
	double y;
	double z;
};

struct tPathSeen{
	PathMsg path;
	std::optional<tPoint> tf; // TF pose when the path arrived
};

static WorldState world; // last /br/world, guarded by the mutex of the fixture

/*
 *
 * Fixture, one launch and one observer node for the whole suite
 *
 */

class BrFake : public ::testing::Test{
	public:
	static void SetUpTestSuite(){
		// Own DDS domain, localhost only: other tests and robots on the network stay out of it
		setenv("ROS_DOMAIN_ID", std::to_string(20 + getpid() % 80).c_str(), 1);
		setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);

		rclcpp::init(0, nullptr);
		node = std::make_shared<rclcpp::Node>("test_br_fake");

		tfBuffer = std::make_unique<tf2_ros::Buffer>(node->get_clock());
		tfListener = std::make_unique<tf2_ros::TransformListener>(*tfBuffer, node, false);

		rclcpp::QoS qosLatched(1);
		qosLatched.reliable().transient_local();
		subWorld = node->create_subscription<WorldState>("/br/world", qosLatched, &BrFake::onWorld);
		subPoses = node->create_subscription<PathMsg>("/br/poses", rclcpp::QoS(20).reliable(), &BrFake::onPoses);
		subStat = node->create_subscription<IrobCmdMsg>("/br/irob_stat", 50, &BrFake::onStat);
		subGoalStatus = node->create_subscription<GoalStatusArray>("/br/mechanism/_action/status", qosLatched, &BrFake::onGoalStatus);
		pubStat = node->create_publisher<IrobCmdMsg>("/br/irob_stat", 10);

		exec = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
		exec->add_node(node);
		spinner = std::thread([](){
			exec->spin();
		});

		const char* envImpl = getenv("BR_TEST_TRAJ_IMPL");
		if(envImpl && std::string(envImpl) == "irob"){
			sTrajImpl = "irob";
			// E12 python node, needs the local patch and these python modules
			if(system("ros2 pkg executables irob_trajectory_maker 2>/dev/null | grep -q irob_trajectory_maker.py") != 0)
				sSkipReason = "irob_trajectory_maker not available";
			for(const std::string sModule : {"numpy", "transforms3d", "ccma"}){
				if(system(("python3 -c 'import " + sModule + "' 2>/dev/null").c_str()) != 0)
					sSkipReason += (sSkipReason.empty() ? "" : ", ") + ("python module " + sModule + " is missing");
			}
		}
		if(!sSkipReason.empty()){
			fprintf(stderr, "skip: %s\n", sSkipReason.c_str()); // gtest on Humble does not print it
			return;
		}

		bLaunched = startLaunch();
	}

	static void TearDownTestSuite(){
		stopLaunch();
		exec->cancel();
		spinner.join();
		exec.reset();
		subWorld.reset();
		subPoses.reset();
		subStat.reset();
		subGoalStatus.reset();
		pubStat.reset();
		tfListener.reset();
		tfBuffer.reset();
		node.reset();
		rclcpp::shutdown();
	}

	void SetUp() override {
		if(!sSkipReason.empty()) GTEST_SKIP() << sSkipReason;
		ASSERT_TRUE(bLaunched) << "could not start ros2 launch";
	}

	static std::optional<tPoint> tfPose(){
		try{
			const auto t = tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
			return tPoint{t.transform.translation.x, t.transform.translation.y, t.transform.translation.z};
		}catch(const tf2::TransformException&){
			return std::nullopt;
		}
	}

	static void onWorld(WorldState::ConstSharedPtr m){
		std::lock_guard<std::mutex> lock(mutex);
		world = *m;
		bWorld = true;
		worldHist.push_back(*m);
	}

	static void onStat(IrobCmdMsg::ConstSharedPtr m){
		std::lock_guard<std::mutex> lock(mutex);
		statLog.push_back({"stat", m->irobcmd});
	}

	// A stale done goes out right away, before the real starting
	static void onPoses(PathMsg::ConstSharedPtr m){
		IrobCmdMsg stale;
		stale.irobcmd = "done";
		{
			std::lock_guard<std::mutex> lock(mutex);
			statLog.push_back({"inject", "done"});
			nInject++;
		}
		pubStat->publish(stale);
		const auto tf = tfPose();
		std::lock_guard<std::mutex> lock(mutex);
		poses.push_back({*m, tf});
		// After a freeze the path is a replan, do not compare with the old goal
		if(poses.size() > 1 && tf && !bAfterFreeze){
			const auto& prev = poses[poses.size() - 2].path.poses.back().pose.position;
			navChecks.push_back(std::hypot(tf->x - prev.x, tf->y - prev.y));
		}
		bAfterFreeze = false;
	}

	static void onGoalStatus(GoalStatusArray::ConstSharedPtr m){
		const auto tf = tfPose();
		std::lock_guard<std::mutex> lock(mutex);
		for(const auto& st : m->status_list){
			if(!goalIds.insert(st.goal_info.goal_id.uuid).second)
				continue;
			if(!poses.empty() && tf){
				const auto& end = poses.back().path.poses.back().pose.position;
				goalChecks.push_back(std::hypot(tf->x - end.x, tf->y - end.y));
				printf("mech goal %zu tf=(%.2f, %.2f) path end=(%.2f, %.2f) status=%d\n",
					goalChecks.size(), tf->x, tf->y, end.x, end.y, st.status);
			}
		}
	}

	template<typename Srv>
	static typename Srv::Response::SharedPtr callService(const std::string& name, typename Srv::Request::SharedPtr req){
		auto cli = node->create_client<Srv>(name);
		if(!cli->wait_for_service(30s))
			return nullptr;
		auto fut = cli->async_send_request(req);
		if(fut.wait_for(10s) != std::future_status::ready)
			return nullptr;
		return fut.get();
	}

	static inline std::shared_ptr<rclcpp::Node> node;
	static inline std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> exec;
	static inline std::thread spinner;
	static inline std::unique_ptr<tf2_ros::Buffer> tfBuffer;
	static inline std::unique_ptr<tf2_ros::TransformListener> tfListener;
	static inline rclcpp::Subscription<WorldState>::SharedPtr subWorld;
	static inline rclcpp::Subscription<PathMsg>::SharedPtr subPoses;
	static inline rclcpp::Subscription<IrobCmdMsg>::SharedPtr subStat;
	static inline rclcpp::Subscription<GoalStatusArray>::SharedPtr subGoalStatus;
	static inline rclcpp::Publisher<IrobCmdMsg>::SharedPtr pubStat;
	static inline bool bLaunched = false;

	static inline std::mutex mutex;
	static inline bool bWorld = false;
	static inline std::vector<WorldState> worldHist;
	static inline std::vector<tPathSeen> poses;
	static inline std::vector<std::pair<std::string, std::string> > statLog;    // stat | inject in arrival order
	static inline std::set<std::array<uint8_t, 16> > goalIds;
	static inline std::vector<double> goalChecks;     // distance to the last path end when a mechanism goal appeared
	static inline std::vector<double> navChecks;      // distance to the previous path end when a new path appeared
	static inline int nInject = 0;
	static inline bool bAfterFreeze = false;
};

/*
 *
 * Tests, in this order (they share one run)
 *
 */

TEST_F(BrFake, PlanPathService){
	auto req = std::make_shared<br_interfaces::srv::PlanPath::Request>();
	req->goal_poi = "transfer";
	auto res = callService<br_interfaces::srv::PlanPath>("/br/plan_path", req);
	ASSERT_TRUE(res) << "plan_path service not available";
	EXPECT_TRUE(res->ok) << res->detail;
	EXPECT_GE(res->path.poses.size(), 2u);
	EXPECT_EQ(res->path.header.frame_id, "map");
	EXPECT_GT(res->est_time_s, 0.0);

	// unknown POI: ok == false, no crash
	auto req2 = std::make_shared<br_interfaces::srv::PlanPath::Request>();
	req2->goal_poi = "no_such_poi";
	auto res2 = callService<br_interfaces::srv::PlanPath>("/br/plan_path", req2);
	ASSERT_TRUE(res2);
	EXPECT_FALSE(res2->ok);
}

TEST_F(BrFake, SetWorldFactCheckedNotInMatchMode){
	auto req = std::make_shared<br_interfaces::srv::SetWorldFact::Request>();
	req->fact_yaml = "bogus: 1";
	auto res = callService<br_interfaces::srv::SetWorldFact>("/br/set_world_fact", req);
	ASSERT_TRUE(res);
	EXPECT_FALSE(res->ok); // unknown key is reported, not applied
}

// Freeze 2 s in the middle of a path, the robot stops, then the match goes on
TEST_F(BrFake, FreezeMidPath){
	auto moving = [](){
					  const auto a = tfPose();
					  std::this_thread::sleep_for(100ms);
					  const auto b = tfPose();
					  return a && b && std::hypot(b->x - a->x, b->y - a->y) > 0.1;
				  };
	ASSERT_TRUE(waitFor(moving, 60.0)) << "the robot never moved";

	auto res = callService<Trigger>("/br/toggle_freeze", std::make_shared<Trigger::Request>());
	ASSERT_TRUE(res);
	EXPECT_EQ(res->message, "frozen");
	{
		std::lock_guard<std::mutex> lock(mutex);
		bAfterFreeze = true;
	}
	std::this_thread::sleep_for(700ms); // the stop has to reach the tracker
	const auto p1 = tfPose();
	std::this_thread::sleep_for(1300ms);
	const auto p2 = tfPose();
	ASSERT_TRUE(p1 && p2);
	EXPECT_LT(std::hypot(p2->x - p1->x, p2->y - p1->y), 0.05) << "the robot kept moving while frozen";

	res = callService<Trigger>("/br/toggle_freeze", std::make_shared<Trigger::Request>());
	ASSERT_TRUE(res);
	EXPECT_EQ(res->message, "running");
}

TEST_F(BrFake, Mission){
	auto done = [](){
					std::lock_guard<std::mutex> lock(mutex);
					if(!bWorld || world.br_tier != 1)
						return false;
					for(const auto& s : world.spots)
						if(s.id == "L1_own_S" && s.height >= 1)
							return true;
					return false;
				};
	ASSERT_TRUE(waitFor(done, 75.0)) << "BR did not place a block on L1_own_S in time, log " << sLaunchLog;

	WorldState w;
	std::vector<WorldState> hist;
	{
		std::lock_guard<std::mutex> lock(mutex);
		w = world;
		hist = worldHist;
	}
	EXPECT_LT(w.match_time, 60.0) << "took more than 60 s of match time";
	EXPECT_EQ(w.br_tier, 1);
	// the BR visited the Transfer Area on L1
	bool bTier1 = false;
	for(const auto& m : hist)
		bTier1 = bTier1 || m.br_tier == 1;
	EXPECT_TRUE(bTier1) << "never in tier 1";
	for(const auto& m : hist)
		EXPECT_FALSE(m.localization_suspect) << "z flagged the tier state at t=" << m.match_time;

	for(const auto& s : w.spots)
		if(s.id == "L1_own_S"){
			EXPECT_GE(s.height, 1);
			EXPECT_EQ(s.layer_type[0], 1); // Earth first
		}
	EXPECT_GT(w.score_estimate, 0);
}

TEST_F(BrFake, PosesContract){
	std::vector<tPathSeen> seen;
	{
		std::lock_guard<std::mutex> lock(mutex);
		seen = poses;
	}
	ASSERT_GE(seen.size(), 2u);
	for(const auto& s : seen){
		const auto& msg = s.path;
		EXPECT_EQ(msg.header.frame_id, "map");
		ASSERT_GE(msg.poses.size(), 2u);
		for(const auto& p : msg.poses)
			EXPECT_EQ(p.header.frame_id, "map");
		if(s.tf){
			const auto& p0 = msg.poses.front().pose.position;
			EXPECT_LT(std::hypot(p0.x - s.tf->x, p0.y - s.tf->y), 0.05) << "first pose is not the TF pose";
		}
		for(size_t i = 1; i + 1 < msg.poses.size(); i++){
			const double x = msg.poses[i].pose.position.x;
			const double y = msg.poses[i].pose.position.y;
			bool bRamp = false;
			for(const auto& r : vRampWps)
				bRamp = bRamp || (std::fabs(x - r.first) < 1e-6 && std::fabs(y - r.second) < 1e-6);
			if(bRamp)
				continue;
			// Straight run into the opening of the Transfer Area and the end of its no turn area
			if(x > 2.12 && x < 2.68 && onCentre(y))
				continue;
			EXPECT_TRUE(onCentre(x) && onCentre(y)) << "interior pose (" << x << ", " << y << ") not on a cell centre";
		}
	}
}

TEST_F(BrFake, StaleDoneDoesNotCompleteAGoal){
	std::vector<std::pair<std::string, std::string> > log;
	std::vector<double> checks, goals;
	int n;
	{
		std::lock_guard<std::mutex> lock(mutex);
		log = statLog;
		checks = navChecks;
		goals = goalChecks;
		n = nInject;
	}
	EXPECT_GE(n, 2);

	// An injected done was followed by a starting for the same goal
	bool bSeen = false;
	for(size_t i = 0; i < log.size() && !bSeen; i++){
		if(log[i].first != "inject")
			continue;
		for(size_t j = i + 1; j < log.size() && j < i + 6; j++)
			if(log[j].first == "stat" && (log[j].second == "running" || log[j].second == "starting"))
				bSeen = true;
	}
	EXPECT_TRUE(bSeen) << "no injected done was followed by running: scenario not exercised";

	// No goal ended early, the next goal starts at the end of the previous path
	EXPECT_FALSE(checks.empty());
	for(double d : checks)
		EXPECT_LT(d, 0.3) << "a new path was issued while the robot was " << d << " m from the previous goal";
	EXPECT_FALSE(goals.empty());
	for(double d : goals)
		EXPECT_LT(d, 0.3) << "a mechanism goal started " << d << " m from the goal";
}

TEST_F(BrFake, CpuBelow3Percent){
	const int pid = findPid("br_autonomy_node");
	ASSERT_GT(pid, 0);
	const double hz = static_cast<double>(sysconf(_SC_CLK_TCK));
	const auto t0 = std::chrono::steady_clock::now();
	const unsigned long c0 = cpuTicks(pid);
	std::this_thread::sleep_for(10s);
	const auto t1 = std::chrono::steady_clock::now();
	const unsigned long c1 = cpuTicks(pid);
	const double sec = std::chrono::duration<double>(t1 - t0).count();
	const double pct = 100.0 * static_cast<double>(c1 - c0) / hz / sec;
	printf("br_autonomy_node CPU over %.1f s: %.2f %%\n", sec, pct);
	EXPECT_GT(c0, 0ul);
	EXPECT_LT(pct, 3.0);
}

// ros2 launch has to stop all nodes after SIGINT by itself
// The operator forces the tier with set_world_fact, a bad tier is refused
TEST_F(BrFake, SetWorldFactForcesTheTier){
	auto req = std::make_shared<br_interfaces::srv::SetWorldFact::Request>();
	req->fact_yaml = "tier: attic";
	auto res = callService<br_interfaces::srv::SetWorldFact>("/br/set_world_fact", req);
	ASSERT_TRUE(res);
	EXPECT_FALSE(res->ok);
	uint8_t u8Now;
	{
		std::lock_guard<std::mutex> lock(mutex);
		u8Now = world.br_tier;
	}
	const std::string sNow = u8Now == 0 ? "ground" : u8Now == 1 ? "L1" : "L2";
	req = std::make_shared<br_interfaces::srv::SetWorldFact::Request>();
	req->fact_yaml = "tier: " + sNow; // the tier it already has, so the match goes on
	res = callService<br_interfaces::srv::SetWorldFact>("/br/set_world_fact", req);
	ASSERT_TRUE(res);
	EXPECT_TRUE(res->ok) << res->detail;
	EXPECT_NE(res->detail.find("tier"), std::string::npos);
}

// max_tier L1 is the default: L2 cannot be forced and the node reports the value it uses
TEST_F(BrFake, MaxTierL1IsTheDefault){
	auto req = std::make_shared<br_interfaces::srv::SetWorldFact::Request>();
	req->fact_yaml = "tier: L2";
	auto res = callService<br_interfaces::srv::SetWorldFact>("/br/set_world_fact", req);
	ASSERT_TRUE(res);
	EXPECT_FALSE(res->ok);
	EXPECT_NE(res->detail.find("max_tier"), std::string::npos) << res->detail;
	auto client = std::make_shared<rclcpp::AsyncParametersClient>(node, "/br/br_autonomy_node");
	ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
	auto fut = client->get_parameters({"max_tier"});
	ASSERT_EQ(fut.wait_for(std::chrono::seconds(5)), std::future_status::ready);
	const auto params = fut.get();
	ASSERT_EQ(params.size(), 1u);
	EXPECT_EQ(params[0].as_string(), "L1");
	uint8_t u8Now;
	{
		std::lock_guard<std::mutex> lock(mutex);
		u8Now = world.br_tier;
	}
	EXPECT_NE(u8Now, 2); // never on L2
}

TEST_F(BrFake, ShutdownIsClean){
	EXPECT_TRUE(stopLaunch()) << "ros2 launch did not stop after SIGINT, log " << sLaunchLog;
}
