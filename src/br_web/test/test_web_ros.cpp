// BR web app tests: world / pose push rate, drive dead-man, match commands, world facts
// Robot Club KMITL (RB27) BR team

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

// ROS2 RCLCPP
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

// our headers
#include "br_web/web_ros.hpp"
#include "br_web/web_server.hpp"

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
using json = nlohmann::json;
using namespace std::chrono_literals;

class tWsClient{
	public:
		explicit tWsClient(unsigned short p) : port(p), ws(ioc){
		}
		bool open(const std::string &target){
			beast::error_code ec;
			ws.next_layer().connect(tcp::endpoint(net::ip::make_address("127.0.0.1"), port), ec);
			if(ec){
				return true;
			}
			ws.handshake("127.0.0.1:" + std::to_string(port), target, ec);
			return static_cast<bool>(ec);
		}
		void send(const std::string &text){
			beast::error_code ec;
			ws.write(net::buffer(text), ec);
		}
		bool read(std::string &out, int ms){
			if(!bPending){
				buf.consume(buf.size());
				bPending = true;
				bDone = false;
				ws.async_read(buf, [this](beast::error_code e, std::size_t){
					bDone = true;
					ec = e;
				});
			}
			ioc.restart();
			ioc.run_for(std::chrono::milliseconds(ms));
			if(!bDone){
				return false;
			}
			bPending = false;
			if(ec){
				return false;
			}
			out = beast::buffers_to_string(buf.data());
			return true;
		}
		// messages of "t" == type that arrive within ms
		std::vector<json> collect(const std::string &type, int ms){
			std::vector<json> out;
			const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
			while(std::chrono::steady_clock::now() < end){
				std::string text;
				const int left = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(end - std::chrono::steady_clock::now()).count());
				if(read(text, std::max(left, 1))){
					json j = json::parse(text, nullptr, false);
					if(j.is_object() && j.value("t", "") == type){
						out.push_back(j);
					}
				}
			}
			return out;
		}

	private:
		unsigned short port;
		net::io_context ioc;
		websocket::stream<tcp::socket> ws;
		beast::flat_buffer buf;
		beast::error_code ec;
		bool bPending = false;
		bool bDone = false;
};

struct tReply{
	int i32Status = 0;
	std::string sBody;
};

// Node, server and a probe node (fake autonomy side) on one executor
class tStack{
	public:
		explicit tStack(bool matchMode) : field(BR_CORE_CONFIG_DIR, "blue"){
			cfg.sPin = "4321";
			cfg.sBind = "127.0.0.1";
			cfg.i32HttpPort = 0;
			cfg.sLogDir = "/tmp/br_web_test_logs";
			cfg.bMatchMode = matchMode;
			cfg.i32MaxWsClients = 4;
			rclcpp::NodeOptions opt;
			opt.parameter_overrides({
				rclcpp::Parameter("irob_cmd_topic", "/test_wb2/irob_cmd"),
				rclcpp::Parameter("freeze_topic", "/test_wb2/freeze"),
				rclcpp::Parameter("cmd_vel_topic", "/test_wb2/cmd_vel"),
				rclcpp::Parameter("start_topic", "/test_wb2/start"),
				rclcpp::Parameter("world_topic", "/test_wb2/world"),
				rclcpp::Parameter("path_topic", "/test_wb2/path"),
				rclcpp::Parameter("fact_service", "/test_wb2/set_world_fact"),
				rclcpp::Parameter("robot_frame_id", "test_wb2_base")
			});
			node = std::make_shared<BrWebNode>(cfg, &field, opt);
			probe = std::make_shared<rclcpp::Node>("br_web_probe");

			subVel = probe->create_subscription<geometry_msgs::msg::Twist>("/test_wb2/cmd_vel", 50,
				[this](geometry_msgs::msg::Twist::ConstSharedPtr m){
					std::lock_guard<std::mutex> lock(mtx);
					vel.push_back(*m);
				});
			subStart = probe->create_subscription<br_interfaces::msg::StartCmd>("/test_wb2/start",
				rclcpp::QoS(1).reliable().transient_local(),
				[this](br_interfaces::msg::StartCmd::ConstSharedPtr m){
					std::lock_guard<std::mutex> lock(mtx);
					starts.push_back(*m);
				});
			subFreeze = probe->create_subscription<std_msgs::msg::Bool>("/test_wb2/freeze",
				rclcpp::QoS(1).reliable().transient_local(),
				[this](std_msgs::msg::Bool::ConstSharedPtr m){
					std::lock_guard<std::mutex> lock(mtx);
					freezes.push_back(m->data);
				});
			pubWorld = probe->create_publisher<br_interfaces::msg::WorldState>("/test_wb2/world",
				rclcpp::QoS(1).reliable().transient_local());
			srvFact = probe->create_service<br_interfaces::srv::SetWorldFact>("/test_wb2/set_world_fact",
				[this](const std::shared_ptr<br_interfaces::srv::SetWorldFact::Request> q,
						std::shared_ptr<br_interfaces::srv::SetWorldFact::Response> r){
					std::lock_guard<std::mutex> lock(mtx);
					facts.push_back(q->fact_yaml);
					r->ok = true;
					r->detail = "applied";
				});
			tfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(probe);

			auth = std::make_unique<WebAuth>(cfg.sPin);
			profiles = std::make_unique<WebProfiles>(cfg);
			health = std::make_unique<WebHealth>();
			tWebHooks hooks;
			hooks.setEstop = [this](bool on){ node->web_setEstop(on); };
			hooks.getEstop = [this](){ return node->web_getEstop(); };
			hooks.getRosState = [this](){ return node->web_rosState(); };
			hooks.worldJson = [this](){ return node->web_worldJson(); };
			hooks.matchStart = [this](bool b, int z, bool r){ node->web_matchStart(b, z, r); };
			hooks.matchFreeze = [this](bool a){ node->web_matchFreeze(a); };
			hooks.setFact = [this](const std::string &y, std::string &d){ return node->web_setFact(y, d); };
			hooks.drive = [this](double vx, double vy, double wz, std::string &why){ return node->web_drive(vx, vy, wz, why); };
			hooks.driveStop = [this](){ node->web_driveStop(); };
			api = std::make_unique<WebApi>(cfg, *auth, *profiles, *health, hooks);
			api->web_setField(&field);
			server = std::make_unique<WebServer>(cfg, *api, *profiles, BR_WEB_DIR);
			node->web_connect(
				[this](const std::string &s, const std::string &j){ server->web_push(s, j); },
				[this](const std::string &s){ return server->web_subscribers(s); }
			);
			server->web_onSubscribers([this](const std::string &s, int n){ node->web_subsChanged(s, n); });
			std::string err;
			EXPECT_TRUE(server->web_listen(err)) << err;
			port = server->web_port();
			serverThread = std::thread([this](){ server->web_run(); });
			exec.add_node(node);
			exec.add_node(probe);
			execThread = std::thread([this](){ exec.spin(); });
		}

		~tStack(){
			stopWorld();
			exec.cancel();
			execThread.join();
			server->web_stop();
			serverThread.join();
		}

		// Fake /br/world at hz, match_time counts up, decision_why filled
		void startWorld(double hz){
			timerWorld = probe->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / hz)),
				[this](){
					br_interfaces::msg::WorldState m;
					m.match_time = static_cast<float>(seq++) * 0.02f;
					m.current_task = "PLACE L1_own_S layer1";
					m.decision_why = "why-test-reason";
					m.score_estimate = 7;
					pubWorld->publish(m);
				});
		}
		void stopWorld(){
			if(timerWorld){
				timerWorld->cancel();
				timerWorld.reset();
			}
		}
		void startTf(){
			timerTf = probe->create_wall_timer(50ms, [this](){
				geometry_msgs::msg::TransformStamped t;
				t.header.stamp = probe->now();
				t.header.frame_id = "map";
				t.child_frame_id = "test_wb2_base";
				t.transform.translation.x = 1.0;
				t.transform.translation.y = 2.0;
				t.transform.translation.z = 1.1;		// L1 (0.6) + base_link_height 0.5
				t.transform.rotation.w = 1.0;
				tfBroadcaster->sendTransform(t);
			});
		}

		tReply request(const std::string &method, const std::string &target, const std::string &body = ""){
			net::io_context ioc;
			tcp::socket socket(ioc);
			socket.connect(tcp::endpoint(net::ip::make_address("127.0.0.1"), port));
			http::request<http::string_body> req;
			req.method(http::string_to_verb(method));
			req.target(target);
			req.version(11);
			req.set(http::field::host, "127.0.0.1");
			req.set(http::field::connection, "close");
			req.set("X-Pin", "4321");
			req.body() = body;
			req.prepare_payload();
			http::write(socket, req);
			beast::flat_buffer buf;
			http::response<http::string_body> res;
			http::read(socket, buf, res);
			tReply r;
			r.i32Status = static_cast<int>(res.result_int());
			r.sBody = res.body();
			return r;
		}

		template<class F>
		bool waitFor(F cond, int ms = 3000){
			for(int i = 0; i < ms / 10; i++){
				{
					std::lock_guard<std::mutex> lock(mtx);
					if(cond()){
						return true;
					}
				}
				std::this_thread::sleep_for(10ms);
			}
			return false;
		}

		tWebConfig cfg;
		WebField field;
		std::shared_ptr<BrWebNode> node;
		std::shared_ptr<rclcpp::Node> probe;
		std::unique_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster;
		rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subVel;
		rclcpp::Subscription<br_interfaces::msg::StartCmd>::SharedPtr subStart;
		rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subFreeze;
		rclcpp::Publisher<br_interfaces::msg::WorldState>::SharedPtr pubWorld;
		rclcpp::Service<br_interfaces::srv::SetWorldFact>::SharedPtr srvFact;
		rclcpp::TimerBase::SharedPtr timerWorld;
		rclcpp::TimerBase::SharedPtr timerTf;
		rclcpp::executors::MultiThreadedExecutor exec;
		std::unique_ptr<WebAuth> auth;
		std::unique_ptr<WebProfiles> profiles;
		std::unique_ptr<WebHealth> health;
		std::unique_ptr<WebApi> api;
		std::unique_ptr<WebServer> server;
		std::thread serverThread;
		std::thread execThread;
		unsigned short port = 0;
		std::mutex mtx;
		std::vector<geometry_msgs::msg::Twist> vel;
		std::vector<br_interfaces::msg::StartCmd> starts;
		std::vector<bool> freezes;
		std::vector<std::string> facts;
		std::atomic<int> seq{1};
};

class WebRos : public ::testing::Test{
	protected:
		static void SetUpTestSuite(){
			rclcpp::init(0, nullptr);
		}
		static void TearDownTestSuite(){
			rclcpp::shutdown();
		}
};

static bool web_isZero(const geometry_msgs::msg::Twist &t){
	return t.linear.x == 0.0 && t.linear.y == 0.0 && t.angular.z == 0.0;
}

TEST_F(WebRos, WorldPushIsRateLimitedAndOnlyForSubscribers){
	tStack st(false);
	tWsClient quiet(st.port);
	ASSERT_FALSE(quiet.open("/ws?pin=4321"));
	tWsClient live(st.port);
	ASSERT_FALSE(live.open("/ws?pin=4321"));
	live.send(R"({"op":"sub","streams":["world"]})");
	st.startWorld(50.0);

	const auto msgs = live.collect("world", 2000);
	// 5 Hz at most over 2 s, plus the first push and some jitter
	EXPECT_LE(msgs.size(), 12u);
	EXPECT_GE(msgs.size(), 6u);
	ASSERT_FALSE(msgs.empty());
	EXPECT_EQ(msgs.back()["decision_why"], "why-test-reason");
	EXPECT_EQ(msgs.back()["current_task"], "PLACE L1_own_S layer1");
	EXPECT_EQ(msgs.back()["score_estimate"], 7);

	// the client that did not subscribe got nothing
	EXPECT_TRUE(quiet.collect("world", 600).empty());

	// after unsub no more pushes
	live.send(R"({"op":"unsub","streams":["world"]})");
	live.collect("world", 400);
	EXPECT_TRUE(live.collect("world", 800).empty());

	// the HTTP side has the last world with decision_why
	const tReply r = st.request("GET", "/api/world");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_EQ(json::parse(r.sBody)["decision_why"], "why-test-reason");
	EXPECT_EQ(st.request("GET", "/api/field").i32Status, 200);
}

TEST_F(WebRos, WorldNotAvailableBeforeFirstMessage){
	tStack st(false);
	EXPECT_EQ(st.request("GET", "/api/world").i32Status, 404);
}

TEST_F(WebRos, PoseFromTfOnlyWhileSubscribed){
	tStack st(false);
	st.startTf();
	tWsClient c(st.port);
	ASSERT_FALSE(c.open("/ws?pin=4321"));
	EXPECT_TRUE(c.collect("pose", 600).empty());
	c.send(R"({"op":"sub","streams":["pose"]})");
	const auto msgs = c.collect("pose", 1500);
	EXPECT_GE(msgs.size(), 8u);
	EXPECT_LE(msgs.size(), 18u);
	ASSERT_FALSE(msgs.empty());
	EXPECT_NEAR(msgs.back()["x"].get<double>(), 1.0, 1e-6);
	EXPECT_NEAR(msgs.back()["z"].get<double>(), 1.1, 1e-6);
	EXPECT_EQ(msgs.back()["tier"], 1);		// L1: z 1.1 minus base_link_height 0.5 is 0.6
	c.send(R"({"op":"unsub","streams":["pose"]})");
	c.collect("pose", 400);
	EXPECT_TRUE(c.collect("pose", 600).empty());
}

TEST_F(WebRos, DriveDeadmanSendsOneZeroThenSilence){
	tStack st(false);
	tWsClient c(st.port);
	ASSERT_FALSE(c.open("/ws?pin=4321"));
	// pad held for 0.5 s, message every 100 ms, over the limit on purpose
	for(int i = 0; i < 5; i++){
		c.send(R"({"op":"drive","vx":5.0,"vy":0.0,"wz":-9.0})");
		c.collect("none", 100);
	}
	std::this_thread::sleep_for(700ms);
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		ASSERT_GE(st.vel.size(), 6u);
		size_t nonZero = 0;
		for(size_t i = 0; i + 1 < st.vel.size(); i++){
			EXPECT_FALSE(web_isZero(st.vel[i]));
			EXPECT_NEAR(st.vel[i].linear.x, 0.5, 1e-9);		// clamped to drive.max_v
			EXPECT_NEAR(st.vel[i].angular.z, -1.5, 1e-9);	// clamped to drive.max_w
			nonZero++;
		}
		EXPECT_EQ(nonZero, st.vel.size() - 1);
		EXPECT_TRUE(web_isZero(st.vel.back()));				// exactly one zero at the end
	}
	size_t before;
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		before = st.vel.size();
	}
	std::this_thread::sleep_for(800ms);
	std::lock_guard<std::mutex> lock(st.mtx);
	EXPECT_EQ(st.vel.size(), before);		// silent afterwards
}

TEST_F(WebRos, DriveStopSendsZeroAtOnce){
	tStack st(false);
	tWsClient c(st.port);
	ASSERT_FALSE(c.open("/ws?pin=4321"));
	c.send(R"({"op":"drive","vx":0.2,"vy":0.0,"wz":0.0})");
	ASSERT_TRUE(st.waitFor([&st](){ return st.vel.size() == 1; }));
	c.send(R"({"op":"drive_stop"})");
	ASSERT_TRUE(st.waitFor([&st](){ return st.vel.size() == 2; }, 200));
	EXPECT_TRUE(web_isZero(st.vel.back()));
}

TEST_F(WebRos, DriveRefusedWhileStopLatched){
	tStack st(false);
	tWsClient c(st.port);
	ASSERT_FALSE(c.open("/ws?pin=4321"));
	EXPECT_EQ(st.request("POST", "/api/estop", R"({"active":true})").i32Status, 200);
	std::this_thread::sleep_for(300ms);
	c.send(R"({"op":"drive","vx":0.3,"vy":0.0,"wz":0.0})");
	const auto refused = c.collect("drive", 500);
	ASSERT_FALSE(refused.empty());
	EXPECT_NE(refused[0]["refused"].get<std::string>().find("STOP"), std::string::npos);
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		for(const auto &t : st.vel){
			EXPECT_TRUE(web_isZero(t));		// only the 10 Hz zeros of the latch
		}
	}
	EXPECT_EQ(st.request("POST", "/api/estop", R"({"active":false})").i32Status, 200);
}

TEST_F(WebRos, DriveRefusedInMatchModeWhileMatchRuns){
	tStack st(true);
	tWsClient c(st.port);
	ASSERT_FALSE(c.open("/ws?pin=4321"));
	st.startWorld(20.0);
	ASSERT_TRUE(st.waitFor([&st](){ return st.seq > 20; }));		// match_time > 0
	c.send(R"({"op":"drive","vx":0.3,"vy":0.0,"wz":0.0})");
	const auto refused = c.collect("drive", 500);
	ASSERT_FALSE(refused.empty());
	std::lock_guard<std::mutex> lock(st.mtx);
	EXPECT_TRUE(st.vel.empty());
}

TEST_F(WebRos, MatchStartAndFreezePublish){
	tStack st(false);
	EXPECT_EQ(st.request("POST", "/api/match/start", R"({"team":"red","zone":"start_A","is_retry":false})").i32Status, 200);
	ASSERT_TRUE(st.waitFor([&st](){ return !st.starts.empty(); }));
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		EXPECT_EQ(st.starts.size(), 1u);
		EXPECT_EQ(st.starts[0].team, 0);
		EXPECT_EQ(st.starts[0].zone, 0);
		EXPECT_FALSE(st.starts[0].is_retry);
	}
	EXPECT_EQ(st.request("POST", "/api/match/start", R"({"team":"blue","zone":"L1_retry","is_retry":true})").i32Status, 200);
	ASSERT_TRUE(st.waitFor([&st](){ return st.starts.size() == 2; }));
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		EXPECT_EQ(st.starts[1].team, 1);
		EXPECT_EQ(st.starts[1].zone, 2);
		EXPECT_TRUE(st.starts[1].is_retry);
	}
	EXPECT_EQ(st.request("POST", "/api/match/start", R"({"team":"blue","zone":"nowhere"})").i32Status, 400);

	EXPECT_EQ(st.request("POST", "/api/match/freeze", R"({"active":true})").i32Status, 200);
	ASSERT_TRUE(st.waitFor([&st](){ return !st.freezes.empty() && st.freezes.back(); }));
	EXPECT_EQ(st.request("POST", "/api/match/freeze", R"({"active":false})").i32Status, 200);
	ASSERT_TRUE(st.waitFor([&st](){ return st.freezes.size() >= 2 && !st.freezes.back(); }));
	// releasing the freeze is not allowed while the web STOP is latched
	st.node->web_setEstop(true);
	EXPECT_EQ(st.request("POST", "/api/match/freeze", R"({"active":false})").i32Status, 409);
}

TEST_F(WebRos, FactIsRefusedInMatchMode){
	tStack st(true);
	const tReply r = st.request("POST", "/api/world/fact", R"({"fact_yaml":"mandate_met: true"})");
	EXPECT_EQ(r.i32Status, 409);
	std::this_thread::sleep_for(200ms);
	std::lock_guard<std::mutex> lock(st.mtx);
	EXPECT_TRUE(st.facts.empty());		// the service was not called
}

TEST_F(WebRos, FactIsForwardedOutsideMatchMode){
	tStack st(false);
	const tReply r = st.request("POST", "/api/world/fact", R"({"fact_yaml":"mandate_met: true"})");
	ASSERT_EQ(r.i32Status, 200) << r.sBody;
	EXPECT_EQ(json::parse(r.sBody)["detail"], "applied");
	std::lock_guard<std::mutex> lock(st.mtx);
	ASSERT_EQ(st.facts.size(), 1u);
	EXPECT_EQ(st.facts[0], "mandate_met: true");
}

TEST_F(WebRos, PreflightHasTheRosChecks){
	tStack st(false);
	st.startTf();
	st.startWorld(5.0);
	std::this_thread::sleep_for(800ms);
	const tReply r = st.request("GET", "/api/preflight");
	ASSERT_EQ(r.i32Status, 200);
	json items = json::parse(r.sBody);
	std::map<std::string, std::string> state;
	for(const auto &i : items){
		state[i["id"]] = i["state"];
	}
	EXPECT_EQ(state["tf"], "ok");
	EXPECT_EQ(state["world"], "ok");
}
