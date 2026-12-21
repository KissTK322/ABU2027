// BR web app tests: in-process server with a Beast client (HTTP and WebSocket)
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <thread>


#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_api.hpp"
#include "br_web/web_server.hpp"

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
using json = nlohmann::json;

struct tReply{
	int i32Status = 0;
	std::string sBody;
};

// WebSocket client: connect and handshake block, read waits at most ms (unfinished read
// stays)
class tWsClient{
	public:
		explicit tWsClient(unsigned short p) : port(p), ws(ioc){
		}
		// true when the handshake failed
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

	private:
		unsigned short port;
		net::io_context ioc;
		websocket::stream<tcp::socket> ws;
		beast::flat_buffer buf;
		beast::error_code ec;
		bool bPending = false;
		bool bDone = false;
};

class WebServerTest : public ::testing::Test{
	protected:
		void SetUp() override{
			cfg.sPin = "4321";
			cfg.sBind = "127.0.0.1";
			cfg.i32HttpPort = 0;
			cfg.sLogDir = "/tmp/br_web_test_logs";
			cfg.i32StatusPeriodMs = 100;
			cfg.i32MaxWsClients = 2;
			tWebProfile p;
			p.sName = "a";
			p.sTitle = "A";
			p.sCommand = "sleep 30";
			cfg.vProfiles = {p};
			auth = std::make_unique<WebAuth>(cfg.sPin);
			profiles = std::make_unique<WebProfiles>(cfg);
			health = std::make_unique<WebHealth>();
			tWebHooks hooks;
			hooks.setEstop = [this](bool on){ estop = on; };
			hooks.getEstop = [this](){ return estop; };
			api = std::make_unique<WebApi>(cfg, *auth, *profiles, *health, hooks);
			server = std::make_unique<WebServer>(cfg, *api, *profiles, BR_WEB_DIR);
			std::string err;
			ASSERT_TRUE(server->web_listen(err)) << err;
			port = server->web_port();
			ASSERT_NE(port, 0);
			thread = std::thread([this](){ server->web_run(); });
		}
		void TearDown() override{
			server->web_stop();
			thread.join();
		}

		tReply get(const std::string &target, const std::string &pin = "", const std::string &method = "GET",
				const std::string &body = ""){
			net::io_context ioc;
			tcp::socket socket(ioc);
			socket.connect(tcp::endpoint(net::ip::make_address("127.0.0.1"), port));
			http::request<http::string_body> req;
			req.method(http::string_to_verb(method));
			req.target(target);
			req.version(11);
			req.set(http::field::host, "127.0.0.1");
			req.set(http::field::connection, "close");
			if(!pin.empty()){
				req.set("X-Pin", pin);
			}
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


		tWebConfig cfg;
		std::unique_ptr<WebAuth> auth;
		std::unique_ptr<WebProfiles> profiles;
		std::unique_ptr<WebHealth> health;
		std::unique_ptr<WebApi> api;
		std::unique_ptr<WebServer> server;
		std::thread thread;
		unsigned short port = 0;
		bool estop = false;
};

TEST_F(WebServerTest, ApiNeedsPin){
	tReply r = get("/api/status");
	EXPECT_EQ(r.i32Status, 401);
	EXPECT_EQ(json::parse(r.sBody)["error"], "bad_pin");
	r = get("/api/status", "9999");
	EXPECT_EQ(r.i32Status, 401);
}

TEST_F(WebServerTest, ApiWithPin){
	tReply r = get("/api/status", "4321");
	ASSERT_EQ(r.i32Status, 200);
	json j = json::parse(r.sBody);
	EXPECT_TRUE(j.contains("cpu_percent"));
	EXPECT_TRUE(j.contains("web_cpu_percent"));
	EXPECT_EQ(j["profiles"]["a"]["state"], "stopped");
	EXPECT_FALSE(j["estop"].get<bool>());
	EXPECT_FALSE(j.contains("topics"));

	r = get("/api/status?topics=1&pin=4321");		// pin in the query, as <img> and WebSocket do
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_TRUE(json::parse(r.sBody).contains("topics"));
}

TEST_F(WebServerTest, ConfigNeverHasPin){
	tReply r = get("/api/config", "4321");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_EQ(r.sBody.find("4321"), std::string::npos);
	EXPECT_EQ(json::parse(r.sBody)["profiles"][0]["name"], "a");
	EXPECT_EQ(json::parse(r.sBody)["video_port"], 8081);
}

TEST_F(WebServerTest, PingNeedsNoPin){
	EXPECT_EQ(get("/api/ping").i32Status, 200);
}

TEST_F(WebServerTest, IndexWithoutPin){
	tReply r = get("/");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_NE(r.sBody.find("<title>"), std::string::npos);
	EXPECT_EQ(get("/index.html").i32Status, 200);
	EXPECT_EQ(get("/app.js").i32Status, 200);
}

TEST_F(WebServerTest, NotFoundAndTraversal){
	EXPECT_EQ(get("/nothing.txt").i32Status, 404);
	EXPECT_EQ(get("/%2e%2e/%2e%2e/etc/passwd").i32Status, 403);
	EXPECT_EQ(get("/../../etc/passwd").i32Status, 403);
	EXPECT_EQ(get("/api/nothing", "4321").i32Status, 404);
	EXPECT_EQ(get("/", "", "DELETE").i32Status, 405);
}

TEST_F(WebServerTest, LockAfterFiveWrongPins){
	for(int i = 0; i < 5; i++){
		get("/api/status", "bad" + std::to_string(i));
	}
	tReply r = get("/api/status", "4321");
	EXPECT_EQ(r.i32Status, 401);
	EXPECT_EQ(json::parse(r.sBody)["error"], "locked");
}

TEST_F(WebServerTest, EstopAndProfilesThroughApi){
	tReply r = get("/api/estop", "4321", "POST", "{\"active\":true}");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_TRUE(estop);
	EXPECT_TRUE(json::parse(get("/api/status", "4321").sBody)["estop"].get<bool>());
	EXPECT_EQ(json::parse(get("/api/preflight", "4321").sBody)[0]["state"], "bad");
	EXPECT_EQ(get("/api/estop", "4321", "POST", "{\"active\":1}").i32Status, 400);
	get("/api/estop", "4321", "POST", "{\"active\":false}");
	EXPECT_FALSE(estop);

	EXPECT_EQ(get("/api/profiles/a/start", "4321", "POST").i32Status, 200);
	EXPECT_EQ(json::parse(get("/api/status", "4321").sBody)["profiles"]["a"]["state"], "running");
	EXPECT_EQ(get("/api/profiles/nope/start", "4321", "POST").i32Status, 404);
	EXPECT_EQ(get("/api/profiles/a/log?lines=5", "4321").i32Status, 200);
	EXPECT_EQ(get("/api/stop_all", "4321", "POST").i32Status, 200);
	profiles->web_shutdown();
}

TEST_F(WebServerTest, WsNeedsPin){
	tWsClient a(port);
	EXPECT_TRUE(a.open("/ws"));
	tWsClient b(port);
	EXPECT_TRUE(b.open("/ws?pin=nope"));
	tWsClient c(port);
	EXPECT_FALSE(c.open("/ws?pin=4321"));
}

TEST_F(WebServerTest, WsStatusOnlyAfterSub){
	tWsClient quiet(port);
	ASSERT_FALSE(quiet.open("/ws?pin=4321"));
	// no sub: several status periods pass and nothing arrives
	std::string msg;
	EXPECT_FALSE(quiet.read(msg, 500));

	tWsClient c(port);
	ASSERT_FALSE(c.open("/ws?pin=4321"));
	c.send("{\"op\":\"sub\",\"streams\":[\"status\"]}");
	ASSERT_TRUE(c.read(msg, 2000));
	json j = json::parse(msg);
	EXPECT_EQ(j["t"], "status");
	EXPECT_TRUE(j.contains("cpu_percent"));
	EXPECT_TRUE(j.contains("profiles"));
	ASSERT_TRUE(c.read(msg, 2000));		// and it keeps coming

	// the unsubscribed one still hears nothing
	EXPECT_FALSE(quiet.read(msg, 300));

	// unsub stops it: drain what was already queued, then silence
	c.send("{\"op\":\"unsub\",\"streams\":[\"status\"]}");
	std::this_thread::sleep_for(std::chrono::milliseconds(300));
	while(c.read(msg, 50)){
	}
	EXPECT_FALSE(c.read(msg, 400));
}

TEST_F(WebServerTest, WsClientLimit){
	tWsClient a(port), b(port), c(port);
	EXPECT_FALSE(a.open("/ws?pin=4321"));
	EXPECT_FALSE(b.open("/ws?pin=4321"));
	EXPECT_TRUE(c.open("/ws?pin=4321"));
}

TEST_F(WebServerTest, PushReachesSubscribedOnly){
	tWsClient sub(port), other(port);
	ASSERT_FALSE(sub.open("/ws?pin=4321"));
	ASSERT_FALSE(other.open("/ws?pin=4321"));
	sub.send("{\"op\":\"sub\",\"streams\":[\"world\"]}");
	std::this_thread::sleep_for(std::chrono::milliseconds(200));
	server->web_push("world", "{\"t\":\"world\",\"n\":1}");
	std::string msg;
	ASSERT_TRUE(sub.read(msg, 2000));
	EXPECT_EQ(msg, "{\"t\":\"world\",\"n\":1}");
	EXPECT_FALSE(other.read(msg, 400));
}

TEST_F(WebServerTest, MaxTierSwitch){
	EXPECT_EQ(json::parse(get("/api/config", "4321").sBody)["max_tier"], "L1");
	EXPECT_EQ(get("/api/config/max_tier", "", "POST", "{\"max_tier\":\"L2\"}").i32Status, 401);
	EXPECT_EQ(get("/api/config/max_tier", "4321", "POST", "{\"max_tier\":\"L3\"}").i32Status, 400);
	EXPECT_EQ(get("/api/config/max_tier", "4321", "POST", "{}").i32Status, 400);
	tReply r = get("/api/config/max_tier", "4321", "POST", "{\"max_tier\":\"L2\"}");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_EQ(json::parse(r.sBody)["max_tier"], "L2");
	EXPECT_EQ(json::parse(get("/api/config", "4321").sBody)["max_tier"], "L2");
}

TEST_F(WebServerTest, SimEnvSwitchGivesTheMapOfThePair){
	json c = json::parse(get("/api/config", "4321").sBody)["sim_env"];
	EXPECT_EQ(c["env"], "field");
	EXPECT_EQ(c["field_positions"].size(), 4u);
	EXPECT_EQ(get("/api/config/sim_env", "", "POST", "{\"env\":\"diamond_hall\"}").i32Status, 401);
	EXPECT_EQ(get("/api/config/sim_env", "4321", "POST", "{\"env\":\"moon\"}").i32Status, 400);
	EXPECT_EQ(get("/api/config/sim_env", "4321", "POST", "{\"env\":\"diamond_hall\",\"field_pos\":\"roof\"}").i32Status, 400);
	tReply r = get("/api/config/sim_env", "4321", "POST", "{\"env\":\"diamond_hall\",\"field_pos\":\"corner\"}");
	ASSERT_EQ(r.i32Status, 200);
	json j = json::parse(r.sBody);
	EXPECT_EQ(j["env"], "diamond_hall");
	EXPECT_EQ(j["field_pos"], "corner");
	EXPECT_NE(j["map"].get<std::string>().find("abu2027_sim_3d_hall_corner.pbstream"), std::string::npos);
	EXPECT_FALSE(j["map_exists"].get<bool>());
	// only the position changes, the env stays
	r = get("/api/config/sim_env", "4321", "POST", "{\"field_pos\":\"centre\"}");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_EQ(json::parse(r.sBody)["env"], "diamond_hall");
	EXPECT_EQ(json::parse(get("/api/config", "4321").sBody)["sim_env"]["field_pos"], "centre");
	r = get("/api/config/sim_env", "4321", "POST", "{\"env\":\"diamond_hall_noceil\"}");
	ASSERT_EQ(r.i32Status, 200);
	j = json::parse(r.sBody);
	EXPECT_EQ(j["env"], "diamond_hall_noceil");
	EXPECT_EQ(j["envs"].size(), 3u);
	EXPECT_NE(j["map"].get<std::string>().find("abu2027_sim_3d_hall_noceil_centre.pbstream"), std::string::npos);
}
