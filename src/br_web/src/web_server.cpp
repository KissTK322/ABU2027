// BR web app server: Beast HTTP, static files, API router and WebSocket sessions
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <vector>

// Boost.Beast (header only)
#include <boost/asio/dispatch.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/signal_set.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_files.hpp"
#include "br_web/web_server.hpp"

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
using json = nlohmann::json;

#define WEB_TICK_TIME_MIL 500		// 500 millisec: reap profile children, escalate stops
#define WEB_BODY_LIMIT 65536
#define WEB_HTTP_TIMEOUT_SEC 30

class WsSession;

struct tWebServerState{
	tWebServerState(const tWebConfig &c, WebApi &a, WebProfiles &p, const std::string &dir)
		: cfg(c), api(a), profiles(p), webDir(dir), acceptor(ioc), tickTimer(ioc), statusTimer(ioc), signals(ioc){
	}
	tWebConfig cfg;
	WebApi &api;
	WebProfiles &profiles;
	std::string webDir;
	// clients per stream, read by the ROS thread
	std::mutex mtxSubs;
	std::map<std::string, int> mSubCount;
	std::function<void(const std::string &, int)> onSubs;

	void subChange(const std::string &stream, int delta){
		int count;
		{
			std::lock_guard<std::mutex> lock(mtxSubs);
			count = (mSubCount[stream] += delta);
		}
		if(onSubs){
			onSubs(stream, count);
		}
	}

	net::io_context ioc{1};
	tcp::acceptor acceptor;
	net::steady_timer tickTimer;
	net::steady_timer statusTimer;
	net::signal_set signals;
	std::vector<std::weak_ptr<WsSession>> vSessions;
};

/*
*
* WebSocket session
*
*/

class WsSession : public std::enable_shared_from_this<WsSession>{
	public:
		WsSession(tcp::socket &&socket, tWebServerState &s) : st(s), ws(std::move(socket)){
		}

		~WsSession(){
			for(const auto &stream : sSubs){
				st.subChange(stream, -1);
			}
		}

		void run(http::request<http::string_body> req){
			ws.set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
			ws.text(true);
			ws.async_accept(req, beast::bind_front_handler(&WsSession::onAccept, shared_from_this()));
		}

		bool subscribed(const std::string &stream) const{
			return sSubs.count(stream) > 0;
		}

		// One write at a time, a newer message of the same stream replaces the one still waiting
		void send(const std::string &stream, const std::string &msg){
			if(pending.find(stream) == pending.end()){
				order.push_back(stream);
			}
			pending[stream] = msg;
			if(!bWriting){
				doWrite();
			}
		}

	private:
		void onAccept(beast::error_code ec){
			if(!ec){
				doRead();
			}
		}

		void doRead(){
			ws.async_read(buffer, beast::bind_front_handler(&WsSession::onRead, shared_from_this()));
		}

		void onRead(beast::error_code ec, std::size_t){
			if(ec){
				return;
			}
			const std::string text = beast::buffers_to_string(buffer.data());
			buffer.consume(buffer.size());
			json msg = json::parse(text, nullptr, false);
			if(msg.is_object() && msg.contains("op") && msg["op"].is_string()){
				const std::string op = msg["op"].get<std::string>();
				if((op == "sub" || op == "unsub") && msg.contains("streams") && msg["streams"].is_array()){
					for(const auto &s : msg["streams"]){
						if(!s.is_string()){
							continue;
						}
						if(op == "sub" && sSubs.size() < 16){
							if(sSubs.insert(s.get<std::string>()).second){
								st.subChange(s.get<std::string>(), 1);
							}
						}else if(op == "unsub"){
							if(sSubs.erase(s.get<std::string>()) > 0){
								st.subChange(s.get<std::string>(), -1);
							}
						}
					}
				}
				if(op == "drive"){
					std::string why;
					const auto num = [&msg](const char *key){
						return (msg.contains(key) && msg[key].is_number()) ? msg[key].get<double>() : 0.0;
					};
					if(!st.api.web_drive(num("vx"), num("vy"), num("wz"), why)){
						send("drive", json{{"t", "drive"}, {"refused", why}}.dump());
					}
				}else if(op == "drive_stop"){
					st.api.web_driveStop();
				}
			}
			doRead();
		}

		void doWrite(){
			if(order.empty()){
				return;
			}
			const std::string stream = order.front();
			order.pop_front();
			current = pending[stream];
			pending.erase(stream);
			bWriting = true;
			ws.async_write(net::buffer(current), beast::bind_front_handler(&WsSession::onWrite, shared_from_this()));
		}

		void onWrite(beast::error_code ec, std::size_t){
			bWriting = false;
			if(ec){
				pending.clear();
				order.clear();
				return;
			}
			doWrite();
		}

		tWebServerState &st;
		websocket::stream<beast::tcp_stream> ws;
		beast::flat_buffer buffer;
		std::set<std::string> sSubs;
		std::map<std::string, std::string> pending;
		std::deque<std::string> order;
		std::string current;
		bool bWriting = false;
};

/*
*
* HTTP session
*
*/

static http::response<http::string_body> web_makeReply(const http::request<http::string_body> &req, http::status status,
		const std::string &type, const std::string &body, const std::string &encoding = ""){
	http::response<http::string_body> res{status, req.version()};
	res.set(http::field::server, "br_web");
	res.set(http::field::content_type, type);
	res.set(http::field::cache_control, "no-store");
	res.set("X-Content-Type-Options", "nosniff");
	if(!encoding.empty()){
		res.set(http::field::content_encoding, encoding);
		res.set(http::field::vary, "Accept-Encoding");
	}
	res.keep_alive(req.keep_alive());
	res.body() = body;
	res.prepare_payload();
	return res;
}

static http::response<http::string_body> web_handleHttp(tWebServerState &st, const http::request<http::string_body> &req,
		const std::string &ip){
	const std::string target(req.target());
	const size_t qpos = target.find('?');
	const std::string path = target.substr(0, qpos);
	const std::string query = (qpos == std::string::npos) ? "" : target.substr(qpos + 1);
	const std::string method(req.method_string());

	if(path == "/api" || path.rfind("/api/", 0) == 0){
		tWebRequest wr;
		wr.sMethod = method;
		wr.sPath = path;
		wr.sQuery = query;
		wr.sBody = req.body();
		wr.sIp = ip;
		wr.sPinHeader = std::string(req["X-Pin"]);
		wr.sAcceptEncoding = std::string(req[http::field::accept_encoding]);
		tWebResponse r = st.api.web_handle(wr);
		return web_makeReply(req, static_cast<http::status>(r.i32Status), r.sType, r.sBody, r.sEncoding);
	}
	if(req.method() != http::verb::get){
		return web_makeReply(req, http::status::method_not_allowed, "application/json", "{\"error\":\"method_not_allowed\"}");
	}
	tWebFile file = web_resolvePath(st.webDir, path);
	if(file.eStatus == eWebFile::Forbidden){
		return web_makeReply(req, http::status::forbidden, "application/json", "{\"error\":\"forbidden\"}");
	}
	std::string content;
	if(file.eStatus != eWebFile::Ok || !web_readFile(file.sPath, content)){
		return web_makeReply(req, http::status::not_found, "application/json", "{\"error\":\"not_found\"}");
	}
	return web_makeReply(req, http::status::ok, web_mimeType(file.sPath), content);
}

class HttpSession : public std::enable_shared_from_this<HttpSession>{
	public:
		HttpSession(tcp::socket &&socket, tWebServerState &s) : stream(std::move(socket)), st(s){
		}

		void run(){
			beast::error_code ec;
			auto ep = stream.socket().remote_endpoint(ec);
			sIp = ec ? "unknown" : ep.address().to_string();
			doRead();
		}

	private:
		void doRead(){
			parser.emplace();
			parser->body_limit(WEB_BODY_LIMIT);
			stream.expires_after(std::chrono::seconds(WEB_HTTP_TIMEOUT_SEC));
			http::async_read(stream, buffer, *parser, beast::bind_front_handler(&HttpSession::onRead, shared_from_this()));
		}

		void onRead(beast::error_code ec, std::size_t){
			if(ec){
				return;
			}
			http::request<http::string_body> req = parser->release();
			if(websocket::is_upgrade(req)){
				upgrade(std::move(req));
				return;
			}
			reply = std::make_shared<http::response<http::string_body>>(web_handleHttp(st, req, sIp));
			http::async_write(stream, *reply, beast::bind_front_handler(&HttpSession::onWrite, shared_from_this()));
		}

		void upgrade(http::request<http::string_body> req){
			const std::string target(req.target());
			const size_t qpos = target.find('?');
			if(target.substr(0, qpos) != "/ws"){
				reply = std::make_shared<http::response<http::string_body>>(
					web_makeReply(req, http::status::not_found, "application/json", "{\"error\":\"not_found\"}"));
				http::async_write(stream, *reply, beast::bind_front_handler(&HttpSession::onWrite, shared_from_this()));
				return;
			}
			tWebRequest wr;
			wr.sQuery = (qpos == std::string::npos) ? "" : target.substr(qpos + 1);
			wr.sIp = sIp;
			wr.sPinHeader = std::string(req["X-Pin"]);
			std::string why;
			if(!st.api.web_authorize(wr, why)){
				reply = std::make_shared<http::response<http::string_body>>(
					web_makeReply(req, http::status::unauthorized, "application/json", json{{"error", why}}.dump()));
				http::async_write(stream, *reply, beast::bind_front_handler(&HttpSession::onWrite, shared_from_this()));
				return;
			}
			int live = 0;
			for(auto it = st.vSessions.begin(); it != st.vSessions.end();){
				if(it->expired()){
					it = st.vSessions.erase(it);
				}else{
					live++;
					++it;
				}
			}
			if(live >= st.cfg.i32MaxWsClients){
				reply = std::make_shared<http::response<http::string_body>>(
					web_makeReply(req, http::status::service_unavailable, "application/json", "{\"error\":\"too_many_clients\"}"));
				http::async_write(stream, *reply, beast::bind_front_handler(&HttpSession::onWrite, shared_from_this()));
				return;
			}
			stream.expires_never();
			auto session = std::make_shared<WsSession>(stream.release_socket(), st);
			st.vSessions.push_back(session);
			session->run(std::move(req));
		}

		void onWrite(beast::error_code ec, std::size_t){
			if(ec || !reply->keep_alive()){
				beast::error_code ignore;
				stream.socket().shutdown(tcp::socket::shutdown_send, ignore);
				return;
			}
			doRead();
		}

		beast::tcp_stream stream;
		beast::flat_buffer buffer;
		tWebServerState &st;
		std::string sIp;
		std::optional<http::request_parser<http::string_body>> parser;
		std::shared_ptr<http::response<http::string_body>> reply;
};

/*
*
* Listener and timers
*
*/

static void web_acceptNext(tWebServerState &st){
	st.acceptor.async_accept([&st](beast::error_code ec, tcp::socket socket){
		if(!ec){
			std::make_shared<HttpSession>(std::move(socket), st)->run();
		}
		if(ec != net::error::operation_aborted){
			web_acceptNext(st);
		}
	});
}

static void web_tickLoop(tWebServerState &st){
	st.tickTimer.expires_after(std::chrono::milliseconds(WEB_TICK_TIME_MIL));
	st.tickTimer.async_wait([&st](beast::error_code ec){
		if(ec){
			return;
		}
		st.profiles.web_tick();
		web_tickLoop(st);
	});
}

static void web_statusLoop(tWebServerState &st){
	st.statusTimer.expires_after(std::chrono::milliseconds(st.cfg.i32StatusPeriodMs));
	st.statusTimer.async_wait([&st](beast::error_code ec){
		if(ec){
			return;
		}
		// nothing is built when no client listens
		std::string msg;
		for(auto it = st.vSessions.begin(); it != st.vSessions.end();){
			auto s = it->lock();
			if(!s){
				it = st.vSessions.erase(it);
				continue;
			}
			if(s->subscribed("status")){
				if(msg.empty()){
					json j = json::parse(st.api.web_statusJson(false));
					j["t"] = "status";
					msg = j.dump();
				}
				s->send("status", msg);
			}
			++it;
		}
		web_statusLoop(st);
	});
}

WebServer::WebServer(const tWebConfig &cfg, WebApi &api, WebProfiles &profiles, const std::string &webDir)
	: state(new tWebServerState(cfg, api, profiles, webDir)){
}

WebServer::~WebServer(){
	state->ioc.stop();
}

bool WebServer::web_listen(std::string &err){
	beast::error_code ec;
	tcp::endpoint ep(net::ip::make_address(state->cfg.sBind, ec), static_cast<unsigned short>(state->cfg.i32HttpPort));
	if(ec){
		err = "bad bind address " + state->cfg.sBind;
		return false;
	}
	state->acceptor.open(ep.protocol(), ec);
	if(!ec){
		state->acceptor.set_option(net::socket_base::reuse_address(true), ec);
	}
	if(!ec){
		state->acceptor.bind(ep, ec);
	}
	if(!ec){
		state->acceptor.listen(net::socket_base::max_listen_connections, ec);
	}
	if(ec){
		err = "Could not listen on " + state->cfg.sBind + ":" + std::to_string(state->cfg.i32HttpPort) + " : " + ec.message();
		return false;
	}
	web_acceptNext(*state);
	web_tickLoop(*state);
	web_statusLoop(*state);
	return true;
}

unsigned short WebServer::web_port() const{
	beast::error_code ec;
	auto ep = state->acceptor.local_endpoint(ec);
	return ec ? 0 : ep.port();
}

void WebServer::web_run(){
	state->ioc.run();
}

void WebServer::web_stop(){
	net::post(state->ioc, [this](){
		state->ioc.stop();
	});
}

void WebServer::web_push(const std::string &stream, const std::string &msg){
	net::post(state->ioc, [this, stream, msg](){
		for(auto it = state->vSessions.begin(); it != state->vSessions.end();){
			auto s = it->lock();
			if(!s){
				it = state->vSessions.erase(it);
				continue;
			}
			if(s->subscribed(stream)){
				s->send(stream, msg);
			}
			++it;
		}
	});
}

void WebServer::web_catchSignals(){
	state->signals.add(SIGINT);
	state->signals.add(SIGTERM);
	state->signals.async_wait([this](beast::error_code, int){
		state->ioc.stop();
	});
}

int WebServer::web_subscribers(const std::string &stream) const{
	std::lock_guard<std::mutex> lock(state->mtxSubs);
	auto it = state->mSubCount.find(stream);
	return it == state->mSubCount.end() ? 0 : it->second;
}

void WebServer::web_onSubscribers(std::function<void(const std::string &, int)> fn){
	state->onSubs = fn;
}
