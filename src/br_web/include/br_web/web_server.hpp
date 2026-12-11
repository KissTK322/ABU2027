#ifndef BR_WEB_SERVER_HPP
#define BR_WEB_SERVER_HPP

// HTTP + WebSocket server on one port, one io_context thread
// Robot Club KMITL (RB27) BR team

#include <functional>
#include <memory>
#include <string>

#include "br_web/web_api.hpp"
#include "br_web/web_config.hpp"
#include "br_web/web_profiles.hpp"

// The Beast types stay in web_server.cpp (heavy header), the only reason for the state
// struct
struct tWebServerState;

class WebServer{
	public:
		WebServer(const tWebConfig &cfg, WebApi &api, WebProfiles &profiles, const std::string &webDir);
		~WebServer();

		// Binds the port (0 = pick a free one, see web_port)
		bool web_listen(std::string &err);
		unsigned short web_port() const;
		// Blocks until web_stop, run it on the thread that owns the server
		void web_run();
		void web_stop();
		// SIGINT / SIGTERM end web_run (the main program only)
		void web_catchSignals();
		// Sends one JSON text to every client of a stream (latest wins per stream), any thread
		void web_push(const std::string &stream, const std::string &json);
		// Clients of a stream (any thread) and a callback when the count changes (server thread)
		int web_subscribers(const std::string &stream) const;
		void web_onSubscribers(std::function<void(const std::string &, int)> fn);

	private:
		std::unique_ptr<tWebServerState> state;
};

#endif
