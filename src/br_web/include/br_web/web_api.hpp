#ifndef BR_WEB_API_HPP
#define BR_WEB_API_HPP

// JSON router of the web app (no sockets here, the server and the tests call web_handle)
// Robot Club KMITL (RB27) BR team

#include <functional>
#include <string>

#include "br_web/web_auth.hpp"
#include "br_web/web_config.hpp"
#include "br_web/web_field.hpp"
#include "br_web/web_health.hpp"
#include "br_web/web_profiles.hpp"

class WebSim;
class WebReplay;

struct tWebRequest{
	std::string sMethod;
	std::string sPath;			// without the query
	std::string sQuery;			// without the '?'
	std::string sBody;
	std::string sIp;
	std::string sPinHeader;		// X-Pin
	std::string sAcceptEncoding;	// Accept-Encoding
};

struct tWebResponse{
	int i32Status = 200;
	std::string sType = "application/json";
	std::string sBody;
	std::string sEncoding;		// Content-Encoding, empty = none
};

// What the Ready page needs from ROS
struct tWebRosState{
	bool bHaveWorld = false;
	double f64WorldAge = -1.0;		// s since the last /br/world, -1 if none yet
	double f64MatchTime = 0.0;
	bool bTfFresh = false;
	double f64TfAge = -1.0;			// -1 = no map -> base_link transform
	double f64X = 0.0, f64Y = 0.0, f64Yaw = 0.0, f64Z = 0.0;
	int i32Tier = -1;				// tier whose z (plus base_link_height) is nearest to the pose z
	bool bTierOk = false;			// within 0.12 m of that tier
};

// The ROS side (BrWebNode); a hook that is not set answers 503
struct tWebHooks{
	std::function<void(bool)> setEstop;
	std::function<bool()> getEstop;
	std::function<tWebRosState()> getRosState;
	std::function<std::string()> worldJson;			// "" until the first /br/world
	std::function<std::string()> topicRates;		// JSON object, topic -> Hz
	std::function<void(bool, int, bool)> matchStart;	// blue, zone 0..2, is_retry
	std::function<void(bool)> matchFreeze;
	std::function<int(const std::string &, std::string &)> setFact;		// HTTP status, detail
	std::function<bool(double, double, double, std::string &)> drive;	// vx, vy, wz, refused reason
	std::function<void()> driveStop;
};

class WebApi{
	public:
		WebApi(const tWebConfig &cfg, WebAuth &auth, WebProfiles &profiles, WebHealth &health, tWebHooks hooks = tWebHooks());

		// Everything under /api/
		tWebResponse web_handle(const tWebRequest &req);
		// PIN from X-Pin or ?pin=, shared with the WebSocket handshake
		bool web_authorize(const tWebRequest &req, std::string &why);
		std::string web_statusJson(bool topics);
		bool web_estop() const;
		// WebSocket drive / drive_stop; false and why when refused (STOP latched, match running)
		bool web_drive(double vx, double vy, double wz, std::string &why);
		void web_driveStop();
		// Static field data for /api/field and the start zone check. null = /api/field gives 503
		void web_setField(const WebField *f){
			field = f;
		}
		// Replay page (bags, conversion), null = /api/replay/* answers 503
		void web_setReplay(WebReplay *r){
			replay = r;
		}
		// Simulation page jobs, null = /api/sim/* answers 503
		void web_setSim(WebSim *s){
			sim = s;
		}

	private:
		tWebResponse reply(int status, const std::string &body) const;
		tWebResponse error(int status, const std::string &what) const;
		std::string preflightJson();
		std::string configJson() const;

		tWebConfig cfg;
		WebAuth &auth;
		WebProfiles &profiles;
		WebHealth &health;
		tWebHooks hooks;
		bool bLocalEstop = false;
		WebSim *sim = nullptr;
		WebReplay *replay = nullptr;
		const WebField *field = nullptr;
};

std::string web_queryParam(const std::string &query, const std::string &key);

#endif
