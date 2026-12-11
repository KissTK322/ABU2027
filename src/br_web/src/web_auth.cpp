// BR web app PIN check
// Robot Club KMITL (RB27) BR team

#include <chrono>

// our headers
#include "br_web/web_auth.hpp"

bool web_constTimeEqual(const std::string &a, const std::string &b){
	// the length of the PIN is not a secret worth hiding, the bytes are
	unsigned char diff = (a.size() != b.size()) ? 1 : 0;
	const std::string &longer = (a.size() >= b.size()) ? a : b;
	const std::string &shorter = (a.size() >= b.size()) ? b : a;
	for(size_t i = 0; i < longer.size(); i++){
		unsigned char c = (i < shorter.size()) ? shorter[i] : 0;
		diff |= static_cast<unsigned char>(longer[i]) ^ c;
	}
	return diff == 0;
}

WebAuth::WebAuth(const std::string &pin, std::function<double()> clk) : sPin(pin), clock(clk){
	if(!clock){
		clock = [](){
			return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
		};
	}
}

bool WebAuth::web_check(const std::string &ip, const std::string &pin, std::string &why){
	std::lock_guard<std::mutex> lock(mtx);
	const double now = clock();
	auto it = mFails.find(ip);
	if(it != mFails.end() && now < it->second.f64LockedUntil){
		why = "locked";
		return false;
	}
	if(!pin.empty() && web_constTimeEqual(pin, sPin)){
		if(it != mFails.end()){
			mFails.erase(it);
		}
		why.clear();
		return true;
	}
	// an empty PIN (page opened, nothing typed yet) is not a try
	if(pin.empty()){
		why = "bad_pin";
		return false;
	}
	tFail &fail = mFails[ip];
	fail.i32Count++;
	if(fail.i32Count >= WEB_AUTH_MAX_TRIES){
		fail.f64LockedUntil = now + WEB_AUTH_LOCK_SEC;
		fail.i32Count = 0;
		why = "locked";
		return false;
	}
	why = "bad_pin";
	return false;
}
