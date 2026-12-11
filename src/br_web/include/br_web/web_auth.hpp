#ifndef BR_WEB_AUTH_HPP
#define BR_WEB_AUTH_HPP

// PIN check with a lock after too many wrong tries
// Robot Club KMITL (RB27) BR team

#include <functional>
#include <map>
#include <mutex>
#include <string>

#define WEB_AUTH_MAX_TRIES 5		// wrong PINs in a row before the lock
#define WEB_AUTH_LOCK_SEC 30.0		// lock time per IP

class WebAuth{
	public:
		// clock gives seconds, a fake one is used by the tests
		WebAuth(const std::string &pin, std::function<double()> clock = nullptr);

		// true if the PIN is right; why = "bad_pin" or "locked" when not
		bool web_check(const std::string &ip, const std::string &pin, std::string &why);

	private:
		struct tFail{
			int i32Count = 0;
			double f64LockedUntil = 0.0;
		};
		std::string sPin;
		std::function<double()> clock;
		std::map<std::string, tFail> mFails;
		std::mutex mtx;
};

// Compare without leaving early on the first different byte
bool web_constTimeEqual(const std::string &a, const std::string &b);

#endif
