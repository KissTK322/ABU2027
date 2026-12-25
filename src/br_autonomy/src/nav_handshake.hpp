// BR navigation handshake with the iRob tracker (no ROS)
// Robot Club KMITL (RB27) BR team
#ifndef BR_AUTONOMY_NAV_HANDSHAKE_HPP
#define BR_AUTONOMY_NAV_HANDSHAKE_HPP

#include <functional>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "br_core/types.hpp"

namespace br_autonomy{

// irob_stat has no goal id, an old done / canceled can arrive any time (D6.3)
// - only `starting` moves WaitStarting -> Running, done / failed before it are stale
// - a `canceled` right after our own stop is ignored (ignore_window_s)
// - start while busy: stop first, send the path after the canceled echo
// - no `starting` in starting_timeout_s: resend once, then Failed
// - Running longer than stuck_factor * est + stuck_extra_s: stop and Failed
// - the pose does not move for stall_s: stop and Failed
//   far from the goal it hangs on something, the next path first goes back backoff_m
//   near the goal the tracker sent no speed, a new path is enough
class NavHandshake{
	public:
	struct Params {
		double starting_timeout_s = 1.0;
		double stop_settle_s = 0.3;
		double ignore_window_s = 1.0;
		double stuck_factor = 2.0;
		double stuck_extra_s = 3.0;
		double stall_s = 2.5;    // 0 = off
		double stall_dist = 0.05; // m, less than this is standing
		double stall_yaw = 0.09;  // rad
		double backoff_m = 0.25;  // 0 = do not go back
		double near_goal = 0.3;   // m, no going back this near
	};
	struct Io {
		std::function<void(const std::vector<br::Pose2>&)> publish_path;
		std::function<void()> publish_stop;
	};
	enum class State { Idle, Stopping, WaitStarting, Running, Succeeded, Failed };

	NavHandshake(Io io, Params p) : io_(std::move(io)), p_(p){}

	void start(const std::vector<br::Pose2>& wps, double est_time_s, double now);
	void stop(double now);
	void onStat(const std::string& stat, double now);
	void update(double now);
	void update(double now, const br::Pose2& pose); // the same with the stall check

	State state() const { return st_; }
	br_bt::OpStatus status() const;
	const std::string& detail() const { return detail_; }
	int staleIgnored() const { return stale_ignored_; }
	int resends() const { return total_resends_; }
	int stalls() const { return stalls_; }

	private:
	void sendPath(double now);
	void fail(const std::string& why){ st_ = State::Failed; detail_ = why; }

	Io io_;
	Params p_;
	State st_ = State::Idle;
	std::string detail_;
	std::vector<br::Pose2> wps_;
	double est_ = 0, t_sent_ = 0, t_stop_ = 0, t_running_ = 0, ignore_canceled_until_ = -1;
	int resends_ = 0, stale_ignored_ = 0, total_resends_ = 0;

	// Stall check
	std::vector<br::Pose2> trail_; // where the robot came from, one pose every 5 cm
	br::Pose2 stand_{};            // pose since t_stand_
	double t_stand_ = -1;
	bool stalled_ = false;
	int stalls_ = 0;
};
} // namespace br_autonomy

#endif
