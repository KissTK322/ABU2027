// BR navigation handshake with the iRob tracker
// Robot Club KMITL (RB27) BR team

#include "nav_handshake.hpp"

namespace br_autonomy{

using br_bt::OpStatus;

OpStatus NavHandshake::status() const{
	switch(st_){
		case State::Idle: return OpStatus::Idle;
		case State::Stopping:
		case State::WaitStarting:
		case State::Running: return OpStatus::Running;
		case State::Succeeded: return OpStatus::Succeeded;
		case State::Failed: return OpStatus::Failed;
	}
	return OpStatus::Idle;
}

void NavHandshake::start(const std::vector<br::Pose2>& wps, double est_time_s, double now){
	wps_ = wps;
	est_ = est_time_s;
	detail_.clear();
	if(st_ == State::Stopping || st_ == State::WaitStarting || st_ == State::Running){
		io_.publish_stop(); // the tracker is (or may be) busy: stop it first, the path follows the echo
		ignore_canceled_until_ = now + p_.ignore_window_s;
		t_stop_ = now;
		st_ = State::Stopping;
		return;
	}
	sendPath(now);
}

void NavHandshake::sendPath(double now){
	io_.publish_path(wps_);
	t_sent_ = now;
	resends_ = 0;
	st_ = State::WaitStarting;
}

void NavHandshake::stop(double now){
	io_.publish_stop();
	ignore_canceled_until_ = now + p_.ignore_window_s;
	st_ = State::Idle;
}

void NavHandshake::onStat(const std::string& s, double now){
	const bool ign_cancel = now <= ignore_canceled_until_;
	switch(st_){
		case State::Stopping:
			if(s == "canceled") sendPath(now); // the echo of our stop
			break;
		case State::WaitStarting:
			// new tracker says "running", old one says "starting"
			if(s == "running" || s == "starting"){
				st_ = State::Running;
				t_running_ = now;
			}else if(s == "canceled"){
				if(ign_cancel) ++stale_ignored_;
				else fail("tracker canceled the goal before starting (empty path?)");
			}else{
				++stale_ignored_; // done / failed before our `starting` belong to an older goal
			}
			break;
		case State::Running:
			if(s == "done") st_ = State::Succeeded;
			else if(s == "failed") fail("tracker reported failed");
			else if(s == "canceled"){
				if(ign_cancel) ++stale_ignored_;
				else fail("tracker canceled the goal");
			}
			break;
		default: break; // Idle / Succeeded / Failed: nothing is expected
	}
}

void NavHandshake::update(double now){
	switch(st_){
		case State::Stopping:
			if(now - t_stop_ > p_.stop_settle_s) sendPath(now);
			break;
		case State::WaitStarting:
			if(now - t_sent_ > p_.starting_timeout_s){
				if(resends_ == 0){
					io_.publish_path(wps_);
					++resends_;
					++total_resends_;
					t_sent_ = now;
				}else{
					fail("no `starting` from the tracker after a resend");
				}
			}
			break;
		case State::Running:
			if(now - t_sent_ > p_.stuck_factor * est_ + p_.stuck_extra_s){
				io_.publish_stop();
				ignore_canceled_until_ = now + p_.ignore_window_s;
				fail("stuck: no `done` within 2 * est + 3 s");
			}
			break;
		default: break;
	}
}

} // namespace br_autonomy
