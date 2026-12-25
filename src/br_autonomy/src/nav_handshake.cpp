// BR navigation handshake with the iRob tracker
// Robot Club KMITL (RB27) BR team

#include "nav_handshake.hpp"

#include <cmath>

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
	// Stood against something: go back the way the robot came, then the new path
	if(stalled_ && p_.backoff_m > 0 && !wps_.empty()){
		for(size_t i = trail_.size(); i-- > 0;){
			if(std::hypot(trail_[i].x - wps_[0].x, trail_[i].y - wps_[0].y) < p_.backoff_m) continue;
			br::Pose2 back = trail_[i];
			back.yaw = wps_[0].yaw;
			wps_.insert(wps_.begin() + 1, back);
			est_ += 2.0;
			break;
		}
	}
	stalled_ = false;
	t_stand_ = -1;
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

void NavHandshake::update(double now, const br::Pose2& pose){
	if(trail_.empty() || std::hypot(pose.x - trail_.back().x, pose.y - trail_.back().y) > 0.05){
		trail_.push_back(pose);
		if(trail_.size() > 40) trail_.erase(trail_.begin());
	}
	const double turn = std::fabs(std::remainder(pose.yaw - stand_.yaw, 2.0 * M_PI));
	if(st_ != State::Running || t_stand_ < 0 || turn > p_.stall_yaw ||
	   std::hypot(pose.x - stand_.x, pose.y - stand_.y) > p_.stall_dist){
		stand_ = pose;
		t_stand_ = now;
	}else if(p_.stall_s > 0 && now - t_stand_ > p_.stall_s){
		io_.publish_stop();
		ignore_canceled_until_ = now + p_.ignore_window_s;
		stalled_ = !wps_.empty() && std::hypot(pose.x - wps_.back().x, pose.y - wps_.back().y) > p_.near_goal;
		++stalls_;
		fail("stuck: the robot does not move");
	}
	update(now);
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
