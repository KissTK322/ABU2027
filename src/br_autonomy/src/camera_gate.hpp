// BR camera gate, the camera is on only near a tower whose top colour can be read
// Robot Club KMITL (RB27) BR team
#ifndef BR_AUTONOMY_CAMERA_GATE_HPP
#define BR_AUTONOMY_CAMERA_GATE_HPP

#include <cmath>
#include <map>
#include <string>

#include "br_core/types.hpp"
#include "br_core/world_state.hpp"

namespace br_autonomy{

struct CameraGateParams{
	double near_m = 1.5;		// distance from the robot to the tower
	double half_angle = 0.9;	// rad, the tower is in front of the robot
	double hold_s = 1.0;		// stay on this long after the last reason
	double reread_s = 5.0;		// look again this long after a colour was read
};

class CameraGate{
	public:
	CameraGate(const CameraGateParams& p = CameraGateParams()) : p_(p){}

	// task: the current task, nullptr if there is none
	bool update(const br::WorldState& w, const br::Action* task, bool bFrozen, double f64Now){
		sSpot_ = bFrozen ? "" : find(w, task, f64Now);
		if(!sSpot_.empty()) f64Last_ = f64Now;
		bOn_ = !bFrozen && f64Now - f64Last_ < p_.hold_s;
		return bOn_;
	}

	// The colour of this tower is known now, no need to look for a while
	void seen(const std::string& id, double f64Now){ mapSeen_[id] = f64Now; }

	bool on() const { return bOn_; }
	const std::string& spot() const { return sSpot_; }

	private:
	// A complete tower in front, or the one that gets its Sky block now
	std::string find(const br::WorldState& w, const br::Action* task, double f64Now) const{
		bool bSky = false; // a Sky block on the robot
		for(uint8_t i = 0; i < w.br.n_carry; i++) bSky |= w.br.carry[i] == br::BlockType::Sky;
		for(const auto& s : w.spots){
			const bool bDone = s.height == 3 && s.layer[2].type == br::BlockType::Sky;
			const bool bSoon = s.height == 2 && bSky && task && task->type == br::ActionType::Place && task->poi == s.id;
			if((!bDone && !bSoon) || s.tier != w.br.tier) continue;
			const auto it = mapSeen_.find(s.id);
			if(bDone && it != mapSeen_.end() && f64Now - it->second < p_.reread_s) continue;
			const double dx = s.centre.x - w.br.pose.x;
			const double dy = s.centre.y - w.br.pose.y;
			if(std::hypot(dx, dy) > p_.near_m) continue;
			const double a = std::remainder(std::atan2(dy, dx) - w.br.pose.yaw, 2.0 * M_PI);
			if(std::fabs(a) < p_.half_angle) return s.id;
		}
		return "";
	}

	CameraGateParams p_;
	bool bOn_ = false;
	double f64Last_ = -1e9;
	std::string sSpot_;
	std::map<std::string, double> mapSeen_;
};

}

#endif
