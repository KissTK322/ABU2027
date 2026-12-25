// BR sim player, one team that plays by itself on a clock from outside
// Robot Club KMITL (RB27) BR team
#include "sim_player.hpp"

#include <algorithm>
#include <cmath>

#include "sim_engine.hpp"

namespace brsim {

namespace {
constexpr double kWaitMax = 2.0;  // s, then it decides again, the other team changes the field
constexpr double kYawRate = 1.1;  // rad/s, like rotate_max_vel of the tracker
constexpr double kRamp = 0.15;    // part of the drive time to speed up, same to brake

// Part of the way after the part u of the time: speed up, drive, brake
double easeWay(double u){
	const double v = 1.0 / (1.0 - kRamp);
	if(u < kRamp) return 0.5 * v * u * u / kRamp;
	if(u > 1.0 - kRamp) return 1.0 - 0.5 * v * (1.0 - u) * (1.0 - u) / kRamp;
	return v * (u - 0.5 * kRamp);
}

std::string poiOf(const br::Action& a){
	switch(a.type){
		case br::ActionType::Place: return a.poi;
		case br::ActionType::EnterL1:
		case br::ActionType::GoPick:
		case br::ActionType::GetMustika: return "transfer";
		case br::ActionType::Enshrine: return "central_pillar";
		default: return "";
	}
}
} // namespace

SimPlayer::SimPlayer(const SimResources& res, uint64_t seed)
	: res_(res), sim_(res, seed), planner_(res.rs.planner, *res.model), pose_(sim_.truth().br.pose){}

void SimPlayer::tick(double t){
	const double dt = t - sim_.now();
	if(dt <= 0.0) return;
	sim_.advanceTo(t);
	// A few phases can end in one tick
	for(int guard = 0; guard < 20 && !sim_.over(); ++guard){
		if(phase_ == Phase::Idle){
			decide();
		}else if(phase_ == Phase::Wait){
			if(sim_.now() < wait_until_) break;
			phase_ = Phase::Idle;
		}else if(phase_ == Phase::Move){
			if(sim_.moveStatus() == OpStatus::Running) break;
			startWork();
		}else{
			if(sim_.mechStatus() == OpStatus::Running) break;
			const MechResult& r = sim_.mechResult();
			// The referee put it in the retry zone, or it climbed
			if(r.retry || (r.success && plan_.mech.set_pose)){
				pose_ = sim_.truth().br.pose;
				path_.clear();
			}
			finish(r.success, r.detail);
		}
	}
	updatePose(dt);
}

void SimPlayer::decide(){
	br::WorldState w = sim_.truth();
	w.sky_left_shared = std::max(0, 12 - sim_.skyDelivered());
	if(br::Spot* s = br::findSpot(w, rival_spot_)) s->accessible = false;
	action_ = planner_.decide(w).action;
	task_ = br::describe(action_);
	const bool park = action_.type == br::ActionType::Park;
	const bool nothing = park && parked_ && w.br.n_carry == 0;
	parked_ = park;
	if(action_.type == br::ActionType::Wait || nothing){
		wait_until_ = sim_.now() + (nothing ? kWaitMax : std::clamp(action_.wait_s, 0.5, kWaitMax));
		phase_ = Phase::Wait;
		return;
	}
	plan_ = SimWorld::MacroPlan{};
	if(br::checkLegal(w, action_, res_.scenario().rules).ok) plan_ = sim_.planMacro(action_);
	if(!plan_.ok){
		finish(false, "no plan");
		wait_until_ = sim_.now() + 1.0;
		phase_ = Phase::Wait;
		return;
	}
	startMove(action_, plan_);
}

void SimPlayer::startMove(const br::Action& a, const SimWorld::MacroPlan& plan){
	path_.clear();
	way_.clear();
	const std::string poi = poiOf(a);
	if(!poi.empty()){
		const br::Route r = res_.router->route(sim_.truth().br.tier, pose_, poi);
		for(const auto& leg : r.legs) path_.insert(path_.end(), leg.poses.begin(), leg.poses.end());
	}
	double sum = 0.0;
	for(size_t k = 0; k < path_.size(); ++k){
		if(k > 0) sum += std::hypot(path_[k].x - path_[k - 1].x, path_[k].y - path_[k - 1].y);
		way_.push_back(sum);
	}
	sim_.startMove(plan.move);
	phase_ = Phase::Move;
}

// The layer it carries still fits, and the other robot is not there
bool SimPlayer::placeStillFree() const {
	return action_.poi != rival_spot_ && br::checkLegal(sim_.truth(), action_, res_.scenario().rules).ok;
}

void SimPlayer::startWork(){
	if(action_.type == br::ActionType::Place && !placeStillFree()){
		finish(false, "spot taken");
		return;
	}
	if(!plan_.has_mech){
		finish(true, "ok");
		return;
	}
	sim_.startMech(plan_.mech);
	phase_ = Phase::Work;
}

void SimPlayer::finish(bool ok, const std::string& how){
	planner_.actionFinished(ok);
	events_.push_back({sim_.now(), br::describe(action_) + " " + (ok ? "ok" : how)});
	phase_ = Phase::Idle;
}

void SimPlayer::updatePose(double dt){
	if(path_.empty()) return;
	const double u = phase_ == Phase::Move ? sim_.moveProgress() : 1.0;
	const double s = easeWay(u) * way_.back();
	size_t k = 1;
	while(k + 1 < path_.size() && way_[k] < s) ++k;
	const br::Pose2& b = path_[std::min(k, path_.size() - 1)];
	const br::Pose2& a = path_[std::min(k, path_.size() - 1) - (path_.size() > 1 ? 1 : 0)];
	const double len = std::hypot(b.x - a.x, b.y - a.y);
	const double f = len > 1e-6 ? std::clamp((s - way_[k - 1]) / len, 0.0, 1.0) : 1.0;
	pose_.x = a.x + f * (b.x - a.x);
	pose_.y = a.y + f * (b.y - a.y);
	const double turn = br::wrapAngle(a.yaw + f * (b.yaw - a.yaw) - pose_.yaw);
	pose_.yaw = br::wrapAngle(pose_.yaw + std::clamp(turn, -kYawRate * dt, kYawRate * dt));
}

bool SimPlayer::setSpot(const br::Spot& s){
	br::Spot* mine = br::findSpot(sim_.mutableTruth(), s.id);
	if(!mine || s.height <= mine->height) return false;
	mine->layer = s.layer;
	mine->height = s.height;
	br::updateMandate(sim_.mutableTruth(), res_.scenario().rules);
	br::touch(sim_.mutableTruth());
	return true;
}

std::vector<PlayerEvent> SimPlayer::takeEvents(){
	std::vector<PlayerEvent> e;
	e.swap(events_);
	return e;
}
} // namespace brsim
