// BR BT motion nodes
// Robot Club KMITL (RB27) BR team
#include "br_bt/nodes/motion.hpp"

#include <algorithm>
#include <cmath>

namespace br_bt {

using BT::NodeStatus;

NodeStatus NavigateToPoiAction::failed(const std::string& why){
	active_ = false;
	brContext->failTask("NavigateToPoi(" + poi_ + "): " + why);
	return NodeStatus::FAILURE;
}

bool NavigateToPoiAction::plan(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	c.syncGrids();
	const Tier tier = c.world.br.tier;
	const br::Pose2 from = c.world.br.pose;
	br::Route best;
	if(poi_ == "climb_station_nearest"){
		if(tier == Tier::Ground) return false;
		const char* action = tier == Tier::L1 ? "climb_up" : "climb_down";
		for(const auto& gc : c.router.grid(tier).connectors()){
			if(gc.kind != "mech" || gc.action != action || gc.from_cell.i < 0) continue;
			br::Route r = c.router.route(tier, from, tier, gc.from_pose);
			if(r.ok && (!best.ok || r.time_s < best.time_s)) best = std::move(r);
		}
	}else{
		best = c.router.route(tier, from, poi_, approach_);
	}
	if(!best.ok){
		if(planRest(from)) return true;
		c.log("route to '" + poi_ + "' failed: " + best.error);
		return false;
	}
	for(const auto& leg : best.legs)
		if(leg.kind != br::RouteLeg::Kind::Drive){
			c.log("route to '" + poi_ + "' needs a mechanism leg (" + leg.action + "), not driven by NavigateToPoi");
			return false;
		}
	if(best.legs.empty() || best.legs.front().poses.size() < 2) return false;
	start_tier_ = tier;
	end_tier_ = best.legs.front().end_tier;
	c.leg_tier = end_tier_;
	leg_ = best.legs.front();
	leg_poi_ = poi_;
	const double est = best.time_s;
	deadline_ = brBackend->now() + (timeout_s_ > 0 ? timeout_s_ : c.params.nav_timeout_factor * est + c.params.nav_timeout_extra_s);
	idle_since_ = -1;
	brBackend->startPath(best.legs.front().poses, est);
	return true;
}

// Stopped on the ramp or just after it: the grid of the tier we came from has no cell
// there. Drive the rest of the same path, the tier changes at its end as always
bool NavigateToPoiAction::planRest(const br::Pose2& from){
	BrContext& c = *brContext;
	const auto& p = leg_.poses;
	if(p.size() < 2 || leg_poi_ != poi_ || leg_.tier == leg_.end_tier || leg_.tier != c.world.br.tier) return false;
	size_t next = 0;
	double near = 0.5; // m, farther than this it is not on the path any more
	for(size_t i = 1; i < p.size(); ++i){
		const double dx = p[i].x - p[i - 1].x, dy = p[i].y - p[i - 1].y;
		const double l2 = dx * dx + dy * dy;
		const double k = l2 > 0 ? std::clamp(((from.x - p[i - 1].x) * dx + (from.y - p[i - 1].y) * dy) / l2, 0.0, 1.0) : 0.0;
		const double d = std::hypot(from.x - p[i - 1].x - k * dx, from.y - p[i - 1].y - k * dy);
		if(d < near){
			near = d;
			next = i;
		}
	}
	if(next == 0) return false;
	std::vector<br::Pose2> rest{from};
	rest.insert(rest.end(), p.begin() + static_cast<long>(next), p.end());
	c.log("no route from here, driving the rest of the path to " + poi_);
	start_tier_ = leg_.tier;
	end_tier_ = leg_.end_tier;
	c.leg_tier = end_tier_;
	deadline_ = brBackend->now() + (timeout_s_ > 0 ? timeout_s_ : c.params.nav_timeout_factor * leg_.time_s + c.params.nav_timeout_extra_s);
	idle_since_ = -1;
	brBackend->startPath(rest, leg_.time_s);
	return true;
}

NodeStatus NavigateToPoiAction::onStart(){
	poi_ = portOr<std::string>(*this, "poi", "");
	approach_ = portOr<int>(*this, "approach_index", -1);
	timeout_s_ = portOr<double>(*this, "timeout_s", -1.0);
	replans_left_ = brContext->params.nav_replans;
	if(poi_.empty()) return failed("empty poi");
	if(!plan()) return failed("no route");
	active_ = true;
	return NodeStatus::RUNNING;
}

NodeStatus NavigateToPoiAction::onRunning(){
	switch(brBackend->motionStatus()){
		case OpStatus::Succeeded:
			active_ = false;
			syncWorld(*brContext, *brBackend);
			// A drive connector (ramp or stairs) at the end of the leg is a tier event
			if(!brContext->params.tier_from_z && end_tier_ != start_tier_)
				brContext->setTier(*brBackend, end_tier_, "drive connector " + poi_);
			return NodeStatus::SUCCESS;
		case OpStatus::Failed:
			if(replans_left_-- > 0){
				++brContext->n_replans;
				brContext->log("motion failed, re-planning to " + poi_);
				if(plan()) return NodeStatus::RUNNING;
			}
			return failed("motion failed");
		case OpStatus::Idle:
			// The backend did not accept the goal yet (or lost it), wait one second
			if(idle_since_ < 0) idle_since_ = brBackend->now();
			if(brBackend->now() - idle_since_ > 1.0){
				brBackend->stopMotion();
				return failed("backend idle after startPath");
			}
			break;
		case OpStatus::Running:
			idle_since_ = -1;
			break;
	}
	if(brBackend->now() > deadline_){
		brBackend->stopMotion();
		return failed("timeout");
	}
	return NodeStatus::RUNNING;
}

void NavigateToPoiAction::onHalted(){
	brBackend->stopMotion();
	active_ = false;
	brContext->task_failed = true; // interrupted, not a finished task
}
} // namespace br_bt
