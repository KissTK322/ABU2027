// BR BT endgame nodes
// Robot Club KMITL (RB27) BR team
#include "br_bt/nodes/endgame.hpp"

#include <cmath>

#include "br_bt/mech_ops.hpp"

namespace br_bt {

using BT::NodeStatus;

NodeStatus ReleaseAndRetreatAction::finish(){
	brContext->endgame_done = true;
	brContext->log("released and retreated");
	return NodeStatus::SUCCESS;
}

NodeStatus ReleaseAndRetreatAction::onStart(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	const br::BrState& b = c.world.br;
	if(c.endgame_done && b.n_carry == 0 && !b.mustika) return NodeStatus::SUCCESS;
	if(b.n_carry > 0 || b.mustika){
		MechGoal g{};
		g.op = mech_op::RELEASE_ALL;
		g.tier = b.tier;
		g.timeout_s = c.params.release_timeout_s;
		deadline_ = brBackend->now() + g.timeout_s + 1.0;
		phase_ = Phase::Release;
		brBackend->startMech(g);
		return NodeStatus::RUNNING;
	}
	return startRetreat();
}

NodeStatus ReleaseAndRetreatAction::startRetreat(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	c.syncGrids();
	const br::WorldState& w = c.world;
	const br::Spot* nearest = nullptr;
	double bd = 1e9;
	for(const auto& s : w.spots){
		if(s.height == 0 || s.tier != w.br.tier) continue;
		const double d = std::hypot(s.centre.x - w.br.pose.x, s.centre.y - w.br.pose.y);
		if(d < bd){
			bd = d;
			nearest = &s;
		}
	}
	if(!nearest || bd > c.params.retreat_trigger_m) return finish();
	const double ux = bd > 1e-6 ? (w.br.pose.x - nearest->centre.x) / bd : 1.0;
	const double uy = bd > 1e-6 ? (w.br.pose.y - nearest->centre.y) / bd : 0.0;
	br::Pose2 goal = w.br.pose;
	goal.x += ux * c.params.retreat_distance_m;
	goal.y += uy * c.params.retreat_distance_m;
	const br::Route r = c.router.route(w.br.tier, w.br.pose, w.br.tier, goal);
	if(!r.ok || r.legs.empty() || r.legs.front().kind != br::RouteLeg::Kind::Drive || r.legs.front().poses.size() < 2){
		c.log("retreat skipped: no route");
		return finish();
	}
	phase_ = Phase::Retreat;
	deadline_ = brBackend->now() + c.params.retreat_timeout_s;
	brBackend->startPath(r.legs.front().poses, r.time_s);
	return NodeStatus::RUNNING;
}

NodeStatus ReleaseAndRetreatAction::onRunning(){
	BrContext& c = *brContext;
	if(phase_ == Phase::Release){
		const OpStatus st = brBackend->mechStatus();
		if(st == OpStatus::Running || st == OpStatus::Idle){
			if(brBackend->now() <= deadline_) return NodeStatus::RUNNING;
			brBackend->cancelMech();
			c.log("WARN: release timed out");
		}else if(st == OpStatus::Failed){
			c.log("WARN: release failed: " + brBackend->mechResult().detail);
		}
		const MechResult r = brBackend->mechResult();
		br::BrState& b = c.world.br;
		b.carry = {BlockType::None, BlockType::None};
		b.n_carry = 0;
		for(BlockType t : r.carry_after) br::addCarry(b, t);
		if(st == OpStatus::Succeeded) b.mustika = false; // released with everything else
		br::touch(c.world);
		return startRetreat();
	}
	const OpStatus st = brBackend->motionStatus();
	if(st == OpStatus::Succeeded || st == OpStatus::Failed) return finish();
	if(brBackend->now() > deadline_){
		brBackend->stopMotion();
		return finish();
	}
	return NodeStatus::RUNNING;
}

void ReleaseAndRetreatAction::onHalted(){
	brBackend->stopMotion();
	if(phase_ == Phase::Release) brBackend->cancelMech();
}
} // namespace br_bt
