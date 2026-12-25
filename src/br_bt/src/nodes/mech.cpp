// BR BT mechanism nodes
// Robot Club KMITL (RB27) BR team
#include "br_bt/nodes/mech.hpp"

#include <algorithm>
#include <cmath>

#include "br_bt/mech_ops.hpp"

namespace br_bt {

using BT::NodeStatus;

Tier tierFromPort(const std::string& s, Tier world_tier){
	if(s == "ground") return Tier::Ground;
	if(s == "L1") return Tier::L1;
	if(s == "L2") return Tier::L2;
	return world_tier;
}

// Mechanism

NodeStatus MechOpAction::failed(const std::string& why){
	active_ = false;
	brContext->failTask(std::string("MechAction(") + mech_op::name(op_) + "): " + why);
	return NodeStatus::FAILURE;
}

void MechOpAction::takeCarry(const MechResult& r){
	br::BrState& b = brContext->world.br;
	b.carry = {BlockType::None, BlockType::None};
	b.n_carry = 0;
	for(BlockType t : r.carry_after) br::addCarry(b, t);
}

NodeStatus MechOpAction::onStart(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	const std::string op = portOr<std::string>(*this, "op", "");
	MechGoal g{};
	g.timeout_s = c.params.mech_timeout_s;
	g.tier = c.world.br.tier;
	br::Action a;
	if(op == "PICK"){
		op_ = mech_op::PICK;
		a.type = br::ActionType::GoPick;
		a.poi = "transfer";
		a.n_earth = uint8_t(std::max(0, portOr<int>(*this, "n_earth", 0)));
		a.n_sky = uint8_t(std::max(0, portOr<int>(*this, "n_sky", 0)));
		g.n_earth = a.n_earth;
		g.n_sky = a.n_sky;
	}else if(op == "PLACE"){
		op_ = mech_op::PLACE;
		a.type = br::ActionType::Place;
		a.poi = portOr<std::string>(*this, "spot", "");
		const br::Spot* s = br::findSpot(c.world, a.poi);
		if(!s) return failed("unknown spot '" + a.poi + "'");
		const int layer = portOr<int>(*this, "layer", -1);
		g.layer = uint8_t(layer >= 0 ? layer : s->height);
		g.tier = s->tier;
		// The mechanism removes this block from its carry list
		(br::nextLayerNeeds(*s) == BlockType::Sky ? g.n_sky : g.n_earth) = 1;
	}else if(op == "CLIMB_UP"){
		op_ = mech_op::CLIMB_UP;
		a.type = br::ActionType::ClimbUp;
	}else if(op == "CLIMB_DOWN"){
		op_ = mech_op::CLIMB_DOWN;
		a.type = br::ActionType::ClimbDown;
	}else if(op == "GRAB_MUSTIKA"){
		op_ = mech_op::GRAB_MUSTIKA;
		a.type = br::ActionType::GetMustika;
		a.poi = "transfer";
	}else if(op == "ENSHRINE"){
		op_ = mech_op::ENSHRINE;
		a.type = br::ActionType::Enshrine;
		a.poi = "central_pillar";
	}else if(op == "RELEASE_ALL"){
		op_ = mech_op::RELEASE_ALL;
		a.type = br::ActionType::Park;
	}else{
		return failed("unknown op '" + op + "'");
	}
	g.op = op_;
	const br::Legality leg = br::checkLegal(c.world, a, c.rules);
	if(!leg.ok){
		c.violations.push_back(std::string("MechAction ") + op + " refused: " + leg.reason);
		c.log("VIOLATION (refused): " + c.violations.back());
		return failed("illegal: " + leg.reason);
	}
	action_ = a;
	deadline_ = brBackend->now() + g.timeout_s + 2.0;
	c.mech_failed = false;
	brBackend->startMech(g);
	active_ = true;
	return NodeStatus::RUNNING;
}

NodeStatus MechOpAction::onRunning(){
	BrContext& c = *brContext;
	const OpStatus st = brBackend->mechStatus();
	if(st == OpStatus::Running || st == OpStatus::Idle){
		if(brBackend->now() > deadline_){
			brBackend->cancelMech();
			return failed("timeout");
		}
		return NodeStatus::RUNNING;
	}
	const MechResult r = brBackend->mechResult();
	active_ = false;
	syncWorld(c, *brBackend);
	if(st == OpStatus::Succeeded && r.success){
		br::WorldState& w = c.world;
		const Tier tier_before = w.br.tier;
		const double t = w.t;
		const br::Pose2 pose = w.br.pose;
		const int tr_before = int(w.transfer.earth) + int(w.transfer.sky);
		w = c.model.applyAssumedSuccess(w, action_);
		w.t = t;
		w.br.pose = pose;
		const int taken = tr_before - (int(w.transfer.earth) + int(w.transfer.sky));
		if(taken > 0) c.last_obs_total = std::max(0, c.last_obs_total - taken);
		takeCarry(r);
		// A finished climb is a tier event, the grid follows it
		if(!c.params.tier_from_z && w.br.tier != tier_before) c.setTier(*brBackend, w.br.tier, "climb");
		br::touch(w);
		return NodeStatus::SUCCESS;
	}
	c.mech_failed = true;
	takeCarry(r); // gripper sensors are right after a failure
	if(r.observed_spot && op_ == mech_op::PLACE)
		if(br::Spot* b = br::findSpot(c.world, action_.poi)){ // the spot is not as believed, trust the sensor
			b->layer = r.observed_spot->layer;
			b->height = r.observed_spot->height;
			b->contested = true;
		}
	br::touch(c.world);
	return failed("mechanism reported failure: " + r.detail);
}

void MechOpAction::onHalted(){
	brBackend->cancelMech();
	active_ = false;
	brContext->task_failed = true;
}

// Transfer Area

NodeStatus TransferHasBlocksCondition::tick(){
	syncWorld(*brContext, *brBackend);
	const br::TransferArea& t = brContext->world.transfer;
	if(!t.from_perception) return NodeStatus::SUCCESS; // assume the blocks are there
	return t.earth >= portOr<int>(*this, "n_earth", 0) && t.sky >= portOr<int>(*this, "n_sky", 0) ? NodeStatus::SUCCESS
	                                                                                             : NodeStatus::FAILURE;
}

NodeStatus WaitForTransferAction::onStart(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	ne_ = portOr<int>(*this, "n_earth", 0);
	ns_ = portOr<int>(*this, "n_sky", 0);
	timeout_ = portOr<double>(*this, "timeout_s", 10.0);
	t_start_ = brBackend->now();
	const br::ActionTimings& tm = c.model.timings();
	const br::WorldState& w = c.world;
	if(ne_ + ns_ == 0){
		assume_wait_ = w.mustika == br::MustikaState::OnPillar ? tm.mustika_fetch_s : 0.0;
	}else{
		const int me = std::max(0, ne_ - int(w.transfer.earth)), ms = std::max(0, ns_ - int(w.transfer.sky));
		assume_wait_ = me * tm.tr_earth_trip_s + ms * tm.tr_sky_trip_s;
		if(w.tr_delivered == 0 && w.transfer.earth == 0 && w.transfer.sky == 0)
			assume_wait_ = std::max(assume_wait_, tm.tr_first_delivery_s - w.t);
		assume_wait_ = std::max(0.0, assume_wait_);
	}
	return check();
}

NodeStatus WaitForTransferAction::onRunning(){ return check(); }

NodeStatus WaitForTransferAction::check(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	const double elapsed = brBackend->now() - t_start_;
	const TransferObs o = brBackend->transferObs();
	if(o.valid){
		const bool ok = (ne_ + ns_ == 0) ? (o.mustika || c.world.mustika == br::MustikaState::AtTransfer)
		                             : (c.world.transfer.earth >= ne_ && c.world.transfer.sky >= ns_);
		if(ok) return NodeStatus::SUCCESS;
		if(elapsed >= timeout_ + assume_wait_){
			c.failTask("WaitForTransfer timed out");
			return NodeStatus::FAILURE;
		}
		return NodeStatus::RUNNING;
	}
	if(elapsed >= assume_wait_) return NodeStatus::SUCCESS; // assume the blocks arrived
	return NodeStatus::RUNNING;
}

// Tiers

NodeStatus ActivateTierGridAction::tick(){
	BrContext& c = *brContext;
	br::WorldState& w = c.world;
	const Tier t = tierFromPort(portOr<std::string>(*this, "tier", "auto"), w.br.tier);
	if(t == Tier::L2 && !c.rules.l2Allowed()){
		c.failTask("ActivateTierGrid L2: max_tier is L1");
		return NodeStatus::FAILURE;
	}
	if(c.params.tier_from_z){
		w.br.tier = t;
		if(t == Tier::L1 || t == Tier::L2) w.br.entered_L1_once = true;
		c.active_tier = t;
		c.syncGrids();
		br::touch(w);
		brBackend->onTierActivated(t, c.router.grid(t));
		c.log(std::string("tier grid activated: ") + br::toString(t));
		return NodeStatus::SUCCESS;
	}
	// The grid follows the tier state, the port never changes the state
	if(t != w.br.tier) c.log(std::string("WARN: ActivateTierGrid ") + br::toString(t) + " ignored, the tier state is " + br::toString(w.br.tier));
	c.setTier(*brBackend, w.br.tier, "ActivateTierGrid");
	c.log(std::string("tier grid activated: ") + br::toString(w.br.tier));
	return NodeStatus::SUCCESS;
}

bool ConfirmTierAction::agrees() const {
	const double z = brBackend->poseZ() - brContext->params.base_link_height;
	return std::fabs(z - brContext->tierZ(tier_)) <= brContext->params.tier_z_tol;
}

NodeStatus ConfirmTierAction::onStart(){
	BrContext& c = *brContext;
	tier_ = tierFromPort(portOr<std::string>(*this, "tier", "auto"), c.world.br.tier);
	const double timeout = portOr<double>(*this, "timeout_s", 2.0);
	if(c.params.tier_from_z){
		deadline_ = brBackend->now() + timeout;
		return onRunning();
	}
	// The event result is the truth, z gets a short look and may only warn
	if(tier_ != c.world.br.tier){
		c.failTask(std::string("ConfirmTier: the tier state is ") + br::toString(c.world.br.tier) + ", not " + br::toString(tier_));
		return NodeStatus::FAILURE;
	}
	deadline_ = brBackend->now() + std::min(timeout, c.params.tier_confirm_wait_s);
	return onRunning();
}

NodeStatus ConfirmTierAction::onRunning(){
	BrContext& c = *brContext;
	if(agrees()) return NodeStatus::SUCCESS;
	if(brBackend->now() >= deadline_){
		if(!c.params.tier_from_z){
			c.log(std::string("WARN: ConfirmTier: z does not agree with ") + br::toString(tier_) + " (tier kept)");
			return NodeStatus::SUCCESS;
		}
		c.failTask(std::string("ConfirmTier: z does not agree with ") + br::toString(tier_));
		return NodeStatus::FAILURE;
	}
	return NodeStatus::RUNNING;
}
} // namespace br_bt
