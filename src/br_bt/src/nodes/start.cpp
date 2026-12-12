// BR BT start nodes
// Robot Club KMITL (RB27) BR team
#include "br_bt/nodes/start.hpp"

#include <cmath>

namespace br_bt {

using BT::NodeStatus;

NodeStatus WaitForStartAction::check(){
	const StartInfo si = brBackend->startInfo();
	if(!si.pressed) return NodeStatus::RUNNING;
	if(brContext->t0 < 0){
		brContext->t0 = brBackend->now();
		brContext->world.t = 0;
		brContext->log("start pressed");
		if(si.team != brContext->world.team) brContext->log("WARN: start team differs from the context team");
	}else if(si.seq != brContext->consumed_seq){
		brContext->log(si.is_retry ? "retry start pressed" : "start pressed again");
	}
	brContext->consumed_seq = si.seq;
	setOutput("zone", int(si.zone));
	setOutput("is_retry", si.is_retry);
	return NodeStatus::SUCCESS;
}

NodeStatus InitLocalizationAction::onStart(){
	const StartInfo si = brBackend->startInfo();
	if(brContext->init_done && brContext->init_seq == si.seq) return NodeStatus::SUCCESS; // resume after a freeze, the pose is still valid
	const int zone = portOr<int>(*this, "zone", int(si.zone));
	const Pose2 p = zonePose(*brContext, zone);
	br::WorldState& w = brContext->world;
	w.br.pose = p;
	w.br.tier = zone == 2 ? Tier::L1 : Tier::Ground;
	if(zone == 2 && !w.br.entered_L1_once) brContext->log("WARN: L1 retry zone used before the BR ever entered L1");
	br::touch(w);
	// A start or retry press sets the zone tier and its grid
	if(!brContext->params.tier_from_z) brContext->setTier(*brBackend, w.br.tier, zone == 2 ? "retry press" : "start press", true);
	brBackend->reinitLocalization(p, brContext->tierZ(w.br.tier) + brContext->params.base_link_height);
	brContext->init_seq = si.seq;
	brContext->init_done = true;
	t_start_ = brBackend->now();
	return NodeStatus::RUNNING;
}

NodeStatus InitLocalizationAction::onRunning(){
	const OpStatus st = brBackend->reinitStatus();
	if(st != OpStatus::Running && brBackend->localizationOk()) return NodeStatus::SUCCESS;
	if(brBackend->now() - t_start_ >= brContext->params.init_loc_timeout_s){
		brContext->log("WARN: localization not confirmed within the timeout, continuing");
		return NodeStatus::SUCCESS;
	}
	return NodeStatus::RUNNING;
}

NodeStatus NoNewStartCondition::tick(){
	if(brContext->t0 < 0) return NodeStatus::SUCCESS;
	const StartInfo si = brBackend->startInfo();
	return (si.pressed && si.seq != brContext->consumed_seq) ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
}

NodeStatus LocalizationOkCondition::tick(){
	if(!brBackend->localizationOk()) return NodeStatus::FAILURE;
	if(!brContext->params.tier_from_z){
		brContext->checkTierZ(*brBackend); // sets localization_suspect, never fails the tree
		return NodeStatus::SUCCESS;
	}
	const double expect = brContext->tierZ(brContext->world.br.tier) + brContext->params.base_link_height;
	return std::fabs(brBackend->poseZ() - expect) <= brContext->params.tier_z_tol ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus IsEndgameCondition::tick(){
	syncWorld(*brContext, *brBackend);
	const double margin = portOr<double>(*this, "margin_s", 6.0);
	return brContext->world.t >= brContext->world.t_end - margin ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}
} // namespace br_bt
