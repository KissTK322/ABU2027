// BR BT planning nodes
// Robot Club KMITL (RB27) BR team
#include "br_bt/nodes/planning.hpp"

#include <algorithm>

namespace br_bt {

using BT::NodeStatus;

namespace {
const char* taskName(br::ActionType t){
	switch(t){
		case br::ActionType::EnterL1: return "ENTER_L1";
		case br::ActionType::GoPick: return "PICK";
		case br::ActionType::Place: return "PLACE";
		case br::ActionType::ClimbUp: return "CLIMB_UP";
		case br::ActionType::ClimbDown: return "CLIMB_DOWN";
		case br::ActionType::GetMustika: return "MUSTIKA";
		case br::ActionType::Enshrine: return "ENSHRINE";
		case br::ActionType::Wait: return "WAIT";
		case br::ActionType::Park: return "PARK";
	}
	return "WAIT";
}
} // namespace

NodeStatus SelectNextTaskAction::tick(){
	BrContext& c = *brContext;
	syncWorld(c, *brBackend);
	c.syncGrids();
	if(c.have_task && c.planner.params().strategy.rfind("script", 0) == 0) c.planner.actionFinished(!c.task_failed);
	c.task_failed = false;
	c.mech_failed = false;

	br::Decision d = c.planner.decide(c.world);
	const br::Legality leg = br::checkLegal(c.world, d.action, c.rules);
	if(!leg.ok){  // the planner should never return this, refuse it
		c.violations.push_back("planner returned an illegal action " + br::describe(d.action) + ": " + leg.reason);
		c.log("VIOLATION (refused): " + c.violations.back());
		d.action = br::Action{};
		d.action.type = br::ActionType::Wait;
		d.action.wait_s = 0.5;
	}
	c.current_action = d.action;
	c.have_task = true;
	if(d.action.type != br::ActionType::Park && d.action.type != br::ActionType::Wait) c.endgame_done = false;
	c.history.push_back({c.world.t, d.action, d.why});

	std::string poi = d.action.poi;
	if(d.action.type == br::ActionType::GoPick || d.action.type == br::ActionType::EnterL1 || d.action.type == br::ActionType::GetMustika)
		poi = "transfer";
	if(d.action.type == br::ActionType::Enshrine) poi = "central_pillar";
	setOutput("task_type", std::string(taskName(d.action.type)));
	setOutput("task_poi", poi);
	setOutput("n_earth", int(d.action.n_earth));
	setOutput("n_sky", int(d.action.n_sky));
	setOutput("wait_s", d.action.wait_s);
	return NodeStatus::SUCCESS;
}

NodeStatus SpotStillValidCondition::tick(){
	const std::string id = portOr<std::string>(*this, "spot", "");
	const br::Spot* s = br::findSpot(brContext->world, id);
	if(!s || !s->accessible) return NodeStatus::FAILURE;
	const br::BlockType need = br::nextLayerNeeds(*s);
	if(need == br::BlockType::None || !br::carries(brContext->world.br, need)){
		brContext->failTask("spot " + id + " no longer matches the carried blocks");
		return NodeStatus::FAILURE;
	}
	return NodeStatus::SUCCESS;
}

NodeStatus CommitFailureAction::tick(){
	BrContext& c = *brContext;
	br::WorldState& w = c.world;
	c.task_failed = true;
	const std::string id = portOr<std::string>(*this, "task_poi", "");
	if(br::Spot* s = br::findSpot(w, id)){
		if(s->failed_attempts < 255) ++s->failed_attempts; // the planner backs off after 2
	}
	c.log("task failed: " + br::describe(c.current_action) + (id.empty() ? "" : " @" + id));
	br::touch(w);
	return NodeStatus::SUCCESS;
}

NodeStatus WaitTaskAction::onStart(){
	const double s = std::min(std::max(0.0, portOr<double>(*this, "wait_s", 0.2)), brContext->params.wait_task_max_s);
	until_ = brBackend->now() + s;
	return s <= 0 ? NodeStatus::SUCCESS : NodeStatus::RUNNING;
}

NodeStatus WaitTaskAction::onRunning(){ return brBackend->now() >= until_ ? NodeStatus::SUCCESS : NodeStatus::RUNNING; }
} // namespace br_bt
