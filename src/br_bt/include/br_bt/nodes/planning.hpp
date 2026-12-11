#ifndef BR_BT_PLANNING_HPP
#define BR_BT_PLANNING_HPP
// Planning nodes: SelectNextTask, SpotStillValid, CommitFailure, WaitTask

#include "br_bt/nodes/common.hpp"

namespace br_bt {

// Ask the planner what to do next and write it to the blackboard
// task_type: ENTER_L1 PICK PLACE CLIMB_UP CLIMB_DOWN MUSTIKA ENSHRINE WAIT PARK
class SelectNextTaskAction : public BrSync {
	public:
	using BrSync::BrSync;
	static BT::PortsList providedPorts(){
		return {BT::OutputPort<std::string>("task_type"), BT::OutputPort<std::string>("task_poi"), BT::OutputPort<int>("n_earth"),
		        BT::OutputPort<int>("n_sky"), BT::OutputPort<double>("wait_s")};
	}
	BT::NodeStatus tick() override;
};

// The next layer of the spot matches what the BR carries, and the spot is reachable
class SpotStillValidCondition : public BrCondition {
	public:
	using BrCondition::BrCondition;
	static BT::PortsList providedPorts(){ return {BT::InputPort<std::string>("spot")}; }
	BT::NodeStatus tick() override;
};

// Record a failed task (spot attempts, carry from the gripper sensors)
// Always returns SUCCESS, it sits in a Fallback after the failed sequence
class CommitFailureAction : public BrSync {
	public:
	using BrSync::BrSync;
	static BT::PortsList providedPorts(){ return {BT::InputPort<std::string>("task_poi")}; }
	BT::NodeStatus tick() override;
};

// Wait min(wait_s, wait_task_max_s) on the backend clock (works with virtual time)
class WaitTaskAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){ return {BT::InputPort<double>("wait_s", 0.2, "seconds")}; }
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override {}

	private:
	double until_ = 0;
};
} // namespace br_bt

#endif
