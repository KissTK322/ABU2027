#ifndef BR_BT_MECH_HPP
#define BR_BT_MECH_HPP
// Mechanism, Transfer Area and tier nodes

#include "br_bt/nodes/common.hpp"

namespace br_bt {

// One Mechanism goal. op: PICK PLACE CLIMB_UP CLIMB_DOWN GRAB_MUSTIKA ENSHRINE
// RELEASE_ALL
// An illegal goal goes to ctx.violations and FAILURE, never to the backend
class MechOpAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){
		return {BT::InputPort<std::string>("op"), BT::InputPort<std::string>("spot", "", "PLACE: building spot id"),
		        BT::InputPort<int>("n_earth", 0, "PICK"), BT::InputPort<int>("n_sky", 0, "PICK"),
		        BT::InputPort<int>("layer", -1, "PLACE: -1 = derive from the world")};
	}
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override;

	private:
	BT::NodeStatus failed(const std::string& why);
	void takeCarry(const MechResult& r);

	br::Action action_;
	uint8_t op_ = 0;
	double deadline_ = 0;
	bool active_ = false;
};

class TransferHasBlocksCondition : public BrCondition {
	public:
	using BrCondition::BrCondition;
	static BT::PortsList providedPorts(){ return {BT::InputPort<int>("n_earth", 0, ""), BT::InputPort<int>("n_sky", 0, "")}; }
	BT::NodeStatus tick() override;
};

// RUNNING until the Transfer Area holds the blocks (0 and 0: until the Mustika is there)
// FAILURE after timeout_s plus the expected delivery wait
// Without an observation it waits the expected time and assumes the blocks are there
class WaitForTransferAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){
		return {BT::InputPort<int>("n_earth", 0, ""), BT::InputPort<int>("n_sky", 0, ""), BT::InputPort<double>("timeout_s", 10.0, "")};
	}
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override { brContext->task_failed = true; }

	private:
	BT::NodeStatus check();
	int ne_ = 0, ns_ = 0;
	double t_start_ = 0, timeout_ = 10, assume_wait_ = 0;
};

// Set the believed tier (ground, L1, L2 or auto) and update the dynamic grid layer
class ActivateTierGridAction : public BrSync {
	public:
	using BrSync::BrSync;
	static BT::PortsList providedPorts(){ return {BT::InputPort<std::string>("tier", "auto", "ground | L1 | L2 | auto")}; }
	BT::NodeStatus tick() override;
};

// Wait until poseZ() - base_link_height matches the tier surface z. FAILURE on timeout
class ConfirmTierAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){
		return {BT::InputPort<std::string>("tier", "auto", "ground | L1 | L2 | auto"), BT::InputPort<double>("timeout_s", 2.0, "")};
	}
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override { brContext->task_failed = true; }

	private:
	bool agrees() const;
	Tier tier_ = Tier::Ground;
	double deadline_ = 0;
};

// Tier from a port string
Tier tierFromPort(const std::string& s, Tier world_tier);
} // namespace br_bt

#endif
