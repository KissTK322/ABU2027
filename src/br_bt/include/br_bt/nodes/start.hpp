#ifndef BR_BT_START_HPP
#define BR_BT_START_HPP
// Start, freeze, localization and endgame timing nodes

#include "br_bt/nodes/common.hpp"

namespace br_bt {

// RUNNING until the start switch is pressed, sets t0 at the first press
// Outputs zone and is_retry
class WaitForStartAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){ return {BT::OutputPort<int>("zone"), BT::OutputPort<bool>("is_retry")}; }
	BT::NodeStatus onStart() override { return check(); }
	BT::NodeStatus onRunning() override { return check(); }
	void onHalted() override {}

	private:
	BT::NodeStatus check();
};

// Set the localization to the zone pose (once per start press), then wait for it
class InitLocalizationAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){ return {BT::InputPort<int>("zone")}; }
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override {}

	private:
	double t_start_ = 0;
};

class NotFrozenCondition : public BrCondition {
	public:
	using BrCondition::BrCondition;
	static BT::PortsList providedPorts(){ return {}; }
	BT::NodeStatus tick() override { return brBackend->frozen() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS; }
};

// FAILURE when a new start press came after the one WaitForStart used
// The guard is halted and the outer loop starts again
class NoNewStartCondition : public BrCondition {
	public:
	using BrCondition::BrCondition;
	static BT::PortsList providedPorts(){ return {}; }
	BT::NodeStatus tick() override;
};

// Localization is fine. tier_from_z: and z matches the believed tier
// Events mode: z only feeds the localization_suspect flag
class LocalizationOkCondition : public BrCondition {
	public:
	using BrCondition::BrCondition;
	static BT::PortsList providedPorts(){ return {}; }
	BT::NodeStatus tick() override;
};

class IsEndgameCondition : public BrCondition {
	public:
	using BrCondition::BrCondition;
	static BT::PortsList providedPorts(){ return {BT::InputPort<double>("margin_s", 6.0, "endgame starts at t_end - margin_s")}; }
	BT::NodeStatus tick() override;
};
} // namespace br_bt

#endif
