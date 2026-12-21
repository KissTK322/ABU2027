#ifndef BR_BT_ENDGAME_HPP
#define BR_BT_ENDGAME_HPP
// Endgame nodes: release and retreat, hold until the buzzer

#include <algorithm>

#include "br_bt/nodes/common.hpp"

namespace br_bt {

// Release everything (if carrying), then drive away from the nearest tower
// Skips the retreat if no tower is close. Always ends with SUCCESS unless halted
class ReleaseAndRetreatAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){ return {}; }
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override;

	private:
	enum class Phase { Release, Retreat };
	BT::NodeStatus startRetreat();
	BT::NodeStatus finish();

	Phase phase_ = Phase::Release;
	double deadline_ = 0;
};

// Stop the motors once, then stay RUNNING (v4 has no AlwaysRunning)
class HoldUntilBuzzerAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){ return {}; }
	BT::NodeStatus onStart() override {
		brBackend->stopMotion();
		brContext->log("holding until the buzzer");
		return BT::NodeStatus::RUNNING;
	}
	BT::NodeStatus onRunning() override {
		brContext->world.t = std::min(brContext->matchTime(brBackend->now()), brContext->world.t_end);
		return BT::NodeStatus::RUNNING;
	}
	void onHalted() override {}
};
} // namespace br_bt

#endif
