#ifndef BR_BT_MOTION_HPP
#define BR_BT_MOTION_HPP
// Navigation node, the nav handshake is in the backend

#include "br_bt/nodes/common.hpp"

namespace br_bt {

// Route on the believed tier (drive legs only), start the path, follow motionStatus
// onHalted stops the motion. poi climb_station_nearest = nearest climb station
class NavigateToPoiAction : public BrStateful {
	public:
	using BrStateful::BrStateful;
	static BT::PortsList providedPorts(){
		return {BT::InputPort<std::string>("poi"), BT::InputPort<int>("approach_index", -1, "-1 = best approach pose"),
		        BT::InputPort<double>("timeout_s", "optional; default factor * estimate + extra")};
	}
	BT::NodeStatus onStart() override;
	BT::NodeStatus onRunning() override;
	void onHalted() override;

	private:
	bool plan();
	bool planRest(const br::Pose2& from);
	BT::NodeStatus failed(const std::string& why);

	std::string poi_;
	int approach_ = -1;
	double timeout_s_ = -1; // port value, < 0 = auto
	double deadline_ = 0;
	double idle_since_ = -1;
	int replans_left_ = 0;
	bool active_ = false;
	Tier start_tier_ = Tier::Ground; // tier at the start of the planned drive leg
	Tier end_tier_ = Tier::Ground; // tier at the end of the planned drive leg
	br::RouteLeg leg_;       // last planned leg
	std::string leg_poi_;
};
} // namespace br_bt

#endif
