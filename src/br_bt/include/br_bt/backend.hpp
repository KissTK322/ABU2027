#ifndef BR_BT_BACKEND_HPP
#define BR_BT_BACKEND_HPP
// Robot backend of the BT nodes
// Used by RosBackend, SimBackend and the test MockBackend. No ROS here

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "br_core/grid.hpp"
#include "br_core/types.hpp"
#include "br_core/world_state.hpp"

namespace br_bt {

using br::BlockType;
using br::Grid;
using br::Pose2;
using br::Team;
using br::Tier;

enum class OpStatus { Idle, Running, Succeeded, Failed };
struct StartInfo { bool pressed; Team team; uint8_t zone; bool is_retry; uint64_t seq; };
struct MechGoal { uint8_t op, n_earth, n_sky, layer; Tier tier; double timeout_s; };
struct MechResult {
	bool success;
	std::vector<BlockType> carry_after;
	std::string detail;
	// What the BR saw at the Building Spot of a failed PLACE (the opponent changed it)
	// MechOpAction copies it into the belief. Empty if there is no spot perception
	std::optional<br::Spot> observed_spot = std::nullopt;
};
struct TransferObs { uint8_t n_earth, n_sky; bool mustika; double stamp; bool valid; };

class IRobotBackend {
	public:
	virtual ~IRobotBackend() = default;
	virtual double now() = 0;                                 // s, monotonic (virtual in sim)
	virtual Pose2 pose() = 0; virtual double poseZ() = 0; virtual bool localizationOk() = 0;
	virtual void startPath(const std::vector<Pose2>& wps, double est_time_s) = 0;
	virtual OpStatus motionStatus() = 0; virtual void stopMotion() = 0;
	virtual void startMech(const MechGoal&) = 0; virtual OpStatus mechStatus() = 0;
	virtual MechResult mechResult() = 0; virtual void cancelMech() = 0;
	virtual StartInfo startInfo() = 0; virtual bool frozen() = 0;
	virtual TransferObs transferObs() = 0;
	virtual void reinitLocalization(const Pose2& p, double z) = 0; virtual OpStatus reinitStatus() = 0;
	virtual void onTierActivated(Tier, const Grid&){}         // viz hook
};
} // namespace br_bt

#endif
