// BR localization client, (re)starts the Cartographer trajectory at a zone pose
// Robot Club KMITL (RB27) BR team
#ifndef BR_AUTONOMY_LOCALIZATION_CLIENT_HPP
#define BR_AUTONOMY_LOCALIZATION_CLIENT_HPP

#include <memory>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "rclcpp/rclcpp.hpp"

namespace br_autonomy{

// mode none: nothing to do, reinit succeeds at once
// mode cartographer: finish and start trajectory (docs/design.md D5.3)
// needs cartographer_ros_msgs at build time, else reinit fails
struct LocalizationParams{
	std::string mode = "none"; // none | cartographer
	std::string configuration_directory;
	std::string configuration_basename = "br_localize_3d.lua";
	std::string start_service = "/start_trajectory";
	std::string finish_service = "/finish_trajectory";
	int relative_to_trajectory_id = 0; // the frozen map trajectory
	// Start pose of trajectory 0 of the frozen map, in the field frame (x, y, z, yaw).
	// The initial pose is sent from it. All zeros = map frame is field frame (real robot)
	std::vector<double> origin = {0.0, 0.0, 0.0, 0.0};
	double timeout_s = 5.0;
	// Wait between finish and start. A scan from before the finish that comes
	// after the start stops cartographer_node ("Non-sorted data added to queue")
	double start_wait_s = 0.3;
	// A trajectory runs at least this long before the finish. With less than
	// 3 nodes the last optimization also stops cartographer_node
	// (standing it makes one node in motion_filter.max_time_seconds, 0.5 s)
	double min_run_s = 3.0;
};

class LocalizationClient{
	public:
	LocalizationClient(rclcpp::Node& node, LocalizationParams p);
	~LocalizationClient();
	// Start a (re)init at (pose, z) in the map frame, a running one is superseded
	void reinit(const br::Pose2& p, double z);
	br_bt::OpStatus status() const;
	const std::string& detail() const;
	static constexpr bool haveCartographer(){
#ifdef BR_HAVE_CARTOGRAPHER_MSGS
		return true;
#else
		return false;
#endif
	}

	private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};
} // namespace br_autonomy

#endif
