// BR robot backend, br_bt::IRobotBackend on ROS 2
// Robot Club KMITL (RB27) BR team
// One thread only, see docs/design.md D6.2
#ifndef BR_AUTONOMY_ROS_BACKEND_HPP
#define BR_AUTONOMY_ROS_BACKEND_HPP

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "br_interfaces/action/mechanism.hpp"
#include "br_interfaces/msg/start_cmd.hpp"
#include "br_interfaces/msg/transfer_area_state.hpp"
#include "irob_msgs/msg/irob_cmd_msg.hpp"
#include "localization_client.hpp"
#include "nav_handshake.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tier_grid_manager.hpp"

namespace br_autonomy{

struct RosBackendParams{
	std::string map_frame = "map", base_frame = "base_link";
	double tf_timeout_s = 0.5;          // localizationOk() needs a TF newer than this
	double transfer_obs_timeout_s = 1.5; // perception older than this is "not valid" (BT assumes deliveries)
	bool latched_inputs = true;         // start / freeze subscribed transient_local
	NavHandshake::Params nav;
	LocalizationParams loc;
};

class RosBackend : public br_bt::IRobotBackend{
	public:
	using Mechanism = br_interfaces::action::Mechanism;
	using GoalHandle = rclcpp_action::ClientGoalHandle<Mechanism>;

	// on_event runs after every async input, the node does an extra tick
	RosBackend(rclcpp::Node& node, RosBackendParams p, std::function<void()> on_event);

	// Per tick, before the tree: refresh TF and run the handshake timers
	void update();
	void setGridManager(TierGridManager* m){ grids_ = m; }

	/* IRobotBackend */
	double now() override { return node_.now().seconds(); }
	br::Pose2 pose() override { return pose_; }
	double poseZ() override { return z_; }
	bool localizationOk() override { return tf_ok_; }
	void startPath(const std::vector<br::Pose2>& wps, double est_time_s) override;
	br_bt::OpStatus motionStatus() override { return nav_.status(); }
	void stopMotion() override;
	void startMech(const br_bt::MechGoal& g) override;
	br_bt::OpStatus mechStatus() override { return mech_st_; }
	br_bt::MechResult mechResult() override { return mech_res_; }
	void cancelMech() override;
	br_bt::StartInfo startInfo() override { return start_; }
	bool frozen() override { return frozen_; }
	br_bt::TransferObs transferObs() override;
	void reinitLocalization(const br::Pose2& p, double z) override {
		loc_.reinit(p, z);
		reinit_pose_ = p;
		++reinit_seq_;
	}
	br_bt::OpStatus reinitStatus() override { return loc_.status(); }
	void onTierActivated(br::Tier t, const br::Grid& g) override;

	/* DIAGNOSTICS */
	const NavHandshake& nav() const { return nav_; }
	// Mount of an upright sensor on the base, false if there is no TF
	bool sensorMount(const std::string& sFrame, br::Pose2& out){ return lookup(p_.base_frame, sFrame, tf2::TimePointZero, out); }
	// Pose of the robot at this time, false if it is not there (yet)
	bool poseAt(const rclcpp::Time& t, br::Pose2& out){ return lookup(p_.map_frame, p_.base_frame, tf2::timeFromSec(t.seconds()), out); }
	bool tfValid() const { return tf_have_; }
	bool mechServerReady() const { return mech_cli_->action_server_is_ready(); }
	// Last Path handed to the tracker, for the planned_path viz topic
	const nav_msgs::msg::Path& lastPath() const { return msgLastPath; }
	uint64_t pathSeq() const { return path_seq_; }
	const br::Pose2& reinitPose() const { return reinit_pose_; }
	uint64_t reinitSeq() const { return reinit_seq_; }

	private:
	void br_publishPath(const std::vector<br::Pose2>& wps);
	void br_publishStop();
	bool lookup(const std::string& sTo, const std::string& sFrom, const tf2::TimePoint& t, br::Pose2& out);
	void br_irobStatCallback(irob_msgs::msg::IrobCmdMsg::ConstSharedPtr m);
	void br_startCallback(br_interfaces::msg::StartCmd::ConstSharedPtr m);
	void br_freezeCallback(std_msgs::msg::Bool::ConstSharedPtr m);
	void br_transferCallback(br_interfaces::msg::TransferAreaState::ConstSharedPtr m);

	rclcpp::Node& node_;
	RosBackendParams p_;
	std::function<void()> on_event_;
	TierGridManager* grids_ = nullptr;

	// Pub
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPoses;
	rclcpp::Publisher<irob_msgs::msg::IrobCmdMsg>::SharedPtr pubCmd;
	// Sub
	rclcpp::Subscription<irob_msgs::msg::IrobCmdMsg>::SharedPtr subStat;
	rclcpp::Subscription<br_interfaces::msg::StartCmd>::SharedPtr subStart;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subFreeze;
	rclcpp::Subscription<br_interfaces::msg::TransferAreaState>::SharedPtr subTransfer;
	rclcpp_action::Client<Mechanism>::SharedPtr mech_cli_;

	tf2_ros::Buffer tf_buf_;
	std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
	br::Pose2 pose_{};
	double z_ = 0;
	bool tf_have_ = false, tf_ok_ = false;
	br::Pose2 reinit_pose_{};
	uint64_t reinit_seq_ = 0;

	NavHandshake nav_;
	LocalizationClient loc_;

	br_bt::OpStatus mech_st_ = br_bt::OpStatus::Idle;
	br_bt::MechResult mech_res_{false, {}, ""};
	GoalHandle::SharedPtr mech_gh_;
	uint64_t mech_gen_ = 0;

	br_bt::StartInfo start_{false, br::Team::Blue, 1, false, 0};
	bool frozen_ = false;
	br_bt::TransferObs transfer_{0, 0, false, -1.0, false};
	double transfer_rx_ = -1e9;

	nav_msgs::msg::Path msgLastPath;
	uint64_t path_seq_ = 0;
};
} // namespace br_autonomy

#endif
