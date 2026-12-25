// BR robot backend, br_bt::IRobotBackend on ROS 2
// Robot Club KMITL (RB27) BR team

#include <cmath>

#include "ros_backend.hpp"

namespace br_autonomy{

using br_bt::OpStatus;

namespace{
double yawOf(const geometry_msgs::msg::Quaternion& q){
	return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
} // namespace

RosBackend::RosBackend(rclcpp::Node& node, RosBackendParams p, std::function<void()> on_event)
	: node_(node),
	p_(std::move(p)),
	on_event_(std::move(on_event)),
	tf_buf_(node.get_clock()),
	nav_(
		NavHandshake::Io{
			std::bind(&RosBackend::br_publishPath, this, std::placeholders::_1),
			std::bind(&RosBackend::br_publishStop, this)
		},
		p_.nav),
	loc_(node, p_.loc){
	// Pub, poses reliable depth 1 (docs/design.md D6.2)
	pubPoses =
		node_.create_publisher<nav_msgs::msg::Path>("poses", rclcpp::QoS(1).reliable());
	pubCmd =
		node_.create_publisher<irob_msgs::msg::IrobCmdMsg>("irob_cmd", rclcpp::QoS(10).reliable());

	// Sub
	subStat =
		node_.create_subscription<irob_msgs::msg::IrobCmdMsg>(
			"irob_stat",
			rclcpp::QoS(10).reliable(),
			std::bind(&RosBackend::br_irobStatCallback, this, std::placeholders::_1)
		);

	rclcpp::QoS latched(1);
	latched.reliable();
	if(p_.latched_inputs) latched.transient_local();

	subStart =
		node_.create_subscription<br_interfaces::msg::StartCmd>(
			"start",
			latched,
			std::bind(&RosBackend::br_startCallback, this, std::placeholders::_1)
		);

	subFreeze =
		node_.create_subscription<std_msgs::msg::Bool>(
			"freeze",
			latched,
			std::bind(&RosBackend::br_freezeCallback, this, std::placeholders::_1)
		);

	subTransfer =
		node_.create_subscription<br_interfaces::msg::TransferAreaState>(
			"transfer_area",
			rclcpp::SensorDataQoS().keep_last(2),
			std::bind(&RosBackend::br_transferCallback, this, std::placeholders::_1)
		);

	mech_cli_ = rclcpp_action::create_client<Mechanism>(&node_, "mechanism");
	// spin_thread false, everything stays on the executor thread
	tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buf_, &node_, false);
}

// Copy the irob status string and tick
void RosBackend::br_irobStatCallback(irob_msgs::msg::IrobCmdMsg::ConstSharedPtr m){
	nav_.onStat(m->irobcmd, now());
	on_event_();
}

void RosBackend::br_startCallback(br_interfaces::msg::StartCmd::ConstSharedPtr m){
	start_.pressed = true;
	start_.team = m->team == 0 ? br::Team::Red : br::Team::Blue;
	start_.zone = m->zone;
	start_.is_retry = m->is_retry;
	++start_.seq;
	RCLCPP_INFO(
		node_.get_logger(),
		"start: team=%s zone=%u retry=%d",
		br::toString(start_.team),
		unsigned(m->zone),
		int(m->is_retry)
	);
	on_event_();
}

void RosBackend::br_freezeCallback(std_msgs::msg::Bool::ConstSharedPtr m){
	if(frozen_ != m->data) RCLCPP_INFO(node_.get_logger(), m->data ? "FREEZE" : "unfreeze");
	frozen_ = m->data;
	on_event_();
}

void RosBackend::br_transferCallback(br_interfaces::msg::TransferAreaState::ConstSharedPtr m){
	transfer_.n_earth = m->n_earth;
	transfer_.n_sky = m->n_sky;
	transfer_.mustika = m->mustika_present;
	transfer_rx_ = now();
	transfer_.stamp = transfer_rx_;
}

bool RosBackend::lookup(const std::string& sTo, const std::string& sFrom, const tf2::TimePoint& t, br::Pose2& out){
	try{
		const auto tf = tf_buf_.lookupTransform(sTo, sFrom, t);
		out = br::Pose2{tf.transform.translation.x, tf.transform.translation.y, yawOf(tf.transform.rotation)};
		return true;
	}catch(const tf2::TransformException&){
		return false;
	}
}

void RosBackend::update(){
	const double t = now();
	try{
		const auto tf = tf_buf_.lookupTransform(p_.map_frame, p_.base_frame, tf2::TimePointZero);
		pose_.x = tf.transform.translation.x;
		pose_.y = tf.transform.translation.y;
		pose_.yaw = yawOf(tf.transform.rotation);
		z_ = tf.transform.translation.z;
		tf_have_ = true;
		const double age = t - rclcpp::Time(tf.header.stamp, node_.get_clock()->get_clock_type()).seconds();
		tf_ok_ = age < p_.tf_timeout_s;
	}catch(const tf2::TransformException&){
		tf_ok_ = false;
	}
	if(tf_ok_) nav_.update(t, pose_);
	else nav_.update(t);
}

void RosBackend::br_publishPath(const std::vector<br::Pose2>& wps){
	nav_msgs::msg::Path m;
	m.header.frame_id = p_.map_frame;
	m.header.stamp = node_.now();
	m.poses.resize(wps.size());
	for(size_t i = 0; i < wps.size(); ++i){
		auto& ps = m.poses[i];
		ps.header = m.header;
		ps.pose.position.x = wps[i].x;
		ps.pose.position.y = wps[i].y;
		ps.pose.orientation.z = std::sin(wps[i].yaw / 2.0);
		ps.pose.orientation.w = std::cos(wps[i].yaw / 2.0);
	}
	pubPoses->publish(m);
	msgLastPath = std::move(m);
	++path_seq_;
}

void RosBackend::br_publishStop(){
	irob_msgs::msg::IrobCmdMsg c;
	c.irobcmd = "stop";
	pubCmd->publish(c);
}

void RosBackend::startPath(const std::vector<br::Pose2>& wps, double est_time_s){
	nav_.start(wps, est_time_s, now());
}

void RosBackend::stopMotion(){
	nav_.stop(now());
}

br_bt::TransferObs RosBackend::transferObs(){
	br_bt::TransferObs o = transfer_;
	o.valid = (now() - transfer_rx_) < p_.transfer_obs_timeout_s;
	return o;
}

void RosBackend::startMech(const br_bt::MechGoal& g){
	++mech_gen_;
	mech_gh_.reset();
	mech_res_ = br_bt::MechResult{false, {}, ""};
	if(!mech_cli_->action_server_is_ready()){
		mech_st_ = OpStatus::Failed;
		mech_res_.detail = "mechanism action server not available";
		return;
	}
	Mechanism::Goal goal;
	goal.op = g.op;
	goal.n_earth = g.n_earth;
	goal.n_sky = g.n_sky;
	goal.layer = g.layer;
	goal.tier = static_cast<uint8_t>(g.tier);
	goal.timeout_s = static_cast<float>(g.timeout_s);
	mech_st_ = OpStatus::Running;
	const uint64_t gen = mech_gen_;
	rclcpp_action::Client<Mechanism>::SendGoalOptions o;
	o.goal_response_callback = [this, gen](GoalHandle::SharedPtr gh){
		if(gen != mech_gen_){ // canceled before the server answered
			if(gh) mech_cli_->async_cancel_goal(gh);
			return;
		}
		if(!gh){
			mech_st_ = OpStatus::Failed;
			mech_res_.detail = "goal rejected";
			on_event_();
			return;
		}
		mech_gh_ = gh;
	};
	o.result_callback = [this, gen](const GoalHandle::WrappedResult& r){
		if(gen != mech_gen_) return;
		mech_res_.carry_after.clear();
		for(uint8_t b : r.result->carry_after){
			if(b == 1) mech_res_.carry_after.push_back(br::BlockType::Earth);
			else if(b == 2) mech_res_.carry_after.push_back(br::BlockType::Sky);
		}
		mech_res_.success = r.result->success && r.code == rclcpp_action::ResultCode::SUCCEEDED;
		mech_res_.detail = r.result->detail;
		mech_st_ = mech_res_.success ? OpStatus::Succeeded : OpStatus::Failed;
		mech_gh_.reset();
		on_event_();
	};
	mech_cli_->async_send_goal(goal, o);
}

void RosBackend::cancelMech(){
	++mech_gen_; // ignore any later callback of the canceled goal
	if(mech_gh_) mech_cli_->async_cancel_goal(mech_gh_);
	mech_gh_.reset();
	if(mech_st_ == OpStatus::Running) mech_st_ = OpStatus::Idle;
}

void RosBackend::onTierActivated(br::Tier t, const br::Grid& g){
	if(grids_) grids_->activate(t, g);
}

} // namespace br_autonomy
