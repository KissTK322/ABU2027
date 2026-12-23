// Fake iRob maneuv3r tracker, same I/O as iRob_maneuv3r_tracker, moves along the path
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include "br_fake_hw/fake_irob_tracker.hpp"
#include "br_fake_hw/fake_zone.hpp"

#define LOOP_TIME_MIL	50 // 50 millisec -> 20Hz

static double fake_wrap(double a){
	return std::atan2(std::sin(a), std::cos(a));
}

FakeIrobTracker::FakeIrobTracker(const rclcpp::NodeOptions& options) : Node("fake_irob_tracker", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting fake iRob tracker..."
	);

	declare_parameter("speed", 1.0);
	declare_parameter("rate", 1000.0 / LOOP_TIME_MIL);
	declare_parameter("tier_heights", std::vector<double>{0.0, 0.6, 0.9});
	declare_parameter("base_link_height", 0.5);
	declare_parameter("map_frame", "map");
	declare_parameter("base_frame", "base_link");

	// Fast tests: the motion runs time_scale times faster
	declare_parameter("time_scale", 1.0);

	// Latency between the path and `starting`, lets tests inject a stale `done` before it
	declare_parameter("start_delay_s", 0.0);

	// Word sent when a goal starts: "running" (new iRob tracker) or "starting" (old)
	declare_parameter("start_word", "running");

	// team (blue or red) and zone (0 start_A, 1 start_B, 2 L1_retry) set initial_pose, tier
	// and tier_boxes unless given. Empty team = no field setup
	declare_parameter("team", "");
	declare_parameter("zone", 1);

	declare_parameter("initial_pose", std::vector<double>{}); // x, y, yaw
	declare_parameter("tier", -1); // -1 = from zone, else 0
	// Flat list [tier, xmin, ymin, xmax, ymax, ...]: inside a box the tier becomes `tier`
	// (a drive connector such as the ramp, where the real z follows the surface)
	declare_parameter("tier_boxes", std::vector<double>{});

	std::string sTeam;
	int i32Zone = 1;
	get_parameter("team", sTeam);
	get_parameter("zone", i32Zone);
	const bool bField = !sTeam.empty();
	const tFakeZone tZone = fake_zonePose(sTeam, i32Zone);

	std::vector<double> initialPose;
	get_parameter("initial_pose", initialPose);
	if(initialPose.size() >= 3)
		tPose = {initialPose[0], initialPose[1], initialPose[2]};
	else if(bField)
		tPose = {tZone.x, tZone.y, tZone.yaw};
	else
		tPose = {0.0, 0.0, 0.0};

	int i32TierParam = -1;
	get_parameter("tier", i32TierParam);
	i32Tier = (i32TierParam >= 0) ? i32TierParam : (bField ? tZone.tier : 0);
	set_parameter(rclcpp::Parameter("tier", i32Tier));

	// Transfer Area box of the team, used when tier_boxes is empty
	if(bField)
		vTeamBoxes = fake_transferBox(sTeam);

	paramCallbackHandle =
		add_on_set_parameters_callback(
			std::bind(
				&FakeIrobTracker::fake_paramCallback,
				this,
				std::placeholders::_1)
		);

	tfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

	// Pub
	pubIrobStat =
		create_publisher<irob_msgs::msg::IrobCmdMsg>("irob_stat", 10);

	// Sub
	subPath =
		create_subscription<nav_msgs::msg::Path>(
			"path",
			10,
			std::bind(
				&FakeIrobTracker::fake_pathCallback,
				this,
				std::placeholders::_1)
		);

	subIrobCmd =
		create_subscription<irob_msgs::msg::IrobCmdMsg>(
			"irob_cmd",
			10,
			std::bind(
				&FakeIrobTracker::fake_cmdCallback,
				this,
				std::placeholders::_1)
		);

	double f64Rate = 20.0;
	get_parameter("rate", f64Rate);
	lastTime = this->now();
	timer_ =
		rclcpp::create_timer(
			this,
			this->get_clock(),
			rclcpp::Duration::from_seconds(1.0 / f64Rate),
			std::bind(
				&FakeIrobTracker::fake_tick,
				this)
		);

	RCLCPP_INFO(
		this->get_logger(),
		"Fake iRob tracker started!"
	);
}

rcl_interfaces::msg::SetParametersResult FakeIrobTracker::fake_paramCallback(const std::vector<rclcpp::Parameter>& params){
	rcl_interfaces::msg::SetParametersResult result;
	result.successful = true;
	for(const auto& p : params){
		if(p.get_name() != "tier")
			continue;
		if(p.get_type() != rclcpp::PARAMETER_INTEGER || p.as_int() < 0 || p.as_int() > 2){
			result.successful = false;
			result.reason = "tier must be 0..2";
			return result;
		}
		i32Tier = static_cast<int>(p.as_int());
	}
	return result;
}

void FakeIrobTracker::fake_pubStat(const std::string& sStat){
	statMsg.irobcmd = sStat;
	pubIrobStat->publish(statMsg);
}

void FakeIrobTracker::fake_pathCallback(const nav_msgs::msg::Path::SharedPtr msg){
	if(msg->poses.empty()){
		tState = FAKE_IDLE;
		fake_pubStat("canceled");
		return;
	}

	// The path starts from where the robot is
	tWaypoints.clear();
	tWaypoints.push_back(tPose);
	for(const auto& ps : msg->poses){
		const auto& q = ps.pose.orientation;
		tWaypoints.push_back({
			ps.pose.position.x,
			ps.pose.position.y,
			std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
		});
	}
	segIndex = 0;
	f64SegDist = 0.0;

	double f64Delay = 0.0;
	get_parameter("start_delay_s", f64Delay);
	if(f64Delay > 0.0){
		tState = FAKE_PENDING;
		f64PendingDue = this->now().seconds() + f64Delay;
	}else{
		tState = FAKE_RUN;
		fake_pubStat(get_parameter("start_word").as_string());
	}
}

void FakeIrobTracker::fake_cmdCallback(const irob_msgs::msg::IrobCmdMsg::SharedPtr msg){
	if(msg->irobcmd == "stop"){
		tState = FAKE_IDLE;
		fake_pubStat("canceled");
	}
}

// Move dist along the waypoints, true when the last one is reached
bool FakeIrobTracker::fake_advance(double dist){
	while(dist > 0.0 && segIndex + 1 < tWaypoints.size()){
		const tFakePose a = tWaypoints[segIndex];
		const tFakePose b = tWaypoints[segIndex + 1];
		const double len = std::hypot(b.x - a.x, b.y - a.y);
		if(f64SegDist + dist >= len){
			dist -= len - f64SegDist;
			segIndex++;
			f64SegDist = 0.0;
			tPose = b;
		}else{
			f64SegDist += dist;
			dist = 0.0;
			const double f = (len > 1e-9) ? f64SegDist / len : 1.0;
			tPose.x = a.x + f * (b.x - a.x);
			tPose.y = a.y + f * (b.y - a.y);
			tPose.yaw = fake_wrap(a.yaw + f * fake_wrap(b.yaw - a.yaw));
		}
	}
	return segIndex + 1 >= tWaypoints.size();
}

void FakeIrobTracker::fake_tick(){
	const rclcpp::Time now = this->now();
	const double dt = (now - lastTime).seconds();
	lastTime = now;

	if(tState == FAKE_PENDING && now.seconds() >= f64PendingDue){
		tState = FAKE_RUN;
		fake_pubStat(get_parameter("start_word").as_string());
	}

	if(tState == FAKE_RUN){
		double f64Speed = 1.0;
		double f64TimeScale = 1.0;
		get_parameter("speed", f64Speed);
		get_parameter("time_scale", f64TimeScale);
		if(fake_advance(f64Speed * f64TimeScale * std::max(dt, 0.0))){
			tState = FAKE_IDLE;
			fake_pubStat("done");
		}
	}

	fake_applyTierBoxes();
	fake_publishTf(now);
}

void FakeIrobTracker::fake_applyTierBoxes(){
	std::vector<double> b;
	get_parameter("tier_boxes", b);
	if(b.empty())
		b = vTeamBoxes;

	for(size_t k = 0; k + 4 < b.size(); k += 5){
		const int boxTier = static_cast<int>(b[k]);
		if(b[k + 1] <= tPose.x && tPose.x <= b[k + 3] && b[k + 2] <= tPose.y && tPose.y <= b[k + 4] && i32Tier != boxTier){
			// through the parameter, so that fake_mechanism (which reads `tier`) sees the same value
			if(!set_parameter(rclcpp::Parameter("tier", boxTier)).successful)
				RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000, "Bad tier in tier_boxes");
		}
	}
}

void FakeIrobTracker::fake_publishTf(const rclcpp::Time& now){
	std::vector<double> heights;
	double f64BaseHeight = 0.5;
	std::string sMapFrame;
	std::string sBaseFrame;
	get_parameter("tier_heights", heights);
	get_parameter("base_link_height", f64BaseHeight);
	get_parameter("map_frame", sMapFrame);
	get_parameter("base_frame", sBaseFrame);

	geometry_msgs::msg::TransformStamped t;
	t.header.stamp = now;
	t.header.frame_id = sMapFrame;
	t.child_frame_id = sBaseFrame;
	t.transform.translation.x = tPose.x;
	t.transform.translation.y = tPose.y;
	t.transform.translation.z = heights.at(i32Tier) + f64BaseHeight;
	t.transform.rotation.z = std::sin(tPose.yaw / 2.0);
	t.transform.rotation.w = std::cos(tPose.yaw / 2.0);
	tfBroadcaster->sendTransform(t);
}
