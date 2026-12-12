// BR web app ROS node (web STOP, world / path / pose push, drive, match commands, rates)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_ros.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;

static double web_steadyNow(){
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

static double web_clamp(double v, double limit){
	if(!std::isfinite(v)){
		return 0.0;
	}
	return std::max(-limit, std::min(limit, v));
}

BrWebNode::BrWebNode(const rclcpp::NodeOptions &options) : BrWebNode(tWebConfig(), nullptr, options){
}

BrWebNode::BrWebNode(const tWebConfig &config, const WebField *fld, const rclcpp::NodeOptions &options)
	: Node("br_web", options), cfg(config), field(fld){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting BR web node..."
	);
	web_init();
	RCLCPP_INFO(
		this->get_logger(),
		"BR web node started!"
	);
}

void BrWebNode::web_init(){
	declare_parameter("irob_cmd_topic", "/br/irob_cmd");
	get_parameter("irob_cmd_topic", sIrobCmdTopic);

	declare_parameter("freeze_topic", "/br/freeze");
	get_parameter("freeze_topic", sFreezeTopic);

	declare_parameter("cmd_vel_topic", "/cmd_vel");
	get_parameter("cmd_vel_topic", sCmdVelTopic);

	declare_parameter("start_topic", "/br/start");
	get_parameter("start_topic", sStartTopic);

	declare_parameter("world_topic", "/br/world");
	get_parameter("world_topic", sWorldTopic);

	declare_parameter("path_topic", "/br/planned_path");
	get_parameter("path_topic", sPathTopic);

	declare_parameter("fact_service", "/br/set_world_fact");
	get_parameter("fact_service", sFactService);

	declare_parameter("map_frame_id", "map");
	get_parameter("map_frame_id", sMapFrame);

	declare_parameter("robot_frame_id", "base_link");
	get_parameter("robot_frame_id", sBaseFrame);

	declare_parameter("base_link_height", 0.5);
	get_parameter("base_link_height", f64BaseLinkHeight);

	declare_parameter("match_length", 180.0);
	get_parameter("match_length", f64MatchLength);

	// Pub
	pubIrobCmd = create_publisher<irob_msgs::msg::IrobCmdMsg>(sIrobCmdTopic, rclcpp::QoS(10).reliable());
	pubFreeze = create_publisher<std_msgs::msg::Bool>(sFreezeTopic, rclcpp::QoS(1).reliable().transient_local());
	pubCmdVel = create_publisher<geometry_msgs::msg::Twist>(sCmdVelTopic, 10);
	pubStart = create_publisher<br_interfaces::msg::StartCmd>(sStartTopic, rclcpp::QoS(1).reliable().transient_local());

	// Sub
	subWorld = create_subscription<br_interfaces::msg::WorldState>(
		sWorldTopic,
		rclcpp::QoS(1).reliable().transient_local(),
		std::bind(&BrWebNode::web_worldCallback, this, std::placeholders::_1)
	);
	subPath = create_subscription<nav_msgs::msg::Path>(
		sPathTopic,
		rclcpp::QoS(1).reliable(),
		std::bind(&BrWebNode::web_pathCallback, this, std::placeholders::_1)
	);

	cliFact = create_client<br_interfaces::srv::SetWorldFact>(sFactService);

	tfBuffer = std::make_unique<tf2_ros::Buffer>(get_clock());
	tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer, this, false);

	timerStop = create_wall_timer(
		std::chrono::milliseconds(WEB_STOP_TIME_MIL),
		std::bind(&BrWebNode::web_stopTimer, this)
	);
	// these run only while somebody listens (world / pose), drives (dead-man) or reads the
	// rates
	timerWorld = create_wall_timer(
		std::chrono::milliseconds(WEB_WORLD_TIME_MIL),
		std::bind(&BrWebNode::web_worldTimer, this)
	);
	timerPose = create_wall_timer(
		std::chrono::milliseconds(WEB_POSE_TIME_MIL),
		std::bind(&BrWebNode::web_poseTimer, this)
	);
	timerDeadman = create_wall_timer(
		std::chrono::milliseconds(WEB_DEADMAN_TIME_MIL),
		std::bind(&BrWebNode::web_deadmanTimer, this)
	);
	timerRates = create_wall_timer(
		1s,
		std::bind(&BrWebNode::web_ratesTimer, this)
	);
	timerWorld->cancel();
	timerPose->cancel();
	timerDeadman->cancel();
	timerRates->cancel();
}

void BrWebNode::web_connect(std::function<void(const std::string &, const std::string &)> push,
		std::function<int(const std::string &)> subs){
	pushFn = push;
	subsFn = subs;
}

void BrWebNode::web_subsChanged(const std::string &stream, int count){
	if(stream == "world"){
		if(count > 0){
			bWorldPending = true;		// a new client gets the current world at the next tick
			timerWorld->reset();
		}else{
			timerWorld->cancel();
		}
	}else if(stream == "pose"){
		if(count > 0){
			timerPose->reset();
		}else{
			timerPose->cancel();
		}
	}else if(stream == "path" && count > 0){
		// the path is sent when it changes, nothing to start
	}
}

/*
*
* Web STOP and drive
*
*/

void BrWebNode::web_setEstop(bool active){
	if(bEstop.exchange(active) == active){
		return;
	}
	std_msgs::msg::Bool freezeMsg;
	freezeMsg.data = active;
	if(active){
		web_stopDriving();
		irob_msgs::msg::IrobCmdMsg cmdMsg;
		cmdMsg.irobcmd = "stop";
		pubIrobCmd->publish(cmdMsg);
		pubFreeze->publish(freezeMsg);
		pubCmdVel->publish(geometry_msgs::msg::Twist());
		RCLCPP_WARN(this->get_logger(), "Web STOP on");
	}else{
		pubFreeze->publish(freezeMsg);
		RCLCPP_INFO(this->get_logger(), "Web STOP released");
	}
}

bool BrWebNode::web_getEstop() const{
	return bEstop.load();
}

void BrWebNode::web_stopTimer(){
	// While latched keep commanding zero so nothing else moves the wheels for long
	if(bEstop.load()){
		pubCmdVel->publish(geometry_msgs::msg::Twist());
	}
}

bool BrWebNode::web_drive(double vx, double vy, double wz, std::string &why){
	if(bEstop.load()){
		why = "web STOP is latched";
		return false;
	}
	if(cfg.bMatchMode && web_matchRunning()){
		why = "match is running";
		return false;
	}
	geometry_msgs::msg::Twist msg;
	msg.linear.x = web_clamp(vx, cfg.f64DriveMaxV);
	msg.linear.y = web_clamp(vy, cfg.f64DriveMaxV);
	msg.angular.z = web_clamp(wz, cfg.f64DriveMaxW);
	std::lock_guard<std::mutex> lock(mtxDrive);
	pubCmdVel->publish(msg);
	f64LastDrive = web_steadyNow();
	if(!bDriving){
		bDriving = true;
		timerDeadman->reset();
	}
	return true;
}

void BrWebNode::web_driveStop(){
	web_stopDriving();
}

// One zero cmd_vel if the pad was in use, then silence
void BrWebNode::web_stopDriving(){
	std::lock_guard<std::mutex> lock(mtxDrive);
	if(bDriving){
		bDriving = false;
		timerDeadman->cancel();
		pubCmdVel->publish(geometry_msgs::msg::Twist());
	}
}

void BrWebNode::web_deadmanTimer(){
	bool lapsed = false;
	{
		std::lock_guard<std::mutex> lock(mtxDrive);
		lapsed = bDriving && (web_steadyNow() - f64LastDrive) * 1000.0 >= cfg.i32DeadmanMs;
	}
	if(lapsed){
		web_stopDriving();
	}
}

/*
*
* Match commands
*
*/

void BrWebNode::web_matchStart(bool blue, int zone, bool isRetry){
	br_interfaces::msg::StartCmd msg;
	msg.team = blue ? 1 : 0;		// 0 red, 1 blue (br_autonomy)
	msg.zone = static_cast<uint8_t>(zone);
	msg.is_retry = isRetry;
	pubStart->publish(msg);
	RCLCPP_INFO(this->get_logger(), "Start sent: team %s zone %d retry %d", blue ? "blue" : "red", zone, isRetry ? 1 : 0);
}

void BrWebNode::web_matchFreeze(bool active){
	std_msgs::msg::Bool msg;
	msg.data = active;
	pubFreeze->publish(msg);
}

int BrWebNode::web_setFact(const std::string &factYaml, std::string &detail){
	if(!cliFact->service_is_ready()){
		detail = "set_world_fact service not available";
		return 503;
	}
	auto req = std::make_shared<br_interfaces::srv::SetWorldFact::Request>();
	req->fact_yaml = factYaml;
	auto future = cliFact->async_send_request(req);
	if(future.wait_for(3s) != std::future_status::ready){
		cliFact->remove_pending_request(future.request_id);
		detail = "no answer from set_world_fact";
		return 504;
	}
	auto res = future.get();
	detail = res->detail;
	if(res->ok){
		return 200;
	}
	return detail.find("refused") != std::string::npos ? 409 : 400;
}

bool BrWebNode::web_matchRunning(){
	std::lock_guard<std::mutex> lock(mtxWorld);
	if(!lastWorld || web_steadyNow() - f64WorldTime > 3.0){
		return false;
	}
	return lastWorld->match_time > 0.0f && lastWorld->match_time < f64MatchLength;
}

/*
*
* World, path, pose
*
*/

std::string web_worldToJson(const br_interfaces::msg::WorldState &m){
	json j;
	j["t"] = "world";
	j["stamp"] = rclcpp::Time(m.stamp).seconds();
	j["match_time"] = m.match_time;
	j["team"] = m.team;
	j["br_tier"] = m.br_tier;
	j["localization_suspect"] = m.localization_suspect;
	j["pose"] = {{"x", m.br_pose.x}, {"y", m.br_pose.y}, {"yaw", m.br_pose.theta}};
	j["carry"] = m.carry;
	j["carrying_mustika"] = m.carrying_mustika;
	j["spots"] = json::array();
	for(const auto &s : m.spots){
		j["spots"].push_back({
			{"id", s.id},
			{"tier", s.tier},
			{"shared", s.shared},
			{"height", s.height},
			{"layer_type", {s.layer_type[0], s.layer_type[1], s.layer_type[2]}},
			{"layer_team", {s.layer_team[0], s.layer_team[1], s.layer_team[2]}},
			{"contested", s.contested}
		});
	}
	j["transfer_earth"] = m.transfer_earth;
	j["transfer_sky"] = m.transfer_sky;
	j["mandate_met"] = m.mandate_met;
	j["mustika_state"] = m.mustika_state;
	j["score_estimate"] = m.score_estimate;
	j["current_task"] = m.current_task;
	j["decision_why"] = m.decision_why;
	return j.dump();
}

void BrWebNode::web_worldCallback(br_interfaces::msg::WorldState::ConstSharedPtr msg){
	{
		std::lock_guard<std::mutex> lock(mtxWorld);
		lastWorld = msg;
		f64WorldTime = web_steadyNow();
	}
	bWorldPending = true;		// the timer sends it if somebody listens
}

void BrWebNode::web_worldTimer(){
	if(!bWorldPending.exchange(false) || !pushFn || !subsFn || subsFn("world") <= 0){
		return;
	}
	const std::string text = web_worldJson();
	if(!text.empty()){
		pushFn("world", text);
	}
}

std::string BrWebNode::web_worldJson(){
	br_interfaces::msg::WorldState::ConstSharedPtr msg;
	{
		std::lock_guard<std::mutex> lock(mtxWorld);
		msg = lastWorld;
	}
	return msg ? web_worldToJson(*msg) : "";
}

void BrWebNode::web_pathCallback(nav_msgs::msg::Path::ConstSharedPtr msg){
	if(!pushFn || !subsFn || subsFn("path") <= 0){
		return;
	}
	json j;
	j["t"] = "path";
	j["poses"] = json::array();
	for(const auto &p : msg->poses){
		j["poses"].push_back({p.pose.position.x, p.pose.position.y});
	}
	pushFn("path", j.dump());
}

bool BrWebNode::web_lookup(tWebRosState &out){
	geometry_msgs::msg::TransformStamped tf;
	try{
		tf = tfBuffer->lookupTransform(sMapFrame, sBaseFrame, tf2::TimePointZero);
	}catch(const tf2::TransformException &){
		return false;
	}
	const auto &q = tf.transform.rotation;
	out.f64X = tf.transform.translation.x;
	out.f64Y = tf.transform.translation.y;
	out.f64Z = tf.transform.translation.z;
	out.f64Yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	out.f64TfAge = (now() - rclcpp::Time(tf.header.stamp, now().get_clock_type())).seconds();
	out.bTfFresh = out.f64TfAge < WEB_TF_FRESH_SEC;
	// tier from z: nearest tier surface under the base_link height
	if(field){
		double best = 1e9;
		for(int t = 0; t < 3; t++){
			const double d = std::fabs(out.f64Z - f64BaseLinkHeight - field->web_tierZ(t));
			if(d < best){
				best = d;
				out.i32Tier = t;
			}
		}
		out.bTierOk = best < 0.12;
	}
	return true;
}

tWebRosState BrWebNode::web_rosState(){
	tWebRosState st;
	{
		std::lock_guard<std::mutex> lock(mtxWorld);
		if(lastWorld){
			st.bHaveWorld = true;
			st.f64WorldAge = web_steadyNow() - f64WorldTime;
			st.f64MatchTime = lastWorld->match_time;
		}
	}
	web_lookup(st);
	return st;
}

void BrWebNode::web_poseTimer(){
	if(!pushFn || !subsFn || subsFn("pose") <= 0){
		return;
	}
	tWebRosState st;
	if(!web_lookup(st)){
		return;
	}
	json j = {{"t", "pose"}, {"x", st.f64X}, {"y", st.f64Y}, {"yaw", st.f64Yaw}, {"z", st.f64Z}, {"tier", st.i32Tier}};
	pushFn("pose", j.dump());
}

/*
*
* Topic rates
*
*/

std::string BrWebNode::web_topicRatesJson(){
	const double now = web_steadyNow();
	std::lock_guard<std::mutex> lock(mtxRates);
	f64RatesRequest = now;
	if(mRates.empty()){
		// type of every configured topic that exists now, the others are tried again next
		// request
		auto known = get_topic_names_and_types();
		for(const auto &name : cfg.vRateTopics){
			auto it = known.find(name);
			if(it == known.end() || it->second.empty()){
				continue;
			}
			auto rate = std::make_shared<tRate>();
			rate->f64LastTime = now;
			rate->sub = create_generic_subscription(
				name,
				it->second.front(),
				rclcpp::SensorDataQoS().keep_last(2),
				[rate](std::shared_ptr<rclcpp::SerializedMessage>){
					rate->u64Count++;
				}
			);
			mRates[name] = rate;
		}
		timerRates->reset();
	}
	json j = json::object();
	for(const auto &name : cfg.vRateTopics){
		auto it = mRates.find(name);
		if(it == mRates.end()){
			j[name] = nullptr;
			continue;
		}
		tRate &r = *it->second;
		const double dt = now - r.f64LastTime;
		if(dt >= 1.0){
			const unsigned long long count = r.u64Count.load();
			r.f64Hz = static_cast<double>(count - r.u64Last) / dt;
			r.u64Last = count;
			r.f64LastTime = now;
		}
		j[name] = r.f64Hz < 0.0 ? json(nullptr) : json(std::round(r.f64Hz * 10.0) / 10.0);
	}
	return j.dump();
}

void BrWebNode::web_ratesTimer(){
	std::lock_guard<std::mutex> lock(mtxRates);
	if(web_steadyNow() - f64RatesRequest > WEB_RATES_DROP_SEC){
		mRates.clear();
		timerRates->cancel();
	}
}

WebRosThread::WebRosThread(std::shared_ptr<BrWebNode> node){
	executor.add_node(node);
	thread = std::thread([this](){
		executor.spin();
	});
}

WebRosThread::~WebRosThread(){
	executor.cancel();
	if(thread.joinable()){
		thread.join();
	}
}
