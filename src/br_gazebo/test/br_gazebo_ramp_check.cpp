// BR Gazebo ramp check, limiter, height on the ramp and the tiers, wheel odometries
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#define CMD_TIME_SEC	0.05	// 50 millisec -> 20Hz, like the tracker
#define BASE_HEIGHT		0.5
#define SLOPE			(0.6 / 3.5)
#define DEG				(180.0 / M_PI)

// Ctrl+C: the node must send a zero command before it ends
static volatile std::sig_atomic_t bStop = 0;

static void check_onSignal(int){
	bStop = 1;
}

static double wrapAngle(double a){
	return std::atan2(std::sin(a), std::cos(a));
}

struct tPose{
	double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0, tilt = 0.0, t = 0.0;
};

static tPose toPose(const nav_msgs::msg::Odometry& m){
	const auto& q = m.pose.pose.orientation;
	tPose p;
	p.x = m.pose.pose.position.x;
	p.y = m.pose.pose.position.y;
	p.z = m.pose.pose.position.z;
	p.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	p.tilt = std::acos(std::clamp(1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1.0));
	p.t = rclcpp::Time(m.header.stamp).seconds();
	return p;
}

class br_rbc_gazebo_ramp_check : public rclcpp::Node{

	public:

	br_rbc_gazebo_ramp_check() : Node("br_gazebo_ramp_check"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR Gazebo ramp check..."
		);

		// limits: limiter and cmd_timeout, route: ramp up, L1, back down, climbs: tier parameter
		declare_parameter("mode", "limits");
		get_parameter("mode", sMode);
		// 1 Blue, -1 Red
		declare_parameter("side", 1.0);
		get_parameter("side", f64Side);
		// Odometry topic to compare with the truth, empty = none
		declare_parameter("odom_check", "");
		get_parameter("odom_check", sOdomCheck);

		pubCmd = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
		subOdom = create_subscription<nav_msgs::msg::Odometry>(
			"/odom", 100, std::bind(&br_rbc_gazebo_ramp_check::check_odomCallback, this, std::placeholders::_1)
		);
		subImu = create_subscription<sensor_msgs::msg::Imu>(
			"/imu", rclcpp::QoS(400).best_effort(),
			std::bind(&br_rbc_gazebo_ramp_check::check_imuCallback, this, std::placeholders::_1)
		);
		if(!sOdomCheck.empty()) subWheel = create_subscription<nav_msgs::msg::Odometry>(
			sOdomCheck, 100, std::bind(&br_rbc_gazebo_ramp_check::check_wheelCallback, this, std::placeholders::_1)
		);
	}

	int check_run(){
		if(check_waitAll()){
			if(sMode == "limits") check_limits();
			if(sMode == "route") check_route();
			if(sMode == "climbs") check_climbs();
		}
		for(int i = 0; i < 5; i++){
			check_send(0.0, 0.0, 0.0);
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(20));
		}
		printf("RESULT: %s\n", i32Fail == 0 && !bStop ? "PASS" : "FAIL");
		return i32Fail == 0 && !bStop ? 0 : 1;
	}

	private:

	void check_odomCallback(const nav_msgs::msg::Odometry::SharedPtr m){
		const tPose last = pose;
		pose = toPose(*m);
		if(i32Odom++ > 0) f64Way += std::hypot(pose.x - last.x, pose.y - last.y);
		if(bRoute) check_height();
	}

	void check_imuCallback(const sensor_msgs::msg::Imu::SharedPtr m){
		i32Imu++;
		f64AccPeak = std::max(f64AccPeak, std::hypot(m->linear_acceleration.x, m->linear_acceleration.y));
	}

	void check_wheelCallback(const nav_msgs::msg::Odometry::SharedPtr m){
		wheel = toPose(*m);
		if(i32Wheel++ == 0) f64WheelFirst = wheel.t;
		// The robot stands: same start for both, ekf_node starts at 0 with yaw 0
		if(!bRoute && i32Odom > 0){
			wheel0 = wheel;
			pose0 = pose;
		}
	}

	void check_result(bool ok, const std::string& text){
		printf("%s: %s\n", ok ? "PASS" : "FAIL", text.c_str());
		fflush(stdout);
		if(!ok) i32Fail++;
	}

	void check_send(double vx, double vy, double wz){
		geometry_msgs::msg::Twist msgCmd;
		msgCmd.linear.x = vx;
		msgCmd.linear.y = vy;
		msgCmd.angular.z = wz;
		pubCmd->publish(msgCmd);
	}

	bool check_waitAll(){
		const auto t0 = std::chrono::steady_clock::now();
		while(!bStop && (i32Odom == 0 || i32Imu == 0 || (!sOdomCheck.empty() && i32Wheel == 0))){
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(2));
			if(std::chrono::steady_clock::now() - t0 > std::chrono::seconds(60)){
				char text[160];
				snprintf(text, sizeof(text), "no data after 60 s: odom %d imu %d %s %d messages",
					i32Odom, i32Imu, sOdomCheck.c_str(), i32Wheel);
				check_result(false, text);
				return false;
			}
		}
		return check_drive(0.5, 0.0, 0.0, 0.0);
	}

	// Sends the command for this sim time
	bool check_drive(double sec, double vx, double vy, double wz, bool send = true){
		const double end = pose.t + sec;
		double next = pose.t;
		const auto t0 = std::chrono::steady_clock::now();
		while(!bStop && pose.t < end - 1e-6){
			if(send && pose.t >= next - 1e-6){
				check_send(vx, vy, wz);
				next = pose.t + CMD_TIME_SEC;
			}
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(1));
			if(std::chrono::steady_clock::now() - t0 > std::chrono::seconds(60)){
				check_result(false, "the sim time stands still");
				return false;
			}
		}
		return !bStop;
	}

	bool check_goTo(double x, double y, double yaw, double vMax = 1.0){
		for(int i = 0; i < 1000; i++){
			const double dx = x - pose.x, dy = y - pose.y, dyaw = wrapAngle(yaw - pose.yaw);
			const double dist = std::hypot(dx, dy);
			if(dist < 0.01 && std::fabs(dyaw) < 0.01) return check_drive(0.4, 0.0, 0.0, 0.0);
			const double v = std::min(vMax, 1.5 * dist);
			const double wx = dist > 1e-6 ? v * dx / dist : 0.0;
			const double wy = dist > 1e-6 ? v * dy / dist : 0.0;
			const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
			if(!check_drive(CMD_TIME_SEC, c * wx + s * wy, -s * wx + c * wy, std::clamp(2.0 * dyaw, -1.0, 1.0))) return false;
		}
		char text[160];
		snprintf(text, sizeof(text), "stuck at (%.2f, %.2f, %.2f), wanted (%.2f, %.2f)", pose.x, pose.y, pose.z, x, y);
		check_result(false, text);
		return false;
	}

	// Speed after the ramp up, wanted values from config/mecanum_a.yaml
	void check_limitRow(const std::string& name, double vx, double vy, double wz, double wantX, double wantY, double wantW){
		if(!check_goTo(0.5, -4.2, 0.0)) return;
		check_drive(1.4, vx, vy, wz);
		const tPose a = pose;
		// Short, a turning body changes its direction
		check_drive(0.1, vx, vy, wz);
		const double dt = pose.t - a.t, h = a.yaw + 0.5 * wrapAngle(pose.yaw - a.yaw);
		const double dx = (pose.x - a.x) / dt, dy = (pose.y - a.y) / dt;
		const double realX = std::cos(h) * dx + std::sin(h) * dy, realY = -std::sin(h) * dx + std::cos(h) * dy;
		const double realW = wrapAngle(pose.yaw - a.yaw) / dt;
		char text[240];
		snprintf(text, sizeof(text), "%-14s command %.1f %.1f %.1f, wanted %.3f %.3f %.3f, real %.3f %.3f %.3f",
			name.c_str(), vx, vy, wz, wantX, wantY, wantW, realX, realY, realW);
		check_result(std::fabs(realX - wantX) < 0.02 && std::fabs(realY - wantY) < 0.02 && std::fabs(realW - wantW) < 0.03, text);
	}

	void check_limits(){
		char text[240];
		check_goTo(3.6, -4.6, 0.0);
		check_limitRow("inside", 0.4, 0.0, 0.0, 0.4, 0.0, 0.0);
		check_limitRow("x", 3.0, 0.0, 0.0, 1.0, 0.0, 0.0);
		// The rollers slip, 0.9 of the sideways speed arrives
		check_limitRow("y", 0.0, -3.0, 0.0, 0.0, -0.63, 0.0);
		check_limitRow("turn", 0.0, 0.0, 9.0, 0.0, 0.0, 1.0 / 0.7);
		// Axis limits 1.0 0.7 2.0, the wheel sum is 3.1 then
		check_limitRow("all", 3.0, 3.0, 9.0, 1.0 / 3.1, 0.9 * 0.7 / 3.1, 2.0 / 3.1);

		// Time from 0 to 1 m/s with 1 m/s2
		check_goTo(0.5, -4.2, 0.0);
		f64AccPeak = 0.0;
		tPose a = pose;
		double v = 0.0;
		const double t0 = pose.t;
		while(!bStop && v < 0.97 && pose.t < t0 + 3.0){
			check_drive(0.1, 3.0, 0.0, 0.0);
			v = (pose.x - a.x) / (pose.t - a.t);
			a = pose;
		}
		snprintf(text, sizeof(text), "speed up to 1 m/s in %.2f s, wanted about 1.0, imu peak %.2f m/s2", pose.t - t0, f64AccPeak);
		check_result(std::fabs(pose.t - t0 - 1.05) < 0.16 && f64AccPeak < 1.5, text);

		// Silence: runs on for 0.5 s, then brakes with 1 m/s2
		for(const double speed : {0.3, 1.0}){
			check_goTo(speed > 0.5 ? -1.0 : 0.5, -4.2, 0.0);
			check_drive(1.5, speed, 0.0, 0.0);
			a = pose;
			check_drive(4.0, 0.0, 0.0, 0.0, false);
			const double moved = std::hypot(pose.x - a.x, pose.y - a.y), want = 0.5 * speed + 0.5 * speed * speed;
			const tPose b = pose;
			check_drive(1.0, 0.0, 0.0, 0.0, false);
			const double after = std::hypot(pose.x - b.x, pose.y - b.y);
			snprintf(text, sizeof(text), "no command after %.1f m/s: %.3f m until it stands, wanted about %.3f, then %.4f m in 1 s",
				speed, moved, want, after);
			check_result(moved < want + 0.08 * speed && after < 0.001, text);
		}
	}

	// Floor under the robot on the route, bUp = came over the ramp
	void check_height(){
		const double x = std::fabs(pose.x);
		const bool ramp = x >= 3.0 && x <= 4.0 && pose.y <= 2.7 && pose.y >= -0.8;
		if(ramp) bUp = pose.y < 1.0;
		const double floor = ramp ? SLOPE * (2.7 - pose.y) : (bUp ? 0.6 : 0.0);
		f64ZErr = std::max(f64ZErr, std::fabs(pose.z - BASE_HEIGHT - floor));
		if(ramp) i32Ramp++;
		// One physics step at the ramp ends is not checked
		if(std::fabs(pose.y - 2.7) < 0.02 || std::fabs(pose.y + 0.8) < 0.02) return;
		f64TiltErr = std::max(f64TiltErr, std::fabs(pose.tilt - (ramp ? std::atan(SLOPE) : 0.0)));
	}

	void check_route(){
		const double s = f64Side, n = M_PI / 2.0;
		char text[300];
		const double imu0 = i32Imu, imuT = pose.t;
		f64Way = 0.0;
		bRoute = true;
		bool ok = check_goTo(s * 4.75, -4.6, n) && check_goTo(s * 4.75, 3.2, n) && check_goTo(s * 3.5, 3.2, -n);
		ok = ok && check_goTo(s * 3.5, -1.3, -n);
		snprintf(text, sizeof(text), "top of the ramp: x %.3f y %.3f z %.4f, wanted z 1.1", pose.x, pose.y, pose.z);
		check_result(ok && std::fabs(pose.z - 1.1) < 0.002, text);
		ok = ok && check_goTo(s * 2.2, -1.3, -n) && check_goTo(s * 2.2, 2.2, -n);
		snprintf(text, sizeof(text), "on L1: x %.3f y %.3f z %.4f, tier parameter %d", pose.x, pose.y, pose.z, check_tier());
		check_result(ok && std::fabs(pose.z - 1.1) < 0.002 && check_tier() == 1, text);
		check_compare("on L1");
		// Turned, so that the ramp gives roll and pitch. Slow: over 0.7 m/s the
		// limiter cuts only vy, the direction is wrong and the robot goes to the rail
		ok = ok && check_goTo(s * 2.2, -1.3, -n) && check_goTo(s * 3.5, -1.3, 0.3) && check_goTo(s * 3.5, 3.2, 0.3, 0.6);
		snprintf(text, sizeof(text), "back on the ground: x %.3f y %.3f z %.4f, tier parameter %d", pose.x, pose.y, pose.z, check_tier());
		check_result(ok && std::fabs(pose.z - 0.5) < 0.002 && check_tier() == 0, text);
		snprintf(text, sizeof(text), "whole route: largest height error %.4f m, tilt error %.3f deg (ramp %.2f deg), %d samples on the ramp",
			f64ZErr, f64TiltErr * DEG, std::atan(SLOPE) * DEG, i32Ramp);
		check_result(f64ZErr < 0.003 && f64TiltErr * DEG < 0.1 && i32Ramp > 100, text);
		snprintf(text, sizeof(text), "imu %.1f Hz on the route", (i32Imu - imu0) / (pose.t - imuT));
		check_result((i32Imu - imu0) / (pose.t - imuT) > 196.0, text);
		check_compare("at the end");
		bRoute = false;
	}

	// The wheel odometries have errors on purpose, the numbers are a report
	void check_compare(const std::string& where){
		if(sOdomCheck.empty()) return;
		const double hz = (i32Wheel - 1) / std::max(0.1, wheel.t - f64WheelFirst);
		const double turn = pose0.yaw - wheel0.yaw, wx = wheel.x - wheel0.x, wy = wheel.y - wheel0.y;
		const double d = std::hypot(
			pose0.x + std::cos(turn) * wx - std::sin(turn) * wy - pose.x,
			pose0.y + std::sin(turn) * wx + std::cos(turn) * wy - pose.y
		);
		char text[240];
		snprintf(text, sizeof(text), "%-15s %-10s %.1f Hz, %.3f m off after %.1f m (%.1f %%), yaw %+.2f deg off", sOdomCheck.c_str(),
			where.c_str(), hz, d, f64Way, 100.0 * d / f64Way, wrapAngle(wheel.yaw + turn - pose.yaw) * DEG);
		check_result(hz > 45.0 && hz < 55.0 && std::isfinite(d) && d < 0.25 * f64Way && std::fabs(wheel.t - pose.t) < 0.2, text);
	}

	int check_tier(){
		auto cli = std::make_shared<rclcpp::AsyncParametersClient>(shared_from_this(), "br_gazebo_terrain");
		if(!cli->wait_for_service(std::chrono::seconds(5))) return -1;
		auto res = cli->get_parameters({"tier"});
		if(rclcpp::spin_until_future_complete(shared_from_this(), res, std::chrono::seconds(5)) != rclcpp::FutureReturnCode::SUCCESS)
			return -1;
		const auto v = res.get();
		return v.empty() ? -1 : static_cast<int>(v[0].as_int());
	}

	// Same call as the mechanism node, the answer comes when the robot is up
	void check_climb(const std::string& name, int tier, double x, double y, double z){
		auto cli = std::make_shared<rclcpp::AsyncParametersClient>(shared_from_this(), "br_gazebo_terrain");
		cli->wait_for_service(std::chrono::seconds(5));
		const double t0 = pose.t;
		f64AccPeak = 0.0;
		auto res = cli->set_parameters({rclcpp::Parameter("tier", tier)});
		const auto ret = rclcpp::spin_until_future_complete(shared_from_this(), res, std::chrono::seconds(15));
		const bool ok = ret == rclcpp::FutureReturnCode::SUCCESS && res.get()[0].successful;
		const double sec = pose.t - t0;
		check_drive(0.3, 0.0, 0.0, 0.0);
		char text[240];
		snprintf(text, sizeof(text), "%-14s x %.3f y %.3f z %.4f, wanted %.2f %.2f %.2f, %.2f s, imu peak %.1f m/s2",
			name.c_str(), pose.x, pose.y, pose.z, x, y, z, sec, f64AccPeak);
		check_result(ok && std::hypot(pose.x - x, pose.y - y) < 0.02 && std::fabs(pose.z - z) < 0.002 && sec > 1.4 && sec < 2.0, text);
	}

	void check_climbs(){
		const double s = f64Side, n = M_PI / 2.0, in = s > 0.0 ? M_PI : 0.0;
		if(!check_goTo(s * 3.5, -3.4, n)) return;
		check_climb("stairs 0 -> 1", 1, s * 3.5, -1.5, 1.1);
		if(!check_goTo(s * 2.3, -1.3, in) || !check_goTo(s * 1.95, 0.0, in)) return;
		check_climb("climb 1 -> 2", 2, s * 1.05, 0.0, 1.4);
		if(!check_goTo(s * 1.05, 0.6, in) || !check_goTo(s * 1.05, 0.0, wrapAngle(in + M_PI))) return;
		check_climb("down 2 -> 1", 1, s * 1.95, 0.0, 1.1);
	}

	rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubCmd;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom, subWheel;
	rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;
	std::string sMode, sOdomCheck;
	double f64Side = 1.0;
	tPose pose, wheel, pose0, wheel0;
	double f64Way = 0.0, f64WheelFirst = 0.0, f64AccPeak = 0.0, f64ZErr = 0.0, f64TiltErr = 0.0;
	int i32Odom = 0, i32Imu = 0, i32Wheel = 0, i32Ramp = 0, i32Fail = 0;
	bool bRoute = false, bUp = false;
};

int main(int argc, char **argv){
	// Own handler: the one of rclcpp closes the publisher before the zero command
	rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
	std::signal(SIGINT, check_onSignal);
	std::signal(SIGTERM, check_onSignal);
	auto brRampCheck {std::make_shared<br_rbc_gazebo_ramp_check>()};
	const int ret = brRampCheck->check_run();
	rclcpp::shutdown();
	return ret;
}
