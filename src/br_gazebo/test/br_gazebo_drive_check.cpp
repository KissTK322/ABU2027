// BR Gazebo drive check, drives the robot and compares the real speed with the command
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <memory>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <gazebo_msgs/msg/model_states.hpp>

// tf2 lib
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#define CMD_TIME_SEC	0.05	// 50 millisec -> 20Hz, like the tracker
#define RAMP_TIME_SEC	0.5		// not measured, the robot gets to its speed
#define MAX_SPEED_ERR	2.0		// percent
#define MAX_ANGLE_ERR	1.0		// degree

// Ctrl+C: the node must send a zero command before it ends
static volatile std::sig_atomic_t bStop = 0;

static void check_onSignal(int){
	bStop = 1;
}

struct tPose{
	double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0, tilt = 0.0;
};

static double wrapAngle(double a){
	return std::atan2(std::sin(a), std::cos(a));
}

static tPose toPose(const geometry_msgs::msg::Pose& p){
	const auto& q = p.orientation;
	tPose out;
	out.x = p.position.x;
	out.y = p.position.y;
	out.z = p.position.z;
	out.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	out.tilt = std::acos(std::min(1.0, std::fabs(1.0 - 2.0 * (q.x * q.x + q.y * q.y))));
	return out;
}

class br_rbc_gazebo_drive_check : public rclcpp::Node{

	public:

	br_rbc_gazebo_drive_check() : Node("br_gazebo_drive_check"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR Gazebo drive check..."
		);

		// drive: the whole table, spawn: only the start pose,
		// topics: start pose and a short drive, hold: drives until Ctrl+C,
		// still: the robot must stand
		declare_parameter("mode", "drive");
		get_parameter("mode", sMode);
		declare_parameter("cmd_vel_topic", "/cmd_vel");
		get_parameter("cmd_vel_topic", sCmdTopic);
		declare_parameter("odom_topic", "/odom");
		get_parameter("odom_topic", sOdomTopic);
		declare_parameter("odom_tf", true);
		get_parameter("odom_tf", bOdomTf);

		// Expected start pose
		declare_parameter("x", 5.15);
		get_parameter("x", startPose.x);
		declare_parameter("y", -5.15);
		get_parameter("y", startPose.y);
		declare_parameter("z", 0.5);
		get_parameter("z", startPose.z);
		declare_parameter("yaw", 1.57079633);
		get_parameter("yaw", startPose.yaw);

		pubCmd = create_publisher<geometry_msgs::msg::Twist>(sCmdTopic, 10);
		subOdom = create_subscription<nav_msgs::msg::Odometry>(
			sOdomTopic, 100,
			std::bind(&br_rbc_gazebo_drive_check::check_odomCallback, this, std::placeholders::_1)
		);
		subStates = create_subscription<gazebo_msgs::msg::ModelStates>(
			"/gazebo/model_states", 10,
			std::bind(&br_rbc_gazebo_drive_check::check_statesCallback, this, std::placeholders::_1)
		);
		subClock = create_subscription<rosgraph_msgs::msg::Clock>(
			"/clock", rclcpp::ClockQoS(),
			std::bind(&br_rbc_gazebo_drive_check::check_clockCallback, this, std::placeholders::_1)
		);
		tfBuffer = std::make_unique<tf2_ros::Buffer>(get_clock());
		tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer, this, false);
	}

	int check_run(){
		if(check_waitRobot()) check_mode();
		check_stop();
		if(bStop) printf("INFO: stopped by a signal, zero command sent\n");
		printf("RESULT: %s\n", i32Fail == 0 ? "PASS" : "FAIL");
		return i32Fail == 0 ? 0 : 1;
	}

	private:

	void check_mode(){
		if(sMode == "hold"){
			while(check_drive(1.0, 0.3, 0.0, 0.0)){}
			return;
		}
		if(sMode == "still") return check_still();
		check_startPose();
		check_rates();
		check_tf();
		if(sMode == "topics") check_speed("x", 1.0, -4.0, 0.0, 0.5, 0.0, 0.0);
		if(sMode == "drive"){
			check_table();
			check_arc(1.0, -4.6, 0.5, 1.0);
			check_walls();
			check_noCommand();
			check_height();
		}
	}

	// Zero command, a few times so that it is not lost
	void check_stop(){
		for(int i = 0; i < 5; i++){
			check_send(0.0, 0.0, 0.0);
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(20));
		}
	}

	void check_still(){
		const tPose a = pose;
		check_wait(2.0);
		const double moved = std::hypot(pose.x - a.x, pose.y - a.y);
		char text[200];
		snprintf(text, sizeof(text), "after Ctrl+C: y %.3f, %.4f m in 2 s", pose.y, moved);
		check_result(moved < 0.001 && std::fabs(pose.y - startPose.y) > 0.1, text);
	}

	void check_odomCallback(const nav_msgs::msg::Odometry::SharedPtr m){
		const double last = pose.yaw;
		pose = toPose(m->pose.pose);
		f64Yaw += i32OdomCount == 0 ? pose.yaw : wrapAngle(pose.yaw - last); // not wrapped, for the turn speed
		f64Time = rclcpp::Time(m->header.stamp).seconds();
		f64ZMin = std::min(f64ZMin, pose.z);
		f64ZMax = std::max(f64ZMax, pose.z);
		f64TiltMax = std::max(f64TiltMax, pose.tilt);
		i32OdomCount++;
	}

	void check_statesCallback(const gazebo_msgs::msg::ModelStates::SharedPtr m){
		for(size_t i = 0; i < m->name.size(); i++)
			if(m->name[i] == "br"){
				statePose = toPose(m->pose[i]);
				bState = true;
			}
	}

	void check_clockCallback(const rosgraph_msgs::msg::Clock::SharedPtr){
		i32ClockCount++;
	}

	void check_result(bool ok, const std::string& text){
		printf("%s: %s\n", ok ? "PASS" : "FAIL", text.c_str());
		fflush(stdout);
		if(!ok) i32Fail++;
	}

	bool check_waitRobot(){
		const auto t0 = std::chrono::steady_clock::now();
		while(!bStop && (i32OdomCount == 0 || !bState)){
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(5));
			if(std::chrono::steady_clock::now() - t0 > std::chrono::seconds(90)){
				check_result(false, "no odometry or no model br after 90 s");
				return false;
			}
		}
		return check_wait(0.5);
	}

	// Sim time wait, no command is sent
	bool check_wait(double sec){
		return check_drive(sec, 0.0, 0.0, 0.0, false);
	}

	// Sends the command for this sim time
	bool check_drive(double sec, double vx, double vy, double wz, bool send = true){
		const double end = f64Time + sec;
		double next = f64Time;
		const auto t0 = std::chrono::steady_clock::now();
		while(!bStop && f64Time < end - 1e-6){
			if(send && f64Time >= next - 1e-6){
				check_send(vx, vy, wz);
				next = f64Time + CMD_TIME_SEC;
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

	void check_send(double vx, double vy, double wz){
		geometry_msgs::msg::Twist msgCmd;
		msgCmd.linear.x = vx;
		msgCmd.linear.y = vy;
		msgCmd.angular.z = wz;
		pubCmd->publish(msgCmd);
	}

	bool check_goTo(double x, double y, double yaw){
		for(int i = 0; i < 600; i++){
			const double dx = x - pose.x, dy = y - pose.y, dyaw = wrapAngle(yaw - pose.yaw);
			const double dist = std::hypot(dx, dy);
			if(dist < 0.005 && std::fabs(dyaw) < 0.003) break;
			const double v = std::min(1.0, 2.5 * dist);
			const double wx = dist > 1e-6 ? v * dx / dist : 0.0;
			const double wy = dist > 1e-6 ? v * dy / dist : 0.0;
			const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
			if(!check_drive(CMD_TIME_SEC, c * wx + s * wy, -s * wx + c * wy, std::clamp(2.5 * dyaw, -1.5, 1.5))) return false;
		}
		check_drive(0.2, 0.0, 0.0, 0.0);
		return std::hypot(x - pose.x, y - pose.y) < 0.02;
	}

	void check_startPose(){
		char text[200];
		const double d = std::hypot(pose.x - startPose.x, pose.y - startPose.y);
		const double dyaw = std::fabs(wrapAngle(pose.yaw - startPose.yaw));
		snprintf(text, sizeof(text), "start pose x %.3f y %.3f z %.3f yaw %.3f, error %.4f m, z %.4f m, yaw %.4f rad",
			pose.x, pose.y, pose.z, pose.yaw, d, pose.z - startPose.z, dyaw);
		check_result(d < 0.01 && std::fabs(pose.z - startPose.z) < 0.005 && dyaw < 0.01, text);
	}

	void check_rates(){
		const double t0 = f64Time;
		const int odom0 = i32OdomCount, clock0 = i32ClockCount;
		const auto w0 = std::chrono::steady_clock::now();
		check_wait(3.0);
		const double sim = f64Time - t0;
		const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
		const double odom = (i32OdomCount - odom0) / sim;
		const double clk = (i32ClockCount - clock0) / sim;
		char text[200];
		snprintf(text, sizeof(text), "odom %.1f Hz, clock %.1f Hz (sim time), real time factor %.3f", odom, clk, sim / wall);
		check_result(odom > 47.0 && clk > 95.0, text);
	}

	void check_tf(){
		bool bTf = false;
		double d = 0.0;
		try{
			const auto t = tfBuffer->lookupTransform("odom", "base_link", tf2::TimePointZero);
			d = std::hypot(t.transform.translation.x - pose.x, t.transform.translation.y - pose.y);
			bTf = true;
		}catch(const tf2::TransformException&){
		}
		char text[200];
		snprintf(text, sizeof(text), "TF odom -> base_link %s, wanted %s, %.4f m from the odometry",
			bTf ? "yes" : "no", bOdomTf ? "yes" : "no", d);
		check_result(bTf == bOdomTf && d < 0.01, text);
	}

	// One row: go to the start of the line, ramp, measure
	void check_speed(const std::string& name, double cx, double cy, double yaw, double vx, double vy, double wz){
		const double v = std::hypot(vx, vy);
		const double sec = v > 0.9 ? 1.5 : 2.0;
		const double len = v * (RAMP_TIME_SEC + sec);
		const double dir = yaw + std::atan2(vy, vx);
		if(!check_goTo(cx - 0.5 * len * std::cos(dir), cy - 0.5 * len * std::sin(dir), yaw)){
			check_result(false, name + ": did not reach the start of the line");
			return;
		}
		check_drive(RAMP_TIME_SEC, vx, vy, wz);
		const tPose a = pose;
		const double ta = f64Time, yawA = f64Yaw;
		check_drive(sec, vx, vy, wz);
		const double dt = f64Time - ta;
		const double dx = pose.x - a.x, dy = pose.y - a.y;
		const double turn = (f64Yaw - yawA) / dt;
		double want = v, real = std::hypot(dx, dy) / dt, off = 0.0;
		if(v > 0.0){
			off = wrapAngle(std::atan2(dy, dx) - a.yaw - std::atan2(vy, vx)) * 180.0 / M_PI;
		}else{
			want = wz;
			real = turn;
		}
		check_drive(0.3, 0.0, 0.0, 0.0);
		check_wait(0.1);
		const double truth = std::hypot(statePose.x - pose.x, statePose.y - pose.y);
		const double err = 100.0 * (real - want) / want;
		char text[240];
		snprintf(text, sizeof(text), "%-22s command %6.3f real %7.4f error %+6.2f %%, direction off %+5.2f deg, gazebo - odom %.4f m",
			name.c_str(), want, real, err, off, truth);
		bool ok = std::fabs(err) <= MAX_SPEED_ERR && std::fabs(off) <= MAX_ANGLE_ERR && truth < 0.01;
		if(v > 0.0 && std::fabs(turn) > 0.01) ok = false; // a straight line must not turn
		check_result(ok, text);
	}

	void check_table(){
		const double cx = 1.0, cy = -4.2; // free floor south of L1
		const double north = M_PI / 2.0;
		check_speed("x + (yaw 90)", cx, cy, north, 0.5, 0.0, 0.0);
		check_speed("x - (yaw 90)", cx, cy, north, -0.5, 0.0, 0.0);
		check_speed("y + (yaw 90)", cx, cy, north, 0.0, 0.5, 0.0);
		check_speed("y - (yaw 90)", cx, cy, north, 0.0, -0.5, 0.0);
		check_speed("turn +", cx, cy, north, 0.0, 0.0, 1.0);
		check_speed("turn -", cx, cy, north, 0.0, 0.0, -1.0);
		check_speed("x + (yaw 180)", cx, cy, M_PI, 0.5, 0.0, 0.0);
		check_speed("y + (yaw 180)", cx, cy, M_PI, 0.0, 0.5, 0.0);
		check_speed("x + fast (yaw 0)", cx, cy, 0.0, 1.2, 0.0, 0.0);
		check_speed("y + fast (yaw 90)", cx, cy, north, 0.0, 1.2, 0.0);
		check_speed("x + slow (yaw 0)", cx, cy, 0.0, 0.1, 0.0, 0.0);
		check_speed("x y (yaw 30)", cx, cy, M_PI / 6.0, 0.4, 0.3, 0.0);
	}

	// Drives and turns at the same time, the end point against the exact circle
	void check_arc(double cx, double cy, double v, double wz){
		if(!check_goTo(cx, cy, 0.0)) return check_result(false, "arc: did not reach the start");
		check_drive(RAMP_TIME_SEC, v, 0.0, wz);
		const tPose a = pose;
		const double ta = f64Time;
		check_drive(3.0, v, 0.0, wz);
		const double turn = wz * (f64Time - ta), r = v / wz;
		const double ex = a.x + r * (std::sin(a.yaw + turn) - std::sin(a.yaw));
		const double ey = a.y - r * (std::cos(a.yaw + turn) - std::cos(a.yaw));
		const double d = std::hypot(pose.x - ex, pose.y - ey);
		check_drive(0.3, 0.0, 0.0, 0.0);
		char text[200];
		snprintf(text, sizeof(text), "arc %.1f m/s %.1f rad/s, 3 s: end point %.4f m off, %.2f %% of the way", v, wz, d, 100.0 * d / (v * 3.0));
		check_result(100.0 * d / (v * 3.0) <= MAX_SPEED_ERR, text);
	}

	// Pushes against a wall, the side of the box must stop at it
	void check_walls(){
		check_goTo(1.0, -4.8, M_PI / 2.0);
		check_drive(3.0, -0.5, 0.0, 0.0);
		char text[200];
		snprintf(text, sizeof(text), "south wall: y %.3f, box touches at -5.200", pose.y);
		check_result(std::fabs(pose.y + 5.2) < 0.02, text);
		check_goTo(1.0, -4.2, M_PI / 2.0);
		check_drive(3.0, 0.5, 0.0, 0.0);
		snprintf(text, sizeof(text), "L1 side: y %.3f, box touches at -3.300", pose.y);
		check_result(std::fabs(pose.y + 3.3) < 0.02, text);
		check_drive(0.3, 0.0, 0.0, 0.0);
	}

	// Command 0.3 m/s, then silence. Only a report, planar_move has no timeout
	void check_noCommand(){
		check_goTo(-0.5, -4.2, 0.0);
		check_drive(1.0, 0.3, 0.0, 0.0);
		const tPose a = pose;
		check_wait(3.0);
		const double moved = std::hypot(pose.x - a.x, pose.y - a.y);
		printf("INFO: 3 s without a command after 0.3 m/s: moved %.3f m, %s\n", moved,
			moved > 0.05 ? "the robot keeps the last command" : "the robot stops");
		check_drive(0.3, 0.0, 0.0, 0.0);
	}

	void check_height(){
		char text[200];
		snprintf(text, sizeof(text), "z %.4f .. %.4f m, max tilt %.5f rad in the whole run", f64ZMin, f64ZMax, f64TiltMax);
		check_result(f64ZMin > startPose.z - 0.005 && f64ZMax < startPose.z + 0.005 && f64TiltMax < 0.005, text);
	}

	rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubCmd;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;
	rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr subStates;
	rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr subClock;
	std::unique_ptr<tf2_ros::Buffer> tfBuffer;
	std::shared_ptr<tf2_ros::TransformListener> tfListener;

	std::string sMode, sCmdTopic, sOdomTopic;
	bool bOdomTf = true, bState = false;
	tPose startPose, pose, statePose;
	double f64Time = 0.0, f64Yaw = 0.0;
	double f64ZMin = 1e9, f64ZMax = -1e9, f64TiltMax = 0.0;
	int i32OdomCount = 0, i32ClockCount = 0, i32Fail = 0;
};

int main(int argc, char **argv){
	// Own handler: the one of rclcpp closes the publisher before the zero command
	rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
	std::signal(SIGINT, check_onSignal);
	std::signal(SIGTERM, check_onSignal);
	auto brDriveCheck {std::make_shared<br_rbc_gazebo_drive_check>()};
	const int ret = brDriveCheck->check_run();
	rclcpp::shutdown();
	return ret;
}
