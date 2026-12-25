// BR Gazebo match check, watches a full match: score, ramp, L1, rails, stuck robot
// It only listens, it sends nothing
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
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <br_interfaces/msg/world_state.hpp>

#define BASE_HEIGHT		0.5
#define HALF_WIDTH		0.30	// m, half of the 0.60 m robot
#define RAIL_END_Y		-0.80	// m, upper end of the ramp rails
#define STUCK_CMD		0.08	// m/s, commanded more than this
#define STUCK_SPEED		0.02	// m/s, but slower than this
#define STUCK_SEC		2.0

static volatile std::sig_atomic_t bStop = 0;

static void check_onSignal(int){
	bStop = 1;
}

class br_rbc_gazebo_match_check : public rclcpp::Node{

	public:

	br_rbc_gazebo_match_check() : Node("br_gazebo_match_check"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR Gazebo match check..."
		);

		// Match length, same as t_end of the launch file
		declare_parameter("t_end", 180.0);
		get_parameter("t_end", f64End);
		declare_parameter("name", "match");
		get_parameter("name", sName);
		// Trace of the drive: t x y z yaw vx vy cmd_x cmd_y clearance task
		declare_parameter("csv", "");
		std::string sCsv;
		get_parameter("csv", sCsv);
		if(!sCsv.empty()) csv = fopen(sCsv.c_str(), "w");

		subOdom = create_subscription<nav_msgs::msg::Odometry>(
			"/odom", 50, std::bind(&br_rbc_gazebo_match_check::check_odomCallback, this, std::placeholders::_1)
		);
		subCmd = create_subscription<geometry_msgs::msg::Twist>(
			"/cmd_vel_limited", 50, std::bind(&br_rbc_gazebo_match_check::check_cmdCallback, this, std::placeholders::_1)
		);
		subPath = create_subscription<nav_msgs::msg::Path>(
			"/br/path", 10, std::bind(&br_rbc_gazebo_match_check::check_pathCallback, this, std::placeholders::_1)
		);
		subWorld = create_subscription<br_interfaces::msg::WorldState>(
			"/br/world", rclcpp::QoS(1).reliable().transient_local(),
			std::bind(&br_rbc_gazebo_match_check::check_worldCallback, this, std::placeholders::_1)
		);
		// Only with opponent:=true
		subOppWorld = create_subscription<br_interfaces::msg::WorldState>(
			"/br_opp/world", rclcpp::QoS(1).reliable().transient_local(),
			[this](const br_interfaces::msg::WorldState::SharedPtr msg){ i32OppScore = msg->score_estimate; }
		);
		subOppPose = create_subscription<geometry_msgs::msg::PoseStamped>(
			"/br_opp/pose", 5, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg){
				const double d = std::hypot(msg->pose.position.x - f64X, msg->pose.position.y - f64Y);
				if(world.match_time <= 0.0 || d >= f64OppDist) return;
				f64OppDist = d;
				f64OppTime = world.match_time;
			}
		);
	}

	~br_rbc_gazebo_match_check() override{
		if(csv) fclose(csv);
	}

	int check_run(){
		const auto t0 = std::chrono::steady_clock::now();
		auto start = t0;
		while(!bStop && world.match_time < f64End - 0.5){
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(2));
			const auto t = std::chrono::steady_clock::now();
			if(world.match_time <= 0.0) start = t;
			// 1.3: the sim may be a little slower than the real time
			if(t - t0 > std::chrono::seconds(120) && world.match_time <= 0.0) break;
			if(std::chrono::duration<double>(t - start).count() > 1.3 * f64End + 20.0) break;
		}
		check_endStuck();
		const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
		char text[300];
		snprintf(text, sizeof(text), "match time %.1f s of %.1f s, real time factor %.2f", world.match_time, f64End, world.match_time / wall);
		check_result(world.match_time >= f64End - 0.5, text);
		snprintf(text, sizeof(text), "score %d, %d blocks placed, way %.1f m", world.score_estimate, i32PlacedMax, f64Way);
		check_result(world.score_estimate > 0 && i32PlacedMax > 0, text);
		// Every placed block must have been on the robot
		snprintf(text, sizeof(text), "%d blocks picked, %d placed", i32Picked, i32PlacedMax);
		check_result(i32PlacedMax <= i32Picked, text);
		snprintf(text, sizeof(text), "ramp %d times up, %.1f s on L1, height error at most %.4f m", i32Up, f64L1Sec, f64ZErr);
		check_result((i32Up > 0 || bStartL1) && f64L1Sec > 1.0 && f64ZErr < 0.003, text);
		snprintf(text, sizeof(text), "ramp rails: smallest gap %.3f m at (%.2f, %.2f), %.1f s closer than 0.01 m",
			f64Gap, f64GapX, f64GapY, f64TouchSec);
		check_result(f64Gap > 0.0, text);
		snprintf(text, sizeof(text), "rail ends on L1: smallest gap %.3f m at (%.2f, %.2f)", f64EndGap, f64EndX, f64EndY);
		check_result(f64EndGap > 0.0, text);
		snprintf(text, sizeof(text), "stuck %d times (longest %.1f s, sum %.1f s)", i32Stuck, f64StuckMax, f64StuckSum);
		check_result(i32Stuck == 0, text);
		printf("INFO: way off the path: mean %.3f m, max %.3f m at (%.2f, %.2f)\n",
			i32Off > 0 ? f64OffSum / i32Off : 0.0, f64OffMax, f64OffX, f64OffY);
		if(i32OppScore >= 0) printf("INFO: opponent score %d, middle to middle at least %.2f m, at %.1f s\n", i32OppScore, f64OppDist, f64OppTime);
		printf("SUMMARY %s score %d placed %d stuck %d gap %.3f off %.3f way %.1f\n",
			sName.c_str(), world.score_estimate, i32PlacedMax, i32Stuck, f64Gap, f64OffMax, f64Way);
		printf("RESULT: %s\n", i32Fail == 0 && !bStop ? "PASS" : "FAIL");
		return i32Fail == 0 && !bStop ? 0 : 1;
	}

	private:

	void check_result(bool ok, const std::string& text){
		printf("%s: %s\n", ok ? "PASS" : "FAIL", text.c_str());
		if(!ok) i32Fail++;
	}

	void check_cmdCallback(const geometry_msgs::msg::Twist::SharedPtr m){
		cmd = *m;
	}

	void check_pathCallback(const nav_msgs::msg::Path::SharedPtr m){
		path = *m;
		f64PathTime = f64T;
	}

	void check_worldCallback(const br_interfaces::msg::WorldState::SharedPtr m){
		if(m->score_estimate != world.score_estimate || m->current_task != world.current_task)
			printf("t %6.1f score %3d at (%.2f, %.2f) %s\n", m->match_time, m->score_estimate, f64X, f64Y, m->current_task.c_str());
		fflush(stdout);
		const int more = static_cast<int>(m->carry.size()) - static_cast<int>(world.carry.size());
		if(more > 0) i32Picked += more;
		world = *m;
		int n = 0;
		for(const auto& s : m->spots) for(size_t k = 0; k < 3; k++) n += s.layer_type[k] != 0 && s.layer_team[k] == m->team;
		i32PlacedMax = std::max(i32PlacedMax, n);
	}

	void check_odomCallback(const nav_msgs::msg::Odometry::SharedPtr m){
		const auto& p = m->pose.pose.position;
		const auto& q = m->pose.pose.orientation;
		const double t = rclcpp::Time(m->header.stamp).seconds(), dt = t - f64T;
		const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
		const double step = std::hypot(p.x - f64X, p.y - f64Y);
		const bool first = f64T <= 0.0;
		f64T = t;
		f64X = p.x;
		f64Y = p.y;
		if(first) bStartL1 = p.z - BASE_HEIGHT > 0.5;
		if(first || dt <= 0.0) return;
		f64Way += step;

		const double ax = std::fabs(p.x), floor = p.z - BASE_HEIGHT;
		const double c = std::fabs(std::cos(yaw)), s = std::fabs(std::sin(yaw));
		const double half = HALF_WIDTH * (c + s);
		double gap = 9.0;
		if(ax > 3.0 && ax < 4.0 && p.y < 2.7 && p.y > -0.8){
			const double want = 0.6 * (2.7 - p.y) / 3.5;
			f64ZErr = std::max(f64ZErr, std::fabs(floor - want));
			gap = std::min(ax - half - 3.0, 4.0 - ax - half);
			if(gap < f64Gap){
				f64Gap = gap;
				f64GapX = p.x;
				f64GapY = p.y;
			}
			if(gap < 0.01) f64TouchSec += dt;
			if(want > 0.3 && !bUp){
				bUp = true;
				i32Up++;
			}
		}
		check_railEnd(p.x, p.y, yaw, floor);
		if(floor < 0.01) bUp = false;
		if(std::fabs(floor - 0.6) < 0.003) f64L1Sec += dt;

		// Stuck: the limiter asks for speed but the robot stands. Speed over 0.2 s
		const double want = std::hypot(cmd.linear.x, cmd.linear.y);
		f64Speed += std::min(1.0, dt / 0.2) * (step / dt - f64Speed);
		if(want > STUCK_CMD && f64Speed < STUCK_SPEED){
			if(f64StuckFrom < 0.0) f64StuckFrom = t;
			if(!bStuck && t - f64StuckFrom > STUCK_SEC){
				bStuck = true;
				i32Stuck++;
				printf("STUCK: match %.1f s at (%.3f, %.3f, floor %.3f) yaw %.3f, command %.2f %.2f %.2f, task %s\n", world.match_time,
					p.x, p.y, floor, yaw, cmd.linear.x, cmd.linear.y, cmd.angular.z, world.current_task.c_str());
			}
		}else check_endStuck();

		check_offPath(want);
		if(csv) fprintf(csv, "%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%s\n", world.match_time, p.x, p.y, p.z, yaw,
			f64Speed, cmd.linear.x, cmd.linear.y, cmd.angular.z, gap, world.current_task.c_str());
	}

	// Gap between the robot and the rail end on L1, the path turns close to it
	void check_railEnd(double x, double y, double yaw, double floor){
		if(floor < 0.5) return;
		for(const double ex : {2.96, 3.0, 4.0, 4.04}){
			const double dx = (x > 0.0 ? ex : -ex) - x, dy = RAIL_END_Y - y;
			const double gx = std::fabs(std::cos(yaw) * dx + std::sin(yaw) * dy) - HALF_WIDTH;
			const double gy = std::fabs(-std::sin(yaw) * dx + std::cos(yaw) * dy) - HALF_WIDTH;
			const double gap = std::max(gx, gy) > 0.0 ? std::hypot(std::max(gx, 0.0), std::max(gy, 0.0)) : std::max(gx, gy);
			if(gap >= f64EndGap) continue;
			f64EndGap = gap;
			f64EndX = x;
			f64EndY = y;
		}
	}

	void check_endStuck(){
		if(bStuck){
			f64StuckMax = std::max(f64StuckMax, f64T - f64StuckFrom);
			f64StuckSum += f64T - f64StuckFrom;
		}
		bStuck = false;
		f64StuckFrom = -1.0;
	}

	// Distance to the lines of the path, only while driving
	void check_offPath(double speed){
		if(speed < 0.05 || path.poses.size() < 2 || f64T - f64PathTime < 0.3) return;
		double best = 1e9;
		for(size_t i = 0; i + 1 < path.poses.size(); i++){
			const auto& a = path.poses[i].pose.position;
			const auto& b = path.poses[i + 1].pose.position;
			const double lx = b.x - a.x, ly = b.y - a.y, len2 = lx * lx + ly * ly;
			const double k = len2 > 1e-12 ? std::clamp(((f64X - a.x) * lx + (f64Y - a.y) * ly) / len2, 0.0, 1.0) : 0.0;
			best = std::min(best, std::hypot(a.x + k * lx - f64X, a.y + k * ly - f64Y));
		}
		i32Off++;
		f64OffSum += best;
		if(best > f64OffMax){
			f64OffMax = best;
			f64OffX = f64X;
			f64OffY = f64Y;
		}
	}

	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subCmd;
	rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subPath;
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subOppWorld;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subOppPose;
	int i32OppScore = -1;
	double f64OppDist = 99.0, f64OppTime = 0.0;
	br_interfaces::msg::WorldState world;
	geometry_msgs::msg::Twist cmd;
	nav_msgs::msg::Path path;
	std::string sName;
	FILE* csv = nullptr;
	double f64End = 180.0, f64T = 0.0, f64X = 0.0, f64Y = 0.0, f64Way = 0.0, f64Speed = 0.0, f64PathTime = 0.0;
	double f64Gap = 9.0, f64GapX = 0.0, f64GapY = 0.0, f64TouchSec = 0.0, f64ZErr = 0.0, f64L1Sec = 0.0;
	double f64EndGap = 9.0, f64EndX = 0.0, f64EndY = 0.0;
	double f64StuckFrom = -1.0, f64StuckMax = 0.0, f64StuckSum = 0.0;
	double f64OffSum = 0.0, f64OffMax = 0.0, f64OffX = 0.0, f64OffY = 0.0;
	int i32Off = 0, i32Stuck = 0, i32Up = 0, i32PlacedMax = 0, i32Picked = 0, i32Fail = 0;
	bool bStuck = false, bUp = false, bStartL1 = false;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
	std::signal(SIGINT, check_onSignal);
	std::signal(SIGTERM, check_onSignal);
	auto brMatchCheck {std::make_shared<br_rbc_gazebo_match_check>()};
	const int ret = brMatchCheck->check_run();
	rclcpp::shutdown();
	return ret;
}
