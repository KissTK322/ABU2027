// BR gz mecanum model between the tracker and gz VelocityControl
// cmd_vel_in -> limits, wheel saturation, accel limits, slip -> cmd_vel_out
// odom (gz truth) -> odom_wheel with scale error and yaw drift (the old
// "truth_wheel" odometry)
// cmd_vel_wheel: the velocity after the limiters and before the slip, the input
// of br_gz_wheel_odom
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <cmath>
#include <memory>
#include <random>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "br_gz_mecanum_limits.hpp"

using namespace br_gz_mecanum;

class br_rbc_gz_mecanum : public rclcpp::Node{

	public:

	br_rbc_gz_mecanum() : Node("br_gz_mecanum"), gen(std::random_device{}()){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz mecanum..."
		);

		lim.vmax_x = param("vmax_x", lim.vmax_x);
		lim.vmax_y = param("vmax_y", lim.vmax_y);
		lim.wmax = param("wmax", lim.wmax);
		lim.k_wheel = param("k_wheel", lim.k_wheel);
		lim.ax_max = param("ax_max", lim.ax_max);
		lim.ay_max = param("ay_max", lim.ay_max);
		lim.aw_max = param("aw_max", lim.aw_max);
		lim.slip_vy = param("slip_vy", lim.slip_vy);
		f64NoiseV = param("noise_v", 0.0);
		f64NoiseW = param("noise_w", 0.0);
		f64ScaleX = param("odom_scale_x", 1.0);
		f64ScaleY = param("odom_scale_y", 0.9);
		f64ScaleW = param("odom_scale_w", 1.0);
		f64YawDrift = param("odom_yaw_drift", 0.002);
		f64Timeout = param("cmd_timeout", 0.5);
		double rate = param("rate", 50.0);

		pubCmd = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_out", 10);
		pubOdom = create_publisher<nav_msgs::msg::Odometry>("odom_wheel", 10);
		pubWheel = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_wheel", 10);
		subCmd = create_subscription<geometry_msgs::msg::Twist>(
			"cmd_vel_in", 10,
			[this](const geometry_msgs::msg::Twist::SharedPtr m){
				target.vx = m->linear.x;
				target.vy = m->linear.y;
				target.wz = m->angular.z;
				tLast = now();
				bGot = true;
			}
		);
		subOdom = create_subscription<nav_msgs::msg::Odometry>(
			"odom", 10,
			std::bind(&br_rbc_gz_mecanum::odomCb, this, std::placeholders::_1)
		);
		tLoop = now();
		timer = create_wall_timer(
			std::chrono::duration<double>(1.0 / rate),
			std::bind(&br_rbc_gz_mecanum::loop, this)
		);
	}

	private:

	double param(const char *n, double d){
		declare_parameter(n, d);
		return get_parameter(n).as_double();
	}

	void loop(){
		rclcpp::Time t = now();
		double dt = (t - tLoop).seconds();
		tLoop = t;
		if(dt <= 0.0 || dt > 0.5) return;
		Vel want;
		if(bGot && (t - tLast).seconds() < f64Timeout) want = limitAxes(target, lim);
		out = limitAccel(out, want, lim, dt);
		// What the wheels are told, before the slip of the rollers
		geometry_msgs::msg::Twist w;
		w.linear.x = out.vx;
		w.linear.y = out.vy;
		w.angular.z = out.wz;
		pubWheel->publish(w);
		Vel o = applySlip(out, lim);
		if(f64NoiseV > 0.0 || f64NoiseW > 0.0){
			std::normal_distribution<double> nv(0.0, f64NoiseV > 0.0 ? f64NoiseV : 1.0);
			std::normal_distribution<double> nw(0.0, f64NoiseW > 0.0 ? f64NoiseW : 1.0);
			if(f64NoiseV > 0.0 && (o.vx != 0.0 || o.vy != 0.0)){
				o.vx += nv(gen);
				o.vy += nv(gen);
			}
			if(f64NoiseW > 0.0 && o.wz != 0.0) o.wz += nw(gen);
		}
		geometry_msgs::msg::Twist m;
		m.linear.x = o.vx;
		m.linear.y = o.vy;
		m.angular.z = o.wz;
		pubCmd->publish(m);
	}

	// Wheel odometry: body frame step of the truth pose with scale error, integrated
	void odomCb(const nav_msgs::msg::Odometry::SharedPtr m){
		const auto &q = m->pose.pose.orientation;
		double tx = m->pose.pose.position.x;
		double ty = m->pose.pose.position.y;
		double tyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
		rclcpp::Time t(m->header.stamp);
		double dt = 0.0;
		if(bOdom){
			dt = (t - tOdom).seconds();
			if(dt > 0.0 && dt < 0.5){
				double dx = tx - lx, dy = ty - ly;
				double c = std::cos(lyaw), s = std::sin(lyaw);
				double bx = (c * dx + s * dy) * f64ScaleX;
				double by = (-s * dx + c * dy) * f64ScaleY;
				double dyaw = std::atan2(std::sin(tyaw - lyaw), std::cos(tyaw - lyaw)) * f64ScaleW + f64YawDrift * dt;
				double cw = std::cos(yaw), sw = std::sin(yaw);
				px += cw * bx - sw * by;
				py += sw * bx + cw * by;
				yaw += dyaw;
			}
		}
		else{
			// Start at the truth pose
			px = tx;
			py = ty;
			yaw = tyaw;
			bOdom = true;
		}
		lx = tx; ly = ty; lyaw = tyaw;
		tOdom = t;
		nav_msgs::msg::Odometry o = *m;
		o.pose.pose.position.x = px;
		o.pose.pose.position.y = py;
		// Wheels see no height: planar odometry, z comes from the lidar and the IMU
		o.pose.pose.position.z = 0.0;
		o.pose.pose.orientation.x = 0.0;
		o.pose.pose.orientation.y = 0.0;
		o.pose.pose.orientation.z = std::sin(yaw / 2.0);
		o.pose.pose.orientation.w = std::cos(yaw / 2.0);
		o.twist.twist.linear.x = m->twist.twist.linear.x * f64ScaleX;
		o.twist.twist.linear.y = m->twist.twist.linear.y * f64ScaleY;
		o.twist.twist.angular.z = m->twist.twist.angular.z * f64ScaleW + f64YawDrift;
		pubOdom->publish(o);
	}

	Limits lim;
	Vel target, out;
	bool bGot = false, bOdom = false;
	rclcpp::Time tLast{0, 0, RCL_ROS_TIME}, tLoop{0, 0, RCL_ROS_TIME}, tOdom{0, 0, RCL_ROS_TIME};
	double f64NoiseV = 0.0, f64NoiseW = 0.0, f64Timeout = 0.5;
	double f64ScaleX = 1.0, f64ScaleY = 0.9, f64ScaleW = 1.0, f64YawDrift = 0.0;
	double px = 0.0, py = 0.0, yaw = 0.0, lx = 0.0, ly = 0.0, lyaw = 0.0;
	std::mt19937 gen;
	rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubCmd;
	rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubWheel;
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subCmd;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;
	rclcpp::TimerBase::SharedPtr timer;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<br_rbc_gz_mecanum>());
	rclcpp::shutdown();
	return 0;
}
