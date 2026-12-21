// BR gz mecanum wheel odometry, realistic version of /odom_wheel
// cmd_vel_wheel (velocity after the limiter, before the slip) -> wheel speeds
// with scale error, acceleration slip and noise -> odom_mecanum
// The body in gz moves with the slip (vy times slip_vy), the wheels do not
// know it, so the sideways slip error is in the data by itself.
// No gz truth is used for the motion (only for the start pose).
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "br_gz_wheel_odom_model.hpp"

class br_rbc_gz_wheel_odom : public rclcpp::Node{

	public:

	br_rbc_gz_wheel_odom() : Node("br_gz_wheel_odom"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz wheel odometry..."
		);

		br_gz_wheel_odom::Config c;
		declare_parameter("k_wheel", c.k_wheel);
		declare_parameter("wheel_scale", std::vector<double>{1.0, 1.0, 1.0, 1.0});
		declare_parameter("acc_slip", c.acc_slip);
		declare_parameter("noise_wheel", c.noise_wheel);
		declare_parameter("cov_v", 0.05);
		declare_parameter("cov_w", 0.05);
		declare_parameter("start_from_truth", true);
		declare_parameter("seed", 1);
		declare_parameter("frame_id", "odom");
		declare_parameter("child_frame_id", "base_link");
		c.k_wheel = get_parameter("k_wheel").as_double();
		std::vector<double> sc = get_parameter("wheel_scale").as_double_array();
		for(size_t i = 0; i < 4 && i < sc.size(); i++) c.scale[i] = sc[i];
		c.acc_slip = get_parameter("acc_slip").as_double();
		c.noise_wheel = get_parameter("noise_wheel").as_double();
		f64CovV = get_parameter("cov_v").as_double();
		f64CovW = get_parameter("cov_w").as_double();
		bStartTruth = get_parameter("start_from_truth").as_bool();
		sFrame = get_parameter("frame_id").as_string();
		sChild = get_parameter("child_frame_id").as_string();
		model = std::make_unique<br_gz_wheel_odom::Model>(c, static_cast<unsigned>(get_parameter("seed").as_int()));
		// Without the truth start the odometry starts at zero
		bStart = !bStartTruth;

		pubOdom = create_publisher<nav_msgs::msg::Odometry>("odom_mecanum", 10);
		subCmd = create_subscription<geometry_msgs::msg::Twist>(
			"cmd_vel_wheel", 10,
			std::bind(&br_rbc_gz_wheel_odom::cmdCb, this, std::placeholders::_1)
		);
		// The robot starts at a known zone, the truth only gives that first pose
		if(bStartTruth){
			subTruth = create_subscription<nav_msgs::msg::Odometry>(
				"odom", 10,
				std::bind(&br_rbc_gz_wheel_odom::truthCb, this, std::placeholders::_1)
			);
		}
	}

	private:

	void truthCb(const nav_msgs::msg::Odometry::SharedPtr m){
		if(bStart) return;
		const auto &q = m->pose.pose.orientation;
		double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
		model->reset(m->pose.pose.position.x, m->pose.pose.position.y, yaw);
		bStart = true;
	}

	void cmdCb(const geometry_msgs::msg::Twist::SharedPtr m){
		if(!bStart) return;
		rclcpp::Time t = now();
		if(bHave){
			double dt = (t - tLast).seconds();
			if(dt > 0.0 && dt < 0.5){
				br_gz_wheel_odom::Vel cmd;
				cmd.vx = m->linear.x;
				cmd.vy = m->linear.y;
				cmd.wz = m->angular.z;
				br_gz_wheel_odom::Vel v = model->step(cmd, dt);
				publish(t, v);
			}
		}
		tLast = t;
		bHave = true;
	}

	void publish(const rclcpp::Time &t, const br_gz_wheel_odom::Vel &v){
		nav_msgs::msg::Odometry o;
		o.header.stamp = t;
		o.header.frame_id = sFrame;
		o.child_frame_id = sChild;
		o.pose.pose.position.x = model->x();
		o.pose.pose.position.y = model->y();
		o.pose.pose.orientation.z = std::sin(model->yaw() / 2.0);
		o.pose.pose.orientation.w = std::cos(model->yaw() / 2.0);
		o.twist.twist.linear.x = v.vx;
		o.twist.twist.linear.y = v.vy;
		o.twist.twist.angular.z = v.wz;
		// Covariance of the planar pose and velocity (x, y, yaw), the EKF reads it
		o.pose.covariance[0] = o.pose.covariance[7] = 0.05;
		o.pose.covariance[14] = o.pose.covariance[21] = o.pose.covariance[28] = 1e6;
		o.pose.covariance[35] = 0.1;
		o.twist.covariance[0] = o.twist.covariance[7] = f64CovV * f64CovV;
		o.twist.covariance[14] = o.twist.covariance[21] = o.twist.covariance[28] = 1e6;
		o.twist.covariance[35] = f64CovW * f64CovW;
		pubOdom->publish(o);
	}

	std::unique_ptr<br_gz_wheel_odom::Model> model;
	bool bStartTruth = true, bStart = false, bHave = false;
	double f64CovV = 0.05, f64CovW = 0.05;
	std::string sFrame, sChild;
	rclcpp::Time tLast{0, 0, RCL_ROS_TIME};
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subCmd;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subTruth;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<br_rbc_gz_wheel_odom>());
	rclcpp::shutdown();
	return 0;
}
