// BR gz IMU, makes /imu from the gz odometry (truth) instead of the gz IMU sensor
// br_gz_terrain teleports z and pitch every tick,
// the gz IMU then shows spikes, so use the odometry
// the accelerations here come from the smooth odometry, low-passed
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <memory>
#include <string>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

// Eigen
#include <Eigen/Geometry>

class br_rbc_gz_imu : public rclcpp::Node{

	public:

	br_rbc_gz_imu() : Node("br_gz_imu"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz IMU..."
		);

		declare_parameter("frame_id", "imu_link");
		get_parameter("frame_id", sFrame);

		// Time constant of the low pass on velocity, acceleration and rate
		declare_parameter("tau_s", 0.08);
		get_parameter("tau_s", f64Tau);

		declare_parameter("gravity", 9.80665);
		get_parameter("gravity", f64Gravity);

		pub = create_publisher<sensor_msgs::msg::Imu>("/imu", rclcpp::SensorDataQoS());
		sub = create_subscription<nav_msgs::msg::Odometry>(
			"/odom", rclcpp::SensorDataQoS(),
			std::bind(&br_rbc_gz_imu::imu_cb, this, std::placeholders::_1)
		);

		RCLCPP_INFO(this->get_logger(), "BR gz IMU started! /odom -> /imu (%s)", sFrame.c_str());
	}

	private:

	std::string sFrame;
	double f64Tau = 0.08;
	double f64Gravity = 9.80665;
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub;

	bool bHave = false;
	double f64T = 0.0;
	Eigen::Vector3d p = Eigen::Vector3d::Zero();
	Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
	Eigen::Vector3d v = Eigen::Vector3d::Zero();
	Eigen::Vector3d a = Eigen::Vector3d::Zero();
	Eigen::Vector3d w = Eigen::Vector3d::Zero();

	void imu_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg){
		const double t = rclcpp::Time(msg->header.stamp).seconds();
		const Eigen::Vector3d pNew(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
		const Eigen::Quaterniond qNew(
			msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
			msg->pose.pose.orientation.y, msg->pose.pose.orientation.z
		);
		if(!bHave){
			bHave = true;
			f64T = t;
			p = pNew;
			q = qNew.normalized();
			return;
		}
		const double dt = t - f64T;
		if(dt <= 1e-6)
			return;

		// First order low pass, k from the step and the time constant
		const double k = dt / (f64Tau + dt);
		const Eigen::Vector3d vRaw = (pNew - p) / dt;
		const Eigen::Vector3d vNew = v + k * (vRaw - v);
		const Eigen::Vector3d aRaw = (vNew - v) / dt;
		a += k * (aRaw - a);
		v = vNew;

		// Rate in the body frame from the step rotation
		const Eigen::Quaterniond qN = qNew.normalized();
		const Eigen::AngleAxisd dq(q.conjugate() * qN);
		double ang = dq.angle();
		if(ang > M_PI)
			ang -= 2.0 * M_PI;
		const Eigen::Vector3d wRaw = dq.axis() * ang / dt;
		w += k * (wRaw - w);

		// Specific force in the body frame, what an accelerometer reads
		const Eigen::Vector3d f = qN.conjugate() * (a + Eigen::Vector3d(0.0, 0.0, f64Gravity));

		sensor_msgs::msg::Imu out;
		out.header.stamp = msg->header.stamp;
		out.header.frame_id = sFrame;
		out.orientation.w = 1.0;
		out.orientation_covariance[0] = -1.0;
		out.angular_velocity.x = w.x();
		out.angular_velocity.y = w.y();
		out.angular_velocity.z = w.z();
		out.linear_acceleration.x = f.x();
		out.linear_acceleration.y = f.y();
		out.linear_acceleration.z = f.z();
		pub->publish(out);

		f64T = t;
		p = pNew;
		q = qN;
	}
};

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<br_rbc_gz_imu>());
	rclcpp::shutdown();
	return 0;
}
