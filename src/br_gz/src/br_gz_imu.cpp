// BR gz IMU, makes /imu from the gz odometry (truth) instead of the gz IMU sensor
// br_gz_terrain teleports z and pitch every tick,
// the gz IMU then shows spikes, so use the odometry
// the accelerations here come from the smooth odometry, low-passed
// 200 Hz like the WLR-722Z: the odometry (250 Hz) is resampled at multiples of 5 ms
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstdint>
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

		// Time constant for the turn rate only (default the same). 0.08 s makes the
		// yaw of Cartographer 5 deg late in a turn, a real gyro is much faster
		declare_parameter("tau_gyro_s", f64Tau);
		get_parameter("tau_gyro_s", f64TauGyro);

		// Constant error of the turn rate, a real gyro has one (default none)
		declare_parameter("gyro_bias_z", 0.0);
		get_parameter("gyro_bias_z", f64BiasZ);

		declare_parameter("gravity", 9.80665);
		get_parameter("gravity", f64Gravity);

		// Output rate (the WLR-722Z IMU is 200 Hz) and the odometry it comes from (250 Hz)
		declare_parameter("rate", 200.0);
		declare_parameter("odom_topic", "/odom_fast");
		const double f64Rate = get_parameter("rate").as_double();
		i64PeriodNs = static_cast<int64_t>(std::llround(1e9 / (f64Rate > 1.0 ? f64Rate : 200.0)));

		pub = create_publisher<sensor_msgs::msg::Imu>("/imu", rclcpp::SensorDataQoS());
		sub = create_subscription<nav_msgs::msg::Odometry>(
			get_parameter("odom_topic").as_string(), rclcpp::SensorDataQoS(),
			std::bind(&br_rbc_gz_imu::imu_cb, this, std::placeholders::_1)
		);

		RCLCPP_INFO(
			this->get_logger(), "BR gz IMU started! %s -> /imu (%s), %.0f Hz",
			get_parameter("odom_topic").as_string().c_str(), sFrame.c_str(), 1e9 / static_cast<double>(i64PeriodNs)
		);
	}

	private:

	std::string sFrame;
	double f64Tau = 0.08;
	double f64TauGyro = 0.08;
	double f64Gravity = 9.80665;
	double f64BiasZ = 0.0;
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub;

	bool bHave = false;
	bool bHaveOut = false;
	int64_t i64TNs = 0;
	int64_t i64PeriodNs = 5000000;
	int64_t i64NextNs = 0;
	Eigen::Vector3d wLast = Eigen::Vector3d::Zero();
	Eigen::Vector3d fLast = Eigen::Vector3d::Zero();
	double f64T = 0.0;
	Eigen::Vector3d p = Eigen::Vector3d::Zero();
	Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
	Eigen::Vector3d v = Eigen::Vector3d::Zero();
	Eigen::Vector3d a = Eigen::Vector3d::Zero();
	Eigen::Vector3d w = Eigen::Vector3d::Zero();

	void imu_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg){
		const int64_t tNs = rclcpp::Time(msg->header.stamp).nanoseconds();
		const double t = static_cast<double>(tNs) * 1e-9;
		const Eigen::Vector3d pNew(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
		const Eigen::Quaterniond qNew(
			msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
			msg->pose.pose.orientation.y, msg->pose.pose.orientation.z
		);
		if(!bHave){
			bHave = true;
			f64T = t;
			i64TNs = tNs;
			p = pNew;
			q = qNew.normalized();
			// first output stamp: the next multiple of the period
			i64NextNs = (tNs / i64PeriodNs + 1) * i64PeriodNs;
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
		w += dt / (f64TauGyro + dt) * (wRaw - w);

		// Specific force in the body frame, what an accelerometer reads
		const Eigen::Vector3d f = qN.conjugate() * (a + Eigen::Vector3d(0.0, 0.0, f64Gravity));

		// One IMU message at every multiple of the period inside this step, linear between
		// the last and this state. The odometry is one per physics step (250 Hz), not 200 Hz
		if(bHaveOut){
			while(i64NextNs <= tNs){
				const double s = static_cast<double>(i64NextNs - i64TNs) / static_cast<double>(tNs - i64TNs);
				const Eigen::Vector3d wOut = wLast + s * (w - wLast);
				const Eigen::Vector3d fOut = fLast + s * (f - fLast);
				sensor_msgs::msg::Imu out;
				out.header.stamp = rclcpp::Time(i64NextNs);
				out.header.frame_id = sFrame;
				out.orientation.w = 1.0;
				out.orientation_covariance[0] = -1.0;
				out.angular_velocity.x = wOut.x();
				out.angular_velocity.y = wOut.y();
				out.angular_velocity.z = wOut.z() + f64BiasZ;
				out.linear_acceleration.x = fOut.x();
				out.linear_acceleration.y = fOut.y();
				out.linear_acceleration.z = fOut.z();
				pub->publish(out);
				i64NextNs += i64PeriodNs;
			}
		}else{
			bHaveOut = true;
		}
		wLast = w;
		fLast = f;

		f64T = t;
		i64TNs = tNs;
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
