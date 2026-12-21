// BR gz dead wheel odometry: two unpowered tracking wheels and the gyro heading
// odom (gz truth body motion) -> wheel counts (scale error, quantisation, noise,
// counts lost on the ramp edges and tier changes)
// imu gyro z with bias drift -> heading
// Output: odom_deadwheel. The truth is only the input of the simulated wheels,
// the output uses the counts and the gyro only
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "br_gz_dead_wheel_model.hpp"

class br_rbc_gz_dead_wheel_odom : public rclcpp::Node{

	public:

	br_rbc_gz_dead_wheel_odom() : Node("br_gz_dead_wheel_odom"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz dead wheel odometry..."
		);

		br_gz_dead_wheel::Config c;
		c.xa = param("xa", c.xa);
		c.ya = param("ya", c.ya);
		c.xb = param("xb", c.xb);
		c.yb = param("yb", c.yb);
		c.wheel_diameter = param("wheel_diameter", c.wheel_diameter);
		declare_parameter("counts_per_rev", c.counts_per_rev);
		c.counts_per_rev = static_cast<int>(get_parameter("counts_per_rev").as_int());
		c.scale_a = param("scale_a", c.scale_a);
		c.scale_b = param("scale_b", c.scale_b);
		c.noise_step = param("noise_step", c.noise_step);
		c.drop_tilt_rate = param("drop_tilt_rate", c.drop_tilt_rate);
		c.drop_fraction = param("drop_fraction", c.drop_fraction);
		double bias = param("gyro_bias", 0.0);
		double walk = param("gyro_bias_walk", 0.0);
		double noise = param("gyro_noise", 0.0);
		f64CovV = param("cov_v", 0.02);
		f64CovW = param("cov_w", 0.01);
		declare_parameter("start_from_truth", true);
		bStartTruth = get_parameter("start_from_truth").as_bool();
		declare_parameter("seed", 1);
		unsigned seed = static_cast<unsigned>(get_parameter("seed").as_int());
		declare_parameter("frame_id", "odom");
		declare_parameter("child_frame_id", "base_link");
		sFrame = get_parameter("frame_id").as_string();
		sChild = get_parameter("child_frame_id").as_string();

		wheels = std::make_unique<br_gz_dead_wheel::Wheels>(c, seed);
		gyro = std::make_unique<br_gz_dead_wheel::Gyro>(bias, walk, noise, seed + 1);
		odom = std::make_unique<br_gz_dead_wheel::Odometry>(c);

		pubOdom = create_publisher<nav_msgs::msg::Odometry>("odom_deadwheel", 10);
		subImu = create_subscription<sensor_msgs::msg::Imu>(
			"imu", rclcpp::SensorDataQoS(),
			std::bind(&br_rbc_gz_dead_wheel_odom::imuCb, this, std::placeholders::_1)
		);
		subTruth = create_subscription<nav_msgs::msg::Odometry>(
			"odom", 10,
			std::bind(&br_rbc_gz_dead_wheel_odom::truthCb, this, std::placeholders::_1)
		);
	}

	private:

	double param(const char *n, double d){
		declare_parameter(n, d);
		return get_parameter(n).as_double();
	}

	// Gyro z with bias drift, summed to a heading change until the next wheel step
	void imuCb(const sensor_msgs::msg::Imu::SharedPtr m){
		rclcpp::Time t(m->header.stamp);
		if(bImu){
			double dt = (t - tImu).seconds();
			if(dt > 0.0 && dt < 0.5){
				f64DYaw += gyro->read(m->angular_velocity.z, dt) * dt;
			}
		}
		tImu = t;
		bImu = true;
		// Tilt rate for the lost counts: roll and pitch rate of the body
		f64Tilt = std::hypot(m->angular_velocity.x, m->angular_velocity.y);
	}

	void truthCb(const nav_msgs::msg::Odometry::SharedPtr m){
		const auto &q = m->pose.pose.orientation;
		double tx = m->pose.pose.position.x;
		double ty = m->pose.pose.position.y;
		double tyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
		rclcpp::Time t(m->header.stamp);
		if(!bTruth){
			// The first truth pose is the known start pose
			if(bStartTruth) odom->reset(tx, ty, tyaw);
			bTruth = true;
			f64DYaw = 0.0;
		}
		else if(bImu){
			double dt = (t - tTruth).seconds();
			if(dt > 0.0 && dt < 0.5){
				// Body step of the truth in the middle body frame of the step
				double dyaw = std::atan2(std::sin(tyaw - lyaw), std::cos(tyaw - lyaw));
				double h = lyaw + 0.5 * dyaw;
				double dx = tx - lx, dy = ty - ly;
				double bx = std::cos(h) * dx + std::sin(h) * dy;
				double by = -std::sin(h) * dx + std::cos(h) * dy;
				br_gz_dead_wheel::Counts c = wheels->step(bx, by, dyaw, f64Tilt);
				if(c.dropped) i32Dropped++;
				double sx, sy;
				double yawBefore = odom->yaw();
				odom->update(c.a, c.b, f64DYaw, sx, sy);
				double dYaw = odom->yaw() - yawBefore;
				f64DYaw = 0.0;
				publish(t, sx / dt, sy / dt, dYaw / dt);
			}
			else{
				f64DYaw = 0.0;
			}
		}
		lx = tx; ly = ty; lyaw = tyaw;
		tTruth = t;
	}

	void publish(const rclcpp::Time &t, double vx, double vy, double wz){
		nav_msgs::msg::Odometry o;
		o.header.stamp = t;
		o.header.frame_id = sFrame;
		o.child_frame_id = sChild;
		o.pose.pose.position.x = odom->x();
		o.pose.pose.position.y = odom->y();
		o.pose.pose.orientation.z = std::sin(odom->yaw() / 2.0);
		o.pose.pose.orientation.w = std::cos(odom->yaw() / 2.0);
		o.twist.twist.linear.x = vx;
		o.twist.twist.linear.y = vy;
		o.twist.twist.angular.z = wz;
		o.pose.covariance[0] = o.pose.covariance[7] = 0.02;
		o.pose.covariance[14] = o.pose.covariance[21] = o.pose.covariance[28] = 1e6;
		o.pose.covariance[35] = 0.05;
		o.twist.covariance[0] = o.twist.covariance[7] = f64CovV * f64CovV;
		o.twist.covariance[14] = o.twist.covariance[21] = o.twist.covariance[28] = 1e6;
		o.twist.covariance[35] = f64CovW * f64CovW;
		pubOdom->publish(o);
		if(++i32Steps % 500 == 0){
			RCLCPP_INFO(get_logger(), "dead wheel: %d steps, %d with lost counts (tilt rate)", i32Steps, i32Dropped);
		}
	}

	std::unique_ptr<br_gz_dead_wheel::Wheels> wheels;
	std::unique_ptr<br_gz_dead_wheel::Gyro> gyro;
	std::unique_ptr<br_gz_dead_wheel::Odometry> odom;
	bool bStartTruth = true, bTruth = false, bImu = false;
	double f64CovV = 0.02, f64CovW = 0.01;
	double f64DYaw = 0.0, f64Tilt = 0.0;
	double lx = 0.0, ly = 0.0, lyaw = 0.0;
	int i32Steps = 0, i32Dropped = 0;
	std::string sFrame, sChild;
	rclcpp::Time tImu{0, 0, RCL_ROS_TIME}, tTruth{0, 0, RCL_ROS_TIME};
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom;
	rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subTruth;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<br_rbc_gz_dead_wheel_odom>());
	rclcpp::shutdown();
	return 0;
}
