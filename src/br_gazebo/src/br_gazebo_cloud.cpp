// BR Gazebo cloud, corrects the angles of gpu_ray, /cloud_gpu -> /cloud_raw
// gpu_ray of Gazebo 11 is one step off: every point has the angles of the
// row below (2.70 deg) and of the column before (0.60 deg). ray is right
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <memory>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class br_rbc_gazebo_cloud : public rclcpp::Node{

	public:

	br_rbc_gazebo_cloud() : Node("br_gazebo_cloud"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR Gazebo cloud..."
		);

		// Angle between two rows and two columns in rad, same scan as in urdf/br.urdf.xacro
		declare_parameter("beam_step", 0.0471367);
		get_parameter("beam_step", f64Step);
		declare_parameter("column_step", 0.0104895);
		get_parameter("column_step", f64Column);

		pubCloud = create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_raw", rclcpp::QoS(5));
		subCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
			"/cloud_gpu", rclcpp::SensorDataQoS(),
			std::bind(&br_rbc_gazebo_cloud::cloud_callback, this, std::placeholders::_1)
		);
	}

	private:

	void cloud_callback(sensor_msgs::msg::PointCloud2::UniquePtr msgCloud){
		const double c = std::cos(f64Column), s = std::sin(f64Column);
		sensor_msgs::PointCloud2Iterator<float> it(*msgCloud, "x");
		for(; it != it.end(); ++it){
			const double flat = std::hypot(it[0], it[1]);
			if(!std::isfinite(flat) || flat < 1e-6) continue;
			const double range = std::hypot(flat, it[2]);
			const double angle = std::atan2(it[2], flat) + f64Step;
			const double k = range * std::cos(angle) / flat;
			const double x = k * it[0], y = k * it[1];
			it[0] = static_cast<float>(c * x - s * y);
			it[1] = static_cast<float>(s * x + c * y);
			it[2] = static_cast<float>(range * std::sin(angle));
		}
		pubCloud->publish(std::move(msgCloud));
	}

	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCloud;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subCloud;
	double f64Step = 0.0471367, f64Column = 0.0104895;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto brGazeboCloud {std::make_shared<br_rbc_gazebo_cloud>()};
	rclcpp::spin(brGazeboCloud);
	rclcpp::shutdown();
	return 0;
}
