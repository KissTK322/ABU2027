// BR gz cloud filter, drops inf, nan, self hit and most floor points of the gz 3D lidar
// Cartographer 3D does not check them, one nan point breaks the scan matcher
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstring>
#include <memory>
#include <string>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class br_rbc_gz_cloud_filter : public rclcpp::Node{

	public:

	br_rbc_gz_cloud_filter() : Node("br_gz_cloud_filter"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz cloud filter..."
		);

		declare_parameter("min_range", 0.3);
		get_parameter("min_range", f64Min);

		declare_parameter("max_range", 29.5);
		get_parameter("max_range", f64Max);

		// Points below this z (sensor frame) are dropped, the floor, off by default
		declare_parameter("min_z", -1000.0);
		get_parameter("min_z", f64MinZ);

		// Floor points (z below floor_z in the sensor
		// frame) are thinned, keep one in floor_keep
		// The flat floor matches at any xy, many floor
		// points pin the scan matcher to the start
		declare_parameter("floor_z", -0.40);
		get_parameter("floor_z", f64FloorZ);

		declare_parameter("floor_keep", 1);
		get_parameter("floor_keep", iFloorKeep);

		pub = create_publisher<sensor_msgs::msg::PointCloud2>("/cloud", rclcpp::SensorDataQoS());
		sub = create_subscription<sensor_msgs::msg::PointCloud2>(
			"/cloud_raw", rclcpp::SensorDataQoS(),
			std::bind(&br_rbc_gz_cloud_filter::filter_cb, this, std::placeholders::_1)
		);

		RCLCPP_INFO(this->get_logger(), "BR gz cloud filter started! /cloud_raw -> /cloud");
	}

	private:

	double f64Min = 0.3;
	double f64Max = 29.5;
	double f64MinZ = -1000.0;
	double f64FloorZ = -0.40;
	int iFloorKeep = 1;
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;

	// Byte offset of a float32 field, -1 when missing
	static int filter_offset(const sensor_msgs::msg::PointCloud2& m, const std::string& name){
		for(const auto& f : m.fields)
			if(f.name == name && f.datatype == sensor_msgs::msg::PointField::FLOAT32)
				return static_cast<int>(f.offset);
		return -1;
	}

	void filter_cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
		const int ox = filter_offset(*msg, "x");
		const int oy = filter_offset(*msg, "y");
		const int oz = filter_offset(*msg, "z");
		if(ox < 0 || oy < 0 || oz < 0 || msg->point_step == 0 || msg->is_bigendian)
			return;

		sensor_msgs::msg::PointCloud2 out;
		out.header = msg->header;
		out.fields = msg->fields;
		out.is_bigendian = false;
		out.point_step = msg->point_step;
		out.is_dense = true;
		out.data.reserve(msg->data.size());

		const size_t n = msg->data.size() / msg->point_step;
		int iFloor = 0;
		for(size_t i = 0; i < n; i++){
			const uint8_t* p = &msg->data[i * msg->point_step];
			float x, y, z;
			std::memcpy(&x, p + ox, sizeof(float));
			std::memcpy(&y, p + oy, sizeof(float));
			std::memcpy(&z, p + oz, sizeof(float));
			if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
				continue;
			const double r = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z);
			if(z < f64MinZ || r < f64Min || r > f64Max)
				continue;
			if(z < f64FloorZ && (iFloor++ % iFloorKeep) != 0)
				continue;
			out.data.insert(out.data.end(), p, p + msg->point_step);
		}
		out.height = 1;
		out.width = static_cast<uint32_t>(out.data.size() / msg->point_step);
		out.row_step = static_cast<uint32_t>(out.data.size());
		pub->publish(out);
	}
};

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<br_rbc_gz_cloud_filter>());
	rclcpp::shutdown();
	return 0;
}
