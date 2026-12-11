// BR Transfer Area perception, crop box -> grid -> components -> classify
// Robot Club KMITL (RB27) BR team
// No PCL, one pass over the points, buffers are preallocated in the constructor
#ifndef BR_AUTONOMY_TRANSFER_PERCEPTION_HPP
#define BR_AUTONOMY_TRANSFER_PERCEPTION_HPP

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "br_interfaces/msg/transfer_area_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace br_autonomy{

struct TransferParams{
	// Transfer Area box in the field frame, for Blue, Red is mirrored (docs/design.md D3.1)
	double box_min_x = 3.0, box_max_x = 4.0, box_min_y = -1.8, box_max_y = -0.8;
	double tier_z = 0.6;
	double z_lo_off = 0.02, z_hi_off = 0.75; // crop z range relative to tier z
	bool red = false;
	double cell = 0.05;
	int min_points_per_cell = 1;
	int min_cells = 3; // components smaller than this are noise
	// classification thresholds (metres)
	double earth_min_extent = 0.31, earth_max_extent = 0.45;
	double earth_min_height = 0.27, earth_max_height = 0.45;
	double sky_min_extent = 0.12, sky_max_extent = 0.29;
	double sky_min_height = 0.12, sky_max_height = 0.27;
	double mustika_lift = 0.05;        // component bottom above floor by this -> held ball
	double mustika_flat_ratio = 0.6;   // top-flatness below this -> sphere
	double flat_tol = 0.015;
};

struct TransferResult{
	int n_earth = 0, n_sky = 0, n_mustika = 0, n_unknown = 0;
	int n_in_box = 0;
};

struct Rigid3 { // p_map = R * p_cloud + t
	float r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	float t[3] = {0, 0, 0};
};

class TransferCore{
	public:
	explicit TransferCore(const TransferParams & p);
	// data is the raw PointCloud2 buffer, float32 x/y/z at the given byte offsets
	TransferResult process(
		const uint8_t * data, size_t n_points, uint32_t point_step,
		uint32_t off_x, uint32_t off_y, uint32_t off_z, const Rigid3 & T);
	const TransferParams & params() const {return p_;}

	private:
	TransferParams p_;
	double x0_, y0_, z_lo_, z_hi_;
	int nx_, ny_;
	std::vector<float> zmax_, zmin_;
	std::vector<uint16_t> cnt_;
	std::vector<int16_t> label_;
	std::vector<int> stack_;
};

class TransferPerception : public rclcpp::Node{
	public:
	explicit TransferPerception(const rclcpp::NodeOptions & options);

	private:
	void br_cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
	std::unique_ptr<TransferCore> core;
	std::shared_ptr<tf2_ros::Buffer> tfBuffer;
	std::shared_ptr<tf2_ros::TransformListener> tfListener;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subCloud;
	rclcpp::Publisher<br_interfaces::msg::TransferAreaState>::SharedPtr pubTransfer;
	std::string sTargetFrame;
	double f64MinPeriod;
	rclcpp::Time lastPub{0, 0, RCL_ROS_TIME};
};
} // namespace br_autonomy

#endif
