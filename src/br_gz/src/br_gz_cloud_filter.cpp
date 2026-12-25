// BR gz cloud filter, drops inf, nan, self hit and most floor points of the gz 3D lidar
// Cartographer 3D does not check them, one nan point breaks the scan matcher
// Option driver_like: stamp, point order and motion skew like the real WLR-722Z driver
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// BR odometry buffer
#include "br_deskew/odom_buffer.hpp"

#define SCAN_PACKETS	600		// packets (azimuth columns) per scan like the real driver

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

		// Points above this height over base_link are dropped, off by default. A flat
		// ceiling matches at any xy like the floor and breaks the map (Diamond Hall)
		declare_parameter("max_z", 1000.0);
		get_parameter("max_z", f64MaxZ);

		// Floor points (z below floor_z in the sensor
		// frame) are thinned, keep one in floor_keep
		// The flat floor matches at any xy, many floor
		// points pin the scan matcher to the start
		declare_parameter("floor_z", -0.40);
		get_parameter("floor_z", f64FloorZ);

		declare_parameter("floor_keep", 1);
		get_parameter("floor_keep", iFloorKeep);

		// Pitch of the lidar on base_link (rad, nose down positive), the floor
		// and min_z tests use the height in the base_link frame, not the tilted lidar frame
		declare_parameter("tilt", 0.0);
		get_parameter("tilt", f64Tilt);
		f64Sin = std::sin(f64Tilt);
		f64Cos = std::cos(f64Tilt);

		// csv of the hits per scan: t, finite points, points
		// beyond min_range, points kept (empty = off)
		declare_parameter("stat_csv", "");
		get_parameter("stat_csv", sCsv);
		if(!sCsv.empty()){
			fCsv = std::fopen(sCsv.c_str(), "w");
			if(fCsv)
				std::fprintf(fCsv, "t,hits,hits_in_range,kept\n");
		}

		// Like the real driver: the points go out in packet order (600 columns,
		// 16 rings, turning clockwise), the stamp is the scan end + driver_delay
		declare_parameter("driver_like", false);
		get_parameter("driver_like", bDriver);

		declare_parameter("driver_delay", 0.01);
		get_parameter("driver_delay", f64Delay);

		// Needs driver_like: the point of packet k is seen at its own time
		// (gz casts all rays at one instant), moved with the gz truth odometry
		declare_parameter("skew", false);
		get_parameter("skew", bSkew);

		declare_parameter("scan_period", 0.2);
		get_parameter("scan_period", f64Period);

		declare_parameter("odom_topic", "/odom");
		get_parameter("odom_topic", sOdomTopic);

		pub = create_publisher<sensor_msgs::msg::PointCloud2>("/cloud", rclcpp::SensorDataQoS());
		sub = create_subscription<sensor_msgs::msg::PointCloud2>(
			"/cloud_raw", rclcpp::SensorDataQoS(),
			std::bind(&br_rbc_gz_cloud_filter::filter_cb, this, std::placeholders::_1)
		);
		if(bDriver){
			subOdom = create_subscription<nav_msgs::msg::Odometry>(
				sOdomTopic, rclcpp::QoS(rclcpp::KeepLast(200)).best_effort(),
				std::bind(&br_rbc_gz_cloud_filter::odom_cb, this, std::placeholders::_1)
			);
		}

		RCLCPP_INFO(
			this->get_logger(),
			"BR gz cloud filter started! /cloud_raw -> /cloud (driver_like %d, skew %d, delay %.3f)",
			static_cast<int>(bDriver), static_cast<int>(bSkew), f64Delay
		);
	}

	~br_rbc_gz_cloud_filter(){
		if(fCsv)
			std::fclose(fCsv);
	}

	private:

	std::string sCsv;
	std::string sOdomTopic;
	FILE* fCsv = nullptr;
	double f64Min = 0.3;
	double f64Max = 29.5;
	double f64MinZ = -1000.0;
	double f64MaxZ = 1000.0;
	double f64Tilt = 0.0;
	double f64Sin = 0.0;
	double f64Cos = 1.0;
	double f64FloorZ = -0.40;
	int iFloorKeep = 1;
	bool bDriver = false;
	bool bSkew = false;
	double f64Delay = 0.01;
	double f64Period = 0.2;
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;

	// Driver-like mode buffers
	br::OdomBuffer odomBuf;
	sensor_msgs::msg::PointCloud2::ConstSharedPtr rawWait;
	sensor_msgs::msg::PointCloud2 outWait;
	bool bOutWait = false;
	double f64OutTime = 0.0;

	// Byte offset of a float32 field, -1 when missing
	static int filter_offset(const sensor_msgs::msg::PointCloud2& m, const std::string& name){
		for(const auto& f : m.fields)
			if(f.name == name && f.datatype == sensor_msgs::msg::PointField::FLOAT32)
				return static_cast<int>(f.offset);
		return -1;
	}

	void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr m){
		br::tOdomSample s;
		const auto &q = m->pose.pose.orientation;
		s.t = rclcpp::Time(m->header.stamp).seconds();
		s.pose.x = m->pose.pose.position.x;
		s.pose.y = m->pose.pose.position.y;
		s.pose.th = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
		s.vx = m->twist.twist.linear.x;
		s.vy = m->twist.twist.linear.y;
		s.w = m->twist.twist.angular.z;
		odomBuf.add(s, 2.0);
		// The odometry is the clock of the driver-like mode
		if(rawWait && (!bSkew || s.t >= rclcpp::Time(rawWait->header.stamp).seconds())){
			auto raw = rawWait;
			rawWait.reset();
			filter_run(raw);
		}
		if(bOutWait && s.t >= f64OutTime){
			pub->publish(outWait);
			bOutWait = false;
		}
	}

	void filter_cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
		if(!bDriver){
			filter_run(msg);
			return;
		}
		// A scan that waits for its odometry is let go with what there is
		if(rawWait){
			auto old = rawWait;
			rawWait.reset();
			filter_run(old);
		}
		if(bOutWait){
			pub->publish(outWait);
			bOutWait = false;
		}
		if(bSkew && (odomBuf.empty() || odomBuf.newestTime() < rclcpp::Time(msg->header.stamp).seconds()))
			rawWait = msg;
		else
			filter_run(msg);
	}

	// Point tests: finite, range, height, floor thinning
	bool filter_keep(float x, float y, float z, int &iHits, int &iRange, int &iFloor){
		if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
			return false;
		iHits++;
		const double r = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z);
		// Height in the base_link frame (rotation about y by the tilt)
		const double zb = -x * f64Sin + z * f64Cos;
		if(zb < f64MinZ || zb > f64MaxZ || r < f64Min || r > f64Max)
			return false;
		iRange++;
		if(zb < f64FloorZ && (iFloor++ % iFloorKeep) != 0)
			return false;
		return true;
	}

	void filter_run(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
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
		int iHits = 0;
		int iRange = 0;
		// Driver-like needs the rows and columns of the gz cloud
		const bool bOrg = bDriver && msg->height > 1 && msg->width > 1;
		if(bDriver && !bOrg)
			RCLCPP_WARN_ONCE(this->get_logger(), "gz cloud is not organized, driver_like is off");
		if(bOrg){
			driver_emit(*msg, out, ox, oy, oz, iHits, iRange, iFloor);
		}else{
			for(size_t i = 0; i < n; i++){
				const uint8_t* p = &msg->data[i * msg->point_step];
				float x, y, z;
				std::memcpy(&x, p + ox, sizeof(float));
				std::memcpy(&y, p + oy, sizeof(float));
				std::memcpy(&z, p + oz, sizeof(float));
				if(filter_keep(x, y, z, iHits, iRange, iFloor))
					out.data.insert(out.data.end(), p, p + msg->point_step);
			}
		}
		out.height = 1;
		out.width = static_cast<uint32_t>(out.data.size() / msg->point_step);
		out.row_step = static_cast<uint32_t>(out.data.size());
		if(!bOrg){
			pub->publish(out);
		}else{
			// Stamp after the last packet, like the driver
			const rclcpp::Time t = rclcpp::Time(msg->header.stamp) + rclcpp::Duration::from_seconds(f64Delay);
			out.header.stamp = t;
			f64OutTime = t.seconds();
			outWait = out;
			bOutWait = true;
			if(f64Delay <= 0.0 || (!odomBuf.empty() && odomBuf.newestTime() >= f64OutTime)){
				pub->publish(outWait);
				bOutWait = false;
			}
		}
		if(fCsv){
			std::fprintf(fCsv, "%.3f,%d,%d,%u\n", rclcpp::Time(msg->header.stamp).seconds(), iHits, iRange, out.width);
			std::fflush(fCsv);
		}
	}

	// The points in packet order like the real driver: 600 packets, turning clockwise from
	// +pi, 16 rings per packet. gz casts all rays at the scan end te, the real lidar sees
	// packet k from the pose at te - (599 - k) period / 600, at the azimuth of the packet.
	// So packet k takes the gz point at the azimuth the world has from the pose of te
	// (the body turned by rel.th) and moves it to the pose of the packet (skew true).
	void driver_emit(
		const sensor_msgs::msg::PointCloud2& msg, sensor_msgs::msg::PointCloud2& out,
		int ox, int oy, int oz, int &iHits, int &iRange, int &iFloor
	){
		const size_t step = msg.point_step;
		const int width = static_cast<int>(msg.width);
		const int height = static_cast<int>(msg.height);
		const double te = rclcpp::Time(msg.header.stamp).seconds();
		br::tPose2 pe;
		const bool bMove = bSkew && odomBuf.poseAt(te, pe, 0.3);
		for(int k = 0; k < SCAN_PACKETS; k++){
			br::tPose2 rel;
			if(bMove){
				const double t = te - f64Period * (SCAN_PACKETS - 1 - k) / SCAN_PACKETS;
				br::tPose2 pt;
				if(!odomBuf.poseAt(t, pt, 0.3))
					pt = pe;
				rel = br::poseRel(pt, pe);
			}
			const double c = std::cos(rel.th);
			const double s = std::sin(rel.th);
			// Azimuth of the packet and of the gz column that has the point
			const double alpha = M_PI - (k + 0.5) * 2.0 * M_PI / SCAN_PACKETS;
			const double theta = br::wrapAngle(alpha - rel.th);
			int h = static_cast<int>(std::lround((theta + M_PI) / (2.0 * M_PI) * (width - 1)));
			h = (h < 0) ? 0 : (h > width - 1 ? width - 1 : h);
			for(int v = 0; v < height; v++){
				const uint8_t* p = &msg.data[(static_cast<size_t>(v) * width + h) * step];
				float x, y, z;
				std::memcpy(&x, p + ox, sizeof(float));
				std::memcpy(&y, p + oy, sizeof(float));
				std::memcpy(&z, p + oz, sizeof(float));
				if(!filter_keep(x, y, z, iHits, iRange, iFloor))
					continue;
				const size_t at = out.data.size();
				out.data.insert(out.data.end(), p, p + step);
				if(!bMove)
					continue;
				// Lidar frame -> base frame (tilt about y) -> pose of the packet -> lidar frame
				const double xb = x * f64Cos + z * f64Sin;
				const double zb = -x * f64Sin + z * f64Cos;
				const double xn = c * xb - s * y + rel.x;
				const double yn = s * xb + c * y + rel.y;
				const float xf = static_cast<float>(xn * f64Cos - zb * f64Sin);
				const float yf = static_cast<float>(yn);
				const float zf = static_cast<float>(xn * f64Sin + zb * f64Cos);
				std::memcpy(&out.data[at + ox], &xf, sizeof(float));
				std::memcpy(&out.data[at + oy], &yf, sizeof(float));
				std::memcpy(&out.data[at + oz], &zf, sizeof(float));
			}
		}
	}
};

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<br_rbc_gz_cloud_filter>());
	rclcpp::shutdown();
	return 0;
}
