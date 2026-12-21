// BR lidar deskew node, moves every point of a scan to the scan end time
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstring>

// ROS2 RCLCPP
#include <sensor_msgs/msg/point_field.hpp>

#include "br_deskew/br_deskew_node.hpp"

br_rbc_deskew::br_rbc_deskew(const rclcpp::NodeOptions &opt) : Node("br_deskew", opt){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting BR lidar deskew..."
	);

	std::string sCloudTopic;
	std::string sOdomTopic;
	std::string sOutTopic;

	declare_parameter("cloud_topic", "cloud");
	get_parameter("cloud_topic", sCloudTopic);

	declare_parameter("odom_topic", "odom");
	get_parameter("odom_topic", sOdomTopic);

	declare_parameter("out_topic", "cloud_deskew");
	get_parameter("out_topic", sOutTopic);

	declare_parameter("base_frame_id", "base_link");
	get_parameter("base_frame_id", sBaseFrameId);

	// false: the cloud is passed on as it is
	declare_parameter("enable", true);
	get_parameter("enable", bEnable);

	// false: points are not moved, only the frame and the stamp change
	declare_parameter("deskew", true);
	get_parameter("deskew", bDeskew);

	// true: stamp = scan end, false: keep the stamp of the driver
	declare_parameter("fix_stamp", true);
	get_parameter("fix_stamp", bFixStamp);

	// interpolate (odometry poses) or velocity (constant twist at the scan end)
	declare_parameter("mode", "interpolate");
	get_parameter("mode", sMode);
	tCfg.mode = (sMode == "velocity") ? 1 : 0;

	declare_parameter("scan_period", 0.2);
	get_parameter("scan_period", tCfg.period);

	declare_parameter("packets_per_scan", 600);
	get_parameter("packets_per_scan", tCfg.packets);

	// Scan end = header stamp - latency (driver stamps after the last packet)
	declare_parameter("latency", 0.0);
	get_parameter("latency", f64Latency);

	// Azimuth of the first packet (rad, atan2(y, -x), lidar frame), 1000 = learn it from
	// scans that cover a full turn, only needed when the points are in a small sector
	declare_parameter("start_azimuth", 1000.0);
	get_parameter("start_azimuth", tCfg.start_azimuth);

	declare_parameter("odom_window", 1.0);
	get_parameter("odom_window", f64OdomWindow);

	declare_parameter("max_odom_extrapolation", 0.3);
	get_parameter("max_odom_extrapolation", tCfg.max_extra);

	tfBuffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
	tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);

	// Pub
	pubCloud = create_publisher<sensor_msgs::msg::PointCloud2>(sOutTopic, rclcpp::SensorDataQoS());

	// Sub
	subOdom = create_subscription<nav_msgs::msg::Odometry>(
		sOdomTopic,
		rclcpp::QoS(rclcpp::KeepLast(200)).best_effort(),
		std::bind(&br_rbc_deskew::deskew_odomCallback, this, std::placeholders::_1)
	);
	subCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
		sCloudTopic,
		rclcpp::SensorDataQoS(),
		std::bind(&br_rbc_deskew::deskew_cloudCallback, this, std::placeholders::_1)
	);

	RCLCPP_INFO(
		this->get_logger(),
		"BR lidar deskew started! %s + %s -> %s (enable %d, mode %s, latency %.3f)",
		sCloudTopic.c_str(),
		sOdomTopic.c_str(),
		sOutTopic.c_str(),
		static_cast<int>(bEnable),
		sMode.c_str(),
		f64Latency
	);
}

void br_rbc_deskew::deskew_odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg){
	br::tOdomSample s;
	const auto &q = msg->pose.pose.orientation;
	s.t = rclcpp::Time(msg->header.stamp).seconds();
	s.pose.x = msg->pose.pose.position.x;
	s.pose.y = msg->pose.pose.position.y;
	s.pose.th = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	s.vx = msg->twist.twist.linear.x;
	s.vy = msg->twist.twist.linear.y;
	s.w = msg->twist.twist.angular.z;
	odomBuf.add(s, f64OdomWindow);
}

// Lidar frame -> base frame, the mount does not move, so it is read once
bool br_rbc_deskew::deskew_getMount(const std::string &frame, br::tMount &mnt){
	auto it = mountCache.find(frame);
	if(it != mountCache.end()){
		mnt = it->second;
		return true;
	}
	geometry_msgs::msg::TransformStamped tf;
	try{
		tf = tfBuffer->lookupTransform(sBaseFrameId, frame, tf2::TimePointZero);
	}catch(const tf2::TransformException &ex){
		RCLCPP_WARN_THROTTLE(
			this->get_logger(),
			*this->get_clock(),
			2000,
			"Could not transform %s to %s: %s",
			frame.c_str(),
			sBaseFrameId.c_str(),
			ex.what()
		);
		return false;
	}
	const auto &q = tf.transform.rotation;
	const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
	const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
	const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
	mnt.r[0] = 1.0 - 2.0 * (yy + zz);
	mnt.r[1] = 2.0 * (xy - wz);
	mnt.r[2] = 2.0 * (xz + wy);
	mnt.r[3] = 2.0 * (xy + wz);
	mnt.r[4] = 1.0 - 2.0 * (xx + zz);
	mnt.r[5] = 2.0 * (yz - wx);
	mnt.r[6] = 2.0 * (xz - wy);
	mnt.r[7] = 2.0 * (yz + wx);
	mnt.r[8] = 1.0 - 2.0 * (xx + yy);
	mnt.t[0] = tf.transform.translation.x;
	mnt.t[1] = tf.transform.translation.y;
	mnt.t[2] = tf.transform.translation.z;
	mountCache[frame] = mnt;
	return true;
}

void br_rbc_deskew::deskew_cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
	if(!bEnable){
		pubCloud->publish(*msg);
		return;
	}

	// Where x, y, z and ring are
	br::tCloudLayout lay;
	lay.step = msg->point_step;
	int ox = -1, oy = -1, oz = -1;
	for(const auto &f : msg->fields){
		if(f.datatype == sensor_msgs::msg::PointField::FLOAT32){
			if(f.name == "x") ox = f.offset;
			if(f.name == "y") oy = f.offset;
			if(f.name == "z") oz = f.offset;
		}
		if(f.name == "ring" && f.datatype == sensor_msgs::msg::PointField::UINT16){
			lay.oring = f.offset;
			lay.ring_size = 2;
		}
		if(f.name == "ring" && f.datatype == sensor_msgs::msg::PointField::UINT32){
			lay.oring = f.offset;
			lay.ring_size = 4;
		}
	}
	if(ox < 0 || oy < 0 || oz < 0 || msg->point_step == 0 || msg->is_bigendian){
		RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Cloud has no float x y z");
		return;
	}
	lay.ox = ox;
	lay.oy = oy;
	lay.oz = oz;

	br::tMount mnt;
	if(!deskew_getMount(msg->header.frame_id, mnt))
		return;

	const size_t n = msg->data.size() / msg->point_step;
	const rclcpp::Time tEnd = rclcpp::Time(msg->header.stamp) - rclcpp::Duration::from_seconds(f64Latency);

	msgCloud.header = msg->header;
	msgCloud.header.frame_id = sBaseFrameId;
	if(bFixStamp)
		msgCloud.header.stamp = tEnd;
	msgCloud.height = 1;
	msgCloud.width = static_cast<uint32_t>(n);
	msgCloud.fields = msg->fields;
	msgCloud.is_bigendian = false;
	msgCloud.point_step = msg->point_step;
	msgCloud.row_step = static_cast<uint32_t>(n * msg->point_step);
	msgCloud.is_dense = msg->is_dense;
	msgCloud.data.resize(n * msg->point_step);

	// Empty buffer = only the mount transform
	static const br::OdomBuffer noOdom(1);
	const int st = deskewer.run(
		msg->data.data(), msgCloud.data.data(), n, lay,
		tEnd.seconds(), bDeskew ? odomBuf : noOdom, tCfg, mnt
	);
	u32Scans++;
	if(bDeskew && st != br::DESKEW_OK){
		u32NoOdom++;
		RCLCPP_WARN_THROTTLE(
			this->get_logger(),
			*this->get_clock(),
			2000,
			"Scan not deskewed (%s), %u of %u scans",
			(st == br::DESKEW_NO_ODOM) ? "no odometry" : "few points",
			u32NoOdom,
			u32Scans
		);
	}
	pubCloud->publish(msgCloud);
}

