// BR Transfer Area perception node and classifier
// Robot Club KMITL (RB27) BR team

#include "transfer_perception.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "rclcpp_components/register_node_macro.hpp"

namespace br_autonomy{

TransferCore::TransferCore(const TransferParams & p)
	: p_(p){
	double mn = p.box_min_x, mx = p.box_max_x;
	if(p.red){
		mn = -p.box_max_x;
		mx = -p.box_min_x;
	}
	x0_ = mn;
	y0_ = p.box_min_y;
	nx_ = std::max(1, static_cast<int>(std::ceil((mx - mn) / p.cell - 1e-9)));
	ny_ = std::max(1, static_cast<int>(std::ceil((p.box_max_y - p.box_min_y) / p.cell - 1e-9)));
	z_lo_ = p.tier_z + p.z_lo_off;
	z_hi_ = p.tier_z + p.z_hi_off;
	const size_t n = static_cast<size_t>(nx_) * ny_;
	zmax_.assign(n, 0.f);
	zmin_.assign(n, 0.f);
	cnt_.assign(n, 0);
	label_.assign(n, 0);
	stack_.reserve(n);
}

TransferResult TransferCore::process(
	const uint8_t * data, size_t n_points, uint32_t step,
	uint32_t ox, uint32_t oy, uint32_t oz, const Rigid3 & T){
	TransferResult res;
	std::fill(cnt_.begin(), cnt_.end(), 0);
	std::fill(label_.begin(), label_.end(), 0);
	const float inv = static_cast<float>(1.0 / p_.cell);
	const float fx0 = static_cast<float>(x0_), fy0 = static_cast<float>(y0_);
	const float zlo = static_cast<float>(z_lo_), zhi = static_cast<float>(z_hi_);

	// single pass: transform, crop, bin
	for(size_t i = 0; i < n_points; ++i){
		const uint8_t * b = data + i * step;
		float p[3];
		std::memcpy(&p[0], b + ox, 4);
		std::memcpy(&p[1], b + oy, 4);
		std::memcpy(&p[2], b + oz, 4);
		const float z = T.r[6] * p[0] + T.r[7] * p[1] + T.r[8] * p[2] + T.t[2];
		// also rejects NaN
		if(!(z >= zlo && z <= zhi)){
			continue;
		}
		const float x = T.r[0] * p[0] + T.r[1] * p[1] + T.r[2] * p[2] + T.t[0];
		const float y = T.r[3] * p[0] + T.r[4] * p[1] + T.r[5] * p[2] + T.t[1];
		const int cx = static_cast<int>(std::floor((x - fx0) * inv));
		const int cy = static_cast<int>(std::floor((y - fy0) * inv));
		if(cx < 0 || cy < 0 || cx >= nx_ || cy >= ny_){
			continue;
		}
		const size_t k = static_cast<size_t>(cy) * nx_ + cx;
		if(cnt_[k] == 0){
			zmax_[k] = zmin_[k] = z;
		}else{
			zmax_[k] = std::max(zmax_[k], z);
			zmin_[k] = std::min(zmin_[k], z);
		}
		if(cnt_[k] < 65535){
			++cnt_[k];
		}
		++res.n_in_box;
	}

	// connected components (8-neighbour) over occupied cells
	const uint16_t minc = static_cast<uint16_t>(std::max(1, p_.min_points_per_cell));
	int next_label = 0;
	for(int sy = 0; sy < ny_; ++sy){
		for(int sx = 0; sx < nx_; ++sx){
			const size_t s = static_cast<size_t>(sy) * nx_ + sx;
			if(cnt_[s] < minc || label_[s] != 0){
				continue;
			}
			++next_label;
			label_[s] = static_cast<int16_t>(next_label);
			stack_.clear();
			stack_.push_back(static_cast<int>(s));
			int ncell = 0, minx = sx, maxx = sx, miny = sy, maxy = sy;
			float top = zmax_[s], bottom = zmin_[s];
			// first sweep: extent/top/bottom
			size_t head = 0;
			while(head < stack_.size()){
				const int c = stack_[head++];
				const int cx = c % nx_, cy = c / nx_;
				++ncell;
				minx = std::min(minx, cx); maxx = std::max(maxx, cx);
				miny = std::min(miny, cy); maxy = std::max(maxy, cy);
				top = std::max(top, zmax_[c]);
				bottom = std::min(bottom, zmin_[c]);
				for(int dy = -1; dy <= 1; ++dy){
					for(int dx = -1; dx <= 1; ++dx){
						const int ax = cx + dx, ay = cy + dy;
						if(ax < 0 || ay < 0 || ax >= nx_ || ay >= ny_){
							continue;
						}
						const size_t a = static_cast<size_t>(ay) * nx_ + ax;
						if(cnt_[a] < minc || label_[a] != 0){
							continue;
						}
						label_[a] = static_cast<int16_t>(next_label);
						stack_.push_back(static_cast<int>(a));
					}
				}
			}
			if(ncell < p_.min_cells){
				continue;
			}
			// stack_ now holds all cells of the component
			int flat = 0;
			for(int c : stack_){
				if(zmax_[c] >= top - static_cast<float>(p_.flat_tol)){
					++flat;
				}
			}
			// bbox in cells overestimates by up to one cell; use (n - 0.5) cells as the estimate
			const double ext = (std::max(maxx - minx + 1, maxy - miny + 1) - 0.5) * p_.cell;
			const double height = top - p_.tier_z;
			const double lift = bottom - p_.tier_z; // bottom above floor
			const double flat_ratio = static_cast<double>(flat) / ncell;
			const bool sphere_size = ext >= p_.sky_min_extent && ext <= p_.sky_max_extent;
			const bool h_ok = height >= p_.sky_min_height && height <= p_.sky_max_height;
			// held ball is above the floor, a ball on the floor has a round top
			if(sphere_size && (lift > p_.mustika_lift || (h_ok && flat_ratio < p_.mustika_flat_ratio))){
				++res.n_mustika;
				continue;
			}
			if(ext >= p_.earth_min_extent && ext <= p_.earth_max_extent &&
			   height >= p_.earth_min_height && height <= p_.earth_max_height){
				++res.n_earth;
			}else if(sphere_size && height >= p_.sky_min_height && height <= p_.sky_max_height){
				++res.n_sky;
			}else{
				++res.n_unknown;
			}
		}
	}
	return res;
}

TransferPerception::TransferPerception(const rclcpp::NodeOptions & options)
	: rclcpp::Node("transfer_perception", options){
	RCLCPP_INFO(
		this->get_logger(),
		"Robot Club Engineering KMITL : Starting BR transfer perception..."
	);

	TransferParams p;
	const auto box = declare_parameter<std::vector<double> >(
		"box", std::vector<double>{3.0, -1.8, 4.0, -0.8}); // minx, miny, maxx, maxy (Blue)
	if(box.size() == 4){
		p.box_min_x = box[0]; p.box_min_y = box[1]; p.box_max_x = box[2]; p.box_max_y = box[3];
	}else{
		RCLCPP_WARN(get_logger(), "box must have 4 values; using defaults");
	}
	p.red = declare_parameter<std::string>("team", "blue") == "red";
	p.tier_z = declare_parameter("tier_z", p.tier_z);
	p.z_lo_off = declare_parameter("z_lo_off", p.z_lo_off);
	p.z_hi_off = declare_parameter("z_hi_off", p.z_hi_off);
	p.cell = declare_parameter("cell", p.cell);
	p.min_points_per_cell = declare_parameter("min_points_per_cell", p.min_points_per_cell);
	p.min_cells = declare_parameter("min_cells", p.min_cells);
	p.earth_min_extent = declare_parameter("earth_min_extent", p.earth_min_extent);
	p.earth_max_extent = declare_parameter("earth_max_extent", p.earth_max_extent);
	p.earth_min_height = declare_parameter("earth_min_height", p.earth_min_height);
	p.earth_max_height = declare_parameter("earth_max_height", p.earth_max_height);
	p.sky_min_extent = declare_parameter("sky_min_extent", p.sky_min_extent);
	p.sky_max_extent = declare_parameter("sky_max_extent", p.sky_max_extent);
	p.sky_min_height = declare_parameter("sky_min_height", p.sky_min_height);
	p.sky_max_height = declare_parameter("sky_max_height", p.sky_max_height);
	p.mustika_lift = declare_parameter("mustika_lift", p.mustika_lift);
	p.mustika_flat_ratio = declare_parameter("mustika_flat_ratio", p.mustika_flat_ratio);
	sTargetFrame = declare_parameter<std::string>("target_frame", "map");
	f64MinPeriod = 1.0 / std::max(0.1, declare_parameter("max_rate_hz", 5.0));
	core = std::make_unique<TransferCore>(p);

	tfBuffer = std::make_shared<tf2_ros::Buffer>(get_clock());
	tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);
	pubTransfer = create_publisher<br_interfaces::msg::TransferAreaState>("transfer_area", 10);
	subCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
		"/cloud", rclcpp::SensorDataQoS(),
		std::bind(&TransferPerception::br_cloudCallback, this, std::placeholders::_1));

	RCLCPP_INFO(
		this->get_logger(),
		"BR transfer perception started!"
	);
}

void TransferPerception::br_cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
	const rclcpp::Time now = get_clock()->now();
	if(lastPub.nanoseconds() != 0 && (now - lastPub).seconds() < f64MinPeriod){
		return;
	}

	uint32_t ox = 0, oy = 0, oz = 0;
	int found = 0;
	for(const auto & f : msg->fields){
		if(f.datatype != sensor_msgs::msg::PointField::FLOAT32){
			continue;
		}
		if(f.name == "x"){
			ox = f.offset; ++found;
		}else if(f.name == "y"){
			oy = f.offset; ++found;
		}else if(f.name == "z"){
			oz = f.offset; ++found;
		}
	}
	if(found != 3){
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cloud lacks float32 x/y/z");
		return;
	}
	geometry_msgs::msg::TransformStamped tf;
	try{
		tf = tfBuffer->lookupTransform(
			sTargetFrame, msg->header.frame_id, msg->header.stamp, rclcpp::Duration::from_seconds(0.02));
	}catch(const tf2::TransformException & e){
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF: %s", e.what());
		return;
	}
	const auto & q = tf.transform.rotation;
	const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
	const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
	const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
	Rigid3 T;
	const double R[9] = {1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy),
		                 2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx),
		                 2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)};
	for(int i = 0; i < 9; ++i){
		T.r[i] = static_cast<float>(R[i]);
	}
	T.t[0] = static_cast<float>(tf.transform.translation.x);
	T.t[1] = static_cast<float>(tf.transform.translation.y);
	T.t[2] = static_cast<float>(tf.transform.translation.z);

	const size_t n = static_cast<size_t>(msg->width) * msg->height;
	const auto r = core->process(msg->data.data(), n, msg->point_step, ox, oy, oz, T);

	br_interfaces::msg::TransferAreaState out;
	out.stamp = msg->header.stamp;
	out.n_earth = static_cast<uint8_t>(std::min(r.n_earth, 255));
	out.n_sky = static_cast<uint8_t>(std::min(r.n_sky, 255));
	out.mustika_present = r.n_mustika > 0;
	const int total = r.n_earth + r.n_sky + r.n_mustika + r.n_unknown;
	out.confidence = total == 0 ? 1.0f : static_cast<float>(total - r.n_unknown) / total;
	pubTransfer->publish(out);
	lastPub = now;
}
} // namespace br_autonomy

RCLCPP_COMPONENTS_REGISTER_NODE(br_autonomy::TransferPerception)
