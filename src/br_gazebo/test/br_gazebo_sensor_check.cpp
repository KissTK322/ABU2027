// BR Gazebo sensor check, measures rates, lidar ranges, imu values and saves images
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <gazebo_msgs/srv/set_entity_state.hpp>

// tf2 lib
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>

#define BEAMS		16
#define COLUMNS		600
#define BEAM_MIN	-0.004660	// rad
#define BEAM_MAX	0.702390	// rad
#define DEG			(180.0 / M_PI)

// Ctrl+C: the node must send a zero command before it ends
static volatile std::sig_atomic_t bStop = 0;

static void check_onSignal(int){
	bStop = 1;
}

// Counts the messages of one topic
struct tRate{
	int count = 0;
	double first = 0.0, last = 0.0, gapMax = 0.0;

	void add(double t){
		if(count == 0) first = t;
		else gapMax = std::max(gapMax, t - last);
		last = t;
		count++;
	}

	double hz() const{
		return count > 1 && last > first ? (count - 1) / (last - first) : 0.0;
	}
};

struct tMean{
	int n = 0;
	double sum = 0.0, sum2 = 0.0;

	void add(double v){
		n++;
		sum += v;
		sum2 += v * v;
	}

	double mean() const{
		return n > 0 ? sum / n : NAN;
	}

	double std() const{
		return n > 0 ? std::sqrt(std::max(0.0, sum2 / n - mean() * mean())) : NAN;
	}
};

struct tPlace{
	std::string name;
	double x, y, z, yaw;
	double wallEast, wallNorth, wallWest, wallSouth; // field coordinate of the wall, NAN = not checked
};

class br_rbc_gazebo_sensor_check : public rclcpp::Node{

	public:

	br_rbc_gazebo_sensor_check() : Node("br_gazebo_sensor_check"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR Gazebo sensor check..."
		);

		// all: every check in the field, rate: only the rates,
		// room: lidar in test/sensor_room.world
		declare_parameter("mode", "all");
		get_parameter("mode", sMode);
		declare_parameter("seconds", 10.0);
		get_parameter("seconds", f64Seconds);
		// Which sensors are on
		declare_parameter("lidar", true);
		get_parameter("lidar", bLidar);
		declare_parameter("imu", true);
		get_parameter("imu", bImu);
		declare_parameter("camera", true);
		get_parameter("camera", bCamera);
		// Points on the own body that are allowed per scan (gpu_ray sees the body mesh)
		declare_parameter("self_max", 0.0);
		get_parameter("self_max", f64SelfMax);
		// Folder for the images (ppm) and one csv of points per place, empty = no files
		declare_parameter("out_dir", "");
		get_parameter("out_dir", sOutDir);

		pubCmd = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
		subOdom = create_subscription<nav_msgs::msg::Odometry>(
			"/odom", 100, std::bind(&br_rbc_gazebo_sensor_check::check_odomCallback, this, std::placeholders::_1)
		);
		if(bImu) subImu = create_subscription<sensor_msgs::msg::Imu>(
			"/imu", rclcpp::QoS(400).best_effort(),
			std::bind(&br_rbc_gazebo_sensor_check::check_imuCallback, this, std::placeholders::_1)
		);
		if(bLidar) subCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
			"/cloud_raw", rclcpp::QoS(10).best_effort(),
			std::bind(&br_rbc_gazebo_sensor_check::check_cloudCallback, this, std::placeholders::_1)
		);
		if(bCamera){
			subImage = create_subscription<sensor_msgs::msg::Image>(
				"/image_raw", rclcpp::QoS(10).best_effort(),
				std::bind(&br_rbc_gazebo_sensor_check::check_imageCallback, this, std::placeholders::_1)
			);
			subInfo = create_subscription<sensor_msgs::msg::CameraInfo>(
				"/camera_info", rclcpp::QoS(10).best_effort(),
				std::bind(&br_rbc_gazebo_sensor_check::check_infoCallback, this, std::placeholders::_1)
			);
		}
		cliState = create_client<gazebo_msgs::srv::SetEntityState>("/gazebo/set_entity_state");
		tfBuffer = std::make_unique<tf2_ros::Buffer>(get_clock());
		tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer, this, false);
	}

	int check_run(){
		if(check_waitAll()){
			check_rates();
			if(sMode == "all"){
				if(bImu) check_imu();
				if(bLidar) check_lidar();
				if(bCamera) check_camera();
			}
			if(sMode == "room") check_lidar();
		}
		for(int i = 0; i < 5; i++){
			check_send(0.0, 0.0);
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(20));
		}
		if(bStop) printf("INFO: stopped by a signal, zero command sent\n");
		printf("RESULT: %s\n", i32Fail == 0 && !bStop ? "PASS" : "FAIL");
		return i32Fail == 0 && !bStop ? 0 : 1;
	}

	private:

	void check_odomCallback(const nav_msgs::msg::Odometry::SharedPtr m){
		f64Time = rclcpp::Time(m->header.stamp).seconds();
		rateOdom.add(f64Time);
		const auto& p = m->pose.pose;
		robot.setOrigin(tf2::Vector3(p.position.x, p.position.y, p.position.z));
		robot.setRotation(tf2::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w));
	}

	void check_imuCallback(const sensor_msgs::msg::Imu::SharedPtr m){
		rateImu.add(rclcpp::Time(m->header.stamp).seconds());
		sImuFrame = m->header.frame_id;
		const auto& a = m->linear_acceleration;
		const auto& w = m->angular_velocity;
		accX.add(a.x);
		accY.add(a.y);
		accZ.add(a.z);
		gyroX.add(w.x);
		gyroY.add(w.y);
		gyroZ.add(w.z);
		f64AccPeak = std::max(f64AccPeak, std::hypot(a.x, a.y));
	}

	void check_cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr m){
		rateCloud.add(rclcpp::Time(m->header.stamp).seconds());
		msgCloud = m;
		if(bKeep) clouds.push_back(m);
	}

	void check_imageCallback(const sensor_msgs::msg::Image::SharedPtr m){
		rateImage.add(rclcpp::Time(m->header.stamp).seconds());
		msgImage = m;
	}

	void check_infoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr m){
		rateInfo.add(rclcpp::Time(m->header.stamp).seconds());
		msgInfo = m;
	}

	void check_result(bool ok, const std::string& text){
		printf("%s: %s\n", ok ? "PASS" : "FAIL", text.c_str());
		fflush(stdout);
		if(!ok) i32Fail++;
	}

	void check_send(double vx, double wz){
		f64CmdX = vx;
		f64CmdW = wz;
		geometry_msgs::msg::Twist msgCmd;
		msgCmd.linear.x = vx;
		msgCmd.angular.z = wz;
		pubCmd->publish(msgCmd);
	}

	bool check_waitAll(){
		const auto t0 = std::chrono::steady_clock::now();
		while(!bStop){
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::milliseconds(2));
			const bool ok = rateOdom.count > 0 && (!bImu || rateImu.count > 0) && (!bLidar || rateCloud.count > 0)
				&& (!bCamera || (rateImage.count > 0 && rateInfo.count > 0));
			if(ok) return check_wait(1.0);
			if(std::chrono::steady_clock::now() - t0 > std::chrono::seconds(60)){
				char text[160];
				snprintf(text, sizeof(text), "no data after 60 s: odom %d imu %d cloud %d image %d camera_info %d messages",
					rateOdom.count, rateImu.count, rateCloud.count, rateImage.count, rateInfo.count);
				check_result(false, text);
				return false;
			}
		}
		return false;
	}

	// Sim time wait
	bool check_wait(double sec){
		const double end = f64Time + sec;
		double next = f64Time + 0.1;
		const auto t0 = std::chrono::steady_clock::now();
		while(!bStop && f64Time < end - 1e-6){
			// The limiter stops the robot after 0.5 s without a command
			if(f64Time >= next){
				check_send(f64CmdX, f64CmdW);
				next = f64Time + 0.1;
			}
			rclcpp::spin_some(shared_from_this());
			rclcpp::sleep_for(std::chrono::microseconds(500));
			if(std::chrono::steady_clock::now() - t0 > std::chrono::seconds(60)){
				check_result(false, "the sim time is too slow or stands still");
				return false;
			}
		}
		return !bStop;
	}

	// Puts the robot somewhere, it must stand (zero command, the limiter brakes with 1 m/s2)
	bool check_place(double x, double y, double z, double yaw){
		check_send(0.0, 0.0);
		if(!check_wait(0.8)) return false;
		if(!cliState->wait_for_service(std::chrono::seconds(5))){
			check_result(false, "no service /gazebo/set_entity_state");
			return false;
		}
		auto req = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
		req->state.name = "br";
		req->state.reference_frame = "world";
		req->state.pose.position.x = x;
		req->state.pose.position.y = y;
		req->state.pose.position.z = z;
		req->state.pose.orientation.z = std::sin(0.5 * yaw);
		req->state.pose.orientation.w = std::cos(0.5 * yaw);
		auto res = cliState->async_send_request(req);
		if(!check_wait(0.6)) return false; // one lidar scan and one image are old after this
		const double d = std::hypot(robot.getOrigin().x() - x, robot.getOrigin().y() - y);
		if(d > 0.01) check_result(false, "the robot is not where it was put");
		return d <= 0.01;
	}

	void check_rateRow(const std::string& name, const tRate& r, double want, double wall){
		char text[200];
		snprintf(text, sizeof(text), "%-12s want %5.1f Hz, sim time %7.2f Hz, wall time %7.2f Hz, longest gap %.3f s, %d messages",
			name.c_str(), want, r.hz(), r.count / wall, r.gapMax, r.count);
		check_result(std::fabs(r.hz() - want) <= 0.02 * want, text);
	}

	void check_clear(){
		rateOdom = rateImu = rateCloud = rateImage = rateInfo = tRate();
		accX = accY = accZ = gyroX = gyroY = gyroZ = tMean();
		f64AccPeak = 0.0;
	}

	void check_rates(){
		double wall = 0.0;
		// The clock of WSL jumps sometimes, then the sim runs faster than real
		// time for a moment and the camera is late. Measure again, 3 times at most
		for(int i = 0; i < 3; i++){
			check_clear();
			const double t0 = f64Time;
			const auto w0 = std::chrono::steady_clock::now();
			if(!check_wait(f64Seconds)) return;
			wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
			const double factor = (f64Time - t0) / wall;
			printf("INFO: real time factor %.3f over %.1f s\n", factor, wall);
			if(factor < 1.02) break;
			printf("INFO: faster than real time, the clock of the PC jumped, measured again\n");
		}
		check_rateRow("/odom", rateOdom, 50.0, wall);
		if(bImu) check_rateRow("/imu", rateImu, 200.0, wall);
		if(bLidar) check_rateRow("/cloud_raw", rateCloud, 5.0, wall);
		if(bCamera){
			check_rateRow("/image_raw", rateImage, 10.0, wall);
			check_rateRow("/camera_info", rateInfo, 10.0, wall);
		}
	}

	void check_imu(){
		char text[240];
		if(!check_place(1.0, -4.2, 0.5, 0.0)) return;
		check_wait(1.0); // br_gz_imu filters the jump
		check_clear();
		if(!check_wait(3.0)) return;
		snprintf(text, sizeof(text), "imu at rest: acc x %.3f y %.3f z %.3f (noise %.3f) m/s2, gyro z %.5f rad/s, frame %s",
			accX.mean(), accY.mean(), accZ.mean(), accZ.std(), gyroZ.mean(), sImuFrame.c_str());
		check_result(std::fabs(accZ.mean() - 9.8) < 0.05 && std::fabs(accX.mean()) < 0.05 && std::fabs(accY.mean()) < 0.05
			&& std::fabs(gyroZ.mean()) < 0.005 && sImuFrame == "imu_link", text);
		for(const double w : {1.0, -1.0}){
			check_send(0.0, w);
			check_wait(1.0);
			check_clear();
			check_wait(2.0);
			snprintf(text, sizeof(text), "imu turning %+.1f rad/s: gyro x %.4f y %.4f z %.4f rad/s, acc z %.3f m/s2",
				w, gyroX.mean(), gyroY.mean(), gyroZ.mean(), accZ.mean());
			check_result(std::fabs(gyroZ.mean() - w) < 0.02 && std::fabs(gyroX.mean()) < 0.01 && std::fabs(accZ.mean() - 9.8) < 0.05, text);
		}
		check_send(0.0, 0.0);
		check_wait(0.3);
		check_clear();
		check_send(0.5, 0.0);
		check_wait(0.5);
		check_send(0.0, 0.0);
		check_wait(0.3);
		printf("INFO: imu, start and stop with 0.5 m/s: peak %.1f m/s2\n", f64AccPeak);
	}

	void check_lidar(){
		const double n = NAN;
		// The side of L1 (y -3.00 and 3.00, 0.6 m high) is the only real wall at the height of
		// the lidar, the border is 0.1 m high. All 4 directions are in the test room
		std::vector<tPlace> places = {
			{"south", 1.0, -4.2, 0.5, 0.0, n, -3.0, n, n},
			{"south_turned", -2.0, -4.4, 0.5, 0.5236, n, -3.0, n, n},
			{"north", 1.0, 3.8, 0.5, 1.5708, n, n, n, 3.0},
			{"start_A", 4.35, -5.15, 0.5, 1.5708, n, n, n, n},
			{"L1", 1.85, 2.62, 1.1, -1.5708, n, n, n, n}
		};
		if(sMode == "room"){
			places = {
				{"room", 2.0, -3.0, 0.5, 0.0, 7.0, 2.0, -3.0, -7.0},
				{"room_turned", 4.0, -5.0, 0.5, 0.5236, 7.0, 2.0, -3.0, -7.0},
				{"near_wall", 2.0, -6.4, 0.5, 1.5708, 7.0, 2.0, -3.0, -7.0}
			};
		}
		try{
			const auto t = tfBuffer->lookupTransform("base_link", "lidar_link", tf2::TimePointZero).transform;
			lidar.setOrigin(tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
			lidar.setRotation(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w));
		}catch(const tf2::TransformException& e){
			return check_result(false, std::string("no TF base_link -> lidar_link: ") + e.what());
		}
		for(const auto& p : places){
			if(!check_place(p.x, p.y, p.z, p.yaw)) return;
			clouds.clear();
			bKeep = true;
			check_wait(2.05);
			bKeep = false;
			check_clouds(p);
		}
	}

	// All scans of one place: walls, own body, beam angles
	void check_clouds(const tPlace& p){
		const double walls[4] = {p.wallEast, p.wallNorth, p.wallWest, p.wallSouth};
		const char* names[4] = {"east", "north", "west", "south"};
		tMean dist[4], plane;
		int self = 0, beamHits[BEAMS] = {};
		double angleErr = 0.0, elMin = 1e9, elMax = -1e9;
		FILE* f = sOutDir.empty() ? nullptr : fopen((sOutDir + "/cloud_" + p.name + ".csv").c_str(), "w");
		if(f) fprintf(f, "scan,beam,column,range,x,y,z\n");
		const tf2::Transform world = robot * lidar;
		const tf2::Vector3 head = world.getOrigin();
		size_t points = 0;
		for(size_t s = 0; s < clouds.size(); s++){
			sensor_msgs::PointCloud2ConstIterator<float> it(*clouds[s], "x");
			for(; it != it.end(); ++it){
				const tf2::Vector3 v(it[0], it[1], it[2]);
				if(!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z())) continue;
				const double r = v.length();
				if(r > 29.9) continue;
				points++;
				const double el = std::atan2(v.z(), std::hypot(v.x(), v.y()));
				const double az = std::atan2(v.y(), v.x());
				const double stepEl = (BEAM_MAX - BEAM_MIN) / (BEAMS - 1);
				const int beam = std::clamp(static_cast<int>(std::lround((el - BEAM_MIN) / stepEl)), 0, BEAMS - 1);
				const int col = static_cast<int>(std::lround((az + M_PI) / (2.0 * M_PI) * (COLUMNS - 1)));
				angleErr = std::max(angleErr, std::fabs(el - BEAM_MIN - beam * stepEl));
				elMin = std::min(elMin, el);
				elMax = std::max(elMax, el);
				beamHits[beam]++;
				// Own body: inside of the robot outline + 2 cm
				const tf2::Vector3 b = lidar * v;
				if(std::fabs(b.x()) < 0.32 && std::fabs(b.y()) < 0.32) self++;
				const tf2::Vector3 w = world * v;
				if(f) fprintf(f, "%zu,%d,%d,%.4f,%.4f,%.4f,%.4f\n", s, beam, col, r, w.x(), w.y(), w.z());
				// Distance to the next wall plane, a wrong beam angle shows here
				if(sMode == "room") plane.add(std::min(
					std::min(std::fabs(w.x() - p.wallEast), std::fabs(w.x() - p.wallWest)),
					std::min(std::fabs(w.y() - p.wallNorth), std::fabs(w.y() - p.wallSouth))));
				// Lowest beam, straight at a wall
				if(beam != 0) continue;
				const double dir = std::atan2(w.y() - head.y(), w.x() - head.x());
				for(int k = 0; k < 4; k++){
					const double off = dir - k * M_PI / 2.0;
					if(std::fabs(std::atan2(std::sin(off), std::cos(off))) > 0.02) continue;
					dist[k].add(k % 2 == 0 ? std::fabs(w.x() - head.x()) : std::fabs(w.y() - head.y()));
				}
			}
		}
		if(f) fclose(f);
		char text[300];
		int beams = 0;
		for(int i = 0; i < BEAMS; i++) beams += beamHits[i] > 0;
		snprintf(text, sizeof(text),
			"lidar %-12s %zu scans, %zu points per scan, %d of 16 beams hit, %.3f .. %.3f deg, beam angle error %.4f deg",
			p.name.c_str(), clouds.size(), clouds.empty() ? 0 : points / clouds.size(), beams, elMin * DEG, elMax * DEG, angleErr * DEG);
		check_result(!clouds.empty() && points > 0 && angleErr * DEG < 0.01, text);
		if(p.name == "near_wall"){
			// The wall fills all the beams from here
			snprintf(text, sizeof(text), "lidar beams %.3f .. %.3f deg, want -0.267 .. 40.244", elMin * DEG, elMax * DEG);
			check_result(beams == BEAMS && std::fabs(elMin - BEAM_MIN) * DEG < 0.01 && std::fabs(elMax - BEAM_MAX) * DEG < 0.01, text);
		}
		for(int k = 0; k < 4; k++){
			if(std::isnan(walls[k])) continue;
			const double real = std::fabs(walls[k] - (k % 2 == 0 ? head.x() : head.y()));
			snprintf(text, sizeof(text), "lidar %-12s %-5s wall: real %.3f m, lidar %.3f m, error %+.4f m (noise %.3f, %d points)",
				p.name.c_str(), names[k], real, dist[k].mean(), dist[k].mean() - real, dist[k].std(), dist[k].n);
			check_result(std::fabs(dist[k].mean() - real) < 0.02, text);
		}
		if(plane.n > 0){
			snprintf(text, sizeof(text), "lidar %-12s all %d points: %.4f m from the walls (mean)", p.name.c_str(), plane.n, plane.mean());
			check_result(plane.mean() < 0.015, text);
		}
		if(p.name == "start_A") return; // the walls are too close to the body here
		const double selfMean = clouds.empty() ? 0.0 : static_cast<double>(self) / clouds.size();
		snprintf(text, sizeof(text), "lidar %-12s points on the own body: %.1f per scan, allowed %.0f", p.name.c_str(), selfMean, f64SelfMax);
		check_result(selfMean <= f64SelfMax, text);
	}

	void check_camera(){
		char text[240];
		const auto& k = msgInfo->k;
		snprintf(text, sizeof(text), "camera_info %u x %u, fx %.2f fy %.2f cx %.1f cy %.1f, frame %s", msgInfo->width, msgInfo->height,
			k[0], k[4], k[2], k[5], msgInfo->header.frame_id.c_str());
		check_result(msgInfo->width == 640 && msgInfo->height == 360 && std::fabs(k[0] - 761.41) < 1.0
			&& std::fabs(k[2] - 320.0) < 1.0 && msgInfo->header.frame_id == "camera_optical_frame", text);
		const std::vector<tPlace> places = {
			{"sky_blocks", 1.9, -4.2, 0.5, 3.1416, 0, 0, 0, 0},
			{"stairs", 3.5, -4.4, 0.5, 1.5708, 0, 0, 0, 0},
			{"L1", 1.85, 2.62, 1.1, -2.2, 0, 0, 0, 0}
		};
		for(const auto& p : places){
			if(!check_place(p.x, p.y, p.z, p.yaw)) return;
			const auto& m = *msgImage;
			tMean grey;
			for(size_t i = 0; i + 2 < m.data.size(); i += 3) grey.add((m.data[i] + m.data[i + 1] + m.data[i + 2]) / 3.0);
			snprintf(text, sizeof(text), "image %-10s %u x %u %s, brightness %.1f, contrast %.1f", p.name.c_str(),
				m.width, m.height, m.encoding.c_str(), grey.mean(), grey.std());
			// A black or one colour image is not a picture
			check_result(m.width == 640 && m.height == 360 && m.encoding == "rgb8" && grey.mean() > 10.0 && grey.std() > 5.0, text);
			if(sOutDir.empty()) continue;
			FILE* f = fopen((sOutDir + "/image_" + p.name + ".ppm").c_str(), "wb");
			if(!f) continue;
			fprintf(f, "P6\n%u %u\n255\n", m.width, m.height);
			fwrite(m.data.data(), 1, m.data.size(), f);
			fclose(f);
		}
	}

	rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubCmd;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;
	rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subCloud;
	rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subImage;
	rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr subInfo;
	rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr cliState;
	std::unique_ptr<tf2_ros::Buffer> tfBuffer;
	std::shared_ptr<tf2_ros::TransformListener> tfListener;

	std::string sMode, sOutDir, sImuFrame;
	double f64CmdX = 0.0, f64CmdW = 0.0;
	double f64Seconds = 10.0, f64SelfMax = 0.0, f64Time = 0.0, f64AccPeak = 0.0;
	bool bLidar = true, bImu = true, bCamera = true, bKeep = false;
	int i32Fail = 0;
	tRate rateOdom, rateImu, rateCloud, rateImage, rateInfo;
	tMean accX, accY, accZ, gyroX, gyroY, gyroZ;
	tf2::Transform robot = tf2::Transform::getIdentity(), lidar = tf2::Transform::getIdentity();
	sensor_msgs::msg::PointCloud2::SharedPtr msgCloud;
	std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> clouds;
	sensor_msgs::msg::Image::SharedPtr msgImage;
	sensor_msgs::msg::CameraInfo::SharedPtr msgInfo;
};

int main(int argc, char **argv){
	// Own handler: the one of rclcpp closes the publisher before the zero command
	rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
	std::signal(SIGINT, check_onSignal);
	std::signal(SIGTERM, check_onSignal);
	auto brSensorCheck {std::make_shared<br_rbc_gazebo_sensor_check>()};
	const int ret = brSensorCheck->check_run();
	rclcpp::shutdown();
	return ret;
}
