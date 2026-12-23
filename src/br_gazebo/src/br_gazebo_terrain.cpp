// BR Gazebo terrain, model plugin, sets z, roll and pitch from the field model
// x, y and yaw come from planar_move. Same floor and climb formulas as br_gz_terrain,
// but inside of the physics step, so nothing is late
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Gazebo
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

// Floor under the robot, z and the slope dz/dy of the ramp
struct tFloor{
	double z = 0.0;
	double slopeY = 0.0;
	bool bRamp = false;
};

class br_rbc_gazebo_terrain : public gazebo::ModelPlugin{

	public:

	~br_rbc_gazebo_terrain() override{
		conUpdate.reset();
		if(executor) executor->cancel();
		if(thSpin.joinable()) thSpin.join();
	}

	void Load(gazebo::physics::ModelPtr m, sdf::ElementPtr sdf) override{
		if(!rclcpp::ok()){
			gzerr << "br_gazebo_terrain: ROS is not running, start gzserver with libgazebo_ros_init.so\n";
			return;
		}
		model = m;
		// model origin = floor + this (base_link_height of the BR stack)
		f64BaseHeight = sdf->Get<double>("base_link_height", 0.5).first;
		// Ramp of Blue (Red is mirrored in x), y at the ground end and at the top
		f64RampX0 = sdf->Get<double>("ramp_x_min", 3.0).first;
		f64RampX1 = sdf->Get<double>("ramp_x_max", 4.0).first;
		f64RampYGround = sdf->Get<double>("ramp_y_ground", 2.7).first;
		f64RampYTop = sdf->Get<double>("ramp_y_top", -0.8).first;
		// Tier heights and the L2 square, br_core/config/field_2027.yaml
		f64L1Z = sdf->Get<double>("l1_z", 0.6).first;
		f64L2Z = sdf->Get<double>("l2_z", 0.9).first;
		f64L2Half = sdf->Get<double>("l2_half", 1.5).first;
		// Climb L1 <-> L2: the robot moves this far along its heading, in this time (s)
		f64ClimbShift = sdf->Get<double>("climb_shift", 0.9).first;
		f64ClimbTime = sdf->Get<double>("climb_time", 1.6).first;
		// End of the stairs on the Transfer Area (Blue)
		f64StairsX = sdf->Get<double>("stairs_x", 3.5).first;
		f64StairsY = sdf->Get<double>("stairs_y", -1.5).first;

		// Own node and thread, a climb may block it without stopping the other plugins
		node = std::make_shared<rclcpp::Node>("br_gazebo_terrain");
		RCLCPP_INFO(node->get_logger(), "Robot Club Engineering KMITL : Starting BR Gazebo terrain...");
		// The mechanism writes `tier` at the end of a climb, the robot moves to that tier
		node->declare_parameter("tier", 0);
		paramCallbackHandle = node->add_on_set_parameters_callback(
			std::bind(&br_rbc_gazebo_terrain::terrain_paramCallback, this, std::placeholders::_1)
		);
		// True pose at 200 Hz, only for br_gz_imu
		pubFast = node->create_publisher<nav_msgs::msg::Odometry>("/odom_fast", rclcpp::QoS(50));
		timer = node->create_wall_timer(
			std::chrono::milliseconds(50),
			std::bind(&br_rbc_gazebo_terrain::terrain_timerCallback, this)
		);
		executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
		executor->add_node(node);
		thSpin = std::thread([this](){ executor->spin(); });
		conUpdate = gazebo::event::Events::ConnectWorldUpdateBegin(
			std::bind(&br_rbc_gazebo_terrain::terrain_update, this, std::placeholders::_1)
		);
	}

	private:

	bool terrain_inRamp(double x, double y) const{
		const double ax = std::fabs(x);
		return ax >= f64RampX0 && ax <= f64RampX1 && y <= f64RampYGround && y >= f64RampYTop;
	}

	// Floor model, ground 0, ramp linear 0 -> L1, L1, L2 (only inside the L2 square)
	tFloor terrain_floor(double x, double y, int tier) const{
		tFloor f;
		if(terrain_inRamp(x, y)){
			f.z = f64L1Z * (f64RampYGround - y) / (f64RampYGround - f64RampYTop);
			f.slopeY = -f64L1Z / (f64RampYGround - f64RampYTop);
			f.bRamp = true;
		}else if(tier == 1){
			f.z = f64L1Z;
		}else if(tier == 2){
			f.z = (std::fabs(x) <= f64L2Half && std::fabs(y) <= f64L2Half) ? f64L2Z : f64L1Z;
		}
		return f;
	}

	// Pose on this floor, roll and pitch put the box flat on the ramp for this yaw
	ignition::math::Pose3d terrain_pose(double x, double y, double yaw, const tFloor& f) const{
		double roll = 0.0, pitch = 0.0;
		if(f.bRamp){
			// surface normal (0, -slope, 1) in the yaw frame
			const double nx = std::sin(yaw) * -f.slopeY;
			const double ny = std::cos(yaw) * -f.slopeY;
			const double len = std::sqrt(nx * nx + ny * ny + 1.0);
			roll = -std::asin(ny / len);
			pitch = std::atan2(nx / len, 1.0 / len);
		}
		return ignition::math::Pose3d(x, y, f.z + f64BaseHeight, roll, pitch, yaw);
	}

	/*
	*
	* ROS thread
	*
	*/

	rcl_interfaces::msg::SetParametersResult terrain_paramCallback(const std::vector<rclcpp::Parameter>& params){
		rcl_interfaces::msg::SetParametersResult result;
		result.successful = true;
		// Our own sync of the parameter is not a climb
		if(bSync) return result;
		for(const auto& p : params){
			if(p.get_name() != "tier") continue;
			if(p.get_type() != rclcpp::PARAMETER_INTEGER || p.as_int() < 0 || p.as_int() > 2){
				result.successful = false;
				result.reason = "tier must be 0..2";
				return result;
			}
			if(!terrain_climb(static_cast<int>(p.as_int()))){
				result.successful = false;
				result.reason = "the climb did not end, is the sim paused?";
			}
		}
		return result;
	}

	// Starts the climb and waits for its end, the mechanism result goes out after this
	bool terrain_climb(int newTier){
		{
			std::lock_guard<std::mutex> lock(mtx);
			if(newTier == i32Tier) return true;
			const ignition::math::Pose3d now = model->WorldPose();
			double x = now.Pos().X(), y = now.Pos().Y();
			const double yaw = now.Rot().Yaw();
			if((i32Tier == 1 && newTier == 2) || (i32Tier == 2 && newTier == 1)){
				x += f64ClimbShift * std::cos(yaw);
				y += f64ClimbShift * std::sin(yaw);
			}else if(i32Tier == 0 && newTier == 1){
				x = std::copysign(f64StairsX, x);
				y = f64StairsY;
			}
			poseFrom = now;
			poseTo = terrain_pose(x, y, yaw, terrain_floor(x, y, newTier));
			RCLCPP_INFO(node->get_logger(), "Tier %d -> %d, robot goes to (%.2f, %.2f)", i32Tier, newTier, x, y);
			i32Tier = newTier;
			f64ClimbStart = -1.0;
			bClimb = true;
		}
		const auto t0 = std::chrono::steady_clock::now();
		while(rclcpp::ok()){
			{
				std::lock_guard<std::mutex> lock(mtx);
				if(!bClimb) return true;
			}
			if(std::chrono::steady_clock::now() - t0 > std::chrono::seconds(20)) return false;
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		return false;
	}

	// Keeps the parameter equal to the tier we track on the ramp, no climb
	void terrain_timerCallback(){
		int tier;
		{
			std::lock_guard<std::mutex> lock(mtx);
			tier = i32Tier;
		}
		if(node->get_parameter("tier").as_int() == tier) return;
		bSync = true;
		node->set_parameter(rclcpp::Parameter("tier", tier));
		bSync = false;
	}

	/*
	*
	* Physics thread, every step
	*
	*/

	void terrain_update(const gazebo::common::UpdateInfo& info){
		std::lock_guard<std::mutex> lock(mtx);
		const ignition::math::Pose3d now = model->WorldPose();
		ignition::math::Pose3d want;
		if(bClimb){
			// Smooth move, a jump would break the IMU and the lidar matching
			if(f64ClimbStart < 0.0) f64ClimbStart = info.simTime.Double();
			const double s = std::min(1.0, (info.simTime.Double() - f64ClimbStart) / f64ClimbTime);
			const double e = s * s * (3.0 - 2.0 * s);
			want.Pos() = poseFrom.Pos() + e * (poseTo.Pos() - poseFrom.Pos());
			want.Rot() = ignition::math::Quaterniond::Slerp(e, poseFrom.Rot(), poseTo.Rot(), true);
			if(s >= 1.0) bClimb = false;
		}else{
			const double x = now.Pos().X(), y = now.Pos().Y();
			terrain_track(x, y, now.Pos().Z() - f64BaseHeight);
			want = terrain_pose(x, y, now.Rot().Yaw(), terrain_floor(x, y, i32Tier));
		}
		if((want.Pos() - now.Pos()).Length() > 1e-6 || std::fabs(want.Rot().Dot(now.Rot())) < 1.0 - 1e-12) model->SetWorldPose(want);

		if(info.simTime.nsec % 5000000 != 0) return;
		nav_msgs::msg::Odometry msgFast;
		msgFast.header.stamp.sec = info.simTime.sec;
		msgFast.header.stamp.nanosec = info.simTime.nsec;
		msgFast.header.frame_id = "odom";
		msgFast.child_frame_id = "base_link";
		msgFast.pose.pose.position.x = want.Pos().X();
		msgFast.pose.pose.position.y = want.Pos().Y();
		msgFast.pose.pose.position.z = want.Pos().Z();
		msgFast.pose.pose.orientation.w = want.Rot().W();
		msgFast.pose.pose.orientation.x = want.Rot().X();
		msgFast.pose.pose.orientation.y = want.Rot().Y();
		msgFast.pose.pose.orientation.z = want.Rot().Z();
		pubFast->publish(msgFast);
	}

	// Tier follows the ramp ends
	void terrain_track(double x, double y, double z){
		if(terrain_inRamp(x, y)){
			if(y >= f64RampYGround - 0.05) i32Tier = 0;
			else if(y <= f64RampYTop + 0.05) i32Tier = 1;
			return;
		}
		// Somebody placed the robot (spawn or a test), take the tier that fits its height
		if(std::fabs(z - terrain_floor(x, y, i32Tier).z) <= 0.06) return;
		for(int t = 0; t < 3; t++){
			if(std::fabs(z - terrain_floor(x, y, t).z) < 0.04){
				i32Tier = t;
				return;
			}
		}
	}

	gazebo::physics::ModelPtr model;
	gazebo::event::ConnectionPtr conUpdate;
	rclcpp::Node::SharedPtr node;
	rclcpp::executors::SingleThreadedExecutor::SharedPtr executor;
	std::thread thSpin;
	rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr paramCallbackHandle;
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubFast;
	rclcpp::TimerBase::SharedPtr timer;

	bool bSync = false; // ROS thread only
	double f64BaseHeight = 0.5;
	double f64RampX0 = 3.0, f64RampX1 = 4.0, f64RampYGround = 2.7, f64RampYTop = -0.8;
	double f64L1Z = 0.6, f64L2Z = 0.9, f64L2Half = 1.5;
	double f64ClimbShift = 0.9, f64ClimbTime = 1.6, f64StairsX = 3.5, f64StairsY = -1.5;

	std::mutex mtx; // the physics and the ROS thread
	int i32Tier = 0;
	bool bClimb = false;
	double f64ClimbStart = -1.0;
	ignition::math::Pose3d poseFrom, poseTo;
};

GZ_REGISTER_MODEL_PLUGIN(br_rbc_gazebo_terrain)
