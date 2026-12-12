// BR Gazebo terrain, sets z, roll and pitch of the robot from the field model
// x, y and yaw come from the physics (cmd_vel), the E12 tracker really drives
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

// BR field
#include "br_core/field_spec.hpp"

// gz transport
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

typedef std::chrono::steady_clock tClock;

// Floor under the robot, z and the slope dz/dy of the ramp
typedef struct{
	double z;
	double slopeY;
	bool bRamp;
}tFloor;

class br_rbc_gz_terrain : public rclcpp::Node{

	public:

	br_rbc_gz_terrain() : Node("br_gz_terrain"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz terrain..."
		);

		declare_parameter("world", "abu_2027");
		get_parameter("world", sWorld);

		declare_parameter("model", "br");
		get_parameter("model", sModel);

		declare_parameter("team", "blue");
		get_parameter("team", sTeam);

		// model origin = floor + this (base_link_height of the BR stack)
		declare_parameter("base_link_height", 0.5);
		get_parameter("base_link_height", f64BaseHeight);

		// Ramp of Blue (Red is mirrored in x): x
		// range, y at the ground end and at the top
		declare_parameter("ramp_x_min", 3.0);
		get_parameter("ramp_x_min", f64RampX0);
		declare_parameter("ramp_x_max", 4.0);
		get_parameter("ramp_x_max", f64RampX1);
		declare_parameter("ramp_y_ground", 2.7);
		get_parameter("ramp_y_ground", f64RampYGround);
		declare_parameter("ramp_y_top", -0.8);
		get_parameter("ramp_y_top", f64RampYTop);

		// L2 is a square around the field centre
		declare_parameter("l2_half", 1.5);
		get_parameter("l2_half", f64L2Half);

		// Climb L1 <-> L2: the robot moves this far
		// along its heading (2 x station offset)
		declare_parameter("climb_shift", 0.9);
		get_parameter("climb_shift", f64ClimbShift);

		// A climb moves the robot smoothly over this time (s),
		// a jump would break the IMU and the lidar matching
		declare_parameter("climb_time", 1.6);
		get_parameter("climb_time", f64ClimbTime);

		// Stairs end pose on the Transfer Area (Blue), x is mirrored for Red
		declare_parameter("stairs_x", 3.5);
		get_parameter("stairs_x", f64StairsX);
		declare_parameter("stairs_y", -1.5);
		get_parameter("stairs_y", f64StairsY);

		// Tier the robot starts on, the mechanism reads
		// and writes it like the fake tracker one
		declare_parameter("tier", 0);
		get_parameter("tier", i32Tier);

		// Pose sending: error limits, period, hold
		// time after a climb, latency of set_pose
		declare_parameter("z_tol", 0.003);
		get_parameter("z_tol", f64ZTol);
		declare_parameter("angle_tol", 0.004);
		get_parameter("angle_tol", f64AngleTol);
		declare_parameter("min_period", 0.03);
		get_parameter("min_period", f64MinPeriod);
		declare_parameter("hold", 0.25);
		get_parameter("hold", f64Hold);
		declare_parameter("latency", 0.0);
		get_parameter("latency", f64Latency);

		std::string sField;
		declare_parameter("field_yaml", "");
		get_parameter("field_yaml", sField);
		if(sField.empty())
			sField = ament_index_cpp::get_package_share_directory("br_core") + "/config/field_2027.yaml";
		const br::Team team = br::parseTeam(sTeam);
		const br::FieldSpec spec = br::FieldSpec::load(sField, team);
		f64L1Z = spec.tier(br::Tier::L1).z;
		f64L2Z = spec.tier(br::Tier::L2).z;
		f64Sign = (team == br::Team::Blue) ? 1.0 : -1.0;

		paramCallbackHandle =
			add_on_set_parameters_callback(
				std::bind(
					&br_rbc_gz_terrain::terrain_paramCallback,
					this,
					std::placeholders::_1)
			);
		postCallbackHandle =
			add_post_set_parameters_callback(
				std::bind(
					&br_rbc_gz_terrain::terrain_postCallback,
					this,
					std::placeholders::_1)
			);

		sSrvPose = "/world/" + sWorld + "/set_pose";
		sTopicPose = "/world/" + sWorld + "/dynamic_pose/info";
		if(!gzNode.Subscribe(sTopicPose, &br_rbc_gz_terrain::terrain_poseCallback, this))
			RCLCPP_ERROR(this->get_logger(), "Could not subscribe to %s", sTopicPose.c_str());

		RCLCPP_INFO(
			this->get_logger(),
			"BR gz terrain started! world %s, model %s, tier %d",
			sWorld.c_str(),
			sModel.c_str(),
			i32Tier
		);
	}

	private:

	/* PARAMETERS */
	std::string sWorld;
	std::string sModel;
	std::string sTeam;
	double f64BaseHeight = 0.5;
	double f64RampX0 = 3.0;
	double f64RampX1 = 4.0;
	double f64RampYGround = 2.7;
	double f64RampYTop = -0.8;
	double f64L2Half = 1.5;
	double f64ClimbShift = 0.9;
	double f64ClimbTime = 1.6;
	double f64StairsX = 3.5;
	double f64StairsY = -1.5;
	double f64ZTol = 0.003;
	double f64AngleTol = 0.004;
	double f64MinPeriod = 0.03;
	double f64Hold = 0.25;
	double f64Latency = 0.0;
	double f64L1Z = 0.6;
	double f64L2Z = 0.9;
	double f64Sign = 1.0;

	OnSetParametersCallbackHandle::SharedPtr paramCallbackHandle;
	PostSetParametersCallbackHandle::SharedPtr postCallbackHandle;

	gz::transport::Node gzNode;
	std::string sSrvPose;
	std::string sTopicPose;

	std::mutex mtx; // gz callbacks run on their own thread
	int i32Tier = 0;
	int i32PubTier = -1;
	std::atomic<bool> bInFlight{false};
	tClock::time_point tLastSend = tClock::now();
	tClock::time_point tHoldUntil = tClock::now();

	// Last measured pose and velocity
	bool bPoseSeen = false;
	double f64X = 0.0;
	double f64Y = 0.0;
	double f64Z = 0.0;
	double f64Roll = 0.0;
	double f64Pitch = 0.0;
	double f64Yaw = 0.0;
	double f64Vx = 0.0;
	double f64Vy = 0.0;
	double f64Wz = 0.0;
	double f64PrevStamp = -1.0;

	static double terrain_wrap(double a){
		return std::atan2(std::sin(a), std::cos(a));
	}

	bool terrain_inRamp(double x, double y){
		const double ax = std::fabs(x);
		return ax >= f64RampX0 && ax <= f64RampX1 && y <= f64RampYGround && y >= f64RampYTop;
	}

	// Floor model, ground 0, ramp linear 0 -> L1, L1, L2 (only inside the L2 square)
	tFloor terrain_floor(double x, double y, int tier){
		tFloor f = {0.0, 0.0, false};
		if(terrain_inRamp(x, y)){
			f.z = f64L1Z * (f64RampYGround - y) / (f64RampYGround - f64RampYTop);
			f.slopeY = -f64L1Z / (f64RampYGround - f64RampYTop);
			f.bRamp = true;
			return f;
		}
		if(tier == 1)
			f.z = f64L1Z;
		else if(tier == 2)
			f.z = (std::fabs(x) <= f64L2Half && std::fabs(y) <= f64L2Half) ? f64L2Z : f64L1Z;
		return f;
	}

	// Roll and pitch that put the box flat on the ramp for this yaw (z-y-x order)
	void terrain_tilt(const tFloor& f, double yaw, double& roll, double& pitch){
		roll = 0.0;
		pitch = 0.0;
		if(!f.bRamp)
			return;
		// surface normal (0, -slope, 1) in the yaw frame
		const double nx = std::sin(yaw) * -f.slopeY;
		const double ny = std::cos(yaw) * -f.slopeY;
		const double len = std::sqrt(nx * nx + ny * ny + 1.0);
		roll = -std::asin(ny / len);
		pitch = std::atan2(nx / len, 1.0 / len);
	}

	rcl_interfaces::msg::SetParametersResult terrain_paramCallback(const std::vector<rclcpp::Parameter>& params){
		rcl_interfaces::msg::SetParametersResult result;
		result.successful = true;
		for(const auto& p : params){
			if(p.get_name() != "tier")
				continue;
			if(p.get_type() != rclcpp::PARAMETER_INTEGER || p.as_int() < 0 || p.as_int() > 2){
				result.successful = false;
				result.reason = "tier must be 0..2";
			}
		}
		return result;
	}

	// The mechanism writes `tier` at the end of a climb, the robot is set on that tier
	void terrain_postCallback(const std::vector<rclcpp::Parameter>& params){
		for(const auto& p : params){
			if(p.get_name() != "tier")
				continue;
			const int newTier = static_cast<int>(p.as_int());
			double x, y, yaw;
			int oldTier;
			{
				std::lock_guard<std::mutex> lock(mtx);
				if(newTier == i32Tier || !bPoseSeen)
					continue;
				oldTier = i32Tier;
				x = f64X;
				y = f64Y;
				yaw = f64Yaw;
			}
			if((oldTier == 1 && newTier == 2) || (oldTier == 2 && newTier == 1)){
				x += f64ClimbShift * std::cos(yaw);
				y += f64ClimbShift * std::sin(yaw);
			}else if(oldTier == 0 && newTier == 1){
				x = f64Sign * f64StairsX;
				y = f64StairsY;
			}
				const tFloor f = terrain_floor(x, y, newTier);
				double roll, pitch;
				terrain_tilt(f, yaw, roll, pitch);
				double x0, y0, z0, roll0, pitch0;
				{
					std::lock_guard<std::mutex> lock(mtx);
					i32Tier = newTier;
					x0 = f64X;
					y0 = f64Y;
					z0 = f64Z;
					roll0 = f64Roll;
					pitch0 = f64Pitch;
					tHoldUntil = tClock::now() + std::chrono::duration_cast<tClock::duration>(std::chrono::duration<double>(f64ClimbTime + f64Hold));
				}
				// Move smoothly (smoothstep), the mechanism result goes out after this
				const int iSteps = std::max(2, static_cast<int>(f64ClimbTime / 0.03));
				for(int k = 1; k <= iSteps; k++){
					const double s = static_cast<double>(k) / iSteps;
					const double e = s * s * (3.0 - 2.0 * s);
					terrain_sendPose(
						x0 + e * (x - x0), y0 + e * (y - y0), z0 + e * (f.z + f64BaseHeight - z0),
						roll0 + e * (roll - roll0), pitch0 + e * (pitch - pitch0), yaw, true
					);
					std::this_thread::sleep_for(std::chrono::milliseconds(30));
				}
				{
					std::lock_guard<std::mutex> lock(mtx);
					f64X = x;
					f64Y = y;
					f64Z = f.z + f64BaseHeight;
					f64Roll = roll;
					f64Pitch = pitch;
					tHoldUntil = tClock::now() + std::chrono::duration_cast<tClock::duration>(std::chrono::duration<double>(f64Hold));
				}
				RCLCPP_INFO(
					this->get_logger(),
					"Tier %d -> %d, robot set at (%.2f, %.2f) floor %.2f",
					oldTier, newTier, x, y, f.z
				);
		}
	}

	// set_pose of the model, wait for the answer when bWait is set
	void terrain_sendPose(double x, double y, double z, double roll, double pitch, double yaw, bool bWait){
		gz::msgs::Pose req;
		req.set_name(sModel);
		req.mutable_position()->set_x(x);
		req.mutable_position()->set_y(y);
		req.mutable_position()->set_z(z);
		// z-y-x to quaternion
		const double cr = std::cos(roll / 2.0), sr = std::sin(roll / 2.0);
		const double cp = std::cos(pitch / 2.0), sp = std::sin(pitch / 2.0);
		const double cy = std::cos(yaw / 2.0), sy = std::sin(yaw / 2.0);
		req.mutable_orientation()->set_w(cr * cp * cy + sr * sp * sy);
		req.mutable_orientation()->set_x(sr * cp * cy - cr * sp * sy);
		req.mutable_orientation()->set_y(cr * sp * cy + sr * cp * sy);
		req.mutable_orientation()->set_z(cr * cp * sy - sr * sp * cy);

		if(bWait){
			gz::msgs::Boolean rep;
			bool bResult = false;
			if(!gzNode.Request(sSrvPose, req, 1000, rep, bResult) || !bResult || !rep.data())
				RCLCPP_WARN(this->get_logger(), "set_pose of %s failed", sModel.c_str());
			return;
		}

		bInFlight = true;
		std::function<void(const gz::msgs::Boolean&, const bool)> cb =
			[this](const gz::msgs::Boolean&, const bool){
				bInFlight = false;
			};
		if(!gzNode.Request(sSrvPose, req, cb))
			bInFlight = false;
	}

	/*
	*
	* Pose of the model from gz
	*
	*/

	void terrain_poseCallback(const gz::msgs::Pose_V& msg){
		for(int i = 0; i < msg.pose_size(); i++){
			if(msg.pose(i).name() == sModel){
				terrain_update(msg.pose(i), msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9);
				int tier = -1;
				{
					std::lock_guard<std::mutex> lock(mtx);
					tier = i32PubTier;
					i32PubTier = -1;
				}
				// The post callback sees the same tier and does nothing
				if(tier >= 0)
					set_parameter(rclcpp::Parameter("tier", tier));
				return;
			}
		}
	}

	void terrain_update(const gz::msgs::Pose& p, double f64Stamp){
		const double qw = p.orientation().w();
		const double qx = p.orientation().x();
		const double qy = p.orientation().y();
		const double qz = p.orientation().z();

		std::lock_guard<std::mutex> lock(mtx);
		const double x = p.position().x();
		const double y = p.position().y();
		const double yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));

		// Velocity from two poses, filtered a little
		if(bPoseSeen && f64Stamp > f64PrevStamp){
			const double dt = f64Stamp - f64PrevStamp;
			if(dt < 0.2){
				f64Vx = 0.5 * f64Vx + 0.5 * (x - f64X) / dt;
				f64Vy = 0.5 * f64Vy + 0.5 * (y - f64Y) / dt;
				f64Wz = 0.5 * f64Wz + 0.5 * terrain_wrap(yaw - f64Yaw) / dt;
			}
		}
		f64PrevStamp = f64Stamp;
		f64X = x;
		f64Y = y;
		f64Z = p.position().z();
		f64Yaw = yaw;
		f64Roll = std::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy));
		f64Pitch = std::asin(std::max(-1.0, std::min(1.0, 2.0 * (qw * qy - qz * qx))));
		bPoseSeen = true;

		// Right after a climb the measured pose is still the old one
		if(tClock::now() < tHoldUntil)
			return;

		// Tier follows the ramp ends
		if(terrain_inRamp(x, y)){
			int newTier = i32Tier;
			if(y >= f64RampYGround - 0.05)
				newTier = 0;
			else if(y <= f64RampYTop + 0.05)
				newTier = 1;
			if(newTier != i32Tier)
				terrain_setTier(newTier);
		}else{
			// Somebody placed the robot with set_pose (a
			// test), take the tier that fits its height
			const double zm = f64Z - f64BaseHeight;
			if(std::fabs(zm - terrain_floor(x, y, i32Tier).z) > 0.06){
				for(int t = 0; t < 3; t++){
					if(std::fabs(zm - terrain_floor(x, y, t).z) < 0.04){
						terrain_setTier(t);
						break;
					}
				}
			}
		}

		const tFloor f = terrain_floor(x, y, i32Tier);
		double roll, pitch;
		terrain_tilt(f, yaw, roll, pitch);
		const double zWanted = f.z + f64BaseHeight;
		if(std::fabs(f64Z - zWanted) <= f64ZTol && std::fabs(f64Roll - roll) <= f64AngleTol && std::fabs(f64Pitch - pitch) <= f64AngleTol)
			return;

		const tClock::time_point now = tClock::now();
		if(bInFlight || std::chrono::duration<double>(now - tLastSend).count() < f64MinPeriod)
			return;
		tLastSend = now;

		// set_pose is applied a little later, send where the robot will be then
		terrain_sendPose(x + f64Vx * f64Latency, y + f64Vy * f64Latency, zWanted, roll, pitch, yaw + f64Wz * f64Latency, false);
	}

	// Keep the parameter equal to the tier we track (written outside the lock, no climb)
	void terrain_setTier(int tier){
		i32Tier = tier;
		i32PubTier = tier;
	}

};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto terrain {std::make_shared<br_rbc_gz_terrain>()};
	rclcpp::spin(terrain);
	rclcpp::shutdown();
}
