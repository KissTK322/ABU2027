// BR Gazebo bridge, shows the BR autonomy in gz sim (kinematic viewer)
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

// tf2 lib
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// RViz fallback
#include <visualization_msgs/msg/marker_array.hpp>

// BR messages and field
#include "br_interfaces/msg/world_state.hpp"
#include "br_interfaces/msg/transfer_area_state.hpp"
#include "br_core/field_spec.hpp"

// gz transport
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/physics.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/transport/Node.hh>

#define LOOP_TIME_MIL 50 // 50 millisec -> 20Hz
#define BLOCK_TIME_MIL 100 // gz create / remove loop
#define MARKER_TIME_MIL 200 // RViz markers

#define EARTH_SIZE 0.35 // m
#define SKY_SIZE 0.20 // m

class br_rbc_gz_bridge : public rclcpp::Node{

	public:

	br_rbc_gz_bridge() : Node("br_gz_bridge"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz bridge..."
		);

		declare_parameter("world", "abu_2027");
		get_parameter("world", sWorld);

		declare_parameter("model", "br");
		get_parameter("model", sModel);

		declare_parameter("team", "blue");
		get_parameter("team", sTeam);

		declare_parameter("map_frame_id", "map");
		get_parameter("map_frame_id", sMapFrame);

		declare_parameter("robot_frame_id", "base_link");
		get_parameter("robot_frame_id", sBaseFrame);

		// tf z = tier + this (the fake tracker value), gz model origin = tier + the model value
		declare_parameter("tracker_base_link_height", 0.5);
		get_parameter("tracker_base_link_height", f64TrackerHeight);

		declare_parameter("model_base_link_height", 0.5);
		get_parameter("model_base_link_height", f64ModelHeight);

		declare_parameter("physics_step", 0.02); // 0 = leave the world physics as it is
		get_parameter("physics_step", f64PhysicsStep);

		declare_parameter("markers", false); // RViz boxes, for a PC where the gz GUI does not render
		get_parameter("markers", bMarkers);

		// false: the physics moves the model (br_drive_gz), this node only handles the blocks
		declare_parameter("follow_pose", true);
		get_parameter("follow_pose", bFollowPose);

		std::string sField;
		declare_parameter("field_yaml", "");
		get_parameter("field_yaml", sField);
		if(sField.empty())
			sField = ament_index_cpp::get_package_share_directory("br_core") + "/config/field_2027.yaml";
		const br::Team team = br::parseTeam(sTeam);
		spec = std::make_unique<br::FieldSpec>(br::FieldSpec::load(sField, team));
		bBlue = (team == br::Team::Blue);

		bridge_initBlocks();

		tfBuffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
		tfListener = std::make_unique<tf2_ros::TransformListener>(*tfBuffer);

		// Sub
		subWorld =
			create_subscription<br_interfaces::msg::WorldState>(
				"/br/world",
				rclcpp::QoS(1).reliable().transient_local(),
				std::bind(&br_rbc_gz_bridge::bridge_worldCallback, this, std::placeholders::_1)
			);
		subTransfer =
			create_subscription<br_interfaces::msg::TransferAreaState>(
				"/br/transfer_area",
				rclcpp::SensorDataQoS().keep_last(2),
				std::bind(&br_rbc_gz_bridge::bridge_transferCallback, this, std::placeholders::_1)
			);

		// Pub
		if(bMarkers){
			pubMarkers = create_publisher<visualization_msgs::msg::MarkerArray>("/br/gz_markers", 1);
			timerMarkers = create_wall_timer(
				std::chrono::milliseconds(MARKER_TIME_MIL),
				std::bind(&br_rbc_gz_bridge::bridge_markerTick, this)
			);
		}

		sSrvPose = "/world/" + sWorld + "/set_pose";
		sSrvCreate = "/world/" + sWorld + "/create";
		sSrvRemove = "/world/" + sWorld + "/remove";
		sSrvPhysics = "/world/" + sWorld + "/set_physics";

		timerPose = create_wall_timer(
			std::chrono::milliseconds(LOOP_TIME_MIL),
			std::bind(&br_rbc_gz_bridge::bridge_poseTick, this)
		);
		timerBlocks = create_wall_timer(
			std::chrono::milliseconds(BLOCK_TIME_MIL),
			std::bind(&br_rbc_gz_bridge::bridge_blockTick, this)
		);

		RCLCPP_INFO(
			this->get_logger(),
			"BR gz bridge started! world %s, model %s, team %s",
			sWorld.c_str(),
			sModel.c_str(),
			sTeam.c_str()
		);
	}

	private:

	/* PARAMETERS */
	std::string sWorld;
	std::string sModel;
	std::string sTeam;
	std::string sMapFrame;
	std::string sBaseFrame;
	double f64TrackerHeight = 0.5;
	double f64ModelHeight = 0.5;
	double f64PhysicsStep = 0.02;
	bool bMarkers = false;
	bool bFollowPose = true;
	bool bBlue = true;

	std::unique_ptr<br::FieldSpec> spec;

	// Pub
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubMarkers;

	// Sub
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;
	rclcpp::Subscription<br_interfaces::msg::TransferAreaState>::SharedPtr subTransfer;

	std::unique_ptr<tf2_ros::Buffer> tfBuffer;
	std::unique_ptr<tf2_ros::TransformListener> tfListener;
	rclcpp::TimerBase::SharedPtr timerPose;
	rclcpp::TimerBase::SharedPtr timerBlocks;
	rclcpp::TimerBase::SharedPtr timerMarkers;

	gz::transport::Node gzNode;
	std::mutex mtx; // gz callbacks run on their own thread
	std::string sSrvPose;
	std::string sSrvCreate;
	std::string sSrvRemove;
	std::string sSrvPhysics;
	bool bGzReady = false;
	bool bPhysicsDone = false;
	bool bBrExists = false;

	// Last sent robot pose
	double f64LastX = 1e9;
	double f64LastY = 1e9;
	double f64LastZ = 1e9;
	double f64LastYaw = 1e9;
	double f64RobotX = 0.0;
	double f64RobotY = 0.0;
	double f64RobotZ = 0.0;
	double f64RobotYaw = 0.0;
	bool bRobotSeen = false;

	// One entity of the field, the world has it (bSpawned) or should have it (bWanted)
	typedef struct{
		std::string name;
		std::string model; // earth_red, earth_blue, sky_block
		double x;
		double y;
		double z;
		bool flip; // sky block, blue half up
		double size;
		bool bWanted;
		bool bSpawned;
		bool bPending;
		int i32Fails;
	}tBlock;

	std::map<std::string, tBlock> mapBlocks;
	std::vector<std::string> vStorageOrder; // earth of our team, top layer first
	std::vector<std::string> vSkyOrder;
	size_t storageNext = 0;
	size_t skyNext = 0;

	// Transfer Area, slot index -> block name, empty = free
	std::vector<std::string> vSlots = std::vector<std::string>(8);
	uint32_t u32TransferCount = 0;
	uint8_t u8LastTrEarth = 0;
	uint8_t u8LastTrSky = 0;
	bool bTrSeen = false;

	/*
	*
	* Block list
	*
	*/

	void bridge_addBlock(const std::string& name, const std::string& model, double x, double y, double z,
		bool flip, double size, bool wanted, bool spawned){
		tBlock b;
		b.name = name;
		b.model = model;
		b.x = x;
		b.y = y;
		b.z = z;
		b.flip = flip;
		b.size = size;
		b.bWanted = wanted;
		b.bSpawned = spawned;
		b.bPending = false;
		b.i32Fails = 0;
		mapBlocks[name] = b;
	}

	// The blocks that the world file already has
	void bridge_initBlocks(){
		const double sign = bBlue ? 1.0 : -1.0;
		for(int layer = 1; layer >= 0; layer--){
			for(int col = 0; col < 5; col++){
				for(int row = 0; row < 2; row++){
					const std::string name = "earth_" + sTeam + "_" + std::to_string(col) + "_" + std::to_string(row) + "_" + std::to_string(layer);
					bridge_addBlock(
						name, "earth_" + sTeam,
						sign * (3.70 + 0.4 * col), 4.7 + 0.5 * row, 0.175 + 0.35 * layer,
						false, EARTH_SIZE, true, true
					);
					vStorageOrder.push_back(name);
				}
			}
		}
		for(int r = 1; r <= 5; r++){
			for(int c = 1; c <= 5; c++){
				if((r + c) % 2 != 0 || (r == 3 && c == 3)) continue;
				const std::string name = "sky_r" + std::to_string(r) + "c" + std::to_string(c);
				bridge_addBlock(
					name, "sky_block",
					(c - 3) * 0.2, -4.25 + (3 - r) * 0.2, 0.1,
					false, SKY_SIZE, true, true
				);
				vSkyOrder.push_back(name);
			}
		}
	}

	void bridge_want(const std::string& name, bool wanted){
		auto it = mapBlocks.find(name);
		if(it != mapBlocks.end())
			it->second.bWanted = wanted;
	}

	/*
	*
	* Robot pose
	*
	*/

	void bridge_poseTick(){
		geometry_msgs::msg::TransformStamped tf;
		try{
			tf = tfBuffer->lookupTransform(sMapFrame, sBaseFrame, tf2::TimePointZero);
		}catch(const tf2::TransformException&){
			return;
		}
		const auto& q = tf.transform.rotation;
		f64RobotX = tf.transform.translation.x;
		f64RobotY = tf.transform.translation.y;
		f64RobotZ = tf.transform.translation.z - f64TrackerHeight + f64ModelHeight;
		f64RobotYaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
		bRobotSeen = true;

		if(!bGzReady && !bridge_checkReady())
			return;

		if(!bFollowPose)
			return;

		std::unique_lock<std::mutex> lock(mtx);
		const double dxy = std::hypot(f64RobotX - f64LastX, f64RobotY - f64LastY);
		const double dz = std::fabs(f64RobotZ - f64LastZ);
		const double dyaw = std::fabs(f64RobotYaw - f64LastYaw);
		const bool bSame = dxy < 0.002 && dz < 0.002 && dyaw < 0.002 && bBrExists;
		lock.unlock();
		if(bSame)
			return;

		gz::msgs::Pose req;
		req.set_name(sModel);
		req.mutable_position()->set_x(f64RobotX);
		req.mutable_position()->set_y(f64RobotY);
		req.mutable_position()->set_z(f64RobotZ);
		req.mutable_orientation()->set_x(0.0);
		req.mutable_orientation()->set_y(0.0);
		req.mutable_orientation()->set_z(std::sin(f64RobotYaw / 2.0));
		req.mutable_orientation()->set_w(std::cos(f64RobotYaw / 2.0));
		const double x = f64RobotX, y = f64RobotY, z = f64RobotZ, yaw = f64RobotYaw;
		std::function<void(const gz::msgs::Boolean&, const bool)> cb =
			[this, x, y, z, yaw](const gz::msgs::Boolean& rep, const bool ok){
				std::lock_guard<std::mutex> lockCb(mtx);
				if(ok && rep.data()){
					f64LastX = x;
					f64LastY = y;
					f64LastZ = z;
					f64LastYaw = yaw;
					if(!bBrExists){
						bBrExists = true;
						RCLCPP_INFO(this->get_logger(), "Model %s found, following the robot pose", sModel.c_str());
					}
				}
			};
		gzNode.Request(sSrvPose, req, cb);
	}

	// True when the world services are advertised
	bool bridge_checkReady(){
		std::vector<std::string> services;
		gzNode.ServiceList(services);
		bool bPose = false;
		bool bCreate = false;
		bool bRemove = false;
		for(const auto& s : services){
			if(s == sSrvPose) bPose = true;
			if(s == sSrvCreate) bCreate = true;
			if(s == sSrvRemove) bRemove = true;
		}
		if(!(bPose && bCreate && bRemove))
			return false;
		bGzReady = true;
		RCLCPP_INFO(this->get_logger(), "Gazebo world %s is up", sWorld.c_str());
		if(f64PhysicsStep > 0.0 && !bPhysicsDone){
			bPhysicsDone = true;
			gz::msgs::Physics req;
			req.set_max_step_size(f64PhysicsStep);
			req.set_real_time_factor(1.0);
			std::function<void(const gz::msgs::Boolean&, const bool)> cb =
				[this](const gz::msgs::Boolean&, const bool ok){
					if(!ok)
						RCLCPP_WARN(this->get_logger(), "Could not set the physics step");
				};
			gzNode.Request(sSrvPhysics, req, cb);
		}
		return true;
	}

	/*
	*
	* Blocks, create and remove
	*
	*/

	void bridge_blockTick(){
		if(!bGzReady){
			bridge_checkReady();
			return;
		}
		std::lock_guard<std::mutex> lock(mtx);
		int sent = 0;
		for(auto& kv : mapBlocks){
			tBlock& b = kv.second;
			if(b.bPending || sent >= 4 || b.i32Fails > 20)
				continue;
			if(b.bWanted && !b.bSpawned){
				bridge_sendCreate(b);
				sent++;
			}else if(!b.bWanted && b.bSpawned){
				bridge_sendRemove(b);
				sent++;
			}
		}
	}

	void bridge_sendCreate(tBlock& b){
		gz::msgs::EntityFactory req;
		req.set_sdf_filename("model://" + b.model);
		req.set_name(b.name);
		req.mutable_pose()->mutable_position()->set_x(b.x);
		req.mutable_pose()->mutable_position()->set_y(b.y);
		req.mutable_pose()->mutable_position()->set_z(b.z);
		if(b.flip){
			req.mutable_pose()->mutable_orientation()->set_x(1.0);
			req.mutable_pose()->mutable_orientation()->set_w(0.0);
		}
		req.set_allow_renaming(false);
		b.bPending = true;
		const std::string name = b.name;
		std::function<void(const gz::msgs::Boolean&, const bool)> cb =
			[this, name](const gz::msgs::Boolean& rep, const bool ok){
				std::lock_guard<std::mutex> lock(mtx);
				auto it = mapBlocks.find(name);
				if(it == mapBlocks.end())
					return;
				it->second.bPending = false;
				if(ok && rep.data()){
					it->second.bSpawned = true;
					it->second.i32Fails = 0;
					RCLCPP_INFO(this->get_logger(), "Created %s", name.c_str());
				}else{
					it->second.i32Fails++;
					RCLCPP_WARN(this->get_logger(), "Could not create %s", name.c_str());
				}
			};
		if(!gzNode.Request(sSrvCreate, req, cb))
			b.bPending = false;
	}

	void bridge_sendRemove(tBlock& b){
		gz::msgs::Entity req;
		req.set_name(b.name);
		req.set_type(gz::msgs::Entity::MODEL);
		b.bPending = true;
		const std::string name = b.name;
		std::function<void(const gz::msgs::Boolean&, const bool)> cb =
			[this, name](const gz::msgs::Boolean& rep, const bool ok){
				std::lock_guard<std::mutex> lock(mtx);
				auto it = mapBlocks.find(name);
				if(it == mapBlocks.end())
					return;
				it->second.bPending = false;
				if(ok && rep.data()){
					it->second.bSpawned = false;
					it->second.i32Fails = 0;
					RCLCPP_INFO(this->get_logger(), "Removed %s", name.c_str());
				}else{
					it->second.i32Fails++;
					RCLCPP_WARN(this->get_logger(), "Could not remove %s", name.c_str());
				}
			};
		if(!gzNode.Request(sSrvRemove, req, cb))
			b.bPending = false;
	}

	/*
	*
	* Placed blocks from /br/world
	*
	*/

	void bridge_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg){
		std::lock_guard<std::mutex> lock(mtx);
		for(const auto& s : msg->spots){
			const br::PoiSpec* poi = spec->findPoi(s.id);
			if(!poi)
				continue;
			const double tierZ = spec->tier(static_cast<br::Tier>(std::min<uint8_t>(s.tier, 2))).z;
			double z = tierZ;
			for(size_t k = 0; k < 3; k++){
				const uint8_t type = s.layer_type[k];
				const std::string key = s.id + "_" + std::to_string(k);
				auto cur = mapPlaced.find(key);
				if(type == 0){
					if(cur != mapPlaced.end()){
						bridge_want(cur->second, false);
						mapPlaced.erase(cur);
					}
					continue;
				}
				const double size = (type == 1) ? EARTH_SIZE : SKY_SIZE;
				const bool bBlueLayer = (s.layer_team[k] == 1);
				const std::string model = (type == 1) ? (bBlueLayer ? "earth_blue" : "earth_red") : "sky_block";
				const bool flip = (type == 2 && bBlueLayer);
				if(cur != mapPlaced.end()){
					const tBlock& old = mapBlocks.at(cur->second);
					if(old.model == model && old.flip == flip){
						z += size;
						continue;
					}
					bridge_want(cur->second, false);
				}
				// New layer (or another colour): a new entity with a new name
				const std::string name = "placed_" + key + "_" + std::to_string(++u32PlaceCount);
				bridge_addBlock(name, model, poi->pose.x, poi->pose.y, z + size / 2.0, flip, size, true, false);
				mapPlaced[key] = name;
				RCLCPP_INFO(this->get_logger(), "Place %s at %s layer %zu", model.c_str(), s.id.c_str(), k);
				z += size;
			}
		}
	}

	std::map<std::string, std::string> mapPlaced; // spot_layer -> block name
	uint32_t u32PlaceCount = 0;

	/*
	*
	* Transfer Area from the fake TR
	*
	*/

	void bridge_slotPose(size_t slot, double& x, double& y, double& z0){
		const br::PoiSpec* poi = spec->findPoi("transfer");
		const double cx = poi ? poi->pose.x : (bBlue ? 3.5 : -3.5);
		const double cy = poi ? poi->pose.y : -1.3;
		const double tierZ = spec->tier(br::Tier::L1).z;
		x = cx + ((slot % 2) ? 0.2 : -0.2);
		y = cy + (((slot / 2) % 2) ? 0.2 : -0.2);
		z0 = tierZ + ((slot / 4) ? EARTH_SIZE : 0.0);
	}

	// Free slot or -1
	int bridge_freeSlot(){
		for(size_t i = 0; i < vSlots.size(); i++)
			if(vSlots[i].empty())
				return static_cast<int>(i);
		return -1;
	}

	size_t bridge_countSlots(const std::string& model){
		size_t n = 0;
		for(const auto& name : vSlots){
			if(name.empty()) continue;
			if(mapBlocks.at(name).model == model)
				n++;
		}
		return n;
	}

	void bridge_transferAdd(bool earth){
		const int slot = bridge_freeSlot();
		if(slot < 0)
			return;
		double x, y, z0;
		bridge_slotPose(static_cast<size_t>(slot), x, y, z0);
		const double size = earth ? EARTH_SIZE : SKY_SIZE;
		const std::string model = earth ? ("earth_" + sTeam) : "sky_block";
		const std::string name = std::string("tr_") + (earth ? "earth_" : "sky_") + std::to_string(++u32TransferCount);
		bridge_addBlock(name, model, x, y, z0 + size / 2.0, false, size, true, false);
		vSlots[static_cast<size_t>(slot)] = name;

		// The TR took this block from its storage or from the Sky grid
		std::vector<std::string>& order = earth ? vStorageOrder : vSkyOrder;
		size_t& next = earth ? storageNext : skyNext;
		if(next < order.size())
			bridge_want(order[next++], false);
	}

	// Remove the newest block of one type
	void bridge_transferRemove(bool earth){
		const std::string model = earth ? ("earth_" + sTeam) : "sky_block";
		for(size_t i = vSlots.size(); i-- > 0;){
			if(vSlots[i].empty()) continue;
			if(mapBlocks.at(vSlots[i]).model != model) continue;
			bridge_want(vSlots[i], false);
			vSlots[i].clear();
			return;
		}
	}

	void bridge_transferCallback(const br_interfaces::msg::TransferAreaState::SharedPtr msg){
		std::lock_guard<std::mutex> lock(mtx);
		// A pick from the Transfer Area takes the block away, a delivery adds one
		while(bridge_countSlots("earth_" + sTeam) < msg->n_earth){
			const size_t before = bridge_countSlots("earth_" + sTeam);
			bridge_transferAdd(true);
			if(bridge_countSlots("earth_" + sTeam) == before) break;
		}
		while(bridge_countSlots("earth_" + sTeam) > msg->n_earth)
			bridge_transferRemove(true);
		while(bridge_countSlots("sky_block") < msg->n_sky){
			const size_t before = bridge_countSlots("sky_block");
			bridge_transferAdd(false);
			if(bridge_countSlots("sky_block") == before) break;
		}
		while(bridge_countSlots("sky_block") > msg->n_sky)
			bridge_transferRemove(false);
	}

	/*
	*
	* RViz fallback
	*
	*/

	void bridge_markerTick(){
		std::lock_guard<std::mutex> lock(mtx);
		visualization_msgs::msg::MarkerArray arr;
		int id = 0;
		auto base = [&](const std::string& ns){
			visualization_msgs::msg::Marker m;
			m.header.frame_id = sMapFrame;
			m.header.stamp = now();
			m.ns = ns;
			m.id = id++;
			m.type = visualization_msgs::msg::Marker::CUBE;
			m.action = visualization_msgs::msg::Marker::ADD;
			m.pose.orientation.w = 1.0;
			m.color.a = 1.0;
			return m;
		};
		// Robot box (the body sits on the tier floor)
		if(bRobotSeen){
			auto m = base("robot");
			m.id = 0;
			m.scale.x = 0.7;
			m.scale.y = 0.7;
			m.scale.z = 0.4;
			m.pose.position.x = f64RobotX;
			m.pose.position.y = f64RobotY;
			m.pose.position.z = f64RobotZ - f64ModelHeight + 0.02 + 0.2;
			m.pose.orientation.z = std::sin(f64RobotYaw / 2.0);
			m.pose.orientation.w = std::cos(f64RobotYaw / 2.0);
			m.color.r = 0.55;
			m.color.g = 0.58;
			m.color.b = 0.62;
			arr.markers.push_back(m);
		}
		id = 1;
		for(const auto& kv : mapBlocks){
			const tBlock& b = kv.second;
			if(!b.bWanted)
				continue;
			auto m = base("blocks");
			m.scale.x = b.size;
			m.scale.y = b.size;
			m.scale.z = b.size;
			m.pose.position.x = b.x;
			m.pose.position.y = b.y;
			m.pose.position.z = b.z;
			if(b.model == "earth_red"){
				m.color.r = 0.77; m.color.g = 0.21; m.color.b = 0.15;
			}else if(b.model == "earth_blue"){
				m.color.r = 0.19; m.color.g = 0.23; m.color.b = 0.59;
			}else{
				m.color.r = 0.6; m.color.g = 0.3; m.color.b = 0.6;
			}
			arr.markers.push_back(m);
		}
		pubMarkers->publish(arr);
	}
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto brGzBridge {std::make_shared<br_rbc_gz_bridge>()};
	rclcpp::spin(brGzBridge);
	rclcpp::shutdown();
}
