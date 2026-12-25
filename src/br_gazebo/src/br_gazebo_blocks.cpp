// BR Gazebo blocks, robot model plugin, shows the blocks and Mustika of the match
// The blocks of the world file are moved: storage -> Transfer Area -> robot -> spot.
// Nothing is created or removed
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <functional>
#include <map>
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
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

// BR messages and field
#include "br_interfaces/msg/world_state.hpp"
#include "br_interfaces/msg/transfer_area_state.hpp"
#include "br_core/field_spec.hpp"

#define EARTH_SIZE			0.35	// m
#define SKY_SIZE			0.20	// m
#define MUSTIKA_R			0.105	// m, ball of 0.21 m
#define MUSTIKA_PILLAR_H	0.5		// m, mustika_pillar_h of field_2027.yaml
#define CENTRAL_PILLAR_H	0.8		// m, central_pillar_h on the L2 floor
#define CARRY_X				0.225	// m, carried blocks in front of the mast (placeholder)
#define CARRY_Z				0.376	// m, over the floor, top of the lowest arm (placeholder)
#define TRANSFER_D			0.2		// m, the 4 stacks of the Transfer Area are at +-this
#define RAMP_Y_GROUND		2.7		// m, ramp_y_ground of br_gazebo_terrain
#define RAMP_Y_TOP			-0.8	// m, ramp_y_top of br_gazebo_terrain
#define HIDE_Z				-5.0	// m, a block that is nowhere
#define STORAGE_WAIT_SEC	1.0		// s, then a block comes from the storage
#define REPEAT_SEC			0.5		// s, a new pose is sent again for this time

typedef ignition::math::Pose3d tPose3;

// One block of the world file
struct tBlock{
	gazebo::physics::ModelPtr model;
	bool bStorage = true;	// still at its start place
	bool bUsed = false;		// shown in a place
};

// One place that must show a block
struct tPlace{
	std::string kind;		// earth_blue, earth_red, sky
	bool bFlip = false;		// sky block, blue half up
	int i32Carry = -1;		// on the robot, 0 lower, 1 upper, -1 fixed
	bool bOpponent = false;	// carried by the opponent
	bool bFromStorage = false;
	tPose3 pose;
	int i32Block = -1;		// index in the list of this kind
	double f64Since = -1.0;	// sim time of the wish
};

// A block that moved a short time ago
struct tRepeat{
	gazebo::physics::ModelPtr model;
	tPose3 pose;
	double f64End;
};

class br_rbc_gazebo_blocks : public gazebo::ModelPlugin{

	public:

	~br_rbc_gazebo_blocks() override{
		conUpdate.reset();
		if(executor) executor->cancel();
		if(thSpin.joinable()) thSpin.join();
	}

	void Load(gazebo::physics::ModelPtr m, sdf::ElementPtr sdf) override{
		if(!rclcpp::ok()){
			gzerr << "br_gazebo_blocks: ROS is not running, start gzserver with libgazebo_ros_init.so\n";
			return;
		}
		robot = m;
		sTeam = sdf->Get<std::string>("team", "blue").first;
		f64BaseHeight = sdf->Get<double>("base_link_height", 0.5).first;
		const br::Team team = br::parseTeam(sTeam);
		bBlue = (team == br::Team::Blue);
		spec = std::make_unique<br::FieldSpec>(br::FieldSpec::load(
			ament_index_cpp::get_package_share_directory("br_core") + "/config/field_2027.yaml", team
		));

		node = std::make_shared<rclcpp::Node>("br_gazebo_blocks");
		RCLCPP_INFO(node->get_logger(), "Robot Club Engineering KMITL : Starting BR Gazebo blocks...");
		blocks_find();
		subWorld = node->create_subscription<br_interfaces::msg::WorldState>(
			"/br/world", rclcpp::QoS(1).reliable().transient_local(),
			std::bind(&br_rbc_gazebo_blocks::blocks_worldCallback, this, std::placeholders::_1)
		);
		subTransfer = node->create_subscription<br_interfaces::msg::TransferAreaState>(
			"/br/transfer_area", rclcpp::SensorDataQoS().keep_last(2),
			std::bind(&br_rbc_gazebo_blocks::blocks_transferCallback, this, std::placeholders::_1)
		);
		// The other team, only with br_opponent
		subOppWorld = node->create_subscription<br_interfaces::msg::WorldState>(
			"/br_opp/world", rclcpp::QoS(1).reliable().transient_local(),
			std::bind(&br_rbc_gazebo_blocks::blocks_oppWorldCallback, this, std::placeholders::_1)
		);
		subOppPose = node->create_subscription<geometry_msgs::msg::PoseStamped>(
			"/br_opp/pose", rclcpp::QoS(5),
			std::bind(&br_rbc_gazebo_blocks::blocks_oppPoseCallback, this, std::placeholders::_1)
		);
		executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
		executor->add_node(node);
		thSpin = std::thread([this](){ executor->spin(); });
		// WorldUpdateEnd: the robot has its new pose, the carried blocks are not late
		conUpdate = gazebo::event::Events::ConnectWorldUpdateEnd(std::bind(&br_rbc_gazebo_blocks::blocks_update, this));
	}

	private:

	// Blocks of the world file, in the order the TR takes them
	void blocks_find(){
		const auto world = robot->GetWorld();
		for(const std::string team : {"blue", "red"}){
			for(int layer = 1; layer >= 0; layer--){
				for(int col = 0; col < 5; col++){
					for(int row = 0; row < 2; row++) blocks_addModel(
						"earth_" + team, "earth_" + team + "_" + std::to_string(col) + "_" + std::to_string(row) + "_" + std::to_string(layer)
					);
				}
			}
		}
		for(int r = 1; r <= 5; r++){
			for(int c = 1; c <= 5; c++){
				if((r + c) % 2 == 0 && !(r == 3 && c == 3))
					blocks_addModel("sky", "sky_r" + std::to_string(r) + "c" + std::to_string(c));
			}
		}
		mustika = world->ModelByName("mustika");
		if(!mustika) RCLCPP_WARN(node->get_logger(), "No model mustika in the world");
		RCLCPP_INFO(
			node->get_logger(), "BR Gazebo blocks started! %zu blue, %zu red, %zu sky, team %s",
			mapBlocks["earth_blue"].size(), mapBlocks["earth_red"].size(), mapBlocks["sky"].size(), sTeam.c_str()
		);
	}

	void blocks_addModel(const std::string& kind, const std::string& name){
		tBlock b;
		b.model = robot->GetWorld()->ModelByName(name);
		if(b.model) mapBlocks[kind].push_back(b);
		else RCLCPP_WARN(node->get_logger(), "No model %s in the world", name.c_str());
	}

	/*
	*
	* ROS thread, which places show a block
	*
	*/

	void blocks_want(const std::string& key, const tPlace& p){
		auto it = mapPlaces.find(key);
		if(it != mapPlaces.end()){
			if(it->second.kind == p.kind && it->second.bFlip == p.bFlip) return;
			blocks_drop(key);
		}
		mapPlaces[key] = p;
	}

	void blocks_drop(const std::string& key){
		auto it = mapPlaces.find(key);
		if(it == mapPlaces.end()) return;
		if(it->second.i32Block >= 0) mapBlocks[it->second.kind][it->second.i32Block].bUsed = false;
		mapPlaces.erase(it);
		bHide = true;
	}

	void blocks_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg){
		std::lock_guard<std::mutex> lock(mtx);
		bMustikaCarried = msg->carrying_mustika || msg->mustika_state == 2;
		u8Mustika = msg->mustika_state;

		// Robot first, a placed block is the one that it carried
		blocks_carry("carry_", *msg, bBlue, false);
		msgWorld = msg;
		blocks_spots();
	}

	void blocks_oppWorldCallback(const br_interfaces::msg::WorldState::SharedPtr msg){
		std::lock_guard<std::mutex> lock(mtx);
		const std::string kind = bBlue ? "earth_red" : "earth_blue";
		blocks_carry("opp_carry_", *msg, !bBlue, true);
		blocks_transfer("opp_tr_", kind, msg->transfer_earth, EARTH_SIZE);
		blocks_transfer("opp_tr_", "sky", msg->transfer_sky, SKY_SIZE);
		blocks_settle("opp_tr_");
		msgOppWorld = msg;
		blocks_spots();
	}

	void blocks_oppPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
		std::lock_guard<std::mutex> lock(mtx);
		const double x = msg->pose.position.x, y = msg->pose.position.y;
		// Floor under it: ground, ramp (tilted), L1 or L2, like br_gazebo_terrain
		double z = 0.0, tilt = 0.0;
		if(std::fabs(x) < 1.5 && std::fabs(y) < 1.5 && msgOppWorld && msgOppWorld->br_tier == 2) z = spec->tier(br::Tier::L2).z;
		else if(std::fabs(x) < 3.0 && std::fabs(y) < 3.0) z = spec->tier(br::Tier::L1).z;
		else if(std::fabs(x) < 4.0 && y > -1.8 && y < RAMP_Y_GROUND){
			const double l1 = spec->tier(br::Tier::L1).z;
			z = l1 * std::min(1.0, (RAMP_Y_GROUND - y) / (RAMP_Y_GROUND - RAMP_Y_TOP));
			if(y > RAMP_Y_TOP) tilt = -std::atan(l1 / (RAMP_Y_GROUND - RAMP_Y_TOP));
		}
		const double yaw = 2.0 * std::atan2(msg->pose.orientation.z, msg->pose.orientation.w);
		oppPose = tPose3(
			ignition::math::Vector3d(x, y, z + f64BaseHeight),
			ignition::math::Quaterniond(tilt, 0.0, 0.0) * ignition::math::Quaterniond(0.0, 0.0, yaw)
		);
		bOppPose = true;
	}

	void blocks_carry(const std::string& prefix, const br_interfaces::msg::WorldState& msg, bool blue, bool opponent){
		for(size_t slot = 0; slot < 2; slot++){
			const uint8_t type = slot < msg.carry.size() ? msg.carry[slot] : 0;
			const std::string key = prefix + std::to_string(slot);
			if(type != 1 && type != 2){
				blocks_drop(key);
				continue;
			}
			tPlace p;
			p.kind = type == 1 ? (blue ? "earth_blue" : "earth_red") : "sky";
			p.bFlip = type == 2 && blue;
			p.i32Carry = static_cast<int>(slot);
			p.bOpponent = opponent;
			blocks_want(key, p);
		}
	}

	// Both teams send all spots, the higher tower is the newer one
	void blocks_spots(){
		std::map<std::string, br_interfaces::msg::SpotState> spots;
		for(const auto& msg : {msgWorld, msgOppWorld}){
			if(!msg) continue;
			for(const auto& s : msg->spots){
				const auto it = spots.find(s.id);
				if(it == spots.end() || s.height > it->second.height) spots[s.id] = s;
			}
		}
		for(const auto& kv : spots){
			const auto& s = kv.second;
			const br::PoiSpec* poi = spec->findPoi(s.id);
			if(!poi) continue;
			double z = spec->tier(static_cast<br::Tier>(std::min<uint8_t>(s.tier, 2))).z;
			for(size_t k = 0; k < 3; k++){
				const uint8_t type = s.layer_type[k];
				const std::string key = s.id + "_" + std::to_string(k);
				if(type == 0){
					blocks_drop(key);
					continue;
				}
				const double size = type == 1 ? EARTH_SIZE : SKY_SIZE;
				tPlace p;
				p.kind = type == 2 ? "sky" : (s.layer_team[k] == 1 ? "earth_blue" : "earth_red");
				p.bFlip = type == 2 && s.layer_team[k] == 1;
				p.pose = blocks_fixed(poi->pose.x, poi->pose.y, z + size / 2.0, p.bFlip);
				blocks_want(key, p);
				z += size;
			}
		}
	}

	void blocks_transferCallback(const br_interfaces::msg::TransferAreaState::SharedPtr msg){
		std::lock_guard<std::mutex> lock(mtx);
		blocks_transfer("tr_", "earth_" + sTeam, msg->n_earth, EARTH_SIZE);
		blocks_transfer("tr_", "sky", msg->n_sky, SKY_SIZE);
		blocks_settle("tr_");
	}

	// 8 slots, 4 stacks of 2. The stacks far from the robot fill first, it stands
	// close to the others. A pick takes the newest block of its kind
	void blocks_transfer(const std::string& prefix, const std::string& kind, int want, double size){
		int have = 0;
		for(int i = 0; i < 8; i++) have += blocks_slotKind(prefix, i) == kind;
		for(int i = 7; i >= 0 && have > want; i--){
			if(blocks_slotKind(prefix, i) != kind) continue;
			blocks_drop(prefix + std::to_string(i));
			have--;
		}
		const br::PoiSpec* poi = spec->findPoi("transfer");
		for(int i = 0; poi && i < 8 && have < want; i++){
			if(!blocks_slotKind(prefix, i).empty()) continue;
			tPlace p;
			p.kind = kind;
			p.bFromStorage = true;
			// The area of the opponent is mirrored in x
			const double x = prefix == "tr_" ? poi->pose.x : -poi->pose.x;
			const double out = x > 0.0 ? TRANSFER_D : -TRANSFER_D;
			p.pose = blocks_fixed(
				x + (i < 4 ? out : -out), poi->pose.y + ((i % 2) ? TRANSFER_D : -TRANSFER_D),
				spec->tier(br::Tier::L1).z + size / 2.0, false
			);
			blocks_want(prefix + std::to_string(i), p);
			have++;
		}
	}

	// Slots 0 1 4 5 are on the floor, 2 3 6 7 on top of them. An upper block
	// lies on the one below, or on the floor when that one is gone
	void blocks_settle(const std::string& prefix){
		for(int i : {2, 3, 6, 7}){
			const auto up = mapPlaces.find(prefix + std::to_string(i));
			if(up == mapPlaces.end()) continue;
			const std::string low = blocks_slotKind(prefix, i - 2);
			const double z = spec->tier(br::Tier::L1).z + (low.empty() ? 0.0 : blocks_size(low));
			up->second.pose.Pos().Z(z + blocks_size(up->second.kind) / 2.0);
		}
	}

	static double blocks_size(const std::string& kind){
		return kind == "sky" ? SKY_SIZE : EARTH_SIZE;
	}

	std::string blocks_slotKind(const std::string& prefix, int i) const{
		const auto it = mapPlaces.find(prefix + std::to_string(i));
		return it == mapPlaces.end() ? "" : it->second.kind;
	}

	static tPose3 blocks_fixed(double x, double y, double z, bool flip){
		return tPose3(x, y, z, flip ? M_PI : 0.0, 0.0, 0.0);
	}

	/*
	*
	* Physics thread, every step
	*
	*/

	void blocks_update(){
		std::lock_guard<std::mutex> lock(mtx);
		const double t = robot->GetWorld()->SimTime().Double();
		const tPose3 base = robot->WorldPose();
		double carryTop = CARRY_Z, oppTop = CARRY_Z;
		if(bOppPose){
			if(!opponent) opponent = robot->GetWorld()->ModelByName("br_opponent");
			if(opponent) blocks_move(opponent, oppPose);
		}
		for(auto& kv : mapPlaces){
			tPlace& p = kv.second;
			if(p.i32Carry >= 0){
				// carry_0 comes before carry_1 in the map, so this is one stack
				const double size = blocks_size(p.kind);
				double& top = p.bOpponent ? oppTop : carryTop;
				p.pose = blocks_onRobot(p.bOpponent ? oppPose : base, top + size / 2.0, p.bFlip);
				top += size;
			}
			if(p.i32Block < 0 && !blocks_take(kv.first, p, t)) continue;
			blocks_move(mapBlocks[p.kind][p.i32Block].model, p.pose);
		}
		// After the places took their blocks, the others go away
		if(bHide){
			bHide = false;
			for(auto& kv : mapBlocks){
				for(auto& b : kv.second) if(!b.bUsed && !b.bStorage) blocks_move(b.model, tPose3(0.0, 0.0, HIDE_Z, 0.0, 0.0, 0.0));
			}
		}
		if(mustika) blocks_move(mustika, blocks_mustikaPose(base, carryTop));
		blocks_repeat(t);
	}

	// A block for this place: one that was just dropped, else one of the storage
	bool blocks_take(const std::string& key, tPlace& p, double t){
		if(p.f64Since < 0.0) p.f64Since = t;
		auto& list = mapBlocks[p.kind];
		int best = -1;
		for(size_t i = 0; i < list.size() && best < 0; i++){
			if(!list[i].bUsed && list[i].bStorage == p.bFromStorage) best = static_cast<int>(i);
		}
		// The messages of the pick and of the carry list are not in order, so wait a little
		if(best < 0 && t - p.f64Since > STORAGE_WAIT_SEC){
			for(size_t i = 0; i < list.size() && best < 0; i++) if(!list[i].bUsed) best = static_cast<int>(i);
		}
		if(best < 0) return false;
		list[best].bUsed = true;
		list[best].bStorage = false;
		p.i32Block = best;
		RCLCPP_INFO(node->get_logger(), "%s -> %s", list[best].model->GetName().c_str(), key.c_str());
		return true;
	}

	tPose3 blocks_onRobot(const tPose3& base, double floorZ, bool flip) const{
		const ignition::math::Vector3d pos = base.Pos() + base.Rot().RotateVector({CARRY_X, 0.0, floorZ - f64BaseHeight});
		return tPose3(pos, base.Rot() * ignition::math::Quaterniond(flip ? M_PI : 0.0, 0.0, 0.0));
	}

	tPose3 blocks_mustikaPose(const tPose3& base, double carryTop) const{
		if(bMustikaCarried) return blocks_onRobot(base, carryTop + MUSTIKA_R, false);
		const char* id = u8Mustika == 0 ? "mustika_pillar" : (u8Mustika == 1 ? "transfer" : (u8Mustika == 3 ? "central_pillar" : ""));
		const br::PoiSpec* poi = spec->findPoi(id);
		double z = MUSTIKA_PILLAR_H + MUSTIKA_R;
		if(u8Mustika == 1) z = spec->tier(br::Tier::L1).z + MUSTIKA_R;
		if(u8Mustika == 3) z = spec->tier(br::Tier::L2).z + CENTRAL_PILLAR_H + MUSTIKA_R;
		if(!poi) return tPose3(0.0, 0.0, HIDE_Z, 0.0, 0.0, 0.0);
		return tPose3(poi->pose.x, poi->pose.y, z, 0.0, 0.0, 0.0);
	}

	// Gazebo sends at most 60 pose messages per s and drops the others, so one
	// move alone may never reach the window, the camera and gpu_ray
	void blocks_move(const gazebo::physics::ModelPtr& m, const tPose3& want){
		const double t = m->GetWorld()->SimTime().Double();
		const tPose3 now = m->WorldPose();
		if((want.Pos() - now.Pos()).Length() < 1e-5 && std::fabs(want.Rot().Dot(now.Rot())) > 1.0 - 1e-10) return;
		m->SetWorldPose(want);
		mapRepeat[m->GetName()] = tRepeat{m, want, t + REPEAT_SEC};
	}

	void blocks_repeat(double t){
		for(auto it = mapRepeat.begin(); it != mapRepeat.end();){
			it->second.model->SetWorldPose(it->second.pose);
			if(t > it->second.f64End) it = mapRepeat.erase(it);
			else ++it;
		}
	}

	gazebo::physics::ModelPtr robot, mustika, opponent;
	gazebo::event::ConnectionPtr conUpdate;
	rclcpp::Node::SharedPtr node;
	rclcpp::executors::SingleThreadedExecutor::SharedPtr executor;
	std::thread thSpin;
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;
	rclcpp::Subscription<br_interfaces::msg::TransferAreaState>::SharedPtr subTransfer;
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subOppWorld;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subOppPose;

	std::string sTeam;
	bool bBlue = true;
	double f64BaseHeight = 0.5;
	std::unique_ptr<br::FieldSpec> spec;

	std::mutex mtx; // the physics and the ROS thread
	std::map<std::string, std::vector<tBlock>> mapBlocks;
	std::map<std::string, tPlace> mapPlaces;
	std::map<std::string, tRepeat> mapRepeat;
	bool bHide = false;
	bool bMustikaCarried = false;
	uint8_t u8Mustika = 0;
	br_interfaces::msg::WorldState::SharedPtr msgWorld, msgOppWorld;
	tPose3 oppPose;
	bool bOppPose = false;
};

GZ_REGISTER_MODEL_PLUGIN(br_rbc_gazebo_blocks)
