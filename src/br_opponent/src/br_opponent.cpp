// BR opponent node, the other team in the sim: decides, drives and builds by itself
// Only its pose and its blocks are simulated (br_sim SimPlayer), no sensors, no control
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

// BR messages and the simulated team
#include "br_interfaces/msg/world_state.hpp"
#include "br_interfaces/srv/set_world_fact.hpp"
#include "br_sim/sim_player.hpp"

class br_rbc_opponent : public rclcpp::Node{

	public:

	br_rbc_opponent() : Node("br_opponent"){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR opponent..."
		);

		/* PARAMETERS */
		// Our team, the opponent is the other one
		declare_parameter("team", "blue");
		std::string sTeam;
		get_parameter("team", sTeam);

		// slow, normal or strong
		declare_parameter("level", "normal");
		std::string sLevel;
		get_parameter("level", sLevel);

		// Same seed: same times and failures
		declare_parameter("seed", 1);
		int i32Seed;
		get_parameter("seed", i32Seed);

		declare_parameter("t_end", 180.0);
		double f64End = 180.0;
		get_parameter("t_end", f64End);

		// true: our autonomy is told what the opponent built on the shared spots
		declare_parameter("tell_autonomy", true);
		get_parameter("tell_autonomy", bTell);

		// Every event with both scores
		declare_parameter("csv_file", "");
		std::string sCsv;
		get_parameter("csv_file", sCsv);
		if(!sCsv.empty()) csv = fopen(sCsv.c_str(), "w");
		if(csv) fprintf(csv, "t,who,event,our_score,opponent_score\n");

		opponent_setup(sTeam, sLevel, i32Seed, f64End);

		// Pub
		pubPose = create_publisher<geometry_msgs::msg::PoseStamped>("/br_opp/pose", rclcpp::QoS(5));
		pubWorld = create_publisher<br_interfaces::msg::WorldState>("/br_opp/world", rclcpp::QoS(1).reliable().transient_local());

		// Sub
		subWorld = create_subscription<br_interfaces::msg::WorldState>(
			"/br/world", rclcpp::QoS(1).reliable().transient_local(),
			std::bind(&br_rbc_opponent::opponent_worldCallback, this, std::placeholders::_1)
		);

		cliFact = create_client<br_interfaces::srv::SetWorldFact>("/br/set_world_fact");

		// Sim clock
		tmrTick = rclcpp::create_timer(
			this, get_clock(), rclcpp::Duration::from_seconds(0.02),
			std::bind(&br_rbc_opponent::opponent_tick, this)
		);

		RCLCPP_INFO(
			this->get_logger(),
			"BR opponent started! team %s, level %s, seed %d",
			br::toString(res->scenario().team), sLevel.c_str(), i32Seed
		);
	}

	~br_rbc_opponent() override{
		if(csv) fclose(csv);
	}

	private:

	// Placeholder levels, the real teams are not known yet
	void opponent_setup(const std::string& sTeam, const std::string& sLevel, int i32Seed, double f64End){
		double f64Speed = 1.0, f64Noise = 1.0;
		if(sLevel == "slow"){
			f64Speed = 0.7;
			f64Noise = 1.5;
		}else if(sLevel == "strong"){
			f64Speed = 1.3;
			f64Noise = 0.5;
		}else if(sLevel != "normal"){
			throw std::runtime_error("level must be slow, normal or strong, not '" + sLevel + "'");
		}

		brsim::ResourceSpec rs;
		rs.field_path = brsim::defaultConfigPath("field_2027.yaml");
		rs.grid_path = brsim::defaultConfigPath("grid_params.yaml");
		rs.time_path = brsim::defaultConfigPath("time_model.yaml");
		rs.planner_path = brsim::defaultConfigPath("planner.yaml");
		rs.scenario.name = "opponent_" + sLevel;
		rs.scenario.team = br::opponentOf(br::parseTeam(sTeam));
		rs.scenario.duration_s = f64End;
		rs.scenario.noise.scale = f64Noise;
		rs.tm = br::TimeModel::load(rs.time_path);
		rs.planner = br::loadPlannerParams(rs.planner_path);
		for(double* v : {&rs.tm.v_max_ground, &rs.tm.v_max_L1, &rs.tm.v_max_L2, &rs.tm.v_ramp, &rs.tm.a_max}) *v *= f64Speed;
		for(double* s : {
			&rs.tm.pick_one_s, &rs.tm.pick_two_s, &rs.tm.place_earth_layer0_s, &rs.tm.place_earth_layer1_s, &rs.tm.place_sky_s,
			&rs.tm.tr_first_delivery_s, &rs.tm.tr_earth_trip_s, &rs.tm.tr_sky_trip_s
		}) *s /= f64Speed;
		res = std::make_unique<brsim::SimResources>(rs);
		player = std::make_unique<brsim::SimPlayer>(*res, static_cast<uint64_t>(i32Seed));
	}

	// The spot names are from the view of one team (own / opp, E / W on L2)
	static std::string opponent_otherName(std::string id){
		static const std::pair<const char*, const char*> swap[] = {{"_own_", "_opp_"}, {"L2_NE", "L2_NW"}, {"L2_SE", "L2_SW"}};
		for(const auto& p : swap){
			const std::string a = p.first, b = p.second;
			size_t i = id.find(a);
			if(i != std::string::npos) return id.replace(i, a.size(), b);
			i = id.find(b);
			if(i != std::string::npos) return id.replace(i, b.size(), a);
		}
		return id;
	}

	// Our robot: match clock, towers and the spot where it works
	void opponent_worldCallback(const br_interfaces::msg::WorldState::SharedPtr msg){
		i32Ours = msg->score_estimate;
		if(msg->match_time > 0.0f){
			f64Offset = rclcpp::Time(msg->stamp).seconds() - msg->match_time;
			bStarted = true;
		}
		std::string sSpot;
		for(const auto& s : msg->spots){
			if(msg->current_task.find("Place(" + s.id + ")") != std::string::npos) sSpot = opponent_otherName(s.id);
			br::Spot spot;
			spot.id = opponent_otherName(s.id);
			spot.height = std::min<uint8_t>(s.height, 3);
			for(size_t k = 0; k < 3; k++){
				spot.layer[k].type = static_cast<br::BlockType>(s.layer_type[k]);
				spot.layer[k].team = static_cast<br::Team>(s.layer_team[k]);
			}
			if(player->setSpot(spot)) opponent_log("we", "Place(" + s.id + ") layer " + std::to_string(s.height));
		}
		player->setRivalSpot(sSpot);
	}

	void opponent_tick(){
		const double t = bStarted ? now().seconds() - f64Offset : 0.0;
		if(bStarted){
			player->tick(std::min(t, player->world().t_end));
			for(const auto& e : player->takeEvents()) opponent_log("opponent", opponent_otherName(e.text));
		}
		const br::Pose2 p = player->pose();
		geometry_msgs::msg::PoseStamped msg;
		msg.header.stamp = now();
		msg.header.frame_id = "map";
		msg.pose.position.x = p.x;
		msg.pose.position.y = p.y;
		msg.pose.orientation.z = std::sin(p.yaw / 2.0);
		msg.pose.orientation.w = std::cos(p.yaw / 2.0);
		pubPose->publish(msg);

		// On change and once per second
		if(player->world().version != u32Version || t - f64LastPub > 1.0 || f64LastPub < 0.0){
			if(bTell && bStarted) opponent_tell();
			opponent_publishWorld(p);
			u32Version = player->world().version;
			f64LastPub = t;
		}
		if(bStarted && !bEnd && t >= player->world().t_end){
			bEnd = true;
			RCLCPP_INFO(this->get_logger(), "MATCH END: we %d, opponent %d", i32Ours, player->score());
			opponent_log("end", "match end");
		}
	}

	void opponent_publishWorld(const br::Pose2& p){
		const br::WorldState& w = player->world();
		br_interfaces::msg::WorldState msg;
		msg.stamp = now();
		msg.match_time = static_cast<float>(bStarted ? w.t : 0.0);
		msg.team = static_cast<uint8_t>(w.team);
		msg.br_tier = static_cast<uint8_t>(w.br.tier);
		msg.br_pose.x = p.x;
		msg.br_pose.y = p.y;
		msg.br_pose.theta = p.yaw;
		for(uint8_t i = 0; i < w.br.n_carry; i++) msg.carry.push_back(static_cast<uint8_t>(w.br.carry[i]));
		msg.carrying_mustika = w.br.mustika;
		for(const auto& s : w.spots){
			br_interfaces::msg::SpotState m;
			m.id = opponent_otherName(s.id); // our names
			m.tier = static_cast<uint8_t>(s.tier);
			m.shared = s.shared;
			m.height = s.height;
			for(size_t k = 0; k < 3; k++){
				m.layer_type[k] = static_cast<uint8_t>(s.layer[k].type);
				m.layer_team[k] = static_cast<uint8_t>(s.layer[k].team);
			}
			msg.spots.push_back(m);
		}
		msg.transfer_earth = w.transfer.earth;
		msg.transfer_sky = w.transfer.sky;
		msg.mandate_met = w.mandate_met;
		msg.mustika_state = static_cast<uint8_t>(w.mustika);
		msg.score_estimate = player->score();
		msg.current_task = opponent_otherName(player->task());
		pubWorld->publish(msg);
	}

	// A new layer of the opponent on a shared spot. The real robot must see it by itself,
	// here the autonomy just gets it
	void opponent_tell(){
		for(const auto& s : player->world().spots){
			if(!s.shared || s.height == 0 || s.layer[s.height - 1].team != player->world().team) continue;
			if(mapTold[s.id] == s.height || !cliFact->service_is_ready()) continue;
			mapTold[s.id] = s.height;
			char text[200];
			snprintf(
				text, sizeof(text), "spot: {id: %s, height: %d, layer_type: [%d, %d, %d], layer_team: [%d, %d, %d], contested: true}",
				opponent_otherName(s.id).c_str(), s.height, int(s.layer[0].type), int(s.layer[1].type), int(s.layer[2].type),
				int(s.layer[0].team), int(s.layer[1].team), int(s.layer[2].team)
			);
			auto q = std::make_shared<br_interfaces::srv::SetWorldFact::Request>();
			q->fact_yaml = text;
			cliFact->async_send_request(q, [this](rclcpp::Client<br_interfaces::srv::SetWorldFact>::SharedFuture f){
				if(!f.get()->ok) RCLCPP_WARN(this->get_logger(), "set_world_fact: %s", f.get()->detail.c_str());
			});
		}
	}

	void opponent_log(const std::string& who, const std::string& text){
		const double t = player->world().t;
		RCLCPP_INFO(this->get_logger(), "t %5.1f %s: %s | we %d, opponent %d", t, who.c_str(), text.c_str(), i32Ours, player->score());
		if(!csv) return;
		fprintf(csv, "%.2f,%s,\"%s\",%d,%d\n", t, who.c_str(), text.c_str(), i32Ours, player->score());
		fflush(csv);
	}

	std::unique_ptr<brsim::SimResources> res;
	std::unique_ptr<brsim::SimPlayer> player;

	// Pub
	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pubPose;
	rclcpp::Publisher<br_interfaces::msg::WorldState>::SharedPtr pubWorld;
	// Sub
	rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;
	rclcpp::Client<br_interfaces::srv::SetWorldFact>::SharedPtr cliFact;
	rclcpp::TimerBase::SharedPtr tmrTick;

	FILE* csv = nullptr;
	bool bTell = true, bStarted = false, bEnd = false;
	int i32Ours = 0;
	double f64Offset = 0.0, f64LastPub = -1.0;
	uint32_t u32Version = 0;
	std::map<std::string, int> mapTold; // shared spot -> height we told
};

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	try{
		rclcpp::spin(std::make_shared<br_rbc_opponent>());
	}catch(const std::exception& e){
		RCLCPP_FATAL(rclcpp::get_logger("br_opponent"), "%s", e.what());
		rclcpp::shutdown();
		return 1;
	}
	rclcpp::shutdown();
	return 0;
}
