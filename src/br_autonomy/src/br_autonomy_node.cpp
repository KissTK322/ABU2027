// BR autonomy node, runs the match behavior tree on the ROS backend
// Robot Club KMITL (RB27) BR team

// std lib
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// YAML for set_world_fact
#include <yaml-cpp/yaml.h>

// ROS2 RCLCPP
#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

// BR libs
#include "br_bt/register_nodes.hpp"
#include "br_core/scoring.hpp"
#include "br_interfaces/msg/sky_top_array.hpp"
#include "br_interfaces/msg/world_state.hpp"
#include "br_interfaces/srv/plan_path.hpp"
#include "br_interfaces/srv/set_world_fact.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "std_msgs/msg/bool.hpp"
#include "camera_gate.hpp"
#include "pillar_pose.hpp"
#include "ref_reset.hpp"
#include "ros_backend.hpp"
#include "sky_top_vote.hpp"
#include "tier_grid_manager.hpp"

#define LOOP_TIME_MIL 50    // 50 millisec -> 20Hz tree tick
#define SLOW_TIME_MIL 1000  // 1 sec, grid publisher poll

namespace br_autonomy{

class BrAutonomyNode : public rclcpp::Node{
	public:
	// false if the config or the tree did not load
	bool bReady = false;

	// Tick the tree on a 50 ms timer, inputs add an extra tick (docs/design.md D9)
	explicit BrAutonomyNode(const rclcpp::NodeOptions& opts = rclcpp::NodeOptions()) : Node("br_autonomy_node", opts){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR autonomy..."
		);

		/* PARAMETERS */
		std::string sMaxTier;
		std::string sTeam, sStrategy, sConfigDir, sTreeFile, sTierSource;
		double f64TEnd, f64BaseLinkHeight;

		declare_parameter("team", "blue");
		get_parameter("team", sTeam);

		declare_parameter("strategy", "");
		get_parameter("strategy", sStrategy);

		declare_parameter("max_tier", ""); // "" = planner.yaml (default L1), L1 | L2 overrides it
		get_parameter("max_tier", sMaxTier);

		declare_parameter("config_dir", "");
		get_parameter("config_dir", sConfigDir);

		declare_parameter("tree_file", "");
		get_parameter("tree_file", sTreeFile);

		declare_parameter("match_mode", false);
		get_parameter("match_mode", bMatchMode);

		declare_parameter("tick_period_s", LOOP_TIME_MIL / 1000.0);
		get_parameter("tick_period_s", f64TickPeriod);

		declare_parameter("world_period_s", 1.0);
		get_parameter("world_period_s", f64WorldPeriod);

		declare_parameter("t_end", 180.0);
		get_parameter("t_end", f64TEnd);

		declare_parameter("base_link_height", 0.5);
		get_parameter("base_link_height", f64BaseLinkHeight);

		// Camera tower tops, vote over the last N frames
		int i32SkyVotes;
		double f64SkyMinConf;
		declare_parameter("sky_top_votes", 5);
		get_parameter("sky_top_votes", i32SkyVotes);

		declare_parameter("sky_top_min_conf", 0.6);
		get_parameter("sky_top_min_conf", f64SkyMinConf);

		// The camera is on only near a complete tower
		CameraGateParams cg;
		declare_parameter("camera_near_m", cg.near_m);
		get_parameter("camera_near_m", cg.near_m);

		declare_parameter("camera_half_angle", cg.half_angle);
		get_parameter("camera_half_angle", cg.half_angle);

		declare_parameter("camera_hold_s", cg.hold_s);
		get_parameter("camera_hold_s", cg.hold_s);

		declare_parameter("camera_reread_s", cg.reread_s);
		get_parameter("camera_reread_s", cg.reread_s);
		cameraGate = CameraGate(cg);

		declare_parameter("map_frame", "map");
		get_parameter("map_frame", sFrame);

		// Behavior tree parameters, defaults come from br_bt
		br_bt::BrParams bp;
		bp.base_link_height = f64BaseLinkHeight;

		declare_parameter("tier_z_tol", bp.tier_z_tol);
		get_parameter("tier_z_tol", bp.tier_z_tol);

		// Tier source: events (state changed by BT events, z only warns) or z (old mode)
		declare_parameter("tier_source", "events");
		get_parameter("tier_source", sTierSource);

		declare_parameter("tier_suspect_window_s", bp.tier_suspect_window_s);
		get_parameter("tier_suspect_window_s", bp.tier_suspect_window_s);

		declare_parameter("tier_suspect_margin_m", bp.tier_suspect_margin_m);
		get_parameter("tier_suspect_margin_m", bp.tier_suspect_margin_m);

		declare_parameter("tier_confirm_wait_s", bp.tier_confirm_wait_s);
		get_parameter("tier_confirm_wait_s", bp.tier_confirm_wait_s);

		if(sTierSource != "events" && sTierSource != "z"){
			RCLCPP_FATAL(this->get_logger(), "tier_source must be events or z, got '%s'", sTierSource.c_str());
			return;
		}
		bp.tier_from_z = sTierSource == "z";

		declare_parameter("nav_timeout_factor", bp.nav_timeout_factor);
		get_parameter("nav_timeout_factor", bp.nav_timeout_factor);

		declare_parameter("nav_timeout_extra_s", bp.nav_timeout_extra_s);
		get_parameter("nav_timeout_extra_s", bp.nav_timeout_extra_s);

		declare_parameter("nav_replans", bp.nav_replans);
		get_parameter("nav_replans", bp.nav_replans);

		declare_parameter("mech_timeout_s", bp.mech_timeout_s);
		get_parameter("mech_timeout_s", bp.mech_timeout_s);

		declare_parameter("init_loc_timeout_s", bp.init_loc_timeout_s);
		get_parameter("init_loc_timeout_s", bp.init_loc_timeout_s);

		declare_parameter("wait_task_max_s", bp.wait_task_max_s);
		get_parameter("wait_task_max_s", bp.wait_task_max_s);

		declare_parameter("retreat_distance_m", bp.retreat_distance_m);
		get_parameter("retreat_distance_m", bp.retreat_distance_m);

		declare_parameter("retreat_trigger_m", bp.retreat_trigger_m);
		get_parameter("retreat_trigger_m", bp.retreat_trigger_m);

		declare_parameter("block_min_height", bp.block_min_height);
		get_parameter("block_min_height", bp.block_min_height);

		// Backend parameters
		RosBackendParams rp;
		rp.map_frame = sFrame;

		declare_parameter("base_frame", "base_link");
		get_parameter("base_frame", rp.base_frame);

		declare_parameter("tf_timeout_s", rp.tf_timeout_s);
		get_parameter("tf_timeout_s", rp.tf_timeout_s);

		declare_parameter("transfer_obs_timeout_s", rp.transfer_obs_timeout_s);
		get_parameter("transfer_obs_timeout_s", rp.transfer_obs_timeout_s);

		declare_parameter("latched_inputs", rp.latched_inputs);
		get_parameter("latched_inputs", rp.latched_inputs);

		declare_parameter("nav.starting_timeout_s", rp.nav.starting_timeout_s);
		get_parameter("nav.starting_timeout_s", rp.nav.starting_timeout_s);

		declare_parameter("nav.stuck_factor", rp.nav.stuck_factor);
		get_parameter("nav.stuck_factor", rp.nav.stuck_factor);

		declare_parameter("nav.stuck_extra_s", rp.nav.stuck_extra_s);
		get_parameter("nav.stuck_extra_s", rp.nav.stuck_extra_s);

		declare_parameter("nav.stall_s", rp.nav.stall_s);
		get_parameter("nav.stall_s", rp.nav.stall_s);

		declare_parameter("nav.backoff_m", rp.nav.backoff_m);
		get_parameter("nav.backoff_m", rp.nav.backoff_m);

		declare_parameter("localization.mode", "none");
		get_parameter("localization.mode", rp.loc.mode);

		declare_parameter("localization.configuration_directory", "");
		get_parameter("localization.configuration_directory", rp.loc.configuration_directory);

		declare_parameter("localization.configuration_basename", rp.loc.configuration_basename);
		get_parameter("localization.configuration_basename", rp.loc.configuration_basename);

		declare_parameter("localization.start_service", rp.loc.start_service);
		get_parameter("localization.start_service", rp.loc.start_service);

		declare_parameter("localization.finish_service", rp.loc.finish_service);
		get_parameter("localization.finish_service", rp.loc.finish_service);

		declare_parameter("localization.origin", rp.loc.origin);
		get_parameter("localization.origin", rp.loc.origin);

		declare_parameter("localization.timeout_s", rp.loc.timeout_s);
		get_parameter("localization.timeout_s", rp.loc.timeout_s);

		declare_parameter("localization.start_wait_s", rp.loc.start_wait_s);
		get_parameter("localization.start_wait_s", rp.loc.start_wait_s);

		declare_parameter("localization.min_run_s", rp.loc.min_run_s);
		get_parameter("localization.min_run_s", rp.loc.min_run_s);

		// Localization reset at a reference point (ramp end, Transfer Area), off by default
		RefResetParams rr;
		declare_parameter("loc_reset.enabled", rr.enabled);
		get_parameter("loc_reset.enabled", rr.enabled);
		declare_parameter("loc_reset.xy_m", rr.xy_m);
		get_parameter("loc_reset.xy_m", rr.xy_m);
		declare_parameter("loc_reset.z_m", rr.z_m);
		get_parameter("loc_reset.z_m", rr.z_m);
		declare_parameter("loc_reset.yaw_rad", rr.yaw_rad);
		get_parameter("loc_reset.yaw_rad", rr.yaw_rad);
		declare_parameter("loc_reset.max_xy_m", rr.max_xy_m);
		get_parameter("loc_reset.max_xy_m", rr.max_xy_m);
		declare_parameter("loc_reset.still_s", rr.still_s);
		get_parameter("loc_reset.still_s", rr.still_s);
		declare_parameter("loc_reset.still_move_m", rr.still_move_m);
		get_parameter("loc_reset.still_move_m", rr.still_move_m);
		declare_parameter("loc_reset.min_points", rr.min_points);
		get_parameter("loc_reset.min_points", rr.min_points);
		declare_parameter("loc_reset.cloud_age_s", rr.cloud_age_s);
		get_parameter("loc_reset.cloud_age_s", rr.cloud_age_s);
		declare_parameter("loc_reset.arrive_wait_s", rr.arrive_wait_s);
		get_parameter("loc_reset.arrive_wait_s", rr.arrive_wait_s);
		declare_parameter("loc_reset.cooldown_s", rr.cooldown_s);
		get_parameter("loc_reset.cooldown_s", rr.cooldown_s);
		declare_parameter("loc_reset.ref_radius_m", f64RefRadius);
		get_parameter("loc_reset.ref_radius_m", f64RefRadius);
		declare_parameter("loc_reset.pois", sRefPois);
		get_parameter("loc_reset.pois", sRefPois);
		std::string sCloudTopic = "/cloud";
		declare_parameter("loc_reset.cloud_topic", sCloudTopic);
		get_parameter("loc_reset.cloud_topic", sCloudTopic);

		// Correction of the Cartographer pose on L1 with the Central Pillar, off by default
		bool bLocFix = false;
		declare_parameter("loc_fix.enabled", bLocFix);
		get_parameter("loc_fix.enabled", bLocFix);
		std::string sFixCloud = "/cloud", sFixImu = "/imu";
		declare_parameter("loc_fix.cloud_topic", sFixCloud);
		get_parameter("loc_fix.cloud_topic", sFixCloud);
		declare_parameter("loc_fix.imu_topic", sFixImu);
		get_parameter("loc_fix.imu_topic", sFixImu);
		declare_parameter("loc_fix.map_child", sCmap);
		get_parameter("loc_fix.map_child", sCmap);
		declare_parameter("loc_fix.max_turn", f64FixMaxTurn);
		get_parameter("loc_fix.max_turn", f64FixMaxTurn);
		double f64Gain = 0.3;
		declare_parameter("loc_fix.gain", f64Gain);
		get_parameter("loc_fix.gain", f64Gain);
		poseFix = PoseFix(f64Gain);

		// Core and backend
		try{
			if(sConfigDir.empty())
				sConfigDir = ament_index_cpp::get_package_share_directory("br_core") + "/config";
			if(sTreeFile.empty())
				sTreeFile = ament_index_cpp::get_package_share_directory("br_bt") + "/trees/br_main.xml";
			ctx = br_bt::BrContext::fromConfigDir(sConfigDir, br::parseTeam(sTeam), bp, sStrategy, sMaxTier);
		}catch(const std::exception& e){
			RCLCPP_FATAL(
				this->get_logger(),
				"Could not load the config from %s : %s",
				sConfigDir.c_str(),
				e.what()
			);
			return;
		}
		ctx->world.t_end = f64TEnd;
		RCLCPP_INFO(this->get_logger(), "max_tier %s", br::toString(ctx->rules.max_tier));
		set_parameter(rclcpp::Parameter("max_tier", std::string(br::toString(ctx->rules.max_tier)))); // the effective value
		backend = std::make_shared<RosBackend>(
			*this,
			rp,
			std::bind(&BrAutonomyNode::br_treeTick, this)
		);
		if(rr.enabled){
			refReset = std::make_unique<RefReset>(rr);
			subCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
				sCloudTopic,
				rclcpp::SensorDataQoS(),
				[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
					nCloudPoints = int(m->width * m->height);
					f64CloudT = this->now().seconds();
				});
			RCLCPP_INFO(
				this->get_logger(),
				"loc_reset on: xy %.2f z %.2f m, yaw %.2f rad, min %d lidar points, cloud %s",
				rr.xy_m, rr.z_m, rr.yaw_rad, rr.min_points, sCloudTopic.c_str()
			);
		}
		rpLoc = rp.loc;
		if(bLocFix && rpLoc.origin.size() > 3){
			PillarParams pp;
			for(const auto& o : ctx->spec.obstacles()){
				if(o.id != "central_pillar") continue;
				pp.x = o.shape.c.x;
				pp.y = o.shape.c.y;
				pp.r = o.shape.r;
			}
			pillar = PillarPose(pp);
			tfFix = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
			br_sendFix();
			subFixCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
				sFixCloud, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { msgCloud = m; });
			subImu = create_subscription<sensor_msgs::msg::Imu>(
				sFixImu, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
					gyroYaw.add(rclcpp::Time(m->header.stamp).seconds(), m->angular_velocity.z, bStanding);
				});
			RCLCPP_INFO(this->get_logger(), "loc_fix on: %s -> %s, pillar at (%.2f, %.2f)", sFrame.c_str(), sCmap.c_str(), pp.x, pp.y);
		}
		grids = std::make_unique<TierGridManager>(*this, sFrame);
		backend->setGridManager(grids.get());
		detector = std::make_unique<TierDetector>(f64BaseLinkHeight);

		// Behavior tree
		if(!br_createBehaviorTree(sTreeFile)) return;

		// Pub
		rclcpp::QoS qosWorld(1);
		qosWorld.reliable().transient_local();
		pubWorld =
			create_publisher<br_interfaces::msg::WorldState>("world", qosWorld);
		pubPlanned =
			create_publisher<nav_msgs::msg::Path>("planned_path", rclcpp::QoS(1).reliable());
		pubCamera =
			create_publisher<std_msgs::msg::Bool>("/br/vision/enable", qosWorld);
		pubCamera->publish(std_msgs::msg::Bool()); // off until there is a tower to read

		// Sub, sky colours from br_vision
		skyVote = SkyTopVote(i32SkyVotes, static_cast<float>(f64SkyMinConf));
		subSkyTops =
			create_subscription<br_interfaces::msg::SkyTopArray>(
				"/br/vision/sky_tops",
				10,
				std::bind(
					&BrAutonomyNode::br_skyTopsCallback,
					this,
					std::placeholders::_1)
			);

		// Services
		srvPlan =
			create_service<br_interfaces::srv::PlanPath>(
				"plan_path",
				std::bind(
					&BrAutonomyNode::br_planPathCallback,
					this,
					std::placeholders::_1,
					std::placeholders::_2)
			);

		srvFact =
			create_service<br_interfaces::srv::SetWorldFact>(
				"set_world_fact",
				std::bind(
					&BrAutonomyNode::br_setWorldFactCallback,
					this,
					std::placeholders::_1,
					std::placeholders::_2)
			);

		// Wall timer to tick the tree
		tmrTick =
			create_wall_timer(
				std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(f64TickPeriod)),
				std::bind(&BrAutonomyNode::br_treeTick, this)
			);
		// Wall timer for the grid publisher
		tmrSlow =
			create_wall_timer(
				std::chrono::milliseconds(SLOW_TIME_MIL),
				std::bind(&BrAutonomyNode::br_slowTick, this)
			);

		RCLCPP_INFO(
			this->get_logger(),
			"BR autonomy started : team=%s tree=%s match_mode=%d localization=%s (cartographer msgs: %s)",
			sTeam.c_str(),
			sTreeFile.c_str(),
			int(bMatchMode),
			rp.loc.mode.c_str(),
			LocalizationClient::haveCartographer() ? "yes" : "no"
		);
		bReady = true;
	}

	private:
	// Register the nodes and create the tree from the XML file
	bool br_createBehaviorTree(const std::string& sTreeFile){
		RCLCPP_INFO(
			this->get_logger(),
			"Registering actions and creating tree..."
		);

		try{
			br_bt::registerBrNodes(factory, backend, ctx);
			tree = factory.createTreeFromFile(sTreeFile);
		}catch(const std::exception& e){
			RCLCPP_FATAL(
				this->get_logger(),
				"Could not load the tree %s : %s",
				sTreeFile.c_str(),
				e.what()
			);
			return false;
		}
		return true;
	}

	// Timer callback, tick the tree once
	void br_treeTick(){
		if(bInTick) return;
		bInTick = true;
		backend->update();
		try{
			tree.tickOnce();
		}catch(const std::exception& e){
			RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000, "BT tick threw: %s", e.what());
		}
		br_afterTick();
		bInTick = false;
	}

	void br_afterTick(){
		const double f64Now = backend->now();

		// The BT event trace (task failures, tier changes) goes to the log, one line each
		for(; u64EventsLogged < ctx->events.size(); u64EventsLogged++)
			RCLCPP_INFO(this->get_logger(), "BT_EVENT t %.1f: %s", ctx->events[u64EventsLogged].t, ctx->events[u64EventsLogged].what.c_str());

		// The path handed to the tracker, only if somebody listens
		if(backend->pathSeq() != u64LastPathSeq){
			u64LastPathSeq = backend->pathSeq();
			if(pubPlanned->get_subscription_count() > 0) pubPlanned->publish(backend->lastPath());
		}

		// z sanity check, never changes the tier (docs/design.md D5.4)
		if(!ctx->params.tier_from_z){
			ctx->checkTierZ(*backend);
			if(ctx->localization_suspect)
				RCLCPP_WARN_THROTTLE(
					this->get_logger(),
					*get_clock(),
					5000,
					"localization_suspect: z %.2f m, the tier state %s has its floor at %.2f m (tier kept)",
					backend->poseZ() - ctx->params.base_link_height,
					br::toString(ctx->world.br.tier),
					ctx->tierZ(ctx->world.br.tier)
				);
		}else if(backend->localizationOk()){ // old mode: z -> tier, warn if the BT disagrees for 2 s
			const br::Tier tierDet = detector->update(backend->poseZ(), f64Now);
			if(ctx->t0 >= 0 && tierDet != ctx->world.br.tier){
				if(f64DisagreeSince < 0) f64DisagreeSince = f64Now;
				if(f64Now - f64DisagreeSince > 2.0)
					RCLCPP_WARN_THROTTLE(
						this->get_logger(),
						*get_clock(),
						5000,
						"localization_degraded: z says %s, BT believes %s",
						br::toString(tierDet),
						br::toString(ctx->world.br.tier)
					);
			}else{
				f64DisagreeSince = -1;
			}
		}

		if(refReset) br_refReset(f64Now);
		if(tfFix) br_locFix(f64Now);

		br_cameraGate(f64Now);

		if(ctx->world.version != u32LastVersion || f64Now - f64LastWorldPub >= f64WorldPeriod)
			br_publishWorld(f64Now);
	}

	// Tell br_vision when it is worth to look
	void br_cameraGate(double f64Now){
		const bool bWas = cameraGate.on();
		const bool bOn = cameraGate.update(ctx->world, ctx->have_task ? &ctx->current_action : nullptr, backend->frozen(), f64Now);
		if(bOn == bWas) return;
		std_msgs::msg::Bool msg;
		msg.data = bOn;
		pubCamera->publish(msg);
		RCLCPP_INFO(this->get_logger(), "Camera %s", bOn ? ("on at " + cameraGate.spot()).c_str() : "off");
	}

	// Reset of the localization at a reference point: the BT has driven there (motion done,
	// tier of the point is the tier state), the robot stands, the lidar sees enough, and
	// the localization is suspect or off the expected pose. One check per arrival
	void br_refReset(double f64Now){
		RefResetInput in;
		in.t = f64Now;
		in.tf_ok = backend->localizationOk();
		in.suspect = ctx->localization_suspect;
		in.est = backend->pose();
		in.est_z = backend->poseZ();
		in.points = nCloudPoints;
		in.cloud_t = f64CloudT;
		const auto& wp = backend->lastPath().poses;
		if(backend->motionStatus() == br_bt::OpStatus::Succeeded && !wp.empty() && !backend->frozen()){
			const auto& q = wp.back().pose;
			in.expected = br::Pose2{q.position.x, q.position.y, 2.0 * std::atan2(q.orientation.z, q.orientation.w)};
			for(const auto& poi : ctx->pois){
				if(std::find(sRefPois.begin(), sRefPois.end(), poi.id) == sRefPois.end()) continue;
				if(poi.tier != ctx->world.br.tier) continue;
				if(std::hypot(poi.pose.x - in.expected.x, poi.pose.y - in.expected.y) > f64RefRadius) continue;
				in.at_reference = true;
				in.expected_z = ctx->tierZ(poi.tier) + ctx->params.base_link_height;
				break;
			}
		}
		const RefResetDecision d = refReset->update(in);
		if(d.checked) RCLCPP_INFO(this->get_logger(), "LOC_RESET_CHECK t %.1f: %s", f64Now, d.why.c_str());
		if(d.reset){
			RCLCPP_WARN(this->get_logger(), "LOC_RESET #%d at the reference point, localization restarted at the expected pose", refReset->resets());
			br::Pose2 at = in.expected;
			if(refReset->params().yaw_rad <= 0.0) at.yaw = in.est.yaw; // keep the yaw, the xy z are the known part
			backend->reinitLocalization(at, in.expected_z);
		}
	}

	// map -> cmap: the start of the map (localization.origin) and the correction
	void br_sendFix(){
		const br::Pose2 p = poseFix.apply({rpLoc.origin[0], rpLoc.origin[1], rpLoc.origin[3]});
		geometry_msgs::msg::TransformStamped tf;
		tf.header.stamp = this->now();
		tf.header.frame_id = sFrame;
		tf.child_frame_id = sCmap;
		tf.transform.translation.x = p.x;
		tf.transform.translation.y = p.y;
		tf.transform.translation.z = rpLoc.origin[2];
		tf.transform.rotation.z = std::sin(p.yaw / 2.0);
		tf.transform.rotation.w = std::cos(p.yaw / 2.0);
		tfFix->sendTransform(tf);
	}

	// Cartographer turns slowly around the pillar on L1, even while the robot stands.
	// Every scan: pose from the pillar and the gyro, the difference goes into map -> cmap
	void br_locFix(double f64Now){
		bStanding = backend->motionStatus() != br_bt::OpStatus::Running;
		if(backend->reinitSeq() != u64Reinit){ // a zone or a reset: Cartographer starts there new
			u64Reinit = backend->reinitSeq();
			gyroYaw.set(backend->reinitPose().yaw);
			poseFix.clear();
			br_sendFix();
		}
		if(!msgCloud) return;
		const double f64Stamp = rclcpp::Time(msgCloud->header.stamp).seconds();
		// Only on L1 and L2: on the ground Cartographer is good, on the ramp the lidar is tilted
		br::Pose2 est, mount;
		if(ctx->world.br.tier == br::Tier::Ground || f64Now - f64Stamp > 0.5 || !gyroYaw.ok(f64Now) || gyroYaw.rate() > f64FixMaxTurn){
			msgCloud.reset();
			return;
		}
		// The pose of the scan time comes a bit later, then the next tick does it
		if(!backend->poseAt(msgCloud->header.stamp, est) || !backend->sensorMount(msgCloud->header.frame_id, mount)) return;
		vPts.clear();
		sensor_msgs::PointCloud2ConstIterator<float> it(*msgCloud, "x");
		for(; it != it.end(); ++it){
			if(!std::isfinite(it[0]) || !std::isfinite(it[1])) continue;
			vPts.push_back({mount.x + std::cos(mount.yaw) * it[0] - std::sin(mount.yaw) * it[1],
							mount.y + std::sin(mount.yaw) * it[0] + std::cos(mount.yaw) * it[1]});
		}
		msgCloud.reset();
		const auto at = pillar.pose(vPts, est, gyroYaw.yawAt(f64Stamp));
		if(!at) return;
		if(!poseFix.add(est, *at)){
			RCLCPP_WARN_THROTTLE(
				this->get_logger(), *get_clock(), 2000, "LOC_FIX: pillar pose (%.2f, %.2f, %.2f) is too far from (%.2f, %.2f, %.2f), not used",
				at->x, at->y, at->yaw, est.x, est.y, est.yaw
			);
			return;
		}
		br_sendFix();
		RCLCPP_INFO_THROTTLE(
			this->get_logger(), *get_clock(), 10000, "LOC_FIX: Cartographer is off by %.2f m %.1f deg here, gyro bias %.4f rad/s",
			poseFix.offset(est), poseFix.yaw() * 180.0 / M_PI, gyroYaw.bias()
		);
	}

	void br_slowTick(){
		grids->poll();
		const br::Grid& g = ctx->router.grid(ctx->active_tier);
		if(g.blockedSpots() != lastBlocked){ // dynamic layer changed (a tower stands on a spot)
			lastBlocked = g.blockedSpots();
			grids->refresh(g);
		}
	}

	void br_publishWorld(double f64Now){
		u32LastVersion = ctx->world.version;
		f64LastWorldPub = f64Now;
		const br::WorldState& w = ctx->world;
		br_interfaces::msg::WorldState msgWorld;
		msgWorld.stamp = this->now();
		msgWorld.match_time = static_cast<float>(w.t);
		msgWorld.team = static_cast<uint8_t>(w.team);
		msgWorld.br_tier = static_cast<uint8_t>(w.br.tier);
		msgWorld.localization_suspect = ctx->localization_suspect;
		msgWorld.br_pose.x = w.br.pose.x;
		msgWorld.br_pose.y = w.br.pose.y;
		msgWorld.br_pose.theta = w.br.pose.yaw;
		for(int i = 0; i < w.br.n_carry; ++i)
			msgWorld.carry.push_back(static_cast<uint8_t>(w.br.carry[static_cast<size_t>(i)]));
		msgWorld.carrying_mustika = w.br.mustika;
		msgWorld.spots.reserve(w.spots.size());
		for(const auto& s : w.spots){
			br_interfaces::msg::SpotState ss;
			ss.id = s.id;
			ss.tier = static_cast<uint8_t>(s.tier);
			ss.shared = s.shared;
			ss.height = s.height;
			for(size_t k = 0; k < 3; ++k){
				ss.layer_type[k] = static_cast<uint8_t>(s.layer[k].type);
				ss.layer_team[k] = static_cast<uint8_t>(s.layer[k].team);
			}
			ss.contested = s.contested;
			msgWorld.spots.push_back(std::move(ss));
		}
		msgWorld.transfer_earth = w.transfer.earth;
		msgWorld.transfer_sky = w.transfer.sky;
		msgWorld.mandate_met = w.mandate_met;
		msgWorld.mustika_state = static_cast<uint8_t>(w.mustika);
		msgWorld.score_estimate = br::scoreFor(w, w.team, ctx->rules).total();
		msgWorld.current_task = ctx->have_task ? br::describe(ctx->current_action) : "";
		msgWorld.decision_why = ctx->history.empty() ? "" : ctx->history.back().why;
		pubWorld->publish(msgWorld);
	}

	// Camera sky colours, a flip is taken only after N frames agree. Not while frozen
	void br_skyTopsCallback(const br_interfaces::msg::SkyTopArray::SharedPtr msg){
		if(!ctx || backend->frozen()) return;
		bool bChanged = false;
		for(const auto& t : msg->tops){
			br::Spot* sp = br::findSpot(ctx->world, t.spot_id);
			if(!sp) continue;
			const br::TopColour c = skyVote.add(t.spot_id, t.colour, t.confidence);
			if(c != br::TopColour::Unknown) cameraGate.seen(t.spot_id, backend->now());
			if(br::setTopColour(*sp, c)){
				RCLCPP_INFO(
					this->get_logger(),
					"Sky top of %s is %s",
					t.spot_id.c_str(),
					c == br::TopColour::Red ? "red" : "blue"
				);
				bChanged = true;
			}
		}
		if(bChanged) br::touch(ctx->world);
	}

	/* SERVICES */
	void br_planPathCallback(
		const std::shared_ptr<br_interfaces::srv::PlanPath::Request> q,
		std::shared_ptr<br_interfaces::srv::PlanPath::Response> r)
	{
		try{
			ctx->syncGrids();
			const br::Tier tierFrom = ctx->world.br.tier;
			const br::Pose2 poseFrom = backend->tfValid() ? backend->pose() : ctx->world.br.pose;
			br::Route route;
			if(!q->goal_poi.empty()){
				route = ctx->router.route(tierFrom, poseFrom, q->goal_poi);
			}else{
				if(q->goal_tier > 2){
					r->ok = false;
					r->detail = "goal_tier must be 0..2";
					return;
				}
				route = ctx->router.route(
					tierFrom,
					poseFrom,
					static_cast<br::Tier>(q->goal_tier),
					br::Pose2{q->goal_pose.x, q->goal_pose.y, q->goal_pose.theta}
				);
			}
			if(!route.ok || route.legs.empty()){
				r->ok = false;
				r->detail = route.error.empty() ? "no route" : route.error;
				return;
			}
			r->path.header.frame_id = sFrame;
			r->path.header.stamp = now();
			const auto& poses = route.legs.front().poses;
			for(const auto& p : poses){
				geometry_msgs::msg::PoseStamped ps;
				ps.header = r->path.header;
				ps.pose.position.x = p.x;
				ps.pose.position.y = p.y;
				ps.pose.orientation.z = std::sin(p.yaw / 2);
				ps.pose.orientation.w = std::cos(p.yaw / 2);
				r->path.poses.push_back(ps);
			}
			r->est_time_s = static_cast<float>(route.time_s);
			r->ok = true;
			r->detail = "legs=" + std::to_string(route.legs.size()) + (route.legs.size() > 1 ? " (path holds the first drive leg only)" : "");
		}catch(const std::exception& e){
			r->ok = false;
			r->detail = e.what();
		}
	}

	void br_setWorldFactCallback(
		const std::shared_ptr<br_interfaces::srv::SetWorldFact::Request> q,
		std::shared_ptr<br_interfaces::srv::SetWorldFact::Response> r)
	{
		if(bMatchMode){
			r->ok = false;
			r->detail = "refused: match_mode is true";
			return;
		}
		try{
			const YAML::Node y = YAML::Load(q->fact_yaml);
			br::WorldState& w = ctx->world;
			std::string sApplied;
			if(y["spot"]){
				const YAML::Node s = y["spot"];
				br::Spot* sp = br::findSpot(w, s["id"].as<std::string>());
				if(!sp) throw std::runtime_error("unknown spot '" + s["id"].as<std::string>() + "'");
				if(s["height"]) sp->height = static_cast<uint8_t>(s["height"].as<int>());
				if(s["layer_type"])
					for(size_t k = 0; k < 3 && k < s["layer_type"].size(); ++k)
						sp->layer[k].type = static_cast<br::BlockType>(s["layer_type"][k].as<int>());
				if(s["layer_team"])
					for(size_t k = 0; k < 3 && k < s["layer_team"].size(); ++k)
						sp->layer[k].team = static_cast<br::Team>(s["layer_team"][k].as<int>());
				if(s["contested"]) sp->contested = s["contested"].as<bool>();
				if(s["failed_attempts"]) sp->failed_attempts = static_cast<uint8_t>(s["failed_attempts"].as<int>());
				sApplied += "spot ";
			}
			if(y["transfer"]){
				if(y["transfer"]["earth"]) w.transfer.earth = static_cast<uint8_t>(y["transfer"]["earth"].as<int>());
				if(y["transfer"]["sky"]) w.transfer.sky = static_cast<uint8_t>(y["transfer"]["sky"].as<int>());
				sApplied += "transfer ";
			}
			if(y["carry"]){
				w.br.carry = {br::BlockType::None, br::BlockType::None};
				w.br.n_carry = 0;
				for(const auto& c : y["carry"]) br::addCarry(w.br, static_cast<br::BlockType>(c.as<int>()));
				sApplied += "carry ";
			}
			if(y["mandate_met"]){
				w.mandate_met = y["mandate_met"].as<bool>();
				sApplied += "mandate_met ";
			}
			if(y["mustika"]){
				w.mustika = static_cast<br::MustikaState>(y["mustika"].as<int>());
				sApplied += "mustika ";
			}
			if(y["tier"]){
				// Operator forces the tier state, the grid follows it
				const std::string t = y["tier"].as<std::string>();
				if(t != "ground" && t != "L1" && t != "L2") throw std::runtime_error("tier must be ground, L1 or L2");
				if(t == "L2" && !ctx->rules.l2Allowed()) throw std::runtime_error("tier L2 refused: max_tier is L1");
				ctx->setTier(*backend, t == "L2" ? br::Tier::L2 : t == "L1" ? br::Tier::L1 : br::Tier::Ground, "operator");
				sApplied += "tier ";
			}
			if(sApplied.empty()) throw std::runtime_error("no known key (spot, transfer, carry, mandate_met, mustika, tier)");
			br::touch(w);
			ctx->syncGrids();
			r->ok = true;
			r->detail = "applied: " + sApplied;
		}catch(const std::exception& e){
			r->ok = false;
			r->detail = e.what();
		}
	}

	bool bMatchMode = false, bInTick = false;
	double f64TickPeriod = 0.05, f64WorldPeriod = 1.0, f64LastWorldPub = -1e9, f64DisagreeSince = -1;
	uint32_t u32LastVersion = UINT32_MAX;
	uint64_t u64LastPathSeq = 0;
	uint64_t u64EventsLogged = 0;
	std::string sFrame;
	std::vector<std::string> lastBlocked;

	std::shared_ptr<br_bt::BrContext> ctx;
	std::shared_ptr<RosBackend> backend;
	std::unique_ptr<TierGridManager> grids;
	std::unique_ptr<TierDetector> detector;
	std::unique_ptr<RefReset> refReset;
	std::vector<std::string> sRefPois = {"transfer"};
	double f64RefRadius = 0.8, f64CloudT = -1e9;
	int nCloudPoints = 0;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subCloud;
	// Correction with the pillar
	bool bStanding = false;
	double f64FixMaxTurn = 0.5;
	uint64_t u64Reinit = 0;
	std::string sCmap = "cmap";
	LocalizationParams rpLoc;
	GyroYaw gyroYaw;
	PillarPose pillar;
	PoseFix poseFix;
	std::vector<PointXY> vPts;
	sensor_msgs::msg::PointCloud2::ConstSharedPtr msgCloud;
	std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tfFix;
	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subFixCloud;
	rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;
	BT::BehaviorTreeFactory factory;
	BT::Tree tree;

	// Pub
	rclcpp::Publisher<br_interfaces::msg::WorldState>::SharedPtr pubWorld;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPlanned;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pubCamera;
	// Sub
	rclcpp::Subscription<br_interfaces::msg::SkyTopArray>::SharedPtr subSkyTops;
	SkyTopVote skyVote;
	CameraGate cameraGate;
	// Services
	rclcpp::Service<br_interfaces::srv::PlanPath>::SharedPtr srvPlan;
	rclcpp::Service<br_interfaces::srv::SetWorldFact>::SharedPtr srvFact;
	// Timers
	rclcpp::TimerBase::SharedPtr tmrTick, tmrSlow;
};

}

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	auto brAutonomy {std::make_shared<br_autonomy::BrAutonomyNode>()};
	if(!brAutonomy->bReady) return 1;
	rclcpp::spin(brAutonomy);
	rclcpp::shutdown();
}
