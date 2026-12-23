// BR web app replay converter: rosbag2 to compact replay JSON
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

#include <zlib.h>

// ROS2 RCLCPP
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rclcpp/version.h"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"

// messages
#include "br_interfaces/msg/world_state.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

// our headers
#include "br_web/web_replay_convert.hpp"

using json = nlohmann::json;
namespace fs = std::filesystem;

#define REPLAY_MAX_ERR_MSGS 50		// bad messages tolerated before the bag counts as broken

// Humble rosbag2 has time_stamp, Jazzy has recv_timestamp
#if RCLCPP_VERSION_GTE(28, 0, 0)
#define BAG_STAMP recv_timestamp
#else
#define BAG_STAMP time_stamp
#endif

static double web_round(double v, double step){
	return std::round(v / step) * step;
}

static double web_r3(double v){
	return web_round(v, 0.001);
}

// One edge of the tf tree: parent <- child
struct tTf{
	std::string sParent;
	double x = 0.0, y = 0.0, z = 0.0;
	double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
};

struct tPose{
	double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0;
};

static std::string web_frame(const std::string &f){
	return (!f.empty() && f[0] == '/') ? f.substr(1) : f;
}

// a * b with a = parent <- mid, b = mid <- child
static tTf web_tfMul(const tTf &a, const tTf &b){
	tTf r;
	// rotate b.pos with a.q: v' = v + 2 w (u x v) + 2 u x (u x v)
	const double ux = a.qx, uy = a.qy, uz = a.qz, w = a.qw;
	const double vx = b.x, vy = b.y, vz = b.z;
	const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
	const double dx = uy * cz - uz * cy, dy = uz * cx - ux * cz, dz = ux * cy - uy * cx;
	r.x = a.x + vx + 2.0 * (w * cx + dx);
	r.y = a.y + vy + 2.0 * (w * cy + dy);
	r.z = a.z + vz + 2.0 * (w * cz + dz);
	r.qw = a.qw * b.qw - a.qx * b.qx - a.qy * b.qy - a.qz * b.qz;
	r.qx = a.qw * b.qx + a.qx * b.qw + a.qy * b.qz - a.qz * b.qy;
	r.qy = a.qw * b.qy - a.qx * b.qz + a.qy * b.qw + a.qz * b.qx;
	r.qz = a.qw * b.qz + a.qx * b.qy - a.qy * b.qx + a.qz * b.qw;
	return r;
}

// base <- map pose by walking child -> parent edges, false if the chain is broken
static bool web_tfChain(const std::map<std::string, tTf> &edges, const std::string &map, const std::string &base, tPose &out){
	tTf acc;
	std::string cur = base;
	for(int depth = 0; depth < 10 && cur != map; depth++){
		auto it = edges.find(cur);
		if(it == edges.end()){
			return false;
		}
		acc = web_tfMul(it->second, acc);
		cur = it->second.sParent;
	}
	if(cur != map){
		return false;
	}
	out.x = acc.x;
	out.y = acc.y;
	out.z = acc.z;
	out.yaw = std::atan2(2.0 * (acc.qw * acc.qz + acc.qx * acc.qy), 1.0 - 2.0 * (acc.qy * acc.qy + acc.qz * acc.qz));
	return true;
}

static json web_pathJson(const nav_msgs::msg::Path &m){
	json pts = json::array();
	for(const auto &p : m.poses){
		pts.push_back({web_r3(p.pose.position.x), web_r3(p.pose.position.y)});
	}
	return pts;
}

// Compact world: only spots with blocks or contested.
// spot = [id, tier, height, types, teams, contested]
static json web_worldJson(const br_interfaces::msg::WorldState &m, double t){
	json j;
	j["t"] = web_r3(t);
	j["mt"] = web_round(m.match_time, 0.01);
	j["team"] = m.team;
	j["tier"] = m.br_tier;
	j["pose"] = {web_r3(m.br_pose.x), web_r3(m.br_pose.y), web_r3(m.br_pose.theta)};
	j["carry"] = m.carry;
	j["mustika_carried"] = m.carrying_mustika;
	json spots = json::array();
	for(const auto &s : m.spots){
		if(s.height == 0 && !s.contested){
			continue;
		}
		spots.push_back({s.id, s.tier, s.height, {s.layer_type[0], s.layer_type[1], s.layer_type[2]},
			{s.layer_team[0], s.layer_team[1], s.layer_team[2]}, s.contested ? 1 : 0});
	}
	j["spots"] = spots;
	j["earth"] = m.transfer_earth;
	j["sky"] = m.transfer_sky;
	j["mandate"] = m.mandate_met;
	j["mustika"] = m.mustika_state;
	j["score"] = m.score_estimate;
	j["task"] = m.current_task;
	j["why"] = m.decision_why;
	return j;
}

// What counts as a change of the world: everything except stamp, match_time and the pose
static std::string web_worldKey(const json &w){
	json k = w;
	k.erase("t");
	k.erase("mt");
	k.erase("pose");
	return k.dump();
}

bool web_replayBuild(const std::string &bag, const tReplayOpts &opts, json &out, std::string &err, tReplayStats *stats){
	tReplayStats st;
	rosbag2_cpp::Reader reader;
	std::map<std::string, std::string> types;
	try{
		reader.open(bag);
		for(const auto &tm : reader.get_all_topics_and_types()){
			types[tm.name] = tm.type;
		}
	}catch(const std::exception &e){
		err = std::string("cannot open the bag: ") + e.what();
		return false;
	}

	rclcpp::Serialization<tf2_msgs::msg::TFMessage> serTf;
	rclcpp::Serialization<br_interfaces::msg::WorldState> serWorld;
	rclcpp::Serialization<nav_msgs::msg::Path> serPath;

	const std::string map = web_frame(opts.sMapFrame), base = web_frame(opts.sBaseFrame);
	const double period = opts.f64PoseHz > 0.0 ? 1.0 / opts.f64PoseHz : 0.1;
	std::map<std::string, tTf> edges;
	json poses = json::array(), worlds = json::array(), paths = json::array(), plans = json::array(), events = json::array();
	json worldPoses = json::array();		// fallback when the bag has no usable /tf
	std::string lastWorldKey, lastPathKey, lastPlanKey, lastTask;
	bool haveWorld = false, havePath = false, havePlan = false, haveTask = false;
	bool t0Set = false, truncated = false;
	int64_t t0 = 0;
	double tLast = 0.0, nextPose = 0.0, nextWorldPose = 0.0;
	double lastPoseT = -1.0, lastWorldPoseT = -1.0;
	tPose lastPose, lastWorldPose;
	int lastWorldTier = 0;
	std::string readErr;

	while(true){
		std::shared_ptr<rosbag2_storage::SerializedBagMessage> msg;
		try{
			if(!reader.has_next()){
				break;
			}
			msg = reader.read_next();
		}catch(const std::exception &e){
			readErr = e.what();
			truncated = true;
			break;
		}
		if(!msg || !msg->serialized_data){
			st.u64Bad++;
			continue;
		}
		st.u64Messages++;
		if(!t0Set){
			t0 = msg->BAG_STAMP;
			t0Set = true;
		}
		const double t = static_cast<double>(msg->BAG_STAMP - t0) * 1e-9;
		tLast = std::max(tLast, t);
		const std::string &topic = msg->topic_name;
		const auto ty = types.find(topic);
		if(ty == types.end()){
			continue;
		}
		try{
			rclcpp::SerializedMessage ser(*msg->serialized_data);
			if((topic == "/tf" || topic == "/tf_static") && ty->second == "tf2_msgs/msg/TFMessage"){
				tf2_msgs::msg::TFMessage m;
				serTf.deserialize_message(&ser, &m);
				for(const auto &tr : m.transforms){
					tTf e;
					e.sParent = web_frame(tr.header.frame_id);
					e.x = tr.transform.translation.x;
					e.y = tr.transform.translation.y;
					e.z = tr.transform.translation.z;
					e.qx = tr.transform.rotation.x;
					e.qy = tr.transform.rotation.y;
					e.qz = tr.transform.rotation.z;
					e.qw = tr.transform.rotation.w;
					edges[web_frame(tr.child_frame_id)] = e;
				}
				tPose p;
				if(topic == "/tf" && web_tfChain(edges, map, base, p)){
					lastPose = p;
					lastPoseT = t;
					if(t >= nextPose - 1e-9){
						poses.push_back({web_r3(t), web_r3(p.x), web_r3(p.y), web_r3(p.z), web_r3(p.yaw)});
						nextPose = t + period;
						lastPoseT = -1.0;		// sample written
					}
				}
			}else if(topic == opts.sWorldTopic && ty->second == "br_interfaces/msg/WorldState"){
				br_interfaces::msg::WorldState m;
				serWorld.deserialize_message(&ser, &m);
				json w = web_worldJson(m, t);
				const std::string key = web_worldKey(w);
				if(!haveWorld || key != lastWorldKey){
					worlds.push_back(w);
					lastWorldKey = key;
					haveWorld = true;
				}
				if(!haveTask || m.current_task != lastTask){
					events.push_back({web_r3(t), m.current_task, m.decision_why, m.score_estimate});
					lastTask = m.current_task;
					haveTask = true;
				}
				// the pose of the world message, used only when the bag has no tf
				lastWorldPose = {m.br_pose.x, m.br_pose.y, 0.0, m.br_pose.theta};
				lastWorldTier = m.br_tier;
				lastWorldPoseT = t;
				if(t >= nextWorldPose - 1e-9){
					worldPoses.push_back({web_r3(t), web_r3(m.br_pose.x), web_r3(m.br_pose.y), nullptr, web_r3(m.br_pose.theta), m.br_tier});
					nextWorldPose = t + period;
					lastWorldPoseT = -1.0;
				}
			}else if(topic == opts.sPathTopic && ty->second == "nav_msgs/msg/Path"){
				nav_msgs::msg::Path m;
				serPath.deserialize_message(&ser, &m);
				json pts = web_pathJson(m);
				const std::string key = pts.dump();
				if(!havePath || key != lastPathKey){
					paths.push_back({web_r3(t), pts});
					lastPathKey = key;
					havePath = true;
				}
			}else if(topic == opts.sPosesTopic && ty->second == "nav_msgs/msg/Path"){
				nav_msgs::msg::Path m;
				serPath.deserialize_message(&ser, &m);
				json pts = web_pathJson(m);
				const std::string key = pts.dump();
				if(!havePlan || key != lastPlanKey){
					plans.push_back({web_r3(t), pts});
					lastPlanKey = key;
					havePlan = true;
				}
			}
		}catch(const std::exception &){
			st.u64Bad++;
			if(st.u64Bad > REPLAY_MAX_ERR_MSGS && st.u64Bad * 2 > st.u64Messages){
				err = "too many unreadable messages, the bag looks corrupt";
				return false;
			}
		}
	}
	if(truncated && st.u64Messages == 0){
		err = "cannot read the bag: " + readErr;
		return false;
	}

	// the last pose sample, so the path ends where the robot ended
	if(lastPoseT >= 0.0){
		poses.push_back({web_r3(lastPoseT), web_r3(lastPose.x), web_r3(lastPose.y), web_r3(lastPose.z), web_r3(lastPose.yaw)});
	}
	if(lastWorldPoseT >= 0.0){
		worldPoses.push_back({web_r3(lastWorldPoseT), web_r3(lastWorldPose.x), web_r3(lastWorldPose.y), nullptr,
			web_r3(lastWorldPose.yaw), lastWorldTier});
	}
	bool fromWorld = false;
	if(poses.empty() && !worldPoses.empty()){
		poses = worldPoses;
		fromWorld = true;
	}

	st.u64Poses = poses.size();
	st.u64Worlds = worlds.size();
	st.u64Paths = paths.size();
	st.u64Events = events.size();

	out = json::object();
	out["version"] = 1;
	out["bag"] = fs::path(bag).filename().string();
	out["t0"] = static_cast<double>(t0) * 1e-9;
	out["duration"] = web_r3(tLast);
	out["base_link_height"] = opts.f64BaseLinkHeight;
	out["pose_from_world"] = fromWorld;
	out["pose"] = poses;				// [t, x, y, z, yaw] (+ tier when z is null)
	out["world"] = worlds;
	out["path"] = paths;				// [t, [[x, y], ...]]
	out["poses"] = plans;
	out["events"] = events;				// [t, task, why, score]
	out["stats"] = {{"messages", st.u64Messages}, {"bad", st.u64Bad}};
	if(truncated){
		out["warning"] = "the bag ends early: " + readErr;
	}
	if(stats){
		*stats = st;
	}
	return true;
}

bool web_gzip(const std::string &in, std::string &out){
	z_stream z{};
	if(deflateInit2(&z, 6, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK){
		return false;
	}
	out.assign(deflateBound(&z, static_cast<uLong>(in.size())) + 32, '\0');
	z.next_in = reinterpret_cast<Bytef *>(const_cast<char *>(in.data()));
	z.avail_in = static_cast<uInt>(in.size());
	z.next_out = reinterpret_cast<Bytef *>(&out[0]);
	z.avail_out = static_cast<uInt>(out.size());
	const int rc = deflate(&z, Z_FINISH);
	const size_t n = out.size() - z.avail_out;
	deflateEnd(&z);
	if(rc != Z_STREAM_END){
		return false;
	}
	out.resize(n);
	return true;
}

static bool web_writeAtomic(const std::string &path, const std::string &data){
	const std::string tmp = path + ".tmp";
	{
		std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
		f.write(data.data(), static_cast<std::streamsize>(data.size()));
		f.flush();
		if(!f){
			std::error_code ec;
			fs::remove(tmp, ec);
			return false;
		}
	}
	std::error_code ec;
	fs::rename(tmp, path, ec);
	return !ec;
}

bool web_replayConvert(const std::string &bag, const std::string &outPath, const tReplayOpts &opts, std::string &err, tReplayStats *stats){
	json j;
	if(!web_replayBuild(bag, opts, j, err, stats)){
		return false;
	}
	const std::string text = j.dump();
	std::string gz;
	if(!web_gzip(text, gz)){
		err = "gzip failed";
		return false;
	}
	// the gzip first: the page treats the plain file as the sign that the bag is converted
	if(!web_writeAtomic(outPath + ".gz", gz) || !web_writeAtomic(outPath, text)){
		err = "cannot write " + outPath;
		return false;
	}
	return true;
}
