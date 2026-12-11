// BR web app tests: replay converter and the /api/replay endpoints
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>

#include <unistd.h>
#include <zlib.h>

#include <gtest/gtest.h>

// ROS2 RCLCPP
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_options.hpp"

// messages
#include "br_interfaces/msg/world_state.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

// JSON
#include <nlohmann/json.hpp>

// our headers
#include "br_web/web_api.hpp"
#include "br_web/web_replay.hpp"
#include "br_web/web_replay_convert.hpp"

using json = nlohmann::json;
namespace fs = std::filesystem;

#define SEC 1000000000LL

// Writes a small bag with the real message types
class BagMaker{
	public:
		explicit BagMaker(const fs::path &dir){
			rosbag2_storage::StorageOptions so;
			so.uri = dir.string();
			so.storage_id = "sqlite3";
			writer.open(so, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
		}
		void topic(const std::string &name, const std::string &type){
			rosbag2_storage::TopicMetadata tm;
			tm.name = name;
			tm.type = type;
			tm.serialization_format = "cdr";
			writer.create_topic(tm);
		}
		template<typename T>
		void put(const std::string &name, const std::string &type, const T &msg, int64_t ns){
			rclcpp::Serialization<T> ser;
			auto sm = std::make_shared<rclcpp::SerializedMessage>();
			ser.serialize_message(&msg, sm.get());
			writer.write(sm, name, type, rclcpp::Time(ns));
		}
		void tf(const std::string &parent, const std::string &child, double x, double y, double z, double yaw, int64_t ns,
				const std::string &topicName = "/tf"){
			tf2_msgs::msg::TFMessage m;
			geometry_msgs::msg::TransformStamped t;
			t.header.frame_id = parent;
			t.child_frame_id = child;
			t.transform.translation.x = x;
			t.transform.translation.y = y;
			t.transform.translation.z = z;
			t.transform.rotation.z = std::sin(yaw / 2.0);
			t.transform.rotation.w = std::cos(yaw / 2.0);
			m.transforms.push_back(t);
			put(topicName, "tf2_msgs/msg/TFMessage", m, ns);
		}
		void world(double matchTime, int score, const std::string &task, int64_t ns, double x = 0.0, int height = 0){
			br_interfaces::msg::WorldState m;
			m.match_time = static_cast<float>(matchTime);
			m.score_estimate = score;
			m.current_task = task;
			m.decision_why = "why " + task;
			m.br_pose.x = x;
			m.br_tier = 1;
			br_interfaces::msg::SpotState s;
			s.id = "L1_own_S";
			s.height = static_cast<uint8_t>(height);
			s.layer_type = {1, 0, 0};
			m.spots.push_back(s);
			br_interfaces::msg::SpotState e;
			e.id = "L1_own_N";
			m.spots.push_back(e);
			put("/br/world", "br_interfaces/msg/WorldState", m, ns);
		}
		void path(const std::string &name, double x, int64_t ns){
			nav_msgs::msg::Path m;
			for(int i = 0; i < 3; i++){
				geometry_msgs::msg::PoseStamped p;
				p.pose.position.x = x + i;
				p.pose.position.y = 1.0;
				m.poses.push_back(p);
			}
			put(name, "nav_msgs/msg/Path", m, ns);
		}
		void close(){
			writer.close();
		}

	private:
		rosbag2_cpp::Writer writer;
};

class WebReplayTest : public ::testing::Test{
	protected:
		void SetUp() override{
			dir = fs::temp_directory_path() / ("br_web_replay_" + std::to_string(::getpid()));
			fs::remove_all(dir);
			fs::create_directories(dir);
		}
		void TearDown() override{
			fs::remove_all(dir);
		}
		static void declare(BagMaker &b){
			b.topic("/tf", "tf2_msgs/msg/TFMessage");
			b.topic("/tf_static", "tf2_msgs/msg/TFMessage");
			b.topic("/br/world", "br_interfaces/msg/WorldState");
			b.topic("/br/planned_path", "nav_msgs/msg/Path");
			b.topic("/br/poses", "nav_msgs/msg/Path");
		}
		// 3 s of tf at 100 Hz, world at 5 Hz that changes only a few times, one path
		fs::path fullBag(const std::string &name){
			const fs::path p = dir / name;
			{
				BagMaker b(p);
				declare(b);
				for(int i = 0; i <= 300; i++){
					const double t = i * 0.01;
					b.tf("map", "base_link", t, 2.0, 1.1, 0.5, 100 * SEC + i * 10000000LL);
					if(i % 20 == 0){
						const int k = i / 20;			// 0..15, 5 Hz
						const int score = k < 8 ? 0 : 5;
						const std::string task = k < 4 ? "GO L1" : (k < 12 ? "PLACE L1_own_S" : "DONE");
						b.world(k * 0.2, score, task, 100 * SEC + i * 10000000LL, t, score ? 1 : 0);
					}
				}
				b.path("/br/planned_path", 0.0, 100 * SEC + 50000000LL);
				b.path("/br/planned_path", 0.0, 100 * SEC + 1000000000LL);		// same again, no change
				b.path("/br/planned_path", 1.0, 100 * SEC + 2000000000LL);
				b.path("/br/poses", 5.0, 100 * SEC + 60000000LL);
				b.close();
			}
			return p;
		}
		fs::path dir;
};

TEST_F(WebReplayTest, PoseIsDecimatedTo10Hz){
	const fs::path bag = fullBag("a");
	json j;
	std::string err;
	tReplayStats st;
	ASSERT_TRUE(web_replayBuild(bag.string(), tReplayOpts(), j, err, &st)) << err;
	const auto &pose = j["pose"];
	// 301 tf messages over 3 s -> about 31 samples
	EXPECT_GE(pose.size(), 30u);
	EXPECT_LE(pose.size(), 32u);
	EXPECT_NEAR(pose[0][0].get<double>(), 0.0, 1e-6);
	for(size_t i = 1; i < pose.size(); i++){
		EXPECT_GE(pose[i][0].get<double>() - pose[i - 1][0].get<double>(), 0.099) << i;
	}
	// last sample is the last message, so the path ends where the robot ended
	EXPECT_NEAR(pose.back()[0].get<double>(), 3.0, 1e-6);
	EXPECT_NEAR(pose.back()[1].get<double>(), 3.0, 1e-6);
	EXPECT_NEAR(pose.back()[2].get<double>(), 2.0, 1e-6);
	EXPECT_NEAR(pose.back()[3].get<double>(), 1.1, 1e-6);
	EXPECT_NEAR(pose.back()[4].get<double>(), 0.5, 1e-3);
	EXPECT_NEAR(j["duration"].get<double>(), 3.0, 1e-6);
	EXPECT_EQ(st.u64Bad, 0u);
}

TEST_F(WebReplayTest, WorldOnlyWhenItChanges){
	const fs::path bag = fullBag("b");
	json j;
	std::string err;
	ASSERT_TRUE(web_replayBuild(bag.string(), tReplayOpts(), j, err)) << err;
	// 16 world messages, content changes at k = 0 (first), 4 (task), 8 (score), 12 (task)
	const auto &w = j["world"];
	ASSERT_EQ(w.size(), 4u);
	EXPECT_EQ(w[0]["task"], "GO L1");
	EXPECT_EQ(w[1]["task"], "PLACE L1_own_S");
	EXPECT_EQ(w[2]["score"], 5);
	EXPECT_EQ(w[3]["task"], "DONE");
	// empty spots are left out, the one with a block stays
	EXPECT_EQ(w[0]["spots"].size(), 0u);
	ASSERT_EQ(w[2]["spots"].size(), 1u);
	EXPECT_EQ(w[2]["spots"][0][0], "L1_own_S");
	// task events follow the task changes
	const auto &ev = j["events"];
	ASSERT_EQ(ev.size(), 3u);
	EXPECT_EQ(ev[1][1], "PLACE L1_own_S");
	EXPECT_NEAR(ev[1][0].get<double>(), 0.8, 1e-6);
	EXPECT_EQ(ev[2][1], "DONE");
}

TEST_F(WebReplayTest, PathsOnChange){
	const fs::path bag = fullBag("c");
	json j;
	std::string err;
	ASSERT_TRUE(web_replayBuild(bag.string(), tReplayOpts(), j, err)) << err;
	ASSERT_EQ(j["path"].size(), 2u);
	EXPECT_NEAR(j["path"][1][0].get<double>(), 2.0, 1e-6);
	EXPECT_EQ(j["path"][1][1].size(), 3u);
	EXPECT_NEAR(j["path"][1][1][0][0].get<double>(), 1.0, 1e-6);
	ASSERT_EQ(j["poses"].size(), 1u);
}

TEST_F(WebReplayTest, TfChainAndStaticFrames){
	const fs::path p = dir / "chain";
	{
		BagMaker b(p);
		declare(b);
		b.tf("map", "odom", 1.0, 0.0, 0.0, 0.0, 10 * SEC);
		b.tf("odom", "base_link", 1.0, 0.0, 0.5, M_PI / 2.0, 10 * SEC + 1);
		b.tf("odom", "base_link", 1.0, 1.0, 0.5, M_PI / 2.0, 10 * SEC + 200000000LL);
		b.close();
	}
	json j;
	std::string err;
	ASSERT_TRUE(web_replayBuild(p.string(), tReplayOpts(), j, err)) << err;
	ASSERT_EQ(j["pose"].size(), 2u);
	EXPECT_NEAR(j["pose"][1][1].get<double>(), 2.0, 1e-3);
	EXPECT_NEAR(j["pose"][1][2].get<double>(), 1.0, 1e-3);
	EXPECT_NEAR(j["pose"][1][4].get<double>(), M_PI / 2.0, 1e-3);
}

TEST_F(WebReplayTest, PoseFromWorldWhenNoTf){
	const fs::path p = dir / "notf";
	{
		BagMaker b(p);
		declare(b);
		for(int i = 0; i < 40; i++){
			b.world(i * 0.05, 0, "GO", 5 * SEC + i * 50000000LL, i * 0.05);
		}
		b.close();
	}
	json j;
	std::string err;
	ASSERT_TRUE(web_replayBuild(p.string(), tReplayOpts(), j, err)) << err;
	EXPECT_TRUE(j["pose_from_world"].get<bool>());
	EXPECT_GE(j["pose"].size(), 19u);
	EXPECT_TRUE(j["pose"][0][3].is_null());		// no z, the page takes the tier
	EXPECT_EQ(j["pose"][0][5], 1);
	EXPECT_EQ(j["world"].size(), 1u);			// nothing but the clock changed
}

TEST_F(WebReplayTest, EmptyBag){
	const fs::path p = dir / "empty";
	{
		BagMaker b(p);
		declare(b);
		b.close();
	}
	json j;
	std::string err;
	ASSERT_TRUE(web_replayBuild(p.string(), tReplayOpts(), j, err)) << err;
	EXPECT_EQ(j["pose"].size(), 0u);
	EXPECT_EQ(j["world"].size(), 0u);
	EXPECT_EQ(j["events"].size(), 0u);
	EXPECT_NEAR(j["duration"].get<double>(), 0.0, 1e-9);
}

TEST_F(WebReplayTest, MissingAndCorruptBags){
	json j;
	std::string err;
	EXPECT_FALSE(web_replayBuild((dir / "nothing").string(), tReplayOpts(), j, err));
	EXPECT_FALSE(err.empty());

	// metadata that is not YAML of a bag
	fs::create_directories(dir / "junk");
	std::ofstream(dir / "junk" / "metadata.yaml") << "this: [is not\n a bag";
	err.clear();
	EXPECT_FALSE(web_replayBuild((dir / "junk").string(), tReplayOpts(), j, err));
	EXPECT_FALSE(err.empty());

	// a good bag whose data file was overwritten with noise
	const fs::path bag = fullBag("noise");
	for(const auto &e : fs::directory_iterator(bag)){
		if(e.path().extension() == ".db3"){
			std::ofstream f(e.path(), std::ios::binary | std::ios::trunc);
			for(int i = 0; i < 4096; i++){
				f.put(static_cast<char>((i * 131 + 7) & 0xff));
			}
		}
	}
	err.clear();
	EXPECT_FALSE(web_replayBuild(bag.string(), tReplayOpts(), j, err));
	EXPECT_FALSE(err.empty());

	// the file output is not created for a bad bag
	const std::string out = (dir / "bad.replay.json").string();
	EXPECT_FALSE(web_replayConvert(bag.string(), out, tReplayOpts(), err));
	EXPECT_FALSE(fs::exists(out));
	EXPECT_FALSE(fs::exists(out + ".gz"));
}

TEST_F(WebReplayTest, ConvertWritesJsonAndGzip){
	const fs::path bag = fullBag("d");
	const std::string out = (dir / "d.replay.json").string();
	std::string err;
	ASSERT_TRUE(web_replayConvert(bag.string(), out, tReplayOpts(), err)) << err;
	std::ifstream f(out);
	json plain = json::parse(f);
	EXPECT_EQ(plain["version"], 1);
	EXPECT_EQ(plain["bag"], "d");
	ASSERT_TRUE(fs::exists(out + ".gz"));
	EXPECT_LT(fs::file_size(out + ".gz"), fs::file_size(out));
}

// ---- endpoints ----

class WebReplayApiTest : public WebReplayTest{
	protected:
		void SetUp() override{
			WebReplayTest::SetUp();
			cfg.sBagsDir = dir.string();
			cfg.sReplayBin = BR_REPLAY_BIN;
			cfg.sLogDir = (dir / "log").string();
			cfg.f64TermAfter = 0.4;
			cfg.f64KillAfter = 1.0;
			cfg.f64RequiresDelay = 0.0;
			tWebProfile fake;
			fake.sName = "fake";
			fake.sTitle = "fake";
			fake.sCommand = "sleep 30";
			cfg.vProfiles = {fake};
			profiles = std::make_unique<WebProfiles>(cfg);
			replay = std::make_unique<WebReplay>(cfg, profiles.get());
			fullBag("br-one");
		}
		void TearDown() override{
			replay.reset();
			profiles.reset();
			WebReplayTest::TearDown();
		}
		tWebResponse call(const std::string &method, const std::string &path, const std::string &query = "",
				const std::string &body = "", const std::string &enc = ""){
			tWebRequest r;
			r.sMethod = method;
			r.sPath = "/api/replay/" + path;
			r.sQuery = query;
			r.sBody = body;
			r.sAcceptEncoding = enc;
			return replay->web_handle(r, {"replay", path});
		}
		json bag(const std::string &name){
			const json all = json::parse(call("GET", "bags").sBody);
			for(const auto &b : all["bags"]){
				if(b["name"] == name){
					return b;
				}
			}
			return json();
		}
		tWebConfig cfg;
		std::unique_ptr<WebProfiles> profiles;
		std::unique_ptr<WebReplay> replay;
};

TEST_F(WebReplayApiTest, ListConvertAndData){
	json b = bag("br-one");
	ASSERT_FALSE(b.is_null());
	EXPECT_EQ(b["state"], "new");
	EXPECT_TRUE(b["valid"].get<bool>());
	EXPECT_GT(b["size"].get<double>(), 1000.0);
	EXPECT_EQ(b["messages"].get<int>(), 301 + 16 + 3 + 1);
	EXPECT_NEAR(b["duration"].get<double>(), 3.0, 0.05);
	EXPECT_GT(b["start"].get<double>(), 90.0);

	// data before the conversion
	EXPECT_EQ(call("GET", "data", "bag=br-one").i32Status, 404);

	tWebResponse r = call("POST", "convert", "", "{\"bag\":\"br-one\"}");
	ASSERT_EQ(r.i32Status, 200) << r.sBody;
	ASSERT_TRUE(replay->web_waitIdle(30.0));
	b = bag("br-one");
	EXPECT_EQ(b["state"], "ready") << b.dump();
	EXPECT_GT(b["converted_size"].get<double>(), 100.0);

	// plain JSON
	r = call("GET", "data", "bag=br-one");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_TRUE(r.sEncoding.empty());
	json j = json::parse(r.sBody);
	EXPECT_EQ(j["world"].size(), 4u);
	EXPECT_GE(j["pose"].size(), 30u);

	// gzip when the browser accepts it, same content
	r = call("GET", "data", "bag=br-one", "", "gzip, deflate");
	ASSERT_EQ(r.i32Status, 200);
	EXPECT_EQ(r.sEncoding, "gzip");
	std::string plain(1 << 20, '\0');
	z_stream z{};
	ASSERT_EQ(inflateInit2(&z, 15 + 16), Z_OK);
	z.next_in = reinterpret_cast<Bytef *>(&r.sBody[0]);
	z.avail_in = static_cast<uInt>(r.sBody.size());
	z.next_out = reinterpret_cast<Bytef *>(&plain[0]);
	z.avail_out = static_cast<uInt>(plain.size());
	ASSERT_EQ(inflate(&z, Z_FINISH), Z_STREAM_END);
	plain.resize(plain.size() - z.avail_out);
	inflateEnd(&z);
	EXPECT_EQ(json::parse(plain)["world"].size(), 4u);
}

TEST_F(WebReplayApiTest, BadRequests){
	EXPECT_EQ(call("POST", "convert", "", "not json").i32Status, 400);
	EXPECT_EQ(call("POST", "convert", "", "{}").i32Status, 400);
	EXPECT_EQ(call("POST", "convert", "", "{\"bag\":\"../etc\"}").i32Status, 400);
	EXPECT_EQ(call("POST", "convert", "", "{\"bag\":\"a/b\"}").i32Status, 400);
	EXPECT_EQ(call("POST", "convert", "", "{\"bag\":\".hidden\"}").i32Status, 400);
	EXPECT_EQ(call("POST", "convert", "", "{\"bag\":\"nope\"}").i32Status, 404);
	EXPECT_EQ(call("GET", "data", "bag=..%2Fx").i32Status, 400);
	EXPECT_EQ(call("GET", "data", "").i32Status, 400);
	EXPECT_EQ(call("GET", "data", "bag=nope").i32Status, 404);
	EXPECT_EQ(call("DELETE", "bags").i32Status, 404);
}

TEST_F(WebReplayApiTest, RefusedWhileFakeRuns){
	std::string err;
	ASSERT_TRUE(profiles->web_start("fake", err)) << err;
	tWebResponse r = call("POST", "convert", "", "{\"bag\":\"br-one\"}");
	EXPECT_EQ(r.i32Status, 409);
	EXPECT_NE(r.sBody.find("fake"), std::string::npos);
	EXPECT_NE(json::parse(call("GET", "bags").sBody)["blocked"].get<std::string>(), "");
	profiles->web_stop("fake");
	for(int i = 0; i < 250 && profiles->web_info("fake").sState != "stopped"; i++){
		profiles->web_tick();
		usleep(20000);
	}
	EXPECT_EQ(call("POST", "convert", "", "{\"bag\":\"br-one\"}").i32Status, 200);
	ASSERT_TRUE(replay->web_waitIdle(30.0));
}

TEST_F(WebReplayApiTest, CorruptBagGivesErrorState){
	fs::create_directories(dir / "br-bad");
	std::ofstream(dir / "br-bad" / "metadata.yaml") << "garbage: [";
	json b = bag("br-bad");
	ASSERT_FALSE(b.is_null());
	EXPECT_FALSE(b["valid"].get<bool>());
	ASSERT_EQ(call("POST", "convert", "", "{\"bag\":\"br-bad\"}").i32Status, 200);
	ASSERT_TRUE(replay->web_waitIdle(30.0));
	b = bag("br-bad");
	EXPECT_EQ(b["state"], "error");
	EXPECT_FALSE(b["error"].get<std::string>().empty());
	EXPECT_EQ(call("GET", "data", "bag=br-bad").i32Status, 404);
}

TEST_F(WebReplayApiTest, OneConversionAtATime){
	fullBag("br-two");
	ASSERT_EQ(call("POST", "convert", "", "{\"bag\":\"br-one\"}").i32Status, 200);
	tWebResponse r = call("POST", "convert", "", "{\"bag\":\"br-two\"}");
	// the first one may already be done on a fast machine, then the second is accepted
	EXPECT_TRUE(r.i32Status == 409 || r.i32Status == 200) << r.i32Status;
	ASSERT_TRUE(replay->web_waitIdle(30.0));
}

// ---- through the PIN router ----

TEST(WebReplayRouter, NeedsPinAndReplay){
	tWebConfig cfg;
	cfg.sBagsDir = (fs::temp_directory_path() / ("br_web_replay_r_" + std::to_string(::getpid()))).string();
	fs::create_directories(cfg.sBagsDir);
	WebAuth auth("4321");
	WebProfiles profiles(cfg);
	WebHealth health;
	WebApi api(cfg, auth, profiles, health);
	tWebRequest r;
	r.sMethod = "GET";
	r.sPath = "/api/replay/bags";
	r.sIp = "1.2.3.4";
	EXPECT_EQ(api.web_handle(r).i32Status, 401);
	r.sPinHeader = "4321";
	EXPECT_EQ(api.web_handle(r).i32Status, 503);		// no replay object set
	WebReplay replay(cfg, &profiles);
	api.web_setReplay(&replay);
	tWebResponse ok = api.web_handle(r);
	EXPECT_EQ(ok.i32Status, 200);
	EXPECT_EQ(json::parse(ok.sBody)["bags"].size(), 0u);
	fs::remove_all(cfg.sBagsDir);
}
