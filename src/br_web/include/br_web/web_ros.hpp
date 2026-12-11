#ifndef BR_WEB_ROS_HPP
#define BR_WEB_ROS_HPP

// ROS side of the web app: web STOP, world / path / pose push, drive, match commands,
// rates
// Robot Club KMITL (RB27) BR team

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

// ROS2 RCLCPP
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"

// tf2 lib
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// iRob command message
#include "irob_msgs/msg/irob_cmd_msg.hpp"

// BR messages
#include "br_interfaces/msg/start_cmd.hpp"
#include "br_interfaces/msg/world_state.hpp"
#include "br_interfaces/srv/set_world_fact.hpp"

// our headers
#include "br_web/web_api.hpp"
#include "br_web/web_config.hpp"
#include "br_web/web_field.hpp"

#define WEB_STOP_TIME_MIL 100		// 100 millisec -> 10Hz zero cmd_vel while STOP is latched
#define WEB_WORLD_TIME_MIL 200		// 200 millisec -> world push at 5Hz at most
#define WEB_POSE_TIME_MIL 100		// 100 millisec -> TF lookup and pose push at 10Hz
#define WEB_DEADMAN_TIME_MIL 50		// 50 millisec: how often the drive dead-man is checked while driving
#define WEB_TF_FRESH_SEC 0.5		// TF older than this is not fresh
#define WEB_RATES_DROP_SEC 5.0		// topic rate subscriptions end this long after the last request

class BrWebNode : public rclcpp::Node{
	public:
		BrWebNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
		BrWebNode(const tWebConfig &cfg, const WebField *field, const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

		// push(stream, json) and subs(stream) come from the server, set before the node spins
		void web_connect(std::function<void(const std::string &, const std::string &)> push, std::function<int(const std::string &)> subs);
		// The server calls it when the client count of a stream changes (start / stop the
		// timers)
		void web_subsChanged(const std::string &stream, int count);

		// Web STOP: irob_cmd stop once, /br/freeze latched, zero cmd_vel at 10Hz until released
		void web_setEstop(bool active);
		bool web_getEstop() const;

		// Drive: clamped to the limits, refused (false, why) while STOP is latched or in
		// match_mode
		bool web_drive(double vx, double vy, double wz, std::string &why);
		void web_driveStop();

		void web_matchStart(bool blue, int zone, bool isRetry);
		void web_matchFreeze(bool active);
		// HTTP status: 200 done, 409 refused by autonomy node, 400 bad fact, 503 no service, 504
		// no answer
		int web_setFact(const std::string &factYaml, std::string &detail);
		bool web_matchRunning();

		std::string web_worldJson();			// "" until the first /br/world
		tWebRosState web_rosState();
		std::string web_topicRatesJson();

	private:
		struct tRate{
			rclcpp::GenericSubscription::SharedPtr sub;
			std::atomic<unsigned long long> u64Count{0};
			unsigned long long u64Last = 0;
			double f64LastTime = 0.0;
			double f64Hz = -1.0;			// -1 until one full window was measured
		};

		void web_init();
		void web_stopTimer();
		void web_worldCallback(br_interfaces::msg::WorldState::ConstSharedPtr msg);
		void web_pathCallback(nav_msgs::msg::Path::ConstSharedPtr msg);
		void web_worldTimer();
		void web_poseTimer();
		void web_deadmanTimer();
		void web_ratesTimer();
		void web_stopDriving();
		bool web_lookup(tWebRosState &out);

		tWebConfig cfg;
		const WebField *field;

		// Pub
		rclcpp::Publisher<irob_msgs::msg::IrobCmdMsg>::SharedPtr pubIrobCmd;
		rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pubFreeze;
		rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubCmdVel;
		rclcpp::Publisher<br_interfaces::msg::StartCmd>::SharedPtr pubStart;

		// Sub
		rclcpp::Subscription<br_interfaces::msg::WorldState>::SharedPtr subWorld;
		rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subPath;

		rclcpp::Client<br_interfaces::srv::SetWorldFact>::SharedPtr cliFact;

		rclcpp::TimerBase::SharedPtr timerStop;
		rclcpp::TimerBase::SharedPtr timerWorld;
		rclcpp::TimerBase::SharedPtr timerPose;
		rclcpp::TimerBase::SharedPtr timerDeadman;
		rclcpp::TimerBase::SharedPtr timerRates;

		std::unique_ptr<tf2_ros::Buffer> tfBuffer;
		std::shared_ptr<tf2_ros::TransformListener> tfListener;

		std::atomic<bool> bEstop{false};
		std::function<void(const std::string &, const std::string &)> pushFn;
		std::function<int(const std::string &)> subsFn;

		std::mutex mtxWorld;
		br_interfaces::msg::WorldState::ConstSharedPtr lastWorld;
		double f64WorldTime = -1.0;
		std::atomic<bool> bWorldPending{false};

		std::mutex mtxDrive;
		bool bDriving = false;
		double f64LastDrive = 0.0;

		std::mutex mtxRates;
		std::map<std::string, std::shared_ptr<tRate>> mRates;
		double f64RatesRequest = 0.0;

		std::string sIrobCmdTopic;
		std::string sFreezeTopic;
		std::string sCmdVelTopic;
		std::string sStartTopic;
		std::string sWorldTopic;
		std::string sPathTopic;
		std::string sFactService;
		std::string sMapFrame;
		std::string sBaseFrame;
		double f64BaseLinkHeight = 0.3;
		double f64MatchLength = 180.0;
};

// WorldState as the JSON of /api/world and the "world" stream
std::string web_worldToJson(const br_interfaces::msg::WorldState &msg);

// Runs the node on its own thread, the HTTP server keeps the main one
class WebRosThread{
	public:
		explicit WebRosThread(std::shared_ptr<BrWebNode> node);
		~WebRosThread();

	private:
		rclcpp::executors::SingleThreadedExecutor executor;
		std::thread thread;
};

#endif
