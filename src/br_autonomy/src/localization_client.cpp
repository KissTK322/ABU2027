// BR localization client, Cartographer trajectory (re)start at a zone pose
// Robot Club KMITL (RB27) BR team

#include "localization_client.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#ifdef BR_HAVE_CARTOGRAPHER_MSGS
#include "cartographer_ros_msgs/msg/status_code.hpp"
#include "cartographer_ros_msgs/srv/finish_trajectory.hpp"
#include "cartographer_ros_msgs/srv/start_trajectory.hpp"
#include "geometry_msgs/msg/pose.hpp"
#endif

namespace br_autonomy{

using br_bt::OpStatus;

struct LocalizationClient::Impl{
	Impl(rclcpp::Node& n, LocalizationParams params) : node(n), p(std::move(params)), t_req(n.now()){}
	rclcpp::Node& node;
	LocalizationParams p;
	OpStatus st = OpStatus::Idle;
	std::string detail;
	int current_id = -1;    // trajectory id started by us (-1: none yet)
	uint64_t generation = 0; // supersedes callbacks of older requests
	rclcpp::Time t_req;

#ifdef BR_HAVE_CARTOGRAPHER_MSGS
	rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedPtr start_cli;
	rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedPtr finish_cli;
	br::Pose2 want{};
	double want_z = 0;
	rclcpp::TimerBase::SharedPtr wait;
	rclcpp::Time t_started{0, 0, RCL_ROS_TIME};

	void after(double s, std::function<void()> f){
		wait = node.create_wall_timer(std::chrono::duration<double>(s), [this, f]() {
				wait->cancel();
				f();
			});
	}

	void doFinish(uint64_t gen){
		auto req = std::make_shared<cartographer_ros_msgs::srv::FinishTrajectory::Request>();
		req->trajectory_id = current_id;
		finish_cli->async_send_request(req, [this, gen](rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedFuture f) {
				if(gen != generation) return;
				const auto r = f.get();
				if(r->status.code != cartographer_ros_msgs::msg::StatusCode::OK)
					RCLCPP_WARN(node.get_logger(), "finish_trajectory code %d: %s", r->status.code, r->status.message.c_str());
				after(p.start_wait_s, [this, gen]() {
						if(gen == generation) doStart(gen);
					});
			});
	}

	void doStart(uint64_t gen){
		using Req = cartographer_ros_msgs::srv::StartTrajectory::Request;
		auto req = std::make_shared<Req>();
		req->configuration_directory = p.configuration_directory;
		req->configuration_basename = p.configuration_basename;
		req->use_initial_pose = true;
		// Pose from the map origin (start of trajectory 0).
		// origin = its x, y, z, yaw in the field frame
		const double ox = p.origin.size() > 3 ? p.origin[0] : 0.0;
		const double oy = p.origin.size() > 3 ? p.origin[1] : 0.0;
		const double oz = p.origin.size() > 3 ? p.origin[2] : 0.0;
		const double oyaw = p.origin.size() > 3 ? p.origin[3] : 0.0;
		const double dx = want.x - ox;
		const double dy = want.y - oy;
		const double ryaw = want.yaw - oyaw;
		req->initial_pose.position.x = std::cos(oyaw) * dx + std::sin(oyaw) * dy;
		req->initial_pose.position.y = -std::sin(oyaw) * dx + std::cos(oyaw) * dy;
		req->initial_pose.position.z = want_z - oz;
		req->initial_pose.orientation.z = std::sin(ryaw / 2.0);
		req->initial_pose.orientation.w = std::cos(ryaw / 2.0);
		req->relative_to_trajectory_id = p.relative_to_trajectory_id;
		start_cli->async_send_request(req, [this, gen](rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedFuture f) {
				if(gen != generation) return;
				const auto r = f.get();
				if(r->status.code == cartographer_ros_msgs::msg::StatusCode::OK){
					current_id = r->trajectory_id;
					t_started = node.now();
					st = OpStatus::Succeeded;
					detail = "trajectory " + std::to_string(current_id);
				}else{
					st = OpStatus::Failed;
					detail = "start_trajectory code " + std::to_string(r->status.code) + ": " + r->status.message;
				}
			});
	}
#endif
};

LocalizationClient::LocalizationClient(rclcpp::Node& node, LocalizationParams p) : impl_(new Impl(node, std::move(p))){
#ifdef BR_HAVE_CARTOGRAPHER_MSGS
	if(impl_->p.mode == "cartographer"){
		impl_->start_cli = node.create_client<cartographer_ros_msgs::srv::StartTrajectory>(impl_->p.start_service);
		impl_->finish_cli = node.create_client<cartographer_ros_msgs::srv::FinishTrajectory>(impl_->p.finish_service);
	}
#endif
	if(impl_->p.mode == "cartographer" && !haveCartographer())
		RCLCPP_ERROR(
			node.get_logger(),
			"localization.mode=cartographer but br_autonomy was built without cartographer_ros_msgs; reinit will fail"
		);
	if(impl_->p.mode != "cartographer" && impl_->p.mode != "none")
		RCLCPP_ERROR(
			node.get_logger(),
			"unknown localization.mode '%s' (none | cartographer)",
			impl_->p.mode.c_str()
		);
}

LocalizationClient::~LocalizationClient() = default;

OpStatus LocalizationClient::status() const{
	Impl& s = *impl_;
	if(s.st == OpStatus::Running && (s.node.now() - s.t_req).seconds() > s.p.timeout_s){
		s.st = OpStatus::Failed;
		s.detail = "timeout";
		++s.generation;
	}
	return s.st;
}

const std::string& LocalizationClient::detail() const{
	return impl_->detail;
}

void LocalizationClient::reinit(const br::Pose2& p, double z){
	Impl& s = *impl_;
	++s.generation;
	s.t_req = s.node.now();
	s.detail.clear();
	if(s.p.mode == "none"){
		s.st = OpStatus::Succeeded;
		s.detail = "mode none: nothing to do";
		return;
	}
#ifdef BR_HAVE_CARTOGRAPHER_MSGS
	if(s.p.mode == "cartographer"){
		s.st = OpStatus::Running;
		s.want = p;
		s.want_z = z;
		const uint64_t gen = s.generation;
		if(!s.start_cli->service_is_ready()){
			s.st = OpStatus::Failed;
			s.detail = "start_trajectory service not available";
			return;
		}
		if(s.current_id >= 0 && s.finish_cli->service_is_ready()){
			const double run = (s.node.now() - s.t_started).seconds();
			s.after(std::max(0.0, std::min(s.p.min_run_s, s.p.min_run_s - run)), [&s, gen]() {
					if(gen == s.generation) s.doFinish(gen);
				});
		}else{
			s.doStart(gen);
		}
		return;
	}
#endif
	(void)p;
	(void)z;
	s.st = OpStatus::Failed;
	s.detail = "localization mode '" + s.p.mode + "' is not available in this build";
}

} // namespace br_autonomy
