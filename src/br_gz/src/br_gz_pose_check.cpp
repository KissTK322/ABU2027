// BR gz pose check, Cartographer pose (map -> base_link) against the gz truth
// The gz odometry is in the field frame, so it is the truth, compared at the same stamp
// Robot Club KMITL (RB27) BR team

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

class br_rbc_gz_pose_check : public rclcpp::Node{

	public:

	br_rbc_gz_pose_check() : Node("br_gz_pose_check"), tfBuffer(this->get_clock()), tfListener(tfBuffer){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR gz pose check..."
		);

		declare_parameter("map_frame", "map");
		get_parameter("map_frame", sMap);

		declare_parameter("odom_frame", "odom");
		get_parameter("odom_frame", sOdom);

		declare_parameter("base_frame", "base_link");
		get_parameter("base_frame", sBase);

		// Floor height of the tiers: ground, L1, L2 (field_2027.yaml)
		declare_parameter("tier_z", std::vector<double>{0.0, 0.6, 0.9});
		get_parameter("tier_z", vTierZ);

		// Same thresholds as the tier detector of br_autonomy
		// (floor height under 0.3 ground, under 0.75 L1, else L2)
		declare_parameter("tier_thresholds", std::vector<double>{0.3, 0.75});
		get_parameter("tier_thresholds", vTierThr);

		// Truth floor must be this close to a tier floor to count (not on the ramp)
		declare_parameter("truth_tier_tol", 0.03);
		get_parameter("truth_tier_tol", f64TruthTol);

		declare_parameter("base_link_height", 0.5);
		get_parameter("base_link_height", f64BaseHeight);

		declare_parameter("rate", 10.0);
		get_parameter("rate", f64Rate);

		declare_parameter("csv_file", "");
		get_parameter("csv_file", sCsv);

		// Samples before this sim time (s) are ignored (trajectory not started)
		declare_parameter("skip_s", 0.0);
		get_parameter("skip_s", f64Skip);

		// Observer mode: the estimate is on its own TF topic (/tf_carto) with
		// the static TF, the truth stays on /tf (the robot drives on the truth)
		declare_parameter("est_tf_topic", "");
		get_parameter("est_tf_topic", sEstTopic);
		if(!sEstTopic.empty()){
			pEstBuffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
			subEst = create_subscription<tf2_msgs::msg::TFMessage>(
				sEstTopic, rclcpp::QoS(100),
				[this](const tf2_msgs::msg::TFMessage::SharedPtr m){
					for(const auto& t : m->transforms)
						pEstBuffer->setTransform(t, "est", false);
				}
			);
			subEstStatic = create_subscription<tf2_msgs::msg::TFMessage>(
				"/tf_static", rclcpp::QoS(100).transient_local(),
				[this](const tf2_msgs::msg::TFMessage::SharedPtr m){
					for(const auto& t : m->transforms)
						pEstBuffer->setTransform(t, "est_static", true);
				}
			);
		}

		if(!sCsv.empty()){
			fCsv = std::fopen(sCsv.c_str(), "w");
			if(fCsv)
				std::fprintf(fCsv, "t,tx,ty,tz,tyaw,ex,ey,ez,eyaw,err_xy,err_yaw,truth_tier,est_tier,age\n");
		}

		timer = this->create_wall_timer(
			std::chrono::duration<double>(1.0 / f64Rate),
			std::bind(&br_rbc_gz_pose_check::check_tick, this)
		);
		tPrint = this->now();

		RCLCPP_INFO(this->get_logger(), "BR gz pose check started! %s -> %s against %s -> %s", sMap.c_str(), sBase.c_str(), sOdom.c_str(), sBase.c_str());
	}

	~br_rbc_gz_pose_check(){
		check_summary();
		if(fCsv)
			std::fclose(fCsv);
	}

	// Result line for the tests, also printed at the end
	void check_summary(){
		if(bPrinted)
			return;
		bPrinted = true;
		RCLCPP_INFO(
			this->get_logger(),
			"POSE_CHECK samples %d mean_xy %.4f max_xy %.4f max_yaw_deg %.2f tier_wrong %d tier_undecided %d tier_checked %d",
			iN,
			iN > 0 ? f64SumXy / iN : 0.0,
			f64MaxXy,
			f64MaxYaw * 180.0 / M_PI,
			iTierWrong,
			iTierUndecided,
			iTierChecked
		);
	}

	private:

	/* PARAMETERS */
	std::string sMap;
	std::string sOdom;
	std::string sBase;
	std::vector<double> vTierZ;
	std::vector<double> vTierThr{0.3, 0.75};
	double f64TruthTol = 0.03;
	double f64BaseHeight = 0.5;
	double f64Rate = 10.0;
	double f64Skip = 0.0;
	std::string sCsv;
	std::string sEstTopic;
	FILE* fCsv = nullptr;
	std::unique_ptr<tf2_ros::Buffer> pEstBuffer;
	rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subEst;
	rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subEstStatic;

	tf2_ros::Buffer tfBuffer;
	tf2_ros::TransformListener tfListener;
	rclcpp::TimerBase::SharedPtr timer;
	rclcpp::Time tPrint;
	rclcpp::Time tLast{0, 0, RCL_ROS_TIME};

	int iN = 0;
	double f64SumXy = 0.0;
	double f64MaxXy = 0.0;
	double f64MaxYaw = 0.0;
	int iTierWrong = 0;
	int iTierUndecided = 0;
	int iTierChecked = 0;
	bool bPrinted = false;

	static double check_yaw(const geometry_msgs::msg::Quaternion& q){
		return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	}

	// Tier whose floor is nearest to z - base height, -1 when none is within tol
	int check_tier(double z, double tol){
		const double floor = z - f64BaseHeight;
		int best = -1;
		double bestD = tol;
		for(size_t i = 0; i < vTierZ.size(); i++){
			const double d = std::fabs(floor - vTierZ[i]);
			if(d <= bestD){
				bestD = d;
				best = static_cast<int>(i);
			}
		}
		return best;
	}

	// Tier of the detector, from the floor height under the robot
	int check_class(double z){
		const double floor = z - f64BaseHeight;
		int t = 0;
		for(const double thr : vTierThr)
			if(floor >= thr)
				t++;
		return t;
	}

	void check_tick(){
		geometry_msgs::msg::TransformStamped est, truth;
		try{
			est = pEstBuffer ? pEstBuffer->lookupTransform(sMap, sBase, tf2::TimePointZero) : tfBuffer.lookupTransform(sMap, sBase, tf2::TimePointZero);
			// Truth at the stamp of the estimate (the latest common time of the chain)
			truth = tfBuffer.lookupTransform(sOdom, sBase, est.header.stamp);
		}catch(const tf2::TransformException&){
			return;
		}
		const rclcpp::Time tEst(est.header.stamp);
		if(tEst == tLast)
			return;
		tLast = tEst;
		const double t = tEst.seconds();
		if(t < f64Skip)
			return;

		const double dx = est.transform.translation.x - truth.transform.translation.x;
		const double dy = est.transform.translation.y - truth.transform.translation.y;
		const double errXy = std::hypot(dx, dy);
		const double yawT = check_yaw(truth.transform.rotation);
		const double yawE = check_yaw(est.transform.rotation);
		const double errYaw = std::fabs(std::atan2(std::sin(yawE - yawT), std::cos(yawE - yawT)));

		iN++;
		f64SumXy += errXy;
		f64MaxXy = std::max(f64MaxXy, errXy);
		f64MaxYaw = std::max(f64MaxYaw, errYaw);

		// Tier from z, only where the truth is on a tier floor (not on the ramp)
		const int tierT = check_tier(truth.transform.translation.z, f64TruthTol);
		const int tierE = check_class(est.transform.translation.z);
		if(tierT >= 0){
			iTierChecked++;
			if(tierE < 0)
				iTierUndecided++;
			else if(tierE != tierT)
				iTierWrong++;
		}

		if(fCsv){
			std::fprintf(
				fCsv, "%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%.3f\n",
				t,
				truth.transform.translation.x, truth.transform.translation.y, truth.transform.translation.z, yawT,
				est.transform.translation.x, est.transform.translation.y, est.transform.translation.z, yawE,
				errXy, errYaw, tierT, tierE, (this->now() - tEst).seconds()
			);
			std::fflush(fCsv);
		}

		if((this->now() - tPrint).seconds() >= 5.0){
			tPrint = this->now();
			check_summary();
			bPrinted = false;
		}
	}
};

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	auto node = std::make_shared<br_rbc_gz_pose_check>();
	rclcpp::spin(node);
	node->check_summary();
	rclcpp::shutdown();
	return 0;
}
