// BR Gazebo map odom, makes cmap -> odom from the Cartographer pose, /tf_carto -> /tf
// With published_frame odom, Cartographer takes the pose of now but odom -> base_link
// of the last scan. While the robot drives the pose is then about 0.1 s ahead.
// Here both have the same time. The real robot has no odom frame, it does not need this
// Robot Club KMITL (RB27) BR team

#include <deque>
#include <memory>
#include <string>

// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

class br_rbc_gazebo_map_odom : public rclcpp::Node{

	public:

	br_rbc_gazebo_map_odom() : Node("br_gazebo_map_odom"), tfBuffer(this->get_clock()), tfListener(tfBuffer), tfOut(this){
		RCLCPP_INFO(
			this->get_logger(),
			"Robot Club Engineering KMITL : Starting BR Gazebo map odom..."
		);

		declare_parameter("odom_frame", "odom");
		get_parameter("odom_frame", sOdom);
		declare_parameter("base_frame", "base_link");
		get_parameter("base_frame", sBase);

		subCarto = create_subscription<tf2_msgs::msg::TFMessage>(
			"/tf_carto", rclcpp::QoS(100),
			std::bind(&br_rbc_gazebo_map_odom::carto_callback, this, std::placeholders::_1)
		);
	}

	private:

	void carto_callback(const tf2_msgs::msg::TFMessage::SharedPtr msgTf){
		for(const auto& t : msgTf->transforms)
			if(t.child_frame_id == sBase) qPose.push_back(t);
		// The odometry of this time can come later, then wait for it
		while(!qPose.empty()){
			const auto& pose = qPose.front();
			geometry_msgs::msg::TransformStamped odom;
			try{
				odom = tfBuffer.lookupTransform(sOdom, sBase, tf2_ros::fromMsg(pose.header.stamp));
			}catch(const tf2::TransformException&){
				if(qPose.size() < 25) return;
				qPose.pop_front();
				continue;
			}
			tf2::Transform tfPose, tfOdom;
			tf2::fromMsg(pose.transform, tfPose);
			tf2::fromMsg(odom.transform, tfOdom);
			geometry_msgs::msg::TransformStamped out;
			out.header = pose.header;
			out.child_frame_id = sOdom;
			out.transform = tf2::toMsg(tfPose * tfOdom.inverse());
			tfOut.sendTransform(out);
			qPose.pop_front();
		}
	}

	std::string sOdom;
	std::string sBase;
	std::deque<geometry_msgs::msg::TransformStamped> qPose;
	tf2_ros::Buffer tfBuffer;
	tf2_ros::TransformListener tfListener;
	tf2_ros::TransformBroadcaster tfOut;
	rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subCarto;
};

int main(int argc, char **argv){
	rclcpp::init(argc, argv);
	auto brGazeboMapOdom {std::make_shared<br_rbc_gazebo_map_odom>()};
	rclcpp::spin(brGazeboMapOdom);
	rclcpp::shutdown();
	return 0;
}
