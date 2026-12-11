cmake_minimum_required(VERSION 3.8)
project(br_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
	"msg/SpotState.msg"
	"msg/WorldState.msg"
	"msg/TransferAreaState.msg"
	"msg/StartCmd.msg"
	"msg/SkyTop.msg"
	"msg/SkyTopArray.msg"
	"srv/PlanPath.srv"
	"srv/SetWorldFact.srv"
	"action/Mechanism.action"
	DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
