cmake_minimum_required(VERSION 3.8)
project(br_autonomy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(br_core REQUIRED)
find_package(br_bt REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(irob_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_index_cpp REQUIRED)

# cartographer_ros_msgs is optional, without it localization mode "cartographer" is a stub that reports Failed
find_package(cartographer_ros_msgs QUIET)

# Transfer Area perception
add_library(transfer_perception SHARED
	src/transfer_perception.cpp
)

target_include_directories(
	transfer_perception PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
	$<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
	transfer_perception
	rclcpp
	rclcpp_components
	sensor_msgs
	geometry_msgs
	tf2
	tf2_ros
	br_interfaces
)

rclcpp_components_register_node(
	transfer_perception
	PLUGIN "br_autonomy::TransferPerception"
	EXECUTABLE transfer_perception_node
)

install(TARGETS transfer_perception
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib
	RUNTIME DESTINATION bin
)

# Autonomy node
add_library(br_autonomy_core STATIC
	src/nav_handshake.cpp
	src/tier_grid_manager.cpp
	src/localization_client.cpp
	src/ref_reset.cpp
	src/pillar_pose.cpp
	src/ros_backend.cpp
)

set_target_properties(br_autonomy_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(
	br_autonomy_core PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
)

target_link_libraries(
	br_autonomy_core PUBLIC
	br_bt::br_bt
	br_core::br_core
)

ament_target_dependencies(
	br_autonomy_core PUBLIC
	rclcpp
	rclcpp_action
	nav_msgs
	std_msgs
	geometry_msgs
	tf2
	tf2_ros
	irob_msgs
	br_interfaces
	sensor_msgs
)

if(cartographer_ros_msgs_FOUND)
	message(STATUS "br_autonomy: cartographer_ros_msgs found, localization mode 'cartographer' enabled")
	target_compile_definitions(br_autonomy_core PUBLIC BR_HAVE_CARTOGRAPHER_MSGS)
	ament_target_dependencies(br_autonomy_core PUBLIC cartographer_ros_msgs)
else()
	message(STATUS "br_autonomy: cartographer_ros_msgs NOT found, localization mode 'cartographer' is a stub (fails)")
endif()

add_executable(br_autonomy_node
	src/br_autonomy_node.cpp
)

target_link_libraries(
	br_autonomy_node
	br_autonomy_core
)

ament_target_dependencies(
	br_autonomy_node
	ament_index_cpp
)

install(TARGETS br_autonomy_node
	RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Cartographer Lua configs are read by cartographer_node and the localization client
install(DIRECTORY launch params lua
	DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)
	find_package(action_msgs REQUIRED)
	find_package(std_srvs REQUIRED)

	ament_add_gtest(test_transfer_perception test/test_transfer_perception.cpp)
	target_link_libraries(test_transfer_perception transfer_perception)
	ament_target_dependencies(test_transfer_perception sensor_msgs)

	ament_add_gtest(test_nav_handshake test/test_nav_handshake.cpp)
	target_link_libraries(test_nav_handshake br_autonomy_core)

	ament_add_gtest(test_ref_reset test/test_ref_reset.cpp)
	target_link_libraries(test_ref_reset br_autonomy_core)

	ament_add_gtest(test_pillar_pose test/test_pillar_pose.cpp)
	target_link_libraries(test_pillar_pose br_autonomy_core)

	ament_add_gtest(test_tier_grid test/test_tier_grid.cpp)
	target_link_libraries(test_tier_grid br_autonomy_core)

	ament_add_gtest(test_camera_gate test/test_camera_gate.cpp)
	target_link_libraries(test_camera_gate br_autonomy_core)

	ament_add_gtest(test_sky_top_vote test/test_sky_top_vote.cpp)
	target_link_libraries(test_sky_top_vote br_autonomy_core)
	target_compile_definitions(test_tier_grid PRIVATE BR_CORE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../br_core/config")

	# Starts ros2 launch br_fake.launch.xml as a child process, needs br_fake_hw, br_traj and ros2launch
	ament_add_gtest(test_br_fake test/test_br_fake.cpp TIMEOUT 240)
	ament_target_dependencies(test_br_fake rclcpp tf2_ros nav_msgs action_msgs std_srvs irob_msgs br_interfaces)

	# Same test with the E12 irob_trajectory_maker, skipped if its python deps are missing
	ament_add_gtest(test_br_fake_irob test/test_br_fake.cpp TIMEOUT 240)
	ament_target_dependencies(test_br_fake_irob rclcpp tf2_ros nav_msgs action_msgs std_srvs irob_msgs br_interfaces)
	set_tests_properties(test_br_fake_irob PROPERTIES ENVIRONMENT "BR_TEST_TRAJ_IMPL=irob")
endif()

ament_package()
