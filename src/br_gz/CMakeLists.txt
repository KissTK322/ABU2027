cmake_minimum_required(VERSION 3.8)
project(br_gz)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(br_core REQUIRED)
find_package(br_deskew REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(yaml-cpp REQUIRED)

set(br_gz_dependencies
	rclcpp
	tf2_ros
	visualization_msgs
	ament_index_cpp
	br_interfaces
)

# Moves the gz model br and the blocks in the match_gz mode
add_executable(br_gz_bridge
	src/br_gz_bridge.cpp
)

ament_target_dependencies(
	br_gz_bridge
	${br_gz_dependencies}
)

target_link_libraries(
	br_gz_bridge
	br_core::br_core
	gz-transport13::gz-transport13
	gz-msgs10::gz-msgs10
)

install(
	TARGETS br_gz_bridge
	DESTINATION lib/${PROJECT_NAME}
)

# Sets z, roll and pitch of the robot from the field model in the drive_gz mode
add_executable(br_gz_terrain
	src/br_gz_terrain.cpp
)

ament_target_dependencies(
	br_gz_terrain
	rclcpp
	ament_index_cpp
)

target_link_libraries(
	br_gz_terrain
	br_core::br_core
	gz-transport13::gz-transport13
	gz-msgs10::gz-msgs10
)

install(
	TARGETS br_gz_terrain
	DESTINATION lib/${PROJECT_NAME}
)

# Compares the Cartographer pose with the gz truth (pose_source cartographer)
add_executable(br_gz_pose_check
	src/br_gz_pose_check.cpp
)

ament_target_dependencies(
	br_gz_pose_check
	rclcpp
	tf2_ros
	tf2_msgs
	geometry_msgs
)

install(
	TARGETS br_gz_pose_check
	DESTINATION lib/${PROJECT_NAME}
)

# IMU from the gz odometry, the gz IMU sensor shows
# the z and pitch teleports of br_gz_terrain as spikes
add_executable(br_gz_imu
	src/br_gz_imu.cpp
)

ament_target_dependencies(
	br_gz_imu
	rclcpp
	nav_msgs
	sensor_msgs
)

target_link_libraries(
	br_gz_imu
	Eigen3::Eigen
)

install(
	TARGETS br_gz_imu
	DESTINATION lib/${PROJECT_NAME}
)

# Drops the inf and nan points of the 3D lidar (Cartographer 3D needs finite points)
add_executable(br_gz_cloud_filter
	src/br_gz_cloud_filter.cpp
)

ament_target_dependencies(
	br_gz_cloud_filter
	rclcpp
	sensor_msgs
	nav_msgs
	br_deskew
)

install(
	TARGETS br_gz_cloud_filter
	DESTINATION lib/${PROJECT_NAME}
)

# Diamond Hall world generator (yaml -> SDF), the library is also used by the test
add_library(br_gz_hall STATIC
	src/br_gz_hall.cpp
)
target_include_directories(br_gz_hall PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(br_gz_hall yaml-cpp)

add_executable(br_gz_hall_gen
	src/br_gz_hall_gen.cpp
)
target_link_libraries(br_gz_hall_gen br_gz_hall)

install(
	TARGETS br_gz_hall_gen
	DESTINATION lib/${PROJECT_NAME}
)

# Mecanum drive model between the tracker and gz VelocityControl
add_executable(br_gz_mecanum
	src/br_gz_mecanum.cpp
)

ament_target_dependencies(
	br_gz_mecanum
	rclcpp
	geometry_msgs
	nav_msgs
)

install(
	TARGETS br_gz_mecanum
	DESTINATION lib/${PROJECT_NAME}
)

# Realistic mecanum wheel odometry (commanded wheel motion with errors, odom_source mecanum)
add_executable(br_gz_wheel_odom
	src/br_gz_wheel_odom.cpp
)

ament_target_dependencies(
	br_gz_wheel_odom
	rclcpp
	geometry_msgs
	nav_msgs
)

# Two dead (tracking) wheels and the gyro heading (odom_source deadwheel)
add_executable(br_gz_dead_wheel_odom
	src/br_gz_dead_wheel_odom.cpp
)

ament_target_dependencies(
	br_gz_dead_wheel_odom
	rclcpp
	nav_msgs
	sensor_msgs
)

install(
	TARGETS br_gz_wheel_odom br_gz_dead_wheel_odom
	DESTINATION lib/${PROJECT_NAME}
)
install(
	PROGRAMS scripts/br_map_route.sh scripts/br_loc_route.sh scripts/br_mem_cap.sh scripts/br_odom_exp.sh scripts/br_odom_summary.sh
	DESTINATION lib/${PROJECT_NAME}
)
install(
	DIRECTORY worlds models urdf config launch rviz meshes
	DESTINATION share/${PROJECT_NAME}
)

# GZ_SIM_RESOURCE_PATH for model://
ament_environment_hooks(env-hooks/br_gz.dsv)

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)
	ament_add_gtest(test_mecanum_limits test/test_mecanum_limits.cpp)
	ament_add_gtest(test_dead_wheel_model test/test_dead_wheel_model.cpp)
	ament_add_gtest(test_hall test/test_hall.cpp)
	target_link_libraries(test_hall br_gz_hall)
	target_compile_definitions(test_hall PRIVATE BR_GZ_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

	# Needs the gz server and software rendering, one test at a time (RAM)
	foreach(mode 2d 3d)
		add_test(
			NAME gz_smoke_${mode}
			COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_test.sh ${mode}
		)
		set_tests_properties(
			gz_smoke_${mode} PROPERTIES
			TIMEOUT 300
			RUN_SERIAL TRUE
			ENVIRONMENT "ROS_DOMAIN_ID=55;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
		)
	endforeach()

	# The whole autonomy plays a short match, gz server only
	add_test(
		NAME gz_match
		COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/match_test.sh
	)
	set_tests_properties(
		gz_match PROPERTIES
		TIMEOUT 400
		RUN_SERIAL TRUE
		ENVIRONMENT "ROS_DOMAIN_ID=56;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
	)

	# Phase B: the E12 tracker follows paths on
	# the ground, the ramp and L1 (gz server only)
	add_test(
		NAME gz_drive_path
		COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/path_test.sh
	)
	set_tests_properties(
		gz_drive_path PROPERTIES
		TIMEOUT 400
		RUN_SERIAL TRUE
		ENVIRONMENT "ROS_DOMAIN_ID=76;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
	)

	# Phase B: a 90 s match, the autonomy drives the gz robot through the tracker
	add_test(
		NAME gz_drive_match
		COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/drive_test.sh
	)
	set_tests_properties(
		gz_drive_match PROPERTIES
		TIMEOUT 500
		RUN_SERIAL TRUE
		ENVIRONMENT "ROS_DOMAIN_ID=77;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
	)

	# Phase C: Cartographer 3D localization on the frozen sim map,
	# pose error under 0.15 m after 20 s of driving (gz server only)
	# Skipped (77) when ~/br_stack/maps/abu2027_sim_3d_U2.pbstream
	# is not there, make it with br_map_gz.launch.xml
	add_test(
		NAME gz_localize
		COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/localize_test.sh
	)
	set_tests_properties(
		gz_localize PROPERTIES
		TIMEOUT 500
		RUN_SERIAL TRUE
		SKIP_RETURN_CODE 77
		ENVIRONMENT "ROS_DOMAIN_ID=78;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
	)
endif()

ament_package()
