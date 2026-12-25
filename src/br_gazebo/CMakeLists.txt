cmake_minimum_required(VERSION 3.8)
project(br_gazebo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(br_core REQUIRED)
find_package(br_deskew REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
# Gazebo Classic is not on Jazzy, then the plugin is not built
find_package(gazebo_ros QUIET)

add_executable(br_gazebo_cloud
	src/br_gazebo_cloud.cpp
)

ament_target_dependencies(
	br_gazebo_cloud
	rclcpp
	sensor_msgs
)

# cmap -> odom from the Cartographer pose
add_executable(br_gazebo_map_odom
	src/br_gazebo_map_odom.cpp
)

ament_target_dependencies(
	br_gazebo_map_odom
	rclcpp
	geometry_msgs
	tf2
	tf2_ros
	tf2_msgs
	tf2_geometry_msgs
)

install(
	TARGETS br_gazebo_cloud br_gazebo_map_odom
	DESTINATION lib/${PROJECT_NAME}
)

if(gazebo_ros_FOUND)
	find_package(gazebo_dev REQUIRED)
	add_library(br_gazebo_terrain SHARED
		src/br_gazebo_terrain.cpp
	)
	ament_target_dependencies(br_gazebo_terrain SYSTEM gazebo_dev rclcpp nav_msgs)
	add_library(br_gazebo_blocks SHARED
		src/br_gazebo_blocks.cpp
	)
	ament_target_dependencies(br_gazebo_blocks SYSTEM gazebo_dev rclcpp geometry_msgs ament_index_cpp br_interfaces br_core)
	install(TARGETS br_gazebo_terrain br_gazebo_blocks DESTINATION lib)
endif()

# The meshes, the drive nodes (plain ROS, no gz) and their
# params stay in the source folder of br_gz, no second copy.
# No find_package for br_gz: it needs Gazebo Harmonic
set(BR_GZ_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../br_gz)
set(BR_GZ_FILES
	${BR_GZ_DIR}/meshes/br_body.obj
	${BR_GZ_DIR}/meshes/br_body.mtl
	${BR_GZ_DIR}/models/abu2027/meshes/ABU_Robocon_2027_Gamefield.obj
	${BR_GZ_DIR}/models/abu2027/meshes/ABU_Robocon_2027_Gamefield.mtl
	${BR_GZ_DIR}/src/br_gz_mecanum.cpp
	${BR_GZ_DIR}/src/br_gz_wheel_odom.cpp
	${BR_GZ_DIR}/src/br_gz_dead_wheel_odom.cpp
	${BR_GZ_DIR}/src/br_gz_imu.cpp
	${BR_GZ_DIR}/config/mecanum_a.yaml
	${BR_GZ_DIR}/config/mecanum_map.yaml
	${BR_GZ_DIR}/config/wheel_odom.yaml
	${BR_GZ_DIR}/config/dead_wheel.yaml
	${BR_GZ_DIR}/config/ekf_sim.yaml
	${BR_GZ_DIR}/config/ekf_fused.yaml
	${BR_GZ_DIR}/config/irob_maneuv3r_sim_br.yaml
	${BR_GZ_DIR}/config/irob_maneuv3r_sim_map.yaml
	${BR_GZ_DIR}/src/br_gz_cloud_filter.cpp
	${BR_GZ_DIR}/src/br_gz_pose_check.cpp
	${BR_GZ_DIR}/src/br_gz_hall.cpp
	${BR_GZ_DIR}/src/br_gz_hall_gen.cpp
	${BR_GZ_DIR}/config/hall_diamond.yaml
	${BR_GZ_DIR}/config/hall_diamond_noceil.yaml
	${BR_GZ_DIR}/scripts/br_map_route.sh
	${BR_GZ_DIR}/scripts/br_loc_route.sh
	${BR_GZ_DIR}/scripts/br_odom_summary.sh
)
foreach(file ${BR_GZ_FILES})
	if(NOT EXISTS ${file})
		message(FATAL_ERROR "br_gazebo: file not found: ${file}\nIt comes from the br_gz source folder, put br_gz next to br_gazebo")
	endif()
endforeach()

# Limiter, wheel odometries and IMU of br_gz, same code for both sims
foreach(name br_gz_mecanum br_gz_wheel_odom br_gz_dead_wheel_odom br_gz_imu)
	add_executable(${name} ${BR_GZ_DIR}/src/${name}.cpp)
	ament_target_dependencies(${name} rclcpp geometry_msgs nav_msgs sensor_msgs)
	target_link_libraries(${name} Eigen3::Eigen)
	install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endforeach()
# Cloud filter, pose check and route scripts for Cartographer, also from br_gz
add_executable(br_gz_cloud_filter ${BR_GZ_DIR}/src/br_gz_cloud_filter.cpp)
ament_target_dependencies(br_gz_cloud_filter rclcpp nav_msgs sensor_msgs br_deskew)
add_executable(br_gz_pose_check ${BR_GZ_DIR}/src/br_gz_pose_check.cpp)
ament_target_dependencies(br_gz_pose_check rclcpp geometry_msgs tf2 tf2_ros tf2_msgs)
# Field world + hall, the hall is only visuals
add_library(br_gz_hall STATIC ${BR_GZ_DIR}/src/br_gz_hall.cpp)
target_include_directories(br_gz_hall PUBLIC ${BR_GZ_DIR}/include)
target_link_libraries(br_gz_hall yaml-cpp)
add_executable(br_gz_hall_gen ${BR_GZ_DIR}/src/br_gz_hall_gen.cpp)
target_link_libraries(br_gz_hall_gen br_gz_hall)
install(TARGETS br_gz_cloud_filter br_gz_pose_check br_gz_hall_gen DESTINATION lib/${PROJECT_NAME})
install(
	PROGRAMS ${BR_GZ_DIR}/scripts/br_map_route.sh ${BR_GZ_DIR}/scripts/br_loc_route.sh ${BR_GZ_DIR}/scripts/br_odom_summary.sh
	DESTINATION lib/${PROJECT_NAME}
)
foreach(name mecanum_a mecanum_map wheel_odom dead_wheel ekf_sim ekf_fused irob_maneuv3r_sim_br irob_maneuv3r_sim_map hall_diamond hall_diamond_noceil)
	install(FILES ${BR_GZ_DIR}/config/${name}.yaml DESTINATION share/${PROJECT_NAME}/config)
endforeach()

install(
	FILES ${BR_GZ_DIR}/meshes/br_body.obj ${BR_GZ_DIR}/meshes/br_body.mtl
	DESTINATION share/${PROJECT_NAME}/meshes
)
install(
	DIRECTORY ${BR_GZ_DIR}/models/abu2027/meshes
	DESTINATION share/${PROJECT_NAME}/models/br_field
)
# The opponent is the same robot
install(
	FILES ${BR_GZ_DIR}/meshes/br_body.obj ${BR_GZ_DIR}/meshes/br_body.mtl
	DESTINATION share/${PROJECT_NAME}/models/br_opponent_red/meshes
)
install(
	DIRECTORY worlds models urdf config launch rviz
	DESTINATION share/${PROJECT_NAME}
)

# GAZEBO_MODEL_PATH for model://, GAZEBO_PLUGIN_PATH for our plugins
ament_environment_hooks(env-hooks/br_gazebo.dsv)

if(BUILD_TESTING)
	# Unit tests of the shared formulas
	find_package(ament_cmake_gtest REQUIRED)
	foreach(name test_mecanum_limits test_dead_wheel_model)
		ament_add_gtest(${name} ${BR_GZ_DIR}/test/${name}.cpp)
	endforeach()

	ament_add_gtest(test_hall ${BR_GZ_DIR}/test/test_hall.cpp)
	target_link_libraries(test_hall br_gz_hall)
	target_compile_definitions(test_hall PRIVATE BR_GZ_SOURCE_DIR="${BR_GZ_DIR}")

	# Gazebo Classic is not on Jazzy, then there is nothing to test
	find_package(gazebo_msgs QUIET)
	if(gazebo_msgs_FOUND)
		find_package(rosgraph_msgs REQUIRED)

		# Drives the robot in the sim and prints commanded and real speed
		add_executable(br_gazebo_drive_check
			test/br_gazebo_drive_check.cpp
		)

		ament_target_dependencies(
			br_gazebo_drive_check
			rclcpp
			geometry_msgs
			nav_msgs
			rosgraph_msgs
			gazebo_msgs
			tf2_ros
		)

		# Rates, lidar, imu and camera
		add_executable(br_gazebo_sensor_check
			test/br_gazebo_sensor_check.cpp
		)

		ament_target_dependencies(
			br_gazebo_sensor_check
			rclcpp
			geometry_msgs
			nav_msgs
			sensor_msgs
			gazebo_msgs
			tf2_ros
		)

		# Limiter, ramp, tiers and wheel odometries
		add_executable(br_gazebo_ramp_check
			test/br_gazebo_ramp_check.cpp
		)

		ament_target_dependencies(
			br_gazebo_ramp_check
			rclcpp
			geometry_msgs
			nav_msgs
			sensor_msgs
		)

		# Watches a match of the autonomy and the E12 tracker
		add_executable(br_gazebo_match_check
			test/br_gazebo_match_check.cpp
		)

		ament_target_dependencies(
			br_gazebo_match_check
			rclcpp
			geometry_msgs
			nav_msgs
			br_interfaces
		)

		foreach(mode drive spawn topics stop limits ramp match localize room sensors)
			add_test(
				NAME gazebo_${mode}
				COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/drive_test.sh ${mode} $<TARGET_FILE:br_gazebo_drive_check>
			)
			set_tests_properties(
				gazebo_${mode} PROPERTIES
				TIMEOUT 300
				SKIP_RETURN_CODE 77
				RUN_SERIAL TRUE
			)
		endforeach()
	endif()
endif()

ament_package()
