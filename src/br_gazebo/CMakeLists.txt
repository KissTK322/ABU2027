cmake_minimum_required(VERSION 3.8)
project(br_gazebo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(br_gazebo_cloud
	src/br_gazebo_cloud.cpp
)

ament_target_dependencies(
	br_gazebo_cloud
	rclcpp
	sensor_msgs
)

install(
	TARGETS br_gazebo_cloud
	DESTINATION lib/${PROJECT_NAME}
)

# The meshes stay in the source folder of br_gz, no second copy.
# No find_package for br_gz: it needs Gazebo Harmonic
set(BR_GZ_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../br_gz)
set(BR_GZ_MESHES
	${BR_GZ_DIR}/meshes/br_body.obj
	${BR_GZ_DIR}/meshes/br_body.mtl
	${BR_GZ_DIR}/models/abu2027/meshes/ABU_Robocon_2027_Gamefield.obj
	${BR_GZ_DIR}/models/abu2027/meshes/ABU_Robocon_2027_Gamefield.mtl
)
foreach(mesh ${BR_GZ_MESHES})
	if(NOT EXISTS ${mesh})
		message(FATAL_ERROR "br_gazebo: mesh not found: ${mesh}\nThe meshes come from the br_gz source folder, put br_gz next to br_gazebo")
	endif()
endforeach()

install(
	FILES ${BR_GZ_DIR}/meshes/br_body.obj ${BR_GZ_DIR}/meshes/br_body.mtl
	DESTINATION share/${PROJECT_NAME}/meshes
)
install(
	DIRECTORY ${BR_GZ_DIR}/models/abu2027/meshes
	DESTINATION share/${PROJECT_NAME}/models/br_field
)
install(
	DIRECTORY worlds models urdf config launch rviz
	DESTINATION share/${PROJECT_NAME}
)

# GAZEBO_MODEL_PATH for model://
ament_environment_hooks(env-hooks/br_gazebo.dsv)

if(BUILD_TESTING)
	# Gazebo Classic is not on Jazzy, then there is nothing to test
	find_package(gazebo_msgs QUIET)
	if(gazebo_msgs_FOUND)
		find_package(geometry_msgs REQUIRED)
		find_package(nav_msgs REQUIRED)
		find_package(rosgraph_msgs REQUIRED)
		find_package(tf2_ros REQUIRED)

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

		foreach(mode drive spawn topics stop room sensors)
			add_test(
				NAME gazebo_${mode}
				COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/drive_test.sh ${mode} $<TARGET_FILE:br_gazebo_drive_check>
			)
			set_tests_properties(
				gazebo_${mode} PROPERTIES
				TIMEOUT 300
				RUN_SERIAL TRUE
			)
		endforeach()
	endif()
endif()

ament_package()
