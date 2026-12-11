cmake_minimum_required(VERSION 3.8)
project(br_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(br_core REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

set(br_vision_dependencies
	rclcpp
	sensor_msgs
	geometry_msgs
	std_msgs
	visualization_msgs
	tf2
	tf2_ros
	cv_bridge
	image_transport
	ament_index_cpp
	br_interfaces
)

# Detectors and camera model (no ROS)
add_library(br_vision_lib
	src/camera_model.cpp
	src/colour_detector.cpp
	src/sky_top_checker.cpp
	src/aruco_detector.cpp
)

target_include_directories(
	br_vision_lib PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
	${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
	br_vision_lib
	${OpenCV_LIBS}
)

# Node class
add_library(br_vision_node_lib
	src/br_vision_node.cpp
)

target_link_libraries(
	br_vision_node_lib
	br_vision_lib
	br_core::br_core
)

ament_target_dependencies(
	br_vision_node_lib
	${br_vision_dependencies}
)

add_executable(br_vision_node
	src/br_vision.cpp
)

target_link_libraries(
	br_vision_node
	br_vision_node_lib
)

install(
	TARGETS br_vision_lib br_vision_node_lib
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib
)

install(
	TARGETS br_vision_node
	DESTINATION lib/${PROJECT_NAME}
)

install(
	DIRECTORY include/
	DESTINATION include
)

install(
	DIRECTORY params launch
	DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)

	ament_add_gtest(test_camera_model test/test_camera_model.cpp)
	target_link_libraries(test_camera_model br_vision_lib)

	ament_add_gtest(test_colour_detector test/test_colour_detector.cpp)
	target_link_libraries(test_colour_detector br_vision_lib)

	ament_add_gtest(test_sky_top_checker test/test_sky_top_checker.cpp)
	target_link_libraries(test_sky_top_checker br_vision_lib)

	ament_add_gtest(test_aruco test/test_aruco.cpp)
	target_link_libraries(test_aruco br_vision_lib)

	ament_add_gtest(test_br_vision_node test/test_br_vision_node.cpp SKIP_LINKING_MAIN_LIBRARIES)
	target_link_libraries(test_br_vision_node br_vision_node_lib)
	target_compile_definitions(test_br_vision_node PRIVATE BR_CORE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../br_core/config")

	# Fake camera and world for the CPU measure, not installed
	add_executable(synthetic_image_pub test/synthetic_image_pub.cpp)
	target_link_libraries(synthetic_image_pub br_vision_node_lib)
endif()

ament_package()
