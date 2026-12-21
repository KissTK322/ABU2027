cmake_minimum_required(VERSION 3.8)
project(br_deskew)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(br_deskew_dependencies
	rclcpp
	nav_msgs
	geometry_msgs
	sensor_msgs
	tf2
	tf2_ros
)

# Deskew math (no ROS)
add_library(br_deskew_core
	src/deskew_core.cpp
)

target_include_directories(
	br_deskew_core PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
)

# Node class
add_library(br_deskew_node
	src/br_deskew_node.cpp
)

target_link_libraries(
	br_deskew_node
	br_deskew_core
)

ament_target_dependencies(
	br_deskew_node
	${br_deskew_dependencies}
)

add_executable(br_deskew
	src/br_deskew.cpp
)

target_link_libraries(
	br_deskew
	br_deskew_node
)

install(
	TARGETS br_deskew_core br_deskew_node
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib
)

install(
	TARGETS br_deskew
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

# br_gz uses odom_buffer.hpp
ament_export_include_directories(include)

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)

	ament_add_gtest(test_deskew_core test/test_deskew_core.cpp)
	target_link_libraries(test_deskew_core br_deskew_core)

	ament_add_gtest(test_deskew_node test/test_deskew_node.cpp SKIP_LINKING_MAIN_LIBRARIES)
	target_link_libraries(test_deskew_node br_deskew_node)
	ament_target_dependencies(test_deskew_node ${br_deskew_dependencies})

	# Load test, publishes a synthetic scan, not run by ctest
	add_executable(br_deskew_bench test/br_deskew_bench.cpp)
	target_link_libraries(br_deskew_bench br_deskew_core)
	ament_target_dependencies(br_deskew_bench ${br_deskew_dependencies})
endif()

ament_package()
