cmake_minimum_required(VERSION 3.8)
project(br_traj)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(br_core REQUIRED)
find_package(ament_index_cpp REQUIRED)

set(br_traj_dependencies
	rclcpp
	nav_msgs
	geometry_msgs
	ament_index_cpp
)

# Interpolation and smoothing math (no ROS)
add_library(br_traj_math
	src/interpolate.cpp
	src/grid_check.cpp
)

target_include_directories(
	br_traj_math PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
)

# Node class
add_library(br_traj_node
	src/br_traj_node.cpp
)

target_link_libraries(
	br_traj_node
	br_traj_math
	br_core::br_core
)

ament_target_dependencies(
	br_traj_node
	${br_traj_dependencies}
)

add_executable(br_traj
	src/br_traj.cpp
)

target_link_libraries(
	br_traj
	br_traj_node
)

install(
	TARGETS br_traj_math br_traj_node
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib
)

install(
	TARGETS br_traj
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

	ament_add_gtest(test_interpolate test/test_interpolate.cpp)
	target_link_libraries(test_interpolate br_traj_math)

	ament_add_gtest(test_grid_check test/test_grid_check.cpp)
	target_link_libraries(test_grid_check br_traj_math)

	ament_add_gtest(test_br_traj_node test/test_br_traj_node.cpp SKIP_LINKING_MAIN_LIBRARIES)
	target_link_libraries(test_br_traj_node br_traj_node)
endif()

ament_package()
