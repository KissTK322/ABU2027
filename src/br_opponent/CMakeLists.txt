cmake_minimum_required(VERSION 3.8)
project(br_opponent)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(br_core REQUIRED)
find_package(br_sim REQUIRED)

add_executable(br_opponent
	src/br_opponent.cpp
)

ament_target_dependencies(
	br_opponent
	rclcpp
	geometry_msgs
	br_interfaces
	br_core
	br_sim
)

install(
	TARGETS br_opponent
	DESTINATION lib/${PROJECT_NAME}
)

ament_package()
