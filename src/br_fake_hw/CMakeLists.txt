cmake_minimum_required(VERSION 3.8)
project(br_fake_hw)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(irob_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)

set(br_fake_hw_dependencies
	rclcpp
	rclcpp_action
	br_interfaces
	irob_msgs
	nav_msgs
	geometry_msgs
	tf2_ros
	std_msgs
	std_srvs
	rcl_interfaces
)

# The node classes, shared by the executables and the tests
add_library(br_fake_hw_nodes
	src/fake_irob_tracker.cpp
	src/fake_mechanism.cpp
	src/fake_start_panel.cpp
	src/fake_tr.cpp
)

target_include_directories(
	br_fake_hw_nodes PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
	br_fake_hw_nodes
	${br_fake_hw_dependencies}
)

foreach(node fake_irob_tracker fake_mechanism fake_start_panel fake_tr)
	add_executable(${node}
		src/${node}_main.cpp
	)
	target_link_libraries(
		${node}
		br_fake_hw_nodes
	)
endforeach()

install(
	TARGETS br_fake_hw_nodes
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib
)

install(
	TARGETS fake_irob_tracker fake_mechanism fake_start_panel fake_tr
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

	ament_add_gtest(test_fake_hw test/test_fake_hw.cpp SKIP_LINKING_MAIN_LIBRARIES)
	target_link_libraries(test_fake_hw br_fake_hw_nodes)
endif()

ament_package()
