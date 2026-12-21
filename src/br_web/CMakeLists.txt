cmake_minimum_required(VERSION 3.8)
project(br_web)

# find dependencies
if(NOT CMAKE_CXX_STANDARD)
	set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(irob_msgs REQUIRED)
find_package(br_interfaces REQUIRED)
find_package(br_core REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(ZLIB REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)

set(br_web_dependencies
	rclcpp
	std_msgs
	geometry_msgs
	irob_msgs
	br_interfaces
	nav_msgs
	tf2_ros
	tf2_msgs
	rosbag2_cpp
	rosbag2_storage
	ament_index_cpp
)

# everything except main, shared with the tests
add_library(br_web_core STATIC
	src/web_config.cpp
	src/web_auth.cpp
	src/web_forkserver.cpp
	src/web_profiles.cpp
	src/web_health.cpp
	src/web_files.cpp
	src/web_api.cpp
	src/web_server.cpp
	src/web_ros.cpp
	src/web_field.cpp
	src/web_sim.cpp
	src/web_replay_convert.cpp
	src/web_replay.cpp
)
target_include_directories(br_web_core PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(br_web_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(br_web_core PUBLIC ${br_web_dependencies})
target_link_libraries(br_web_core PUBLIC
	Boost::system
	nlohmann_json::nlohmann_json
	br_core::br_core
	yaml-cpp
	ZLIB::ZLIB
)

add_executable(br_web_server src/web_main.cpp)
target_link_libraries(br_web_server br_web_core)

add_executable(br_replay_convert src/web_replay_main.cpp)
target_link_libraries(br_replay_convert br_web_core)

install(TARGETS br_web_server br_replay_convert DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)

	set(br_web_test_defs
		BR_WEB_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
		BR_WEB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/web"
		BR_WEB_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/web.yaml"
	)

	ament_add_gtest(test_web_auth test/test_web_auth.cpp)
	target_link_libraries(test_web_auth br_web_core)

	ament_add_gtest(test_web_files test/test_web_files.cpp)
	target_link_libraries(test_web_files br_web_core)

	ament_add_gtest(test_web_profiles test/test_web_profiles.cpp TIMEOUT 120)
	target_link_libraries(test_web_profiles br_web_core)
	target_compile_definitions(test_web_profiles PRIVATE ${br_web_test_defs})

	ament_add_gtest(test_web_health test/test_web_health.cpp)
	target_link_libraries(test_web_health br_web_core)
	target_compile_definitions(test_web_health PRIVATE ${br_web_test_defs})

	ament_add_gtest(test_web_server test/test_web_server.cpp TIMEOUT 120)
	target_link_libraries(test_web_server br_web_core)
	target_compile_definitions(test_web_server PRIVATE ${br_web_test_defs})

	ament_add_gtest(test_web_sim test/test_web_sim.cpp TIMEOUT 180)
	target_link_libraries(test_web_sim br_web_core)

	ament_add_gtest(test_web_estop test/test_web_estop.cpp TIMEOUT 60)
	target_link_libraries(test_web_estop br_web_core)

	ament_add_gtest(test_web_forkserver test/test_web_forkserver.cpp TIMEOUT 60)
	target_link_libraries(test_web_forkserver br_web_core)

	ament_add_gtest(test_web_field test/test_web_field.cpp)
	target_link_libraries(test_web_field br_web_core)
	target_compile_definitions(test_web_field PRIVATE BR_CORE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../br_core/config")

	ament_add_gtest(test_web_replay test/test_web_replay.cpp TIMEOUT 120)
	target_link_libraries(test_web_replay br_web_core)
	target_compile_definitions(test_web_replay PRIVATE BR_REPLAY_BIN="$<TARGET_FILE:br_replay_convert>")
	add_dependencies(test_web_replay br_replay_convert)

	ament_add_gtest(test_web_ros test/test_web_ros.cpp TIMEOUT 120)
	target_link_libraries(test_web_ros br_web_core)
	target_compile_definitions(test_web_ros PRIVATE ${br_web_test_defs} BR_CORE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../br_core/config")
endif()

ament_package()
