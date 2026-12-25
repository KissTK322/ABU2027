cmake_minimum_required(VERSION 3.8)
project(br_sim)

# Do not hard-set CMAKE_BUILD_TYPE / CMAKE_CXX_FLAGS (CPU doc section 12).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(br_core REQUIRED)
find_package(br_bt REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

# Default config locations: the installed br_core share dir first, then the source tree.
get_filename_component(BR_CORE_SHARE_CONFIG "${br_core_DIR}/../config" ABSOLUTE)
get_filename_component(BR_BT_SHARE_TREES "${br_bt_DIR}/../trees" ABSOLUTE)
get_filename_component(BR_BT_SRC_TREES "${CMAKE_CURRENT_SOURCE_DIR}/../br_bt/trees" ABSOLUTE)
get_filename_component(BR_CORE_SRC_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/../br_core/config" ABSOLUTE)

add_library(br_sim_lib STATIC
	src/sim_config.cpp src/rng.cpp src/tr_model.cpp src/opponent_model.cpp src/sim_world.cpp src/sim_engine.cpp src/sim_player.cpp)
target_include_directories(br_sim_lib PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
	$<INSTALL_INTERFACE:include>)
ament_target_dependencies(br_sim_lib PUBLIC br_core)
target_link_libraries(br_sim_lib PUBLIC Threads::Threads)
target_compile_definitions(br_sim_lib PUBLIC
	BR_SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
	BR_CORE_SHARE_CONFIG="${BR_CORE_SHARE_CONFIG}"
	BR_CORE_SRC_CONFIG="${BR_CORE_SRC_CONFIG}")

# BT-in-loop engine (SimBackend over SimWorld + the br_bt tree).
add_library(br_sim_bt STATIC src/sim_backend.cpp)
target_link_libraries(br_sim_bt PUBLIC br_sim_lib br_bt::br_bt)
target_compile_definitions(br_sim_bt PUBLIC
	BR_BT_SHARE_TREES="${BR_BT_SHARE_TREES}"
	BR_BT_SRC_TREES="${BR_BT_SRC_TREES}")

add_executable(br_sim src/br_sim_main.cpp)
target_link_libraries(br_sim br_sim_bt)

install(TARGETS br_sim RUNTIME DESTINATION lib/${PROJECT_NAME})
# Library for br_opponent
install(DIRECTORY src/ DESTINATION include/${PROJECT_NAME} FILES_MATCHING PATTERN "*.hpp")
install(TARGETS br_sim_lib EXPORT export_br_sim ARCHIVE DESTINATION lib)
ament_export_targets(export_br_sim HAS_LIBRARY_TARGET)
ament_export_dependencies(br_core Threads)
install(DIRECTORY scenarios scripts DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)
	ament_add_gtest(test_sim test/test_sim.cpp)
	target_link_libraries(test_sim br_sim_lib)
	target_compile_definitions(test_sim PRIVATE BR_SIM_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")

	ament_add_gtest(test_player test/test_player.cpp)
	target_link_libraries(test_player br_sim_lib)

	# T9 acceptance (3): BT engine == planner engine action sequence at zero noise; violations == 0.
	ament_add_gtest(test_bt_engine test/test_bt_engine.cpp)
	target_link_libraries(test_bt_engine br_sim_bt)
	target_compile_definitions(test_bt_engine PRIVATE BR_SIM_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")
	add_test(NAME br_sim_bt_engine_cli
		COMMAND sh -c "$<TARGET_FILE:br_sim> --engine bt --scenario ${CMAKE_CURRENT_SOURCE_DIR}/scenarios/tr_follow_no_opp.yaml --runs 3 --seed 1 --out ${CMAKE_CURRENT_BINARY_DIR}/bt_acc.json --quiet && grep -q '\"violations\": 0' ${CMAKE_CURRENT_BINARY_DIR}/bt_acc.json")

	# T8 acceptance: 2000 runs in < 10 s, violations == 0.
	add_test(NAME br_sim_2000_runs
		COMMAND sh -c "timeout 10 $<TARGET_FILE:br_sim> --scenario ${CMAKE_CURRENT_SOURCE_DIR}/scenarios/tr_follow_no_opp.yaml --strategy lookahead --runs 2000 --seed 1 --out ${CMAKE_CURRENT_BINARY_DIR}/acc_a.json --quiet && grep -q '\"violations\": 0' ${CMAKE_CURRENT_BINARY_DIR}/acc_a.json")
	# Same seed -> byte-identical JSON (also across thread counts).
	add_test(NAME br_sim_byte_identical
		COMMAND sh -c "$<TARGET_FILE:br_sim> --scenario ${CMAKE_CURRENT_SOURCE_DIR}/scenarios/tr_follow_opp_medium.yaml --strategy lookahead --runs 300 --seed 7 --threads 1 --out ${CMAKE_CURRENT_BINARY_DIR}/b1.json --quiet && $<TARGET_FILE:br_sim> --scenario ${CMAKE_CURRENT_SOURCE_DIR}/scenarios/tr_follow_opp_medium.yaml --strategy lookahead --runs 300 --seed 7 --threads 4 --out ${CMAKE_CURRENT_BINARY_DIR}/b2.json --quiet && cmp ${CMAKE_CURRENT_BINARY_DIR}/b1.json ${CMAKE_CURRENT_BINARY_DIR}/b2.json")
endif()

ament_package()
