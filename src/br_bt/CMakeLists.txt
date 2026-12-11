cmake_minimum_required(VERSION 3.8)
project(br_bt)

# Do not set CMAKE_BUILD_TYPE or CMAKE_CXX_FLAGS here
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(br_core REQUIRED)
find_package(behaviortree_cpp REQUIRED)

file(GLOB BR_BT_SOURCES CONFIGURE_DEPENDS
	${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
	${CMAKE_CURRENT_SOURCE_DIR}/src/nodes/*.cpp)

add_library(br_bt ${BR_BT_SOURCES})
target_include_directories(br_bt PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>)
target_link_libraries(br_bt PUBLIC br_core::br_core behaviortree_cpp::behaviortree_cpp)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})
install(TARGETS br_bt EXPORT export_br_bt
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)
	# One gtest per test/test_*.cpp
	file(GLOB BR_BT_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp)
	foreach(test_src ${BR_BT_TESTS})
		get_filename_component(test_name ${test_src} NAME_WE)
		ament_add_gtest(${test_name} ${test_src})
		target_link_libraries(${test_name} br_bt)
		target_compile_definitions(${test_name} PRIVATE
			BR_BT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
			BR_CORE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../br_core/config")
	endforeach()
endif()

ament_export_include_directories(include)
ament_export_targets(export_br_bt HAS_LIBRARY_TARGET)
ament_export_dependencies(br_core behaviortree_cpp)
ament_package()
