cmake_minimum_required(VERSION 3.8)
project(br_core)

# Do not hard-set CMAKE_BUILD_TYPE / CMAKE_CXX_FLAGS (CPU doc section 12).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# Sources are globbed so that later tasks (T4 grid, T5 path, T7 planner) only add files.
file(GLOB BR_CORE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)

add_library(br_core ${BR_CORE_SOURCES})
target_include_directories(br_core PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>)
if(TARGET yaml-cpp::yaml-cpp)
	target_link_libraries(br_core PUBLIC yaml-cpp::yaml-cpp)
else()
	target_link_libraries(br_core PUBLIC yaml-cpp)
endif()

# Command line tools (T4 adds tools/br_grid_tool.cpp): one executable per file.
file(GLOB BR_CORE_TOOLS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/*.cpp)
foreach(tool_src ${BR_CORE_TOOLS})
	get_filename_component(tool_name ${tool_src} NAME_WE)
	add_executable(${tool_name} ${tool_src})
	target_link_libraries(${tool_name} br_core)
	install(TARGETS ${tool_name} RUNTIME DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS br_core EXPORT export_br_core
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
	find_package(ament_cmake_gtest REQUIRED)

	# One gtest executable per test/test_*.cpp.
	file(GLOB BR_CORE_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp)
	foreach(test_src ${BR_CORE_TESTS})
		get_filename_component(test_name ${test_src} NAME_WE)
		ament_add_gtest(${test_name} ${test_src})
		target_link_libraries(${test_name} br_core)
		target_compile_definitions(${test_name} PRIVATE
			BR_CORE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
	endforeach()

	# CLI smoke test (T4): `br_grid_tool ... --ascii` prints exactly 24 rows for L1.
	add_test(NAME br_grid_tool_smoke
		COMMAND sh -c "$<TARGET_FILE:br_grid_tool> --field ${CMAKE_CURRENT_SOURCE_DIR}/config/field_2027.yaml --params ${CMAKE_CURRENT_SOURCE_DIR}/config/grid_params.yaml --team blue --tier L1 --ascii | wc -l | grep -qx 24")
endif()

ament_export_include_directories(include)
ament_export_targets(export_br_core HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml_cpp_vendor yaml-cpp)
ament_package()
