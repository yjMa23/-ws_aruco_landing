cmake_minimum_required(VERSION 3.16)
project(contact_native_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "Read-only project package")
set(PX4_SOURCE "" CACHE PATH "Read-only PX4 source at registered HEAD")
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/generate_native_headers.py"
  --px4 "${PX4_SOURCE}" --output "${CMAKE_CURRENT_BINARY_DIR}/native_headers"
  RESULT_VARIABLE GENERATE_RESULT)
if(NOT GENERATE_RESULT EQUAL 0)
  message(FATAL_ERROR "Native source/header/parameter preparation failed")
endif()
add_library(native_position_rate STATIC native_position_rate_adapter.cpp
  "${PX4_SOURCE}/src/modules/mc_pos_control/PositionControl/PositionControl.cpp"
  "${PX4_SOURCE}/src/modules/mc_pos_control/PositionControl/ControlMath.cpp"
  "${PX4_SOURCE}/src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp")
target_include_directories(native_position_rate PUBLIC "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/native_headers" "${PX4_SOURCE}/src" "${PX4_SOURCE}/src/lib"
  "${PX4_SOURCE}/src/lib/matrix" "${PX4_SOURCE}/platforms/common/include"
  "${PX4_SOURCE}/platforms/common"
  "${PX4_SOURCE}/src/modules/mc_pos_control/PositionControl"
  "${PX4_SOURCE}/src/modules/mc_att_control/AttitudeControl")
target_compile_definitions(native_position_rate PUBLIC __PX4_POSIX)
target_compile_options(native_position_rate PUBLIC -include "${PX4_SOURCE}/src/include/visibility.h")
target_link_libraries(native_position_rate PUBLIC Eigen3::Eigen)
add_executable(native_execution_test native_execution_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp")
target_include_directories(native_execution_test PRIVATE "${PACKAGE_ROOT}/include"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(native_execution_test PRIVATE native_position_rate GTest::gtest_main)
enable_testing()
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME native_execution_test COMMAND native_execution_test
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/native_execution_test.gtest.xml")
set_tests_properties(native_execution_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP native_cases)
add_test(NAME native_execution_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_native_execution_reference.py"
  --cases "${CMAKE_CURRENT_BINARY_DIR}/cases" --output "${CMAKE_CURRENT_BINARY_DIR}/native_reference.json")
set_tests_properties(native_execution_reference_py PROPERTIES FIXTURES_REQUIRED native_cases)

add_test(NAME native_float_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_native_float_reference.py"
  --cases "${CMAKE_CURRENT_BINARY_DIR}/cases" --output "${CMAKE_CURRENT_BINARY_DIR}/native_float_reference.json")
set_tests_properties(native_float_reference_py PROPERTIES FIXTURES_REQUIRED native_cases)
