cmake_minimum_required(VERSION 3.16)
project(contact_observed_nominal_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
enable_testing()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_general_window_offline" general)
add_executable(contact_observed_nominal_test contact_observed_nominal_test.cpp
  "${CMAKE_CURRENT_LIST_DIR}/../terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_observed_nominal_test PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}/../contact_simulation_joint_offline"
  "${CMAKE_CURRENT_LIST_DIR}/../contact_general_window_offline"
  "${CMAKE_CURRENT_LIST_DIR}/../terminal_nmpc_offline")
target_link_libraries(contact_observed_nominal_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_observed_nominal_test PROPERTIES
  BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
add_test(NAME contact_observed_nominal_test COMMAND contact_observed_nominal_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_observed_nominal_test.gtest.xml)

file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
set_tests_properties(contact_observed_nominal_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
