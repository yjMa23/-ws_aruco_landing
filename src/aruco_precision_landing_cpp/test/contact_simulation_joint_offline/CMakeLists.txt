cmake_minimum_required(VERSION 3.16)
project(contact_simulation_joint_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(GTest REQUIRED)
enable_testing()
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_general_window_offline" general)
add_executable(contact_simulation_joint_test contact_simulation_joint_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_simulation_joint_test PRIVATE
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline" "${PACKAGE_ROOT}/test/contact_general_window_offline")
target_link_libraries(contact_simulation_joint_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_simulation_joint_test PROPERTIES
  BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
add_executable(contact_simulation_joint_export contact_simulation_joint_export.cpp)
target_include_directories(contact_simulation_joint_export PRIVATE
  "${PACKAGE_ROOT}/test/contact_general_window_offline")
target_link_libraries(contact_simulation_joint_export PRIVATE contact_window_math)
add_test(NAME contact_simulation_joint_test COMMAND contact_simulation_joint_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_simulation_joint_test.gtest.xml)
