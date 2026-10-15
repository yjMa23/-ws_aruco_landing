cmake_minimum_required(VERSION 3.16)
project(contact_vertical_reachability_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_requests.py"
  --prior "${ORIGINAL_OBJECTIVE_RUN}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_vertical_requests.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
add_executable(contact_vertical_reachability_test contact_vertical_reachability_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_vertical_reachability_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_vertical_reachability_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_vertical_reachability_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_vertical_reachability_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_vertical_reachability_test COMMAND contact_vertical_reachability_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_vertical_reachability_test.gtest.xml)
set_tests_properties(contact_vertical_reachability_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
