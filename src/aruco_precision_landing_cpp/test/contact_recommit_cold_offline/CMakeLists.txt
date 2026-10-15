cmake_minimum_required(VERSION 3.16)
project(recommit_cold_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_original_requests.py"
  --original "${ORIGINAL_RECOMMIT_REQUESTS}" --manifest "${ORIGINAL_RECOMMIT_MANIFEST}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_cold_requests.hpp" COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
add_executable(recommit_cold_test recommit_cold_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(recommit_cold_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(recommit_cold_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(recommit_cold_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
add_executable(recommit_outer_test recommit_outer_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(recommit_outer_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(recommit_outer_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(recommit_outer_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(recommit_outer_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
