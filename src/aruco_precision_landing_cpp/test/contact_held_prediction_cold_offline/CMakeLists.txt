cmake_minimum_required(VERSION 3.16)
project(contact_held_prediction_cold_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_requests.py"
  --frozen "${FROZEN_HELD_REQUESTS}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_variant_requests.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
add_executable(contact_held_prediction_cold_test held_prediction_cold_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_held_prediction_cold_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_held_prediction_cold_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
option(CONTACT_HELD_PREDICTION_SEED "Explicit offline A-PRED noncertifying cold gap seed study" OFF)
if(CONTACT_HELD_PREDICTION_SEED)
  target_compile_definitions(contact_held_prediction_cold_test PRIVATE CONTACT_HELD_PREDICTION_SEED=1)
endif()
target_link_libraries(contact_held_prediction_cold_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_held_prediction_cold_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_held_prediction_cold_test COMMAND contact_held_prediction_cold_test
  --gtest_filter=*HeldPredictionColdReservation.*:HeldPredictionColdContract.*
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/tests.xml")
set_tests_properties(contact_held_prediction_cold_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
