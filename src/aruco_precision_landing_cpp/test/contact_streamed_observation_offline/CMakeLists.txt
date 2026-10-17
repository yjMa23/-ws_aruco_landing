cmake_minimum_required(VERSION 3.16)
project(contact_streamed_observation_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(GTest REQUIRED)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_observed_coarse_recovery_offline" coarse)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_harness.py"
  "${CMAKE_CURRENT_BINARY_DIR}/coarse/generated/observed_coarse_recovery_test.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
  message(FATAL_ERROR "Streamed observation harness generation failed")
endif()
add_library(streamed_estimator STATIC "${PACKAGE_ROOT}/src/deck_motion_estimator.cpp")
target_link_libraries(streamed_estimator PUBLIC observed_common_source)
add_executable(streamed_observation_test "${CMAKE_CURRENT_BINARY_DIR}/generated/streamed_recovery_test.cpp"
  streamed_observation_test.cpp "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(streamed_observation_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_LIST_DIR}/../contact_observed_coarse_recovery_offline"
  "${CMAKE_CURRENT_LIST_DIR}/../contact_observed_approach_offline"
  "${CMAKE_CURRENT_BINARY_DIR}/coarse/generated" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(streamed_observation_test PRIVATE streamed_estimator observed_gnss_guidance GTest::gtest_main)
set_target_properties(streamed_observation_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}"
  BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
add_executable(streamed_estimator_regression "${PACKAGE_ROOT}/test/deck_motion_estimator_test.cpp")
target_link_libraries(streamed_estimator_regression PRIVATE streamed_estimator GTest::gtest_main)
