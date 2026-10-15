cmake_minimum_required(VERSION 3.16)
project(contact_observed_common_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}")
if(NOT OBSERVED_RUNTIME_DIR)
  message(FATAL_ERROR "An executable runtime directory outside noexec SHM is required")
endif()
enable_testing()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_common_mission_offline" common)
add_library(observed_common_source STATIC observed_common_source.cpp observed_common_adapter.cpp)
target_link_libraries(observed_common_source PUBLIC frozen_baseline_vertical contact_window_math)
target_include_directories(observed_common_source PUBLIC "${CMAKE_CURRENT_LIST_DIR}")
add_executable(observed_common_source_test observed_common_source_test.cpp)
target_link_libraries(observed_common_source_test PRIVATE observed_common_source GTest::gtest_main)
add_executable(observed_common_execution_test observed_common_execution_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(observed_common_execution_test PRIVATE "${PACKAGE_ROOT}/test"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(observed_common_execution_test PRIVATE observed_common_source GTest::gtest_main)
foreach(TARGET observed_common_source_test observed_common_execution_test)
  set_target_properties(${TARGET} PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
endforeach()
target_compile_definitions(observed_common_execution_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1
  CONTACT_COMMON_DEFER_TRACE_EXPORT=1 CONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=1
  CONTACT_COMMON_FIXED_STEP_REFINEMENT=1 CONTACT_COMMON_FIXED_STEP_NOMINAL=1
  CONTACT_COMMON_SLEW_RECOVERY=1 CONTACT_COMMON_GENERATE_OPPORTUNITIES=1
  CONTACT_COMMON_LONGEST_HORIZON_FIRST=1)
