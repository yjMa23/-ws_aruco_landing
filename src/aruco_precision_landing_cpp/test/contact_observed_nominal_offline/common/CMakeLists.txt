cmake_minimum_required(VERSION 3.16)
project(observed_nominal_common_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}")
enable_testing()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../contact_observed_common_offline" observed)
add_executable(observed_nominal_common_test observed_nominal_common_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(observed_nominal_common_test PRIVATE "${PACKAGE_ROOT}/test"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(observed_nominal_common_test PRIVATE observed_common_source GTest::gtest_main)
set_target_properties(observed_nominal_common_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
target_compile_definitions(observed_nominal_common_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1
  CONTACT_COMMON_DEFER_TRACE_EXPORT=1 CONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=1
  CONTACT_COMMON_FIXED_STEP_REFINEMENT=1 CONTACT_COMMON_FIXED_STEP_NOMINAL=1
  CONTACT_COMMON_SLEW_RECOVERY=1 CONTACT_COMMON_GENERATE_OPPORTUNITIES=1
  CONTACT_COMMON_LONGEST_HORIZON_FIRST=1)
