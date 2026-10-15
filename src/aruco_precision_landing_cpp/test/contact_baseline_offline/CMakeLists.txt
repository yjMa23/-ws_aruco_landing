cmake_minimum_required(VERSION 3.16)
project(contact_baseline_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "Read-only project package")
set(PIRMPC_PROFILE_MANIFEST "${PACKAGE_ROOT}/../../results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/manifest.json" CACHE FILEPATH "Historical profile metadata, no bag scoring")
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(osqp REQUIRED)
find_package(OsqpEigen 0.11.2 EXACT REQUIRED)
enable_testing()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/generate_frozen_profiles.py"
  --package "${PACKAGE_ROOT}" --manifest "${PIRMPC_PROFILE_MANIFEST}" --output "${CMAKE_CURRENT_BINARY_DIR}/baseline_headers"
  RESULT_VARIABLE PROFILE_RESULT)
if(NOT PROFILE_RESULT EQUAL 0)
  message(FATAL_ERROR "Frozen source-profile generation failed")
endif()
add_subdirectory("${PACKAGE_ROOT}/test/contact_native_offline" native)
add_library(frozen_baseline_math STATIC frozen_baseline_bridge.cpp
  "${PACKAGE_ROOT}/src/coordinate_transform.cpp"
  "${PACKAGE_ROOT}/src/motion_predictor.cpp"
  "${PACKAGE_ROOT}/src/moving_target_tracking_controller.cpp"
  "${PACKAGE_ROOT}/src/adaptive_relative_velocity_gain.cpp"
  "${PACKAGE_ROOT}/src/prediction_informed_reference.cpp"
  "${PACKAGE_ROOT}/src/relative_mpc_controller.cpp")
target_include_directories(frozen_baseline_math PUBLIC "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/baseline_headers" "${PACKAGE_ROOT}/include")
target_link_libraries(frozen_baseline_math PUBLIC Eigen3::Eigen native_position_rate OsqpEigen::OsqpEigen)
foreach(MATH_TARGET coordinate_transform motion_predictor moving_target_tracking_controller adaptive_relative_velocity_gain prediction_informed_reference relative_mpc_controller)
  add_executable("${MATH_TARGET}_test" "${PACKAGE_ROOT}/test/${MATH_TARGET}_test.cpp")
  target_link_libraries("${MATH_TARGET}_test" PRIVATE frozen_baseline_math GTest::gtest_main)
  add_test(NAME "${MATH_TARGET}_test" COMMAND "${MATH_TARGET}_test"
    "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/${MATH_TARGET}_test.gtest.xml")
endforeach()
add_executable(frozen_baseline_bridge_test frozen_baseline_bridge_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/terminal_synthetic_deck_trajectory.cpp")
target_include_directories(frozen_baseline_bridge_test PRIVATE "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(frozen_baseline_bridge_test PRIVATE frozen_baseline_math GTest::gtest_main)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bridge_cases")
add_test(NAME frozen_baseline_bridge_test COMMAND frozen_baseline_bridge_test
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/frozen_baseline_bridge_test.gtest.xml")
set_tests_properties(frozen_baseline_bridge_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bridge_cases" FIXTURES_SETUP bridge_cases)
add_test(NAME frozen_baseline_bridge_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_baseline_bridge_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --native-reference "${PACKAGE_ROOT}/test/contact_native_offline/test_native_float_reference.py"
  --output "${CMAKE_CURRENT_BINARY_DIR}/bridge_reference.json")
set_tests_properties(frozen_baseline_bridge_reference_py PROPERTIES FIXTURES_REQUIRED bridge_cases)
