cmake_minimum_required(VERSION 3.16)
project(contact_baseline_vertical_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "Current SHA-recorded package")
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_subdirectory("${PACKAGE_ROOT}/test/contact_baseline_offline" baseline)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/generate_vertical_profiles.py"
  --package "${PACKAGE_ROOT}" --output "${CMAKE_CURRENT_BINARY_DIR}/vertical_headers"
  RESULT_VARIABLE VERTICAL_RESULT)
if(NOT VERTICAL_RESULT EQUAL 0)
  message(FATAL_ERROR "Frozen vertical parameter extraction failed")
endif()
add_library(frozen_baseline_vertical STATIC frozen_baseline_vertical_task.cpp
  "${PACKAGE_ROOT}/src/landing_window.cpp"
  "${PACKAGE_ROOT}/src/relative_descent_controller.cpp"
  "${PACKAGE_ROOT}/src/final_descent_controller.cpp"
  "${PACKAGE_ROOT}/src/touchdown_detector.cpp")
target_include_directories(frozen_baseline_vertical PUBLIC "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/vertical_headers")
target_link_libraries(frozen_baseline_vertical PUBLIC frozen_baseline_math)
add_executable(frozen_baseline_vertical_test frozen_baseline_vertical_task_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/terminal_synthetic_deck_trajectory.cpp")
target_include_directories(frozen_baseline_vertical_test PRIVATE "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(frozen_baseline_vertical_test PRIVATE frozen_baseline_vertical GTest::gtest_main)
enable_testing()
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/vertical_cases")
add_test(NAME frozen_baseline_vertical_test COMMAND frozen_baseline_vertical_test
  "--gtest_filter=FrozenBaselineVertical.*"
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/frozen_baseline_vertical_test.gtest.xml")
set_tests_properties(frozen_baseline_vertical_test PROPERTIES WORKING_DIRECTORY
  "${CMAKE_CURRENT_BINARY_DIR}/vertical_cases" FIXTURES_SETUP vertical_cases)
add_test(NAME frozen_baseline_vertical_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_vertical_task_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/vertical_reference.json")
set_tests_properties(frozen_baseline_vertical_reference_py PROPERTIES FIXTURES_REQUIRED vertical_cases)
