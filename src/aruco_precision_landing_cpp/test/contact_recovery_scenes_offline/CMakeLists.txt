cmake_minimum_required(VERSION 3.16)
project(contact_recovery_scenes_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(NOT IS_DIRECTORY "${FROZEN_TRANSLATION_CASES}")
  message(FATAL_ERROR "Requires original failed TRANSLATION cases for unchanged replay")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_recovery_scenes_reference.py"
  --emit-fixture --frozen "${FROZEN_TRANSLATION_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/translation_failure.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
enable_testing()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_reservation_offline" reservation)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_recovery_scenes_test contact_recovery_scenes_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/coordinate_transform.cpp")
target_include_directories(contact_recovery_scenes_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}" "${PACKAGE_ROOT}/test"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline" "${PACKAGE_ROOT}/test/contact_window_offline")
target_link_libraries(contact_recovery_scenes_test PRIVATE contact_window_math native_position_rate GTest::gtest_main)
target_compile_definitions(contact_recovery_scenes_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
set_target_properties(contact_recovery_scenes_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/scenes_cases")
add_test(NAME contact_recovery_scenes_test COMMAND contact_recovery_scenes_test
  "--gtest_filter=*ContactRecoveryScenes*"
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_recovery_scenes_test.gtest.xml")
set_tests_properties(contact_recovery_scenes_test PROPERTIES WORKING_DIRECTORY
  "${CMAKE_CURRENT_BINARY_DIR}/scenes_cases" FIXTURES_SETUP recovery_scenes)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME contact_recovery_scenes_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_recovery_scenes_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --frozen "${FROZEN_TRANSLATION_CASES}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_scenes.json")
set_tests_properties(contact_recovery_scenes_reference_py PROPERTIES FIXTURES_REQUIRED recovery_scenes)
