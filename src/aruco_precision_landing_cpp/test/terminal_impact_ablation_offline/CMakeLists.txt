cmake_minimum_required(VERSION 3.16)
project(terminal_impact_ablation_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT IS_DIRECTORY "${FROZEN_FULL_DURATION}" OR NOT EXISTS "${TERMINAL_LANDING_DIR}/../preflight.json")
  message(FATAL_ERROR "Requires immutable original six-scene inputs and preflight result")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" -c
  "import json; assert json.load(open('${TERMINAL_LANDING_DIR}/../preflight.json'))['pass']"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_terminal_offline" terminal)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(terminal_impact_ablation_test terminal_impact_ablation_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_full_duration.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(terminal_impact_ablation_test PRIVATE "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(terminal_impact_ablation_test PRIVATE contact_terminal_math GTest::gtest_main)
set_target_properties(terminal_impact_ablation_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME terminal_impact_ablation_test COMMAND terminal_impact_ablation_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/terminal_impact_ablation_test.gtest.xml)
set_tests_properties(terminal_impact_ablation_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP impact_ablation)
add_test(NAME terminal_impact_ablation_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_impact_ablation_reference.py" --cases "${CMAKE_CURRENT_BINARY_DIR}/cases"
  --frozen "${FROZEN_FULL_DURATION}" --landing "${TERMINAL_LANDING_DIR}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_ablation.json")
set_tests_properties(terminal_impact_ablation_reference_py PROPERTIES FIXTURES_REQUIRED impact_ablation)
if(FROZEN_ABLATION_ROOT)
  execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_ablation_nominal_step_reference.py"
    --emit-fixture --frozen "${FROZEN_ABLATION_ROOT}" --landing "${TERMINAL_LANDING_DIR}"
    --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_ablation_nominal_step.hpp" COMMAND_ERROR_IS_FATAL ANY)
  add_executable(terminal_ablation_nominal_step_test terminal_ablation_nominal_step_test.cpp
    "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
  target_include_directories(terminal_ablation_nominal_step_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
    "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
  target_link_libraries(terminal_ablation_nominal_step_test PRIVATE contact_terminal_math GTest::gtest_main)
  set_target_properties(terminal_ablation_nominal_step_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/nominal_cases")
  add_test(NAME terminal_ablation_nominal_step_test COMMAND terminal_ablation_nominal_step_test
    --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/terminal_ablation_nominal_step_test.gtest.xml)
  set_tests_properties(terminal_ablation_nominal_step_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/nominal_cases" FIXTURES_SETUP ablation_step)
  add_test(NAME terminal_ablation_nominal_step_reference_py COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_LIST_DIR}/test_ablation_nominal_step_reference.py" --frozen "${FROZEN_ABLATION_ROOT}"
    --landing "${TERMINAL_LANDING_DIR}" --build "${CMAKE_CURRENT_BINARY_DIR}"
    --output "${CMAKE_CURRENT_BINARY_DIR}/independent_nominal_step.json")
  set_tests_properties(terminal_ablation_nominal_step_reference_py PROPERTIES FIXTURES_REQUIRED ablation_step)
endif()
