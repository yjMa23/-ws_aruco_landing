cmake_minimum_required(VERSION 3.16)
project(contact_postcapture_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_library(contact_postcapture_math STATIC contact_postcapture_evaluator.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/terminal_synthetic_deck_trajectory.cpp")
target_include_directories(contact_postcapture_math PUBLIC "${CMAKE_CURRENT_LIST_DIR}"
  "${PACKAGE_ROOT}/include" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_postcapture_math PUBLIC Eigen3::Eigen)
add_executable(contact_postcapture_test contact_postcapture_test.cpp)
target_link_libraries(contact_postcapture_test PRIVATE contact_postcapture_math GTest::gtest_main)
add_executable(precontact_original_regression "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant_test.cpp")
target_link_libraries(precontact_original_regression PRIVATE contact_postcapture_math GTest::gtest_main)
set(POSTCAPTURE_ACTUAL_CASES "" CACHE PATH "Read-only common actual TERMINAL input, optional")
set(ACTUAL_ARGS)
if(POSTCAPTURE_ACTUAL_CASES)
  list(APPEND ACTUAL_ARGS --cases "${POSTCAPTURE_ACTUAL_CASES}")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/prepare_actual_input.py"
  --fixtures "${CMAKE_CURRENT_LIST_DIR}/fixture.json" ${ACTUAL_ARGS}
  --output "${CMAKE_CURRENT_BINARY_DIR}/fixture_inputs.hpp"
  --manifest "${CMAKE_CURRENT_BINARY_DIR}/inputs_manifest.json" RESULT_VARIABLE INPUT_RESULT)
if(NOT INPUT_RESULT EQUAL 0)
  message(FATAL_ERROR "Frozen fixture/actual adopted TERMINAL input provenance failed")
endif()
target_include_directories(contact_postcapture_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
enable_testing()
add_test(NAME precontact_original_regression COMMAND precontact_original_regression
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/precontact_original_regression.gtest.xml")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_postcapture_test COMMAND contact_postcapture_test
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_postcapture_test.gtest.xml")
set_tests_properties(contact_postcapture_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases"
  FIXTURES_SETUP postcapture_cases)
add_test(NAME contact_postcapture_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_postcapture_reference.py" --cases "${CMAKE_CURRENT_BINARY_DIR}/cases"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_postcapture.json")
set_tests_properties(contact_postcapture_reference_py PROPERTIES FIXTURES_REQUIRED postcapture_cases)
