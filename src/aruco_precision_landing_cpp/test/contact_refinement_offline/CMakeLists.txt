cmake_minimum_required(VERSION 3.16)
project(contact_refinement_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT CONTACT_CANDIDATE_RESERVATION OR NOT IS_DIRECTORY "${FROZEN_COMMON_CASES}")
  message(FATAL_ERROR "Requires explicit reservation and original immutable common failure cases")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_validated_refinement_reference.py"
  --emit-fixture --frozen "${FROZEN_COMMON_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_refinement.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_validated_refinement_test contact_validated_refinement_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_validated_refinement_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_validated_refinement_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_validated_refinement_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_validated_refinement_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_validated_refinement_test COMMAND contact_validated_refinement_test
  --gtest_filter=ContactValidatedRefinement.* --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_validated_refinement_test.gtest.xml)
set_tests_properties(contact_validated_refinement_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP refinement)
add_test(NAME contact_validated_refinement_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_validated_refinement_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --frozen "${FROZEN_COMMON_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_refinement.json")
set_tests_properties(contact_validated_refinement_reference_py PROPERTIES FIXTURES_REQUIRED refinement)
