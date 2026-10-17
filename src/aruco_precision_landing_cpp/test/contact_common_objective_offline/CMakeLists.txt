cmake_minimum_required(VERSION 3.16)
project(contact_common_objective_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
file(READ "${COMMON_CONSTRAINT_PREFLIGHT}" qualification)
string(JSON qualified GET "${qualification}" pass)
string(JSON common GET "${qualification}" common_terminal_constraints)
string(JSON expected_library GET "${qualification}" generated_library_sha256)
file(SHA256 "${TERMINAL_LANDING_DIR}/libacados_ocp_solver_terminal_landing.so" actual_library)
if(NOT qualified OR NOT common OR NOT expected_library STREQUAL actual_library)
  message(FATAL_ERROR "Common objective test requires matching common-constraint preflight")
endif()
configure_file("${COMMON_CONSTRAINT_PREFLIGHT}" "${CMAKE_CURRENT_BINARY_DIR}/objective_preflight.json" COPYONLY)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_failure_stems.py"
  --frozen "${FROZEN_HISTORY_REQUESTS}" --output "${CMAKE_CURRENT_BINARY_DIR}/original_failure_stems.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_frozen_history_offline" history)
add_executable(contact_common_objective_test contact_common_objective_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_common_objective_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/history"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_common_objective_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_common_objective_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_common_objective_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
foreach(group ordered)
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${group}_cases")
  add_test(NAME contact_common_objective_${group}_test COMMAND contact_common_objective_test
    --gtest_filter=CommonConstraintObjectives.${group}
    "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/${group}_tests.xml")
  set_tests_properties(contact_common_objective_${group}_test PROPERTIES
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${group}_cases")
endforeach()
