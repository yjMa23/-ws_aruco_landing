cmake_minimum_required(VERSION 3.16)
project(contact_reservation_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT CONTACT_CANDIDATE_RESERVATION OR NOT IS_DIRECTORY "${FROZEN_RECOVERY_CASES}")
  message(FATAL_ERROR "Requires explicit reservation ON and original frozen recovery cases")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_reservation_reference.py"
  --emit-fixture --frozen "${FROZEN_RECOVERY_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_requests.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_recovery_offline" recovery)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_candidate_reservation_test contact_candidate_reservation_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/coordinate_transform.cpp")
target_include_directories(contact_candidate_reservation_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/terminal_nmpc_offline"
  "${PACKAGE_ROOT}/test/contact_window_offline")
target_link_libraries(contact_candidate_reservation_test PRIVATE contact_window_math native_position_rate GTest::gtest_main)
target_compile_definitions(contact_candidate_reservation_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
set_target_properties(contact_candidate_reservation_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/recovery_cases")
add_test(NAME contact_candidate_reservation_test COMMAND contact_candidate_reservation_test
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_candidate_reservation_test.gtest.xml")
set_tests_properties(contact_candidate_reservation_test PROPERTIES WORKING_DIRECTORY
  "${CMAKE_CURRENT_BINARY_DIR}/recovery_cases" FIXTURES_SETUP reserved_recovery)
add_test(NAME contact_reservation_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_reservation_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --frozen "${FROZEN_RECOVERY_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_reservation.json")
set_tests_properties(contact_reservation_reference_py PROPERTIES FIXTURES_REQUIRED reserved_recovery)
