cmake_minimum_required(VERSION 3.16)
project(contact_frozen_history_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_requests.py"
  --frozen "${FROZEN_HISTORY_REQUESTS}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_variant_requests.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
add_executable(contact_frozen_history_test contact_frozen_history_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_frozen_history_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_frozen_history_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_frozen_history_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_frozen_history_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_frozen_history_test COMMAND contact_frozen_history_test
  --gtest_filter=FrozenActualHistory.* "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/tests.xml")
set_tests_properties(contact_frozen_history_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/boundary_guard_cases")
add_test(NAME contact_frozen_reservation_boundary_test COMMAND contact_frozen_history_test
  --gtest_filter=FrozenReservationBoundary.* "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/boundary_tests.xml")
set_tests_properties(contact_frozen_reservation_boundary_test PROPERTIES
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/boundary_guard_cases")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/causality_contract_cases")
add_test(NAME contact_frozen_reservation_causality_test COMMAND contact_frozen_history_test
  --gtest_filter=FrozenReservationCausality.* "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/causality_tests.xml")
set_tests_properties(contact_frozen_reservation_causality_test PROPERTIES
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/causality_contract_cases")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/slew_capture_cases")
add_test(NAME contact_frozen_thrust_slew_capture_test COMMAND contact_frozen_history_test
  --gtest_filter=FrozenThrustSlewCapture.* "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/slew_capture_tests.xml")
set_tests_properties(contact_frozen_thrust_slew_capture_test PROPERTIES
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/slew_capture_cases")
