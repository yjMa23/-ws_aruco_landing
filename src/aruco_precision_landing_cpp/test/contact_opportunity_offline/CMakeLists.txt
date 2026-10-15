cmake_minimum_required(VERSION 3.16)
project(contact_opportunity_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT IS_DIRECTORY "${FROZEN_OPPORTUNITY_CASES}")
  message(FATAL_ERROR "Requires original unchanged cold failure requests and donors")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_opportunity_reference.py"
  --emit-fixture --frozen "${FROZEN_OPPORTUNITY_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_opportunities.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
if(NOT CONTACT_CANDIDATE_RESERVATION)
  message(FATAL_ERROR "Explicit offline reservation required")
endif()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_recovery_offline" recovery)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_opportunity_recovery_test contact_opportunity_recovery_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/coordinate_transform.cpp")
target_compile_definitions(contact_opportunity_recovery_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_include_directories(contact_opportunity_recovery_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}" "${PACKAGE_ROOT}/test"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_opportunity_recovery_test PRIVATE contact_window_math native_position_rate GTest::gtest_main)
set_target_properties(contact_opportunity_recovery_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_opportunity_recovery_test COMMAND contact_opportunity_recovery_test
  "--gtest_filter=*ContactOpportunityRecovery*" "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_opportunity_recovery_test.gtest.xml")
set_tests_properties(contact_opportunity_recovery_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP opportunity)
add_test(NAME contact_opportunity_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_opportunity_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --frozen "${FROZEN_OPPORTUNITY_CASES}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_opportunity.json")
set_tests_properties(contact_opportunity_reference_py PROPERTIES FIXTURES_REQUIRED opportunity)
