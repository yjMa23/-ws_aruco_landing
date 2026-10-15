cmake_minimum_required(VERSION 3.16)
project(contact_cold_gap_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_variant_reservation_offline" variant)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_cold_gap_test contact_cold_gap_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_cold_gap_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/variant"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_cold_gap_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_cold_gap_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_cold_gap_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_cold_gap_first_test COMMAND contact_cold_gap_test "--gtest_filter=*ColdGapFirst*:ColdGapContract.*"
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/actual.gtest.xml")
set_tests_properties(contact_cold_gap_first_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP cold_first)
add_test(NAME contact_cold_gap_first_reference_py COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_cold_gap_reference.py"
  --frozen "${FROZEN_VARIANT_CASES}" --build "${CMAKE_CURRENT_BINARY_DIR}" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_first.json")
set_tests_properties(contact_cold_gap_first_reference_py PROPERTIES FIXTURES_REQUIRED cold_first)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/all_requests/cases")
add_test(NAME contact_cold_gap_all_requests_test COMMAND contact_cold_gap_test "--gtest_filter=*ColdGapAllRequests*"
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/all_requests/actual.gtest.xml")
set_tests_properties(contact_cold_gap_all_requests_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/all_requests/cases" FIXTURES_SETUP cold_all)
add_test(NAME contact_cold_gap_all_requests_reference_py COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_cold_gap_reference.py"
  --frozen "${FROZEN_VARIANT_CASES}" --build "${CMAKE_CURRENT_BINARY_DIR}/all_requests" --output "${CMAKE_CURRENT_BINARY_DIR}/all_requests/independent_all.json")
set_tests_properties(contact_cold_gap_all_requests_reference_py PROPERTIES FIXTURES_REQUIRED cold_all)
