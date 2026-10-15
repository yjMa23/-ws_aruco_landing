cmake_minimum_required(VERSION 3.16)
project(contact_general_window_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
add_executable(contact_general_opportunity_test contact_general_opportunity_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_general_opportunity_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_general_opportunity_test PRIVATE contact_window_math GTest::gtest_main)
target_compile_definitions(contact_general_opportunity_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_general_opportunity_test COMMAND contact_general_opportunity_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_general_opportunity_test.gtest.xml)
set_tests_properties(contact_general_opportunity_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP general_cases)
add_test(NAME contact_general_opportunity_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_general_opportunity_reference.py" --cases "${CMAKE_CURRENT_BINARY_DIR}/cases"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_general.json")
set_tests_properties(contact_general_opportunity_reference_py PROPERTIES FIXTURES_REQUIRED general_cases)
