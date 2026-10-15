cmake_minimum_required(VERSION 3.16)
project(contact_delay_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT CONTACT_CANDIDATE_RESERVATION)
  message(FATAL_ERROR "Delayed candidate tests require explicit reservation ON")
endif()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_terminal_offline" terminal)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_delay_prefix_test contact_delay_prefix_test.cpp
  "${PACKAGE_ROOT}/src/contact_delay_prefix.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_delay_prefix_test PRIVATE "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_delay_prefix_test PRIVATE contact_terminal_math GTest::gtest_main)
set_target_properties(contact_delay_prefix_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_delay_prefix_test COMMAND contact_delay_prefix_test
  "--gtest_filter=*ContactDelayPrefix*" "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_delay_prefix_test.gtest.xml")
set_tests_properties(contact_delay_prefix_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP delay_prefix)
add_test(NAME contact_delay_prefix_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_delay_prefix_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_delay.json")
set_tests_properties(contact_delay_prefix_reference_py PROPERTIES FIXTURES_REQUIRED delay_prefix)
