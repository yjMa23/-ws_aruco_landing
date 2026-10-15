cmake_minimum_required(VERSION 3.16)
project(contact_dispatch_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT CONTACT_CANDIDATE_RESERVATION)
  message(FATAL_ERROR "Explicit offline reservation required")
endif()
if(NOT IS_DIRECTORY "${FROZEN_DELAY_CASES}")
  message(FATAL_ERROR "Requires unchanged delayed failure requests")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_dispatch_reference.py"
  --emit-fixture --frozen "${FROZEN_DELAY_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_delays.hpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_delayed_dispatch_test contact_delayed_dispatch_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_compile_definitions(contact_delayed_dispatch_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_include_directories(contact_delayed_dispatch_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}" "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_delayed_dispatch_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_delayed_dispatch_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_delayed_dispatch_test COMMAND contact_delayed_dispatch_test
  "--gtest_filter=*ContactDelayedDispatch*" "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_delayed_dispatch_test.gtest.xml")
set_tests_properties(contact_delayed_dispatch_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP delayed_dispatch)
add_test(NAME contact_delayed_dispatch_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_dispatch_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --frozen "${FROZEN_DELAY_CASES}" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_dispatch.json")
set_tests_properties(contact_delayed_dispatch_reference_py PROPERTIES FIXTURES_REQUIRED delayed_dispatch)
