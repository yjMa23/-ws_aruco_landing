cmake_minimum_required(VERSION 3.16)
project(contact_recovery_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
enable_testing()
add_subdirectory("${PACKAGE_ROOT}/test/contact_window_offline" window)
add_subdirectory("${PACKAGE_ROOT}/test/contact_native_offline" native)
add_executable(contact_recovery_handover_test contact_recovery_handover_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/coordinate_transform.cpp")
target_include_directories(contact_recovery_handover_test PRIVATE "${PACKAGE_ROOT}/test"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline" "${PACKAGE_ROOT}/test/contact_window_offline")
target_link_libraries(contact_recovery_handover_test PRIVATE contact_window_math native_position_rate GTest::gtest_main)
set_target_properties(contact_recovery_handover_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/recovery_cases")
add_test(NAME contact_recovery_handover_test COMMAND contact_recovery_handover_test
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_recovery_handover_test.gtest.xml")
set_tests_properties(contact_recovery_handover_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/recovery_cases" FIXTURES_SETUP recovery_cases)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME contact_recovery_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_recovery_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_recovery_reference.json")
set_tests_properties(contact_recovery_reference_py PROPERTIES FIXTURES_REQUIRED recovery_cases)
