cmake_minimum_required(VERSION 3.16)
project(contact_adjacent_reservation_offline LANGUAGES CXX)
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
  message(FATAL_ERROR "Adjacent reservation replay requires the original common-constraint library")
endif()
configure_file("${COMMON_CONSTRAINT_PREFLIGHT}" "${CMAKE_CURRENT_BINARY_DIR}/objective_preflight.json" COPYONLY)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_fixture.py"
  --frozen "${FROZEN_ADJACENT_INPUTS}" --manifest "${ADJACENT_INPUT_MANIFEST}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_variant_requests.hpp" COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
# Only this isolated target can keep the actual original strategy before the target request.
target_compile_definitions(contact_terminal_math PRIVATE CONTACT_ADJACENT_RESERVATION_TEST_CONTROL=1)
add_executable(contact_adjacent_reservation_test contact_adjacent_reservation_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_adjacent_reservation_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_adjacent_reservation_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_adjacent_reservation_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_adjacent_reservation_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_adjacent_reservation_test COMMAND contact_adjacent_reservation_test
  --gtest_filter=*AdjacentReservation* --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/tests.xml)
set_tests_properties(contact_adjacent_reservation_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
