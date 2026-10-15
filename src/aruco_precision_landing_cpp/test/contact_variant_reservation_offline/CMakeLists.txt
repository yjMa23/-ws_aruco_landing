cmake_minimum_required(VERSION 3.16)
project(contact_variant_reservation_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
if(NOT CONTACT_CANDIDATE_RESERVATION OR NOT IS_DIRECTORY "${FROZEN_VARIANT_CASES}" OR NOT EXISTS "${FROZEN_VARIANT_MANIFEST}")
  message(FATAL_ERROR "Requires explicit reservation and SHA-frozen original variant cases")
endif()
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_variant_reservation_reference.py"
  --emit-fixture --frozen "${FROZEN_VARIANT_CASES}" --manifest "${FROZEN_VARIANT_MANIFEST}"
  --output "${CMAKE_CURRENT_BINARY_DIR}/frozen_variant_requests.hpp" COMMAND_ERROR_IS_FATAL ANY)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_window_offline" window)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(contact_variant_reservation_test contact_variant_reservation_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_variant_reservation_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${PACKAGE_ROOT}/test/contact_window_offline" "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_variant_reservation_test PRIVATE CONTACT_RESERVATION_TEST_INPUT=1)
target_link_libraries(contact_variant_reservation_test PRIVATE contact_window_math GTest::gtest_main)
set_target_properties(contact_variant_reservation_test PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_variant_reservation_test COMMAND contact_variant_reservation_test
  "--gtest_filter=*FrozenVariantFirst*:VariantReservationMapping.*" "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_variant_reservation_test.gtest.xml")
set_tests_properties(contact_variant_reservation_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP variants)
add_test(NAME contact_variant_reservation_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_variant_reservation_reference.py" --frozen "${FROZEN_VARIANT_CASES}"
  --build "${CMAKE_CURRENT_BINARY_DIR}" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_variants.json")
set_tests_properties(contact_variant_reservation_reference_py PROPERTIES FIXTURES_REQUIRED variants)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/all_requests/cases")
add_test(NAME contact_variant_all_original_requests_test COMMAND contact_variant_reservation_test
  "--gtest_filter=*FrozenVariantAllRequests*" "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/all_requests/actual.gtest.xml")
set_tests_properties(contact_variant_all_original_requests_test PROPERTIES
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/all_requests/cases" FIXTURES_SETUP all_variant_requests)
add_test(NAME contact_variant_all_original_requests_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_variant_reservation_reference.py" --frozen "${FROZEN_VARIANT_CASES}"
  --build "${CMAKE_CURRENT_BINARY_DIR}/all_requests" --output "${CMAKE_CURRENT_BINARY_DIR}/all_requests/independent_variants.json")
set_tests_properties(contact_variant_all_original_requests_reference_py PROPERTIES FIXTURES_REQUIRED all_variant_requests)
