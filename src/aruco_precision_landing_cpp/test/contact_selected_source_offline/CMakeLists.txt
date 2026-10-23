cmake_minimum_required(VERSION 3.16)
project(contact_selected_source_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_singer_process_noise_calibration_offline" selected)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_exporter.py" "${CMAKE_CURRENT_BINARY_DIR}/generated"
 RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
 message(FATAL_ERROR "Selected source exporter generation failed")
endif()
add_executable(qualified_source_test qualified_source_test.cpp)
add_executable(qualified_export "${CMAKE_CURRENT_BINARY_DIR}/generated/qualified_export.cpp")
foreach(name qualified_source_test qualified_export)
 target_include_directories(${name} PRIVATE "${CMAKE_CURRENT_LIST_DIR}" "${PACKAGE_ROOT}/test"
  "${PACKAGE_ROOT}/test/contact_singer_translation_offline" "${PACKAGE_ROOT}/test/contact_singer_process_noise_offline"
  "${PACKAGE_ROOT}/test/contact_singer_source_offline")
 target_link_libraries(${name} PRIVATE streamed_estimator GTest::gtest_main)
 set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}"
  BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
endforeach()
add_executable(prior_singer_source_test "${PACKAGE_ROOT}/test/contact_singer_continuous_offline/continuous_source_test.cpp")
target_include_directories(prior_singer_source_test PRIVATE "${PACKAGE_ROOT}/test")
target_link_libraries(prior_singer_source_test PRIVATE streamed_estimator GTest::gtest_main)
set_target_properties(prior_singer_source_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}"
 BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
