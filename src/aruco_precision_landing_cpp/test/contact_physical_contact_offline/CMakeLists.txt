cmake_minimum_required(VERSION 3.16)
project(contact_physical_contact_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_actual_contact_offline" actual)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_physical_harness.py"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
  message(FATAL_ERROR "Physical contact harness generation failed")
endif()
add_executable(contact_physical_contact_test "${CMAKE_CURRENT_BINARY_DIR}/generated/physical_contact_test.cpp"
  physical_contract_test.cpp "${CMAKE_CURRENT_LIST_DIR}/../contact_actual_contact_offline/force_bias_test.cpp"
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
get_target_property(ACTUAL_INCLUDES contact_actual_contact_test INCLUDE_DIRECTORIES)
get_target_property(ACTUAL_DEFINITIONS contact_actual_contact_test COMPILE_DEFINITIONS)
get_target_property(ACTUAL_RPATH contact_actual_contact_test BUILD_RPATH)
target_include_directories(contact_physical_contact_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" ${ACTUAL_INCLUDES})
target_compile_definitions(contact_physical_contact_test PRIVATE ${ACTUAL_DEFINITIONS})
target_link_libraries(contact_physical_contact_test PRIVATE frozen_baseline_vertical contact_window_math GTest::gtest_main)
set_target_properties(contact_physical_contact_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${ACTUAL_CONTACT_RUNTIME_DIR}"
  BUILD_RPATH "${ACTUAL_RPATH}")
