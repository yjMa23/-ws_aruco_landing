cmake_minimum_required(VERSION 3.16)
project(contact_geometric_preload_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(NOT GEOMETRIC_PRELOAD_FROZEN_INPUT)
  message(FATAL_ERROR "Original frozen near-contact failure input is required")
endif()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_physical_contact_offline" policy)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_geometric_harness.py"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" "${GEOMETRIC_PRELOAD_FROZEN_INPUT}" RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
  message(FATAL_ERROR "Geometric preload harness generation failed")
endif()
add_executable(contact_geometric_preload_test "${CMAKE_CURRENT_BINARY_DIR}/generated/geometric_preload_test.cpp"
  geometric_preload_control_test.cpp "${PACKAGE_ROOT}/test/contact_physical_contact_offline/physical_contract_test.cpp"
  "${PACKAGE_ROOT}/test/contact_actual_contact_offline/force_bias_test.cpp"
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
get_target_property(POLICY_INCLUDES contact_physical_contact_test INCLUDE_DIRECTORIES)
get_target_property(POLICY_DEFINITIONS contact_physical_contact_test COMPILE_DEFINITIONS)
get_target_property(POLICY_RPATH contact_physical_contact_test BUILD_RPATH)
target_include_directories(contact_geometric_preload_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" ${POLICY_INCLUDES})
target_compile_definitions(contact_geometric_preload_test PRIVATE ${POLICY_DEFINITIONS})
target_link_libraries(contact_geometric_preload_test PRIVATE frozen_baseline_vertical contact_window_math GTest::gtest_main)
set_target_properties(contact_geometric_preload_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${ACTUAL_CONTACT_RUNTIME_DIR}"
  BUILD_RPATH "${POLICY_RPATH}")
