cmake_minimum_required(VERSION 3.16)
project(contact_actual_contact_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_common_mission_offline" common)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_harness.py"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
  message(FATAL_ERROR "Actual contact harness generation failed")
endif()
add_executable(contact_actual_contact_test "${CMAKE_CURRENT_BINARY_DIR}/generated/actual_contact_test.cpp"
  force_bias_test.cpp "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
target_include_directories(contact_actual_contact_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated"
  "${PACKAGE_ROOT}/test" "${PACKAGE_ROOT}/test/contact_window_offline"
  "${PACKAGE_ROOT}/test/contact_common_mission_offline" "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_compile_definitions(contact_actual_contact_test PRIVATE CONTACT_COMMON_DEFER_TRACE_EXPORT=1
  CONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=1 CONTACT_COMMON_FIXED_STEP_REFINEMENT=1
  CONTACT_COMMON_FIXED_STEP_NOMINAL=1 CONTACT_COMMON_SLEW_RECOVERY=1
  CONTACT_COMMON_GENERATE_OPPORTUNITIES=1 CONTACT_COMMON_LONGEST_HORIZON_FIRST=1
  CONTACT_COMMON_RECORD_TERMINATION_PERIODS=1 CONTACT_COMMON_BOUNDED_SEARCH=1
  CONTACT_COMMON_COLD_GAP_RESERVATION=1)
target_link_libraries(contact_actual_contact_test PRIVATE frozen_baseline_vertical contact_window_math GTest::gtest_main)
set_target_properties(contact_actual_contact_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${ACTUAL_CONTACT_RUNTIME_DIR}"
  BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
execute_process(COMMAND "${Python3_EXECUTABLE}"
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/prepare_actual_input.py"
  --fixtures "${PACKAGE_ROOT}/test/contact_postcapture_offline/fixture.json"
  --output "${CMAKE_CURRENT_BINARY_DIR}/generated/fixture_inputs.hpp"
  --manifest "${CMAKE_CURRENT_BINARY_DIR}/generated/inputs_manifest.json" RESULT_VARIABLE FIXTURE_RESULT)
if(NOT FIXTURE_RESULT EQUAL 0)
  message(FATAL_ERROR "Original contact evaluator fixtures failed")
endif()
add_executable(contact_actual_evaluator_regression
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_test.cpp"
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_actual_evaluator_regression PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_actual_evaluator_regression PRIVATE frozen_baseline_vertical contact_window_math GTest::gtest_main)
add_executable(contact_actual_schedule_replay contact_actual_schedule_replay.cpp
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_actual_schedule_replay PRIVATE "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_actual_schedule_replay PRIVATE frozen_baseline_vertical contact_window_math)
add_executable(contact_event_dwell_test ../contact_event_dwell_offline/contact_event_dwell_test.cpp
  ../contact_event_dwell_offline/contact_dwell_exclusion_test.cpp
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(contact_event_dwell_test PRIVATE "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(contact_event_dwell_test PRIVATE frozen_baseline_vertical contact_window_math GTest::gtest_main)
