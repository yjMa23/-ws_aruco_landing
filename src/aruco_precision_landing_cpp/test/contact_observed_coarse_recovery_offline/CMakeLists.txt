cmake_minimum_required(VERSION 3.16)
project(contact_observed_coarse_recovery_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(gz-math7 REQUIRED)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_observed_approach_offline" approach)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_harness.py"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
  message(FATAL_ERROR "Coarse recovery generation failed")
endif()
add_library(observed_gnss_guidance STATIC "${PACKAGE_ROOT}/src/geodetic_converter.cpp"
  "${PACKAGE_ROOT}/src/gnss_rendezvous_guidance.cpp" "${PACKAGE_ROOT}/src/visual_handover_guidance.cpp")
target_link_libraries(observed_gnss_guidance PUBLIC frozen_baseline_vertical)
add_executable(observed_coarse_recovery_test "${CMAKE_CURRENT_BINARY_DIR}/generated/observed_coarse_recovery_test.cpp"
  coarse_recovery_test.cpp "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(observed_coarse_recovery_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" "${CMAKE_CURRENT_LIST_DIR}/../contact_observed_approach_offline"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline")
target_link_libraries(observed_coarse_recovery_test PRIVATE observed_common_source observed_gnss_guidance GTest::gtest_main)
add_executable(observed_gnss_export gnss_export.cpp "${PACKAGE_ROOT}/../moving_deck_sim/src/gnss_sensor_model.cpp")
target_include_directories(observed_gnss_export PRIVATE "${PACKAGE_ROOT}/../moving_deck_sim/include")
target_link_libraries(observed_gnss_export PRIVATE contact_window_math gz-math7::gz-math7)
foreach(TARGET observed_coarse_recovery_test observed_gnss_export)
  set_target_properties(${TARGET} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}"
    BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
endforeach()
add_executable(observed_gnss_primitive_test "${PACKAGE_ROOT}/test/gnss_rendezvous_guidance_test.cpp")
add_executable(observed_handover_primitive_test "${PACKAGE_ROOT}/test/visual_handover_guidance_test.cpp")
foreach(TARGET observed_gnss_primitive_test observed_handover_primitive_test)
  target_link_libraries(${TARGET} PRIVATE observed_gnss_guidance GTest::gtest_main)
endforeach()
add_executable(observed_gnss_sensor_test "${PACKAGE_ROOT}/../moving_deck_sim/test/gnss_sensor_model_test.cpp"
  "${PACKAGE_ROOT}/../moving_deck_sim/src/gnss_sensor_model.cpp")
target_include_directories(observed_gnss_sensor_test PRIVATE "${PACKAGE_ROOT}/../moving_deck_sim/include")
target_link_libraries(observed_gnss_sensor_test PRIVATE gz-math7::gz-math7 GTest::gtest_main)
add_executable(coarse_abort_latch_test coarse_abort_latch_test.cpp)
target_include_directories(coarse_abort_latch_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(coarse_abort_latch_test PRIVATE observed_common_source observed_gnss_guidance GTest::gtest_main)
