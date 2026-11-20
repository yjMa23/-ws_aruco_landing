cmake_minimum_required(VERSION 3.16)
project(contact_observed_static_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(GTest REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(Threads REQUIRED)
enable_testing()

add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_normal_slew_mpc_offline" normal)
# 本离线任务固定请求增量预留，缺少构建支持时须在运行前明确拒绝。
if(NOT CONTACT_CANDIDATE_RESERVATION)
  message(FATAL_ERROR "Observed STATIC requires CONTACT_CANDIDATE_RESERVATION=ON")
endif()
include("${CMAKE_CURRENT_LIST_DIR}/source.cmake")
# HPIPM的BLASFEO间接依赖需要固定前缀；完整任务由原NMPC依赖直接装载同一库。
set_tests_properties(observed_static_source_test PROPERTIES
  ENVIRONMENT "LD_LIBRARY_PATH=${HPIPM_PREFIX}/lib")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_LIST_DIR}/emit_observed_harness.py"
  "${PACKAGE_ROOT}/src/terminal_nmpc_solver.cpp" "${PACKAGE_ROOT}/src/contact_window_task.cpp")
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/emit_observed_harness.py"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" "${NORMAL_SLEW_FROZEN_INPUT}" RESULT_VARIABLE EMIT_RESULT)
if(NOT EMIT_RESULT EQUAL 0)
  message(FATAL_ERROR "Observed STATIC final harness adaptation failed")
endif()
# 同一离线ELF仅显式diagnostic豁免计算deadline；strict沿用原比较/阈值和backend配置。
get_target_property(OBSERVED_TERMINAL_SOURCES contact_terminal_math SOURCES)
list(FILTER OBSERVED_TERMINAL_SOURCES EXCLUDE REGEX "/terminal_nmpc_solver\\.cpp$")
add_library(observed_static_terminal_math STATIC ${OBSERVED_TERMINAL_SOURCES}
  "${CMAKE_CURRENT_BINARY_DIR}/generated/terminal_nmpc_solver.cpp")
foreach(PROP INCLUDE_DIRECTORIES COMPILE_DEFINITIONS LINK_DIRECTORIES LINK_LIBRARIES)
  get_target_property(VALUE contact_terminal_math ${PROP})
  if(VALUE)
    set_property(TARGET observed_static_terminal_math PROPERTY ${PROP} "${VALUE}")
    set_property(TARGET observed_static_terminal_math PROPERTY INTERFACE_${PROP} "${VALUE}")
  endif()
endforeach()
add_library(observed_static_window_math STATIC "${CMAKE_CURRENT_BINARY_DIR}/generated/contact_window_task.cpp"
  "${PACKAGE_ROOT}/src/runtime_control_ownership_state_machine.cpp" "${PACKAGE_ROOT}/src/contact_delay_prefix.cpp")
target_link_libraries(observed_static_window_math PUBLIC observed_static_terminal_math)
target_include_directories(observed_static_terminal_math PRIVATE "${CMAKE_CURRENT_LIST_DIR}")
target_include_directories(observed_static_window_math PRIVATE "${CMAKE_CURRENT_LIST_DIR}")
add_executable(contact_observed_static_test "${CMAKE_CURRENT_BINARY_DIR}/generated/observed_static_test.cpp"
  "${PACKAGE_ROOT}/src/target_state_estimator.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/observed_normal_slew.cpp"
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp")
get_target_property(NORMAL_INCLUDES contact_normal_slew_mpc_test INCLUDE_DIRECTORIES)
get_target_property(NORMAL_DEFINITIONS contact_normal_slew_mpc_test COMPILE_DEFINITIONS)
get_target_property(NORMAL_RPATH contact_normal_slew_mpc_test BUILD_RPATH)
include("${CMAKE_CURRENT_LIST_DIR}/receipt_guard.cmake")
target_include_directories(contact_observed_static_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated" ${NORMAL_INCLUDES}
  "${PACKAGE_ROOT}/test/contact_observed_approach_offline"
  "${PACKAGE_ROOT}/test/contact_actual_contact_offline")
target_compile_definitions(contact_observed_static_test PRIVATE ${NORMAL_DEFINITIONS})
target_link_libraries(contact_observed_static_test PRIVATE observed_static_source
  frozen_baseline_vertical observed_static_window_math GTest::gtest_main)
set_target_properties(contact_observed_static_test PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${ACTUAL_CONTACT_RUNTIME_DIR}" BUILD_RPATH "${NORMAL_RPATH}")
add_executable(observed_static_warmup_test warmup_estimator_test.cpp "${PACKAGE_ROOT}/src/target_state_estimator.cpp")
target_include_directories(observed_static_warmup_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}")
target_link_libraries(observed_static_warmup_test PRIVATE frozen_baseline_vertical GTest::gtest_main)
add_test(NAME observed_static_warmup_test COMMAND observed_static_warmup_test)
add_executable(observed_normal_slew_test observed_normal_slew_test.cpp observed_normal_slew.cpp)
target_include_directories(observed_normal_slew_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}" ${NORMAL_INCLUDES})
target_compile_definitions(observed_normal_slew_test PRIVATE ${NORMAL_DEFINITIONS})
target_link_libraries(observed_normal_slew_test PRIVATE frozen_baseline_vertical contact_window_math GTest::gtest_main)
set_target_properties(observed_normal_slew_test PROPERTIES BUILD_RPATH "${NORMAL_RPATH}")
add_test(NAME observed_normal_slew_test COMMAND observed_normal_slew_test)
add_executable(observed_body_measurement_test body_measurement_test.cpp)
target_link_libraries(observed_body_measurement_test PRIVATE frozen_baseline_math contact_terminal_math GTest::gtest_main)
set_target_properties(observed_body_measurement_test PROPERTIES BUILD_RPATH "${NORMAL_RPATH}")
add_test(NAME observed_body_measurement_test COMMAND observed_body_measurement_test)
add_executable(observed_strict_plant_test strict_plant_test.cpp
  "${PACKAGE_ROOT}/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(observed_strict_plant_test PRIVATE ${NORMAL_INCLUDES})
target_compile_definitions(observed_strict_plant_test PRIVATE ${NORMAL_DEFINITIONS})
target_link_libraries(observed_strict_plant_test PRIVATE contact_terminal_math Threads::Threads GTest::gtest_main)
set_target_properties(observed_strict_plant_test PROPERTIES BUILD_RPATH "${NORMAL_RPATH}")
add_test(NAME observed_strict_plant_test COMMAND observed_strict_plant_test)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/strict_local_tests")
set_tests_properties(observed_strict_plant_test PROPERTIES ENVIRONMENT
  "CONTACT_OBSERVED_STATIC_STRICT_TEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}/strict_local_tests")
foreach(TEST_NAME runner harness storage_budget evaluate_static verify_source
    continuous_trajectory_reference verify_full_dwell evaluate_full_static observed_normal_slew_reference
    dyadic_interval validated_matrix validated_defect_reference acceptance_admission evaluate_strict proof_io
    certified_velocity_reference external_evidence review_boundaries
    recovery_storage_routing recovery_source_storage recovery_routed_runner recovery_source_prerequisites
    source_archive source_archive_release entry_information_harness
    physical_forecast_reference source_physical_reference physical_forecast_codec physical_orientation_reference early_handover_audit source_usage_audit
    final_preload_cache_hold)
  add_test(NAME observed_static_${TEST_NAME}_py COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_LIST_DIR}/test_${TEST_NAME}.py")
endforeach()
target_link_libraries(contact_observed_static_test PRIVATE Threads::Threads)
# 全任务由run_static.py独占运行并计次，不能混入CTest小范围回归。

# OpenSSL is already a Source dependency; import its target in this directory scope.
find_package(OpenSSL REQUIRED)
# Insert after the existing observed-static dependency targets are defined.
add_executable(observed_proposed_approach_test proposed_approach_test.cpp
  "${PACKAGE_ROOT}/src/target_state_estimator.cpp")
target_include_directories(observed_proposed_approach_test PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}" ${NORMAL_INCLUDES}
  "${PACKAGE_ROOT}/test/contact_observed_approach_offline"
  "${PACKAGE_ROOT}/test/contact_actual_contact_offline")
target_compile_definitions(observed_proposed_approach_test PRIVATE ${NORMAL_DEFINITIONS}
  PROPOSED_APPROACH_REFERENCE_FIXTURE="${CMAKE_CURRENT_LIST_DIR}/fixtures/proposed_approach_reference.json")
target_link_libraries(observed_proposed_approach_test PRIVATE frozen_baseline_vertical
  observed_static_window_math GTest::gtest_main OpenSSL::Crypto)
set_target_properties(observed_proposed_approach_test PROPERTIES BUILD_RPATH "${NORMAL_RPATH}")
add_test(NAME observed_proposed_approach_test COMMAND observed_proposed_approach_test)
add_test(NAME observed_proposed_approach_reference_py COMMAND "${Python3_EXECUTABLE}" -B
  "${CMAKE_CURRENT_LIST_DIR}/test_proposed_approach_reference.py")

add_test(NAME observed_static_proposed_approach_audit_py COMMAND "${Python3_EXECUTABLE}" -B
  "${CMAKE_CURRENT_LIST_DIR}/test_proposed_approach_audit.py")
add_test(NAME observed_static_proposed_full_reader_py COMMAND "${Python3_EXECUTABLE}" -B
  "${CMAKE_CURRENT_LIST_DIR}/test_proposed_full_reader.py")
add_test(NAME observed_static_strict_anchor_reader_py COMMAND "${Python3_EXECUTABLE}" -B
  "${CMAKE_CURRENT_LIST_DIR}/test_strict_anchor_reader.py")

add_executable(observed_entry_information_test entry_information_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp")
target_include_directories(observed_entry_information_test PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}" ${NORMAL_INCLUDES})
target_compile_definitions(observed_entry_information_test PRIVATE ${NORMAL_DEFINITIONS}
  ENTRY_INFORMATION_REFERENCE_FIXTURE="${CMAKE_CURRENT_LIST_DIR}/fixtures/entry_information_reference.json")
target_link_libraries(observed_entry_information_test PRIVATE
  observed_static_window_math GTest::gtest_main)
set_target_properties(observed_entry_information_test PROPERTIES BUILD_RPATH "${NORMAL_RPATH}")
add_test(NAME observed_entry_information_test COMMAND observed_entry_information_test)
