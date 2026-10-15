cmake_minimum_required(VERSION 3.16)
project(terminal_nmpc_offline_readiness LANGUAGES C CXX)

option(TERMINAL_CURVATURE_GUARD "Qualify per-SQP reduced-curvature guard offline" OFF)
option(TERMINAL_FULL_DURATION "Validate fixed terminal time with independent continuous plant offline" OFF)
if(TERMINAL_FULL_DURATION AND NOT TERMINAL_CURVATURE_GUARD)
  message(FATAL_ERROR "TERMINAL_FULL_DURATION requires qualified TERMINAL_CURVATURE_GUARD=ON")
endif()
set(GUARD_CONTRACT_ARGS)
if(TERMINAL_CURVATURE_GUARD)
  list(APPEND GUARD_CONTRACT_ARGS --curvature-guard)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
if(NOT TERMINAL_GENERATED_DIR)
  message(FATAL_ERROR "TERMINAL_GENERATED_DIR must point to generated CasADi C")
endif()

add_library(
  terminal_nominal_reference STATIC
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/terminal_synthetic_deck_trajectory.cpp"
)
target_include_directories(
  terminal_nominal_reference
  PUBLIC "${PACKAGE_ROOT}/include"
)
target_link_libraries(terminal_nominal_reference PUBLIC Eigen3::Eigen)

add_library(
  terminal_generated_math STATIC
  "${TERMINAL_GENERATED_DIR}/terminal_nmpc_model.c"
)
target_include_directories(terminal_generated_math PUBLIC "${TERMINAL_GENERATED_DIR}")
if(UNIX)
  target_link_libraries(terminal_generated_math PUBLIC m)
endif()

add_executable(generated_model_test generated_model_test.cpp)
target_link_libraries(
  generated_model_test
  PRIVATE terminal_nominal_reference terminal_generated_math GTest::gtest_main
)
add_test(NAME generated_model_test COMMAND generated_model_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/generated_model.gtest.xml)
set(TERMINAL_REPLAY_SNAPSHOT "" CACHE FILEPATH "Lossless original exact-request snapshot")
set(TERMINAL_EXACT_MATH_SAMPLES "" CACHE FILEPATH "Lossless hex-bit diagnostic math samples")
set(TERMINAL_DIAGNOSTIC_ITERATE "" CACHE FILEPATH "Optional failed iterate for math diagnostics only")
set(TERMINAL_STATIONARITY_REPLAY "" CACHE PATH "Read-only current-run normal-policy primal/dual diagnostics")
set(TERMINAL_LEGACY_SOLVER_TEST "" CACHE FILEPATH "Read-only pre-repair NH0=0 solver-test artifact")
set(TERMINAL_LEGACY_LANDING_DIR "" CACHE PATH "Read-only pre-repair generated landing artifacts")
set(TERMINAL_LEGACY_REPLAY_DIR "" CACHE PATH "Current-run legacy replay evidence, never solver warm history")
set(TERMINAL_HESSIAN_EVALUATION "" CACHE PATH "Current arm zero-solve Hessian evaluation evidence")
set(TERMINAL_HESSIAN_SAMPLE_RESULT "" CACHE FILEPATH "Frozen validated prefix result proving preflight sample identity")
set(TERMINAL_HEAVE_SNAPSHOT "" CACHE FILEPATH "Frozen bound-GN HEAVE adjacent request snapshot")
set(TERMINAL_HEAVE_REPLAY "" CACHE PATH "Current arm fixed HEAVE comparison evidence")
set(TERMINAL_HEAVE_COMPARISON_REPLAY "" CACHE PATH "Bound-GN HEAVE comparison evidence")
set(TERMINAL_COMPARISON_LANDING "" CACHE PATH "Read-only NH0=39 GN generated comparison arm")
set(TERMINAL_COMPARISON_REPLAY "" CACHE PATH "Read-only NH0=39 GN original fixed request evidence")
if(TERMINAL_EXACT_MATH_SAMPLES)
  target_compile_definitions(generated_model_test PRIVATE
    TERMINAL_EXACT_MATH_SAMPLES_PATH="${TERMINAL_EXACT_MATH_SAMPLES}")
endif()

add_test(
  NAME symbolic_contract_py
  COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_LIST_DIR}/test_symbolic_contract.py"
    --config "${PACKAGE_ROOT}/config/terminal_nmpc_synthetic_development.json"
)
set_tests_properties(symbolic_contract_py PROPERTIES WORKING_DIRECTORY "${PACKAGE_ROOT}/../..")

if(TERMINAL_SMOKE_DIR AND ACADOS_PREFIX
   AND EXISTS "${TERMINAL_SMOKE_DIR}/acados_solver_terminal_smoke.h"
   AND EXISTS "${TERMINAL_SMOKE_DIR}/libacados_ocp_solver_terminal_smoke.so")
  add_executable(nonlinear_ocp_smoke nonlinear_ocp_smoke.cpp)
  target_include_directories(
    nonlinear_ocp_smoke
    PRIVATE
      "${TERMINAL_SMOKE_DIR}"
      "${ACADOS_PREFIX}/include"
      "${ACADOS_PREFIX}/include/blasfeo/include"
      "${ACADOS_PREFIX}/include/hpipm/include"
  )
  target_link_directories(nonlinear_ocp_smoke PRIVATE "${ACADOS_PREFIX}/lib")
  target_link_libraries(
    nonlinear_ocp_smoke
    PRIVATE
      "${TERMINAL_SMOKE_DIR}/libacados_ocp_solver_terminal_smoke.so"
      acados hpipm blasfeo m
  )
  set_target_properties(
    nonlinear_ocp_smoke
    PROPERTIES BUILD_RPATH "${TERMINAL_SMOKE_DIR};${ACADOS_PREFIX}/lib"
  )
  add_test(NAME nonlinear_ocp_smoke COMMAND nonlinear_ocp_smoke)
endif()

if(TERMINAL_LANDING_DIR AND ACADOS_PREFIX
   AND EXISTS "${TERMINAL_LANDING_DIR}/acados_solver_terminal_landing.h"
   AND EXISTS "${TERMINAL_LANDING_DIR}/libacados_ocp_solver_terminal_landing.so")
  add_executable(
    terminal_nmpc_solver_test
    terminal_nmpc_solver_test.cpp
    "${PACKAGE_ROOT}/src/terminal_nmpc_solver.cpp"
    "${PACKAGE_ROOT}/src/terminal_nmpc_closed_loop.cpp"
  )
  target_include_directories(
    terminal_nmpc_solver_test
    PRIVATE
      "${TERMINAL_LANDING_DIR}"
      "${ACADOS_PREFIX}/include"
      "${ACADOS_PREFIX}/include/blasfeo/include"
      "${ACADOS_PREFIX}/include/hpipm/include"
  )
  target_link_directories(terminal_nmpc_solver_test PRIVATE "${ACADOS_PREFIX}/lib")
  target_link_libraries(
    terminal_nmpc_solver_test
    PRIVATE
      terminal_nominal_reference
      GTest::gtest_main
      "${TERMINAL_LANDING_DIR}/libacados_ocp_solver_terminal_landing.so"
      acados hpipm blasfeo m
  )
  set_target_properties(
    terminal_nmpc_solver_test
    PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib"
  )
  # 当前所有必要契约与严格promotion均运行；跨版本不适用的legacy断言只用旧artifact执行。
  add_test(NAME terminal_nmpc_solver_test COMMAND terminal_nmpc_solver_test
    --gtest_filter=-TerminalNmpcReplayGate.*:TerminalNmpcLegacyReplayTest.*:TerminalQpCurvatureGuardTest.*
    --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/solver_contract.gtest.xml)
  if(TERMINAL_LEGACY_SOLVER_TEST AND EXISTS "${TERMINAL_LEGACY_SOLVER_TEST}")
    add_test(NAME terminal_nmpc_legacy_reproduction COMMAND "${TERMINAL_LEGACY_SOLVER_TEST}"
      --gtest_filter=TerminalNmpcReplayTest.ResetColdFreshColdAndFailureHistoryAreDeterministic
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/legacy_reproduction.gtest.xml)
    set_tests_properties(terminal_nmpc_legacy_reproduction PROPERTIES LABELS "LEGACY_REPRODUCTION")
  else()
    message(WARNING "LEGACY REPRODUCTION NOT_RUN: supply read-only TERMINAL_LEGACY_SOLVER_TEST artifact")
  endif()
  if(TERMINAL_REPLAY_SNAPSHOT)
    add_test(NAME terminal_nmpc_exact_request_gate COMMAND terminal_nmpc_solver_test
      --gtest_filter=TerminalNmpcReplayGate.*
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/exact_request.gtest.xml)
    target_compile_definitions(terminal_nmpc_solver_test PRIVATE
      TERMINAL_REPLAY_SNAPSHOT_PATH="${TERMINAL_REPLAY_SNAPSHOT}")
    set(LANDING_CONTRACT_ARGS
      --config "${PACKAGE_ROOT}/config/terminal_nmpc_synthetic_development.json"
      --snapshot "${TERMINAL_REPLAY_SNAPSHOT}.json"
      --landing "${TERMINAL_LANDING_DIR}" ${GUARD_CONTRACT_ARGS})
    if(TERMINAL_DIAGNOSTIC_ITERATE)
      list(APPEND LANDING_CONTRACT_ARGS --diagnostic-iterate "${TERMINAL_DIAGNOSTIC_ITERATE}")
    endif()
    add_test(NAME landing_contract_py COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS})
    # 修复后的NH0必须有真实函数/Jacobian/runtime证据，不仅是JSON数字。
    add_test(NAME landing_initial_constraint_coverage_gate COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS}
      --initial-constraint-coverage)
    if(TERMINAL_STATIONARITY_REPLAY AND TERMINAL_LEGACY_LANDING_DIR AND TERMINAL_LEGACY_REPLAY_DIR)
      add_test(NAME terminal_same_input_qualification_py COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS}
        --same-input-replay "${TERMINAL_STATIONARITY_REPLAY}"
        --legacy-landing "${TERMINAL_LEGACY_LANDING_DIR}"
        --legacy-replay "${TERMINAL_LEGACY_REPLAY_DIR}")
    endif()
    if(TERMINAL_COMPARISON_LANDING)
      add_test(NAME terminal_hessian_configuration_py COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS}
        --comparison-landing "${TERMINAL_COMPARISON_LANDING}")
    endif()
    if(TERMINAL_HESSIAN_EVALUATION AND TERMINAL_HESSIAN_SAMPLE_RESULT)
      add_test(NAME terminal_hessian_zero_solve_gate COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS}
        --hessian-evaluation "${TERMINAL_HESSIAN_EVALUATION}"
        --hessian-sample-result "${TERMINAL_HESSIAN_SAMPLE_RESULT}")
    endif()
    if(TERMINAL_COMPARISON_REPLAY AND TERMINAL_STATIONARITY_REPLAY)
      add_test(NAME terminal_hessian_same_input_py COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS}
        --same-input-replay "${TERMINAL_STATIONARITY_REPLAY}"
        --comparison-replay "${TERMINAL_COMPARISON_REPLAY}")
    endif()
    if(TERMINAL_HEAVE_SNAPSHOT)
      target_compile_definitions(terminal_nmpc_solver_test PRIVATE
        TERMINAL_HEAVE_SNAPSHOT_PATH="${TERMINAL_HEAVE_SNAPSHOT}")
    endif()
    if(TERMINAL_HEAVE_SNAPSHOT AND TERMINAL_HEAVE_REPLAY AND TERMINAL_HEAVE_COMPARISON_REPLAY)
      add_test(NAME terminal_heave_same_input_py COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py"
        --config "${PACKAGE_ROOT}/config/terminal_nmpc_synthetic_development.json"
        --snapshot "${TERMINAL_HEAVE_SNAPSHOT}.json" --landing "${TERMINAL_LANDING_DIR}" ${GUARD_CONTRACT_ARGS}
        --same-input-replay "${TERMINAL_HEAVE_REPLAY}"
        --comparison-replay "${TERMINAL_HEAVE_COMPARISON_REPLAY}")
      add_test(NAME terminal_heave_stationarity_py COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py"
        --config "${PACKAGE_ROOT}/config/terminal_nmpc_synthetic_development.json"
        --snapshot "${TERMINAL_HEAVE_SNAPSHOT}.json" --landing "${TERMINAL_LANDING_DIR}" ${GUARD_CONTRACT_ARGS}
        --stationarity-replay "${TERMINAL_HEAVE_REPLAY}")
    endif()
    if(TERMINAL_STATIONARITY_REPLAY)
      add_test(NAME terminal_stationarity_contract_py COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/test_landing_contract.py" ${LANDING_CONTRACT_ARGS}
        --stationarity-replay "${TERMINAL_STATIONARITY_REPLAY}")
    endif()
  else()
    message(WARNING "Exact-request promotion gate NOT_RUN: supply TERMINAL_REPLAY_SNAPSHOT after capture")
  endif()

  add_executable(
    terminal_nmpc_closed_loop_test
    terminal_nmpc_closed_loop_test.cpp terminal_nmpc_snapshot.cpp
    "${PACKAGE_ROOT}/src/terminal_nmpc_solver.cpp"
    "${PACKAGE_ROOT}/src/terminal_nmpc_closed_loop.cpp"
  )
  target_include_directories(
    terminal_nmpc_closed_loop_test
    PRIVATE
      "${TERMINAL_LANDING_DIR}"
      "${ACADOS_PREFIX}/include"
      "${ACADOS_PREFIX}/include/blasfeo/include"
      "${ACADOS_PREFIX}/include/hpipm/include"
  )
  target_link_directories(terminal_nmpc_closed_loop_test PRIVATE "${ACADOS_PREFIX}/lib")
  target_link_libraries(
    terminal_nmpc_closed_loop_test
    PRIVATE
      terminal_nominal_reference
      GTest::gtest_main
      "${TERMINAL_LANDING_DIR}/libacados_ocp_solver_terminal_landing.so"
      acados hpipm blasfeo m
  )
  set_target_properties(
    terminal_nmpc_closed_loop_test
    PROPERTIES BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib"
  )
  add_test(NAME terminal_nmpc_closed_loop_test COMMAND terminal_nmpc_closed_loop_test
    --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/closed_loop.gtest.xml)

  target_sources(terminal_nmpc_solver_test PRIVATE terminal_nmpc_snapshot.cpp)
  add_executable(
    terminal_nmpc_replay
    terminal_nmpc_replay.cpp terminal_nmpc_snapshot.cpp
    "${PACKAGE_ROOT}/src/terminal_nmpc_solver.cpp"
    "${PACKAGE_ROOT}/src/terminal_nmpc_closed_loop.cpp"
  )
  target_include_directories(
    terminal_nmpc_replay PRIVATE "${TERMINAL_LANDING_DIR}"
    "${ACADOS_PREFIX}/include" "${ACADOS_PREFIX}/include/blasfeo/include"
    "${ACADOS_PREFIX}/include/hpipm/include"
  )
  target_link_directories(terminal_nmpc_replay PRIVATE "${ACADOS_PREFIX}/lib")
  target_link_libraries(
    terminal_nmpc_replay PRIVATE terminal_nominal_reference
    "${TERMINAL_LANDING_DIR}/libacados_ocp_solver_terminal_landing.so"
    acados hpipm blasfeo m ${CMAKE_DL_LIBS}
  )
  set_target_properties(
    terminal_nmpc_replay PROPERTIES
    BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib"
  )
  foreach(target terminal_nmpc_solver_test terminal_nmpc_closed_loop_test terminal_nmpc_replay)
    target_compile_definitions(${target} PRIVATE TERMINAL_CURVATURE_GUARD=$<BOOL:${TERMINAL_CURVATURE_GUARD}>)
  endforeach()
  if(TERMINAL_CURVATURE_GUARD)
    set(TERMINAL_GUARD_MATH_WORKDIR "${CMAKE_CURRENT_BINARY_DIR}" CACHE PATH
      "Fresh directory for exclusive curvature fixture evidence")
    file(MAKE_DIRECTORY "${TERMINAL_GUARD_MATH_WORKDIR}")
    add_test(NAME terminal_qp_curvature_guard_math COMMAND terminal_nmpc_solver_test
      --gtest_filter=TerminalQpCurvatureGuardTest.*
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/guard_math.gtest.xml)
    set_tests_properties(terminal_qp_curvature_guard_math PROPERTIES
      WORKING_DIRECTORY "${TERMINAL_GUARD_MATH_WORKDIR}")
  endif()

  if(TERMINAL_FULL_DURATION)
    add_library(terminal_continuous_plant STATIC terminal_continuous_plant.cpp)
    target_include_directories(terminal_continuous_plant PUBLIC
      "${CMAKE_CURRENT_LIST_DIR}" "${PACKAGE_ROOT}/include")
    target_link_libraries(terminal_continuous_plant PUBLIC Eigen3::Eigen)
    add_executable(terminal_continuous_plant_test terminal_continuous_plant_test.cpp)
    target_link_libraries(terminal_continuous_plant_test PRIVATE
      terminal_continuous_plant terminal_nominal_reference GTest::gtest_main)
    add_test(NAME terminal_continuous_plant_test COMMAND terminal_continuous_plant_test
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/continuous_plant.gtest.xml)

    add_executable(terminal_shrinking_horizon_test terminal_shrinking_horizon_test.cpp
      terminal_nmpc_snapshot.cpp "${PACKAGE_ROOT}/src/terminal_nmpc_solver.cpp"
      "${PACKAGE_ROOT}/src/terminal_nmpc_closed_loop.cpp")
    add_executable(terminal_nmpc_full_duration_test terminal_nmpc_full_duration_test.cpp
      terminal_nmpc_full_duration.cpp terminal_nmpc_snapshot.cpp
      "${PACKAGE_ROOT}/src/terminal_nmpc_solver.cpp"
      "${PACKAGE_ROOT}/src/terminal_nmpc_closed_loop.cpp")
    foreach(target terminal_shrinking_horizon_test terminal_nmpc_full_duration_test)
      target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
        "${TERMINAL_LANDING_DIR}" "${ACADOS_PREFIX}/include"
        "${ACADOS_PREFIX}/include/blasfeo/include" "${ACADOS_PREFIX}/include/hpipm/include")
      target_link_directories(${target} PRIVATE "${ACADOS_PREFIX}/lib")
      target_link_libraries(${target} PRIVATE terminal_nominal_reference GTest::gtest_main
        "${TERMINAL_LANDING_DIR}/libacados_ocp_solver_terminal_landing.so" acados hpipm blasfeo m)
      target_compile_definitions(${target} PRIVATE TERMINAL_CURVATURE_GUARD=1)
      set_target_properties(${target} PROPERTIES
        BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
    endforeach()
    target_link_libraries(terminal_nmpc_full_duration_test PRIVATE terminal_continuous_plant)
    set(TERMINAL_SHRINKING_MATH_WORKDIR "${CMAKE_CURRENT_BINARY_DIR}/shrinking_math" CACHE PATH
      "Fresh zero-solve all-horizon evidence directory")
    set(TERMINAL_FULL_DURATION_WORKDIR "${CMAKE_CURRENT_BINARY_DIR}/full_duration" CACHE PATH
      "Fresh full-duration episode evidence directory")
    file(MAKE_DIRECTORY "${TERMINAL_SHRINKING_MATH_WORKDIR}" "${TERMINAL_FULL_DURATION_WORKDIR}")
    add_test(NAME terminal_shrinking_horizon_math COMMAND terminal_shrinking_horizon_test
      --gtest_filter=TerminalShrinkingHorizonMath.*
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/shrinking_math.gtest.xml)
    set_tests_properties(terminal_shrinking_horizon_math PROPERTIES
      WORKING_DIRECTORY "${TERMINAL_SHRINKING_MATH_WORKDIR}" FIXTURES_SETUP shrinking_fixture_data)
    add_test(NAME terminal_shrinking_curvature_reference_py COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_LIST_DIR}/test_shrinking_curvature_reference.py"
      --fixtures "${TERMINAL_SHRINKING_MATH_WORKDIR}/shrinking_math_cases"
      --output "${TERMINAL_SHRINKING_MATH_WORKDIR}/independent_reference.json")
    set_tests_properties(terminal_shrinking_curvature_reference_py PROPERTIES
      FIXTURES_REQUIRED shrinking_fixture_data FIXTURES_SETUP shrinking_math_qualified)
    add_test(NAME terminal_shrinking_horizon_solve COMMAND terminal_nmpc_full_duration_test
      --gtest_filter=TerminalShrinkingHorizonSolve.*
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/shrinking_solve.gtest.xml)
    add_test(NAME terminal_full_duration_scenes COMMAND terminal_nmpc_full_duration_test
      --gtest_filter=TerminalFullDurationTest.*
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/full_scenes.gtest.xml)
    add_test(NAME terminal_full_duration_ablations COMMAND terminal_nmpc_full_duration_test
      --gtest_filter=TerminalFullDurationAblation.*
      --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/full_ablations.gtest.xml)
    set_tests_properties(terminal_shrinking_horizon_solve terminal_full_duration_scenes
      terminal_full_duration_ablations PROPERTIES
      WORKING_DIRECTORY "${TERMINAL_FULL_DURATION_WORKDIR}" FIXTURES_REQUIRED shrinking_math_qualified)
  endif()

endif()

enable_testing()
