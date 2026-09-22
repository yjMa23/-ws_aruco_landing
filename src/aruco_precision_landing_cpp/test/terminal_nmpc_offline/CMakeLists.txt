cmake_minimum_required(VERSION 3.16)
project(terminal_nmpc_offline_readiness LANGUAGES C CXX)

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
add_test(NAME generated_model_test COMMAND generated_model_test)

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

enable_testing()
