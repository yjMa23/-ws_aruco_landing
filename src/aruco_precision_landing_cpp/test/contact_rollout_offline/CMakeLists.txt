cmake_minimum_required(VERSION 3.16)
project(contact_rollout_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_library(contact_rollout_math STATIC
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_uncertainty_tightening.cpp"
  "${PACKAGE_ROOT}/src/contact_prediction_guard.cpp"
  "${PACKAGE_ROOT}/src/contact_approach_coverage.cpp"
  "${PACKAGE_ROOT}/src/contact_candidate_rollout.cpp")
target_include_directories(contact_rollout_math PUBLIC "${PACKAGE_ROOT}/include")
target_link_libraries(contact_rollout_math PUBLIC Eigen3::Eigen)
foreach(TEST_NAME contact_uncertainty_tightening_test contact_prediction_guard_test contact_approach_coverage_test contact_candidate_rollout_test)
  add_executable(${TEST_NAME} "${PACKAGE_ROOT}/test/${TEST_NAME}.cpp")
  target_link_libraries(${TEST_NAME} PRIVATE contact_rollout_math GTest::gtest_main)
endforeach()
enable_testing()
foreach(TEST_NAME contact_uncertainty_tightening_test contact_prediction_guard_test contact_approach_coverage_test contact_candidate_rollout_test)
  add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME} --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/${TEST_NAME}.gtest.xml)
endforeach()
add_executable(contact_rollout_probe contact_rollout_probe.cpp)
target_link_libraries(contact_rollout_probe PRIVATE contact_rollout_math)
add_test(NAME contact_rollout_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_contact_rollout_reference.py"
  --probe "$<TARGET_FILE:contact_rollout_probe>" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_reference.json")
if(CONTACT_FULL_DURATION_EVIDENCE)
  add_test(NAME contact_rollout_full_duration_py COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_LIST_DIR}/test_contact_rollout_reference.py"
    --probe "$<TARGET_FILE:contact_rollout_probe>" --evidence "${CONTACT_FULL_DURATION_EVIDENCE}"
    --output "${CMAKE_CURRENT_BINARY_DIR}/historical_integration.json")
endif()
