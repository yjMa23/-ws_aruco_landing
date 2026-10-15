cmake_minimum_required(VERSION 3.16)
project(contact_prediction_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_library(contact_prediction_math STATIC
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_uncertainty_tightening.cpp"
  "${PACKAGE_ROOT}/src/contact_prediction_guard.cpp")
target_include_directories(contact_prediction_math PUBLIC "${PACKAGE_ROOT}/include")
target_link_libraries(contact_prediction_math PUBLIC Eigen3::Eigen)
foreach(TEST_NAME contact_uncertainty_tightening_test contact_prediction_guard_test)
  add_executable(${TEST_NAME} "${PACKAGE_ROOT}/test/${TEST_NAME}.cpp")
  target_link_libraries(${TEST_NAME} PRIVATE contact_prediction_math GTest::gtest_main)
endforeach()
add_executable(contact_prediction_probe contact_prediction_probe.cpp)
target_link_libraries(contact_prediction_probe PRIVATE contact_prediction_math)
enable_testing()
foreach(TEST_NAME contact_uncertainty_tightening_test contact_prediction_guard_test)
  add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME}
    --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/${TEST_NAME}.gtest.xml)
endforeach()
add_test(NAME contact_prediction_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_contact_prediction_reference.py"
  --probe "$<TARGET_FILE:contact_prediction_probe>" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_reference.json")
if(CONTACT_FULL_DURATION_EVIDENCE)
  add_test(NAME contact_prediction_full_duration_py COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_LIST_DIR}/test_contact_prediction_reference.py"
    --probe "$<TARGET_FILE:contact_prediction_probe>" --evidence "${CONTACT_FULL_DURATION_EVIDENCE}"
    --output "${CMAKE_CURRENT_BINARY_DIR}/historical_integration.json")
endif()
