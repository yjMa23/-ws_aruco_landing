cmake_minimum_required(VERSION 3.16)
project(contact_uncertainty_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_library(contact_uncertainty_math STATIC
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/contact_uncertainty_tightening.cpp")
target_include_directories(contact_uncertainty_math PUBLIC "${PACKAGE_ROOT}/include")
target_link_libraries(contact_uncertainty_math PUBLIC Eigen3::Eigen)
add_executable(contact_uncertainty_tightening_test "${PACKAGE_ROOT}/test/contact_uncertainty_tightening_test.cpp")
target_link_libraries(contact_uncertainty_tightening_test PRIVATE contact_uncertainty_math GTest::gtest_main)
add_executable(contact_uncertainty_probe contact_uncertainty_probe.cpp)
target_link_libraries(contact_uncertainty_probe PRIVATE contact_uncertainty_math)
enable_testing()
add_test(NAME contact_uncertainty_tightening_test COMMAND contact_uncertainty_tightening_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_uncertainty.gtest.xml)
add_test(NAME contact_uncertainty_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_contact_uncertainty_reference.py"
  --probe "$<TARGET_FILE:contact_uncertainty_probe>" --output "${CMAKE_CURRENT_BINARY_DIR}/independent_reference.json")
if(CONTACT_FULL_DURATION_EVIDENCE)
  add_test(NAME contact_uncertainty_full_duration_py COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_LIST_DIR}/test_contact_uncertainty_reference.py"
    --probe "$<TARGET_FILE:contact_uncertainty_probe>"
    --evidence "${CONTACT_FULL_DURATION_EVIDENCE}" --output "${CMAKE_CURRENT_BINARY_DIR}/historical_integration.json")
endif()
