cmake_minimum_required(VERSION 3.16)
project(contact_slew_recovery_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "Recorded project package")
set(FROZEN_RECOVERY_HEADER "" CACHE FILEPATH "SHA-verified original recovery fixture")
if(NOT EXISTS "${FROZEN_RECOVERY_HEADER}")
  message(FATAL_ERROR "Requires SHA-verified original recovery fixture")
endif()
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
add_subdirectory("${PACKAGE_ROOT}/test/contact_native_offline" native)
get_filename_component(FROZEN_RECOVERY_DIRECTORY "${FROZEN_RECOVERY_HEADER}" DIRECTORY)
add_executable(contact_slew_recovery_test contact_slew_recovery_test.cpp
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline/terminal_continuous_plant.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/terminal_synthetic_deck_trajectory.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/coordinate_transform.cpp")
target_include_directories(contact_slew_recovery_test PRIVATE "${PACKAGE_ROOT}/include"
  "${PACKAGE_ROOT}/test/terminal_nmpc_offline" "${FROZEN_RECOVERY_DIRECTORY}")
target_link_libraries(contact_slew_recovery_test PRIVATE native_position_rate GTest::gtest_main)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases")
add_test(NAME contact_slew_recovery_test COMMAND contact_slew_recovery_test
  "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/contact_slew_recovery_test.gtest.xml")
set_tests_properties(contact_slew_recovery_test PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cases" FIXTURES_SETUP slew_cases)
add_test(NAME contact_slew_recovery_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_slew_recovery_reference.py" --build "${CMAKE_CURRENT_BINARY_DIR}"
  --frozen "${FROZEN_RECOVERY_DIRECTORY}/frozen_recovery_inputs.json"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_slew_recovery.json")
set_tests_properties(contact_slew_recovery_reference_py PROPERTIES FIXTURES_REQUIRED slew_cases)
