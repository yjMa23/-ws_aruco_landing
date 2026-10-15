cmake_minimum_required(VERSION 3.16)
project(synthetic_prediction_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_library(synthetic_prediction_math STATIC
  "${PACKAGE_ROOT}/src/deck_motion_estimator.cpp"
  "${PACKAGE_ROOT}/src/deck_plane_geometry.cpp"
  "${PACKAGE_ROOT}/src/contact_relative_state.cpp"
  "${PACKAGE_ROOT}/src/terminal_nominal_model.cpp"
  "${PACKAGE_ROOT}/src/terminal_synthetic_deck_trajectory.cpp")
target_include_directories(synthetic_prediction_math PUBLIC "${PACKAGE_ROOT}/include")
target_link_libraries(synthetic_prediction_math PUBLIC Eigen3::Eigen)
add_executable(synthetic_prediction_dataset synthetic_prediction_dataset.cpp)
target_link_libraries(synthetic_prediction_dataset PRIVATE synthetic_prediction_math)
add_executable(deck_motion_estimator_test "${PACKAGE_ROOT}/test/deck_motion_estimator_test.cpp")
target_link_libraries(deck_motion_estimator_test PRIVATE synthetic_prediction_math GTest::gtest_main)
enable_testing()
add_test(NAME deck_motion_estimator_test COMMAND deck_motion_estimator_test
  --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/deck_motion_estimator_test.gtest.xml)
add_test(NAME synthetic_prediction_reference_py COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_synthetic_prediction_reference.py"
  --binary "$<TARGET_FILE:synthetic_prediction_dataset>"
  --dataset "${CMAKE_CURRENT_BINARY_DIR}/dataset"
  --output "${CMAKE_CURRENT_BINARY_DIR}/independent_prediction.json")
