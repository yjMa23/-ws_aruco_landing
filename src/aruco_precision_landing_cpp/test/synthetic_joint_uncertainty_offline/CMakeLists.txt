cmake_minimum_required(VERSION 3.16)
project(synthetic_joint_uncertainty_offline LANGUAGES CXX)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_testing()
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../synthetic_prediction_offline" source)
add_test(NAME synthetic_joint_uncertainty_math COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_LIST_DIR}/test_joint_uncertainty.py")
