cmake_minimum_required(VERSION 3.16)
project(contact_batch_interior_diagnostic_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.10.5 REQUIRED)
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
set(ORIGINAL "${CMAKE_CURRENT_SOURCE_DIR}/../contact_batch_interior_support_offline")
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/instrument.py"
  --source "${ORIGINAL}/batch.cpp" --output "${CMAKE_CURRENT_BINARY_DIR}/diagnostic_batch.cpp"
  RESULT_VARIABLE GENERATED_STATUS)
if(NOT GENERATED_STATUS EQUAL 0)
  message(FATAL_ERROR "Frozen original source or instrumentation identity failed")
endif()
add_compile_options(-O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off)
add_executable(llt_failure_probe probe.cpp "${CMAKE_CURRENT_BINARY_DIR}/diagnostic_batch.cpp")
target_include_directories(llt_failure_probe PRIVATE "${ORIGINAL}")
target_link_libraries(llt_failure_probe PRIVATE Eigen3::Eigen nlohmann_json::nlohmann_json)
enable_testing()
add_test(NAME llt_diagnostic_readers COMMAND "${CMAKE_COMMAND}" -E env
  "DIAGNOSTIC_PROBE=$<TARGET_FILE:llt_failure_probe>" "DIAGNOSTIC_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/synthetic_driver_tests"
  "${Python3_EXECUTABLE}" -B -m unittest discover -v -p "test_*.py")
set_tests_properties(llt_diagnostic_readers PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
