cmake_minimum_required(VERSION 3.16)
project(contact_singer_process_noise_calibration_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(GTest REQUIRED)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_streamed_observation_offline" stream)
add_executable(process_noise_sensor_generator sensor_generator.cpp)
target_link_libraries(process_noise_sensor_generator PRIVATE streamed_estimator)
add_executable(process_noise_source_test process_noise_source_test.cpp)
target_include_directories(process_noise_source_test PRIVATE
  "${PACKAGE_ROOT}/test/contact_singer_translation_offline"
  "${PACKAGE_ROOT}/test/contact_singer_process_noise_offline"
  "${PACKAGE_ROOT}/test/contact_singer_source_offline")
target_link_libraries(process_noise_source_test PRIVATE streamed_estimator GTest::gtest_main)
add_executable(process_noise_source_export process_noise_source_export.cpp)
target_include_directories(process_noise_source_export PRIVATE
  "${PACKAGE_ROOT}/test/contact_singer_translation_offline"
  "${PACKAGE_ROOT}/test/contact_singer_process_noise_offline"
  "${PACKAGE_ROOT}/test/contact_singer_source_offline")
target_link_libraries(process_noise_source_export PRIVATE streamed_estimator)
foreach(name process_noise_sensor_generator process_noise_source_test process_noise_source_export)
  set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${OBSERVED_RUNTIME_DIR}"
    BUILD_RPATH "${TERMINAL_LANDING_DIR};${ACADOS_PREFIX}/lib")
endforeach()
