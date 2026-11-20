# Test-only live source; all numerical libraries retain their existing compile contract.
if(NOT TARGET global_position_publication)
  add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../contact_global_position_publication_offline"
    "${CMAKE_CURRENT_BINARY_DIR}/observed_source_dependencies")
endif()
add_library(observed_static_source STATIC "${CMAKE_CURRENT_LIST_DIR}/sensor_source.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/physical_forecast.cpp")
target_include_directories(observed_static_source PUBLIC "${CMAKE_CURRENT_LIST_DIR}")
target_link_libraries(observed_static_source PUBLIC global_position_publication persistent_axis
  query_slot positive_dual native_continuous Eigen3::Eigen)
target_compile_options(observed_static_source PRIVATE -O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off)
add_executable(observed_static_source_test "${CMAKE_CURRENT_LIST_DIR}/source_test.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/physical_forecast_test.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/physical_forecast_codec_test.cpp")
target_link_libraries(observed_static_source_test PRIVATE observed_static_source GTest::gtest_main)
add_test(NAME observed_static_source_test COMMAND observed_static_source_test)

# 当前速度交集的固定数值fixture属于局部GTest输入，不在producer中读取。
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_LIST_DIR}/fixtures/frame193_velocity.json")
