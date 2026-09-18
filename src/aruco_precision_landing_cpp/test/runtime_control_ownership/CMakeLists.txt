cmake_minimum_required(VERSION 3.16)
project(runtime_control_ownership_offline LANGUAGES CXX)

# Pure C++ entry: no ament, ROS, OSQP, flight node, transport or simulator.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
option(OWNERSHIP_ENABLE_SANITIZERS "Enable address/undefined sanitizers for offline tests" OFF)
find_package(GTest REQUIRED)
find_package(Threads REQUIRED)
enable_testing()
get_filename_component(PACKAGE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
add_library(runtime_control_ownership_offline STATIC
  "${PACKAGE_ROOT}/src/runtime_control_ownership_state_machine.cpp")
target_include_directories(runtime_control_ownership_offline PUBLIC "${PACKAGE_ROOT}/include")
target_compile_options(runtime_control_ownership_offline PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(runtime_control_ownership_state_machine_test
  "${PACKAGE_ROOT}/test/runtime_control_ownership_state_machine_test.cpp"
  "${PACKAGE_ROOT}/test/runtime_control_ownership_regression_test.cpp")
target_link_libraries(runtime_control_ownership_state_machine_test PRIVATE
  runtime_control_ownership_offline GTest::gtest_main Threads::Threads)
target_compile_options(runtime_control_ownership_state_machine_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
if(OWNERSHIP_ENABLE_SANITIZERS)
  foreach(target runtime_control_ownership_offline runtime_control_ownership_state_machine_test)
    target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(${target} PRIVATE -fsanitize=address,undefined)
  endforeach()
endif()
add_test(NAME runtime_control_ownership_state_machine_test
  COMMAND runtime_control_ownership_state_machine_test
  "--gtest_output=xml:${CMAKE_BINARY_DIR}/runtime_control_ownership_state_machine_test.xml")
install(TARGETS runtime_control_ownership_offline ARCHIVE DESTINATION lib)
install(FILES "${PACKAGE_ROOT}/include/aruco_precision_landing_cpp/runtime_control_ownership_state_machine.hpp"
  DESTINATION include/aruco_precision_landing_cpp)
