cmake_minimum_required(VERSION 3.8)
project(aruco_precision_landing_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(OsqpEigen 0.11.2 EXACT REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(
  aruco_landing_math
  src/coordinate_transform.cpp
  src/geodetic_converter.cpp
  src/gnss_rendezvous_guidance.cpp
  src/visual_handover_guidance.cpp
  src/target_state_estimator.cpp
  src/fixed_lag_innovation_reconstruction.cpp
  src/motion_predictor.cpp
  src/moving_target_tracking_controller.cpp
  src/adaptive_relative_velocity_gain.cpp
  src/px4_ros_time_mapper.cpp
  src/vehicle_pose_history.cpp
  src/landing_window.cpp
  src/predictive_landing_window.cpp
  src/prediction_informed_reference.cpp
  src/deck_attitude_estimator.cpp
  src/deck_motion_estimator.cpp
  src/deck_plane_geometry.cpp
  src/contact_relative_state.cpp
  src/terminal_nominal_model.cpp
  src/contact_uncertainty_tightening.cpp
  src/contact_prediction_guard.cpp
  src/contact_approach_coverage.cpp
  src/contact_candidate_rollout.cpp
  src/relative_descent_controller.cpp
  src/vertical_state_estimator.cpp
  src/touchdown_detector.cpp
  src/final_descent_controller.cpp
  src/touchdown_hold_controller.cpp
  src/relative_mpc_controller.cpp
  src/relative_velocity_mpc_controller.cpp
  src/terminal_contact_stabilization.cpp
  src/runtime_control_ownership_state_machine.cpp
)
target_compile_features(aruco_landing_math PUBLIC cxx_std_17)
target_include_directories(
  aruco_landing_math
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  aruco_landing_math
  PUBLIC
    Eigen3::Eigen
    OsqpEigen::OsqpEigen
)

add_executable(
  px4_aruco_landing_node
  src/px4_aruco_landing_node.cpp
)
target_compile_features(px4_aruco_landing_node PUBLIC cxx_std_17)
target_link_libraries(px4_aruco_landing_node aruco_landing_math)

add_executable(
  deck_motion_estimator_replay
  src/deck_motion_estimator_replay.cpp
)
target_compile_features(deck_motion_estimator_replay PUBLIC cxx_std_17)
target_link_libraries(deck_motion_estimator_replay aruco_landing_math)

add_executable(
  relative_mpc_reference_counterfactual
  src/relative_mpc_reference_counterfactual.cpp
)
target_compile_features(relative_mpc_reference_counterfactual PUBLIC cxx_std_17)
target_link_libraries(relative_mpc_reference_counterfactual aruco_landing_math)

add_executable(
  fixed_lag_innovation_mpc_same_input_isolation
  src/fixed_lag_innovation_mpc_same_input_isolation.cpp
)
target_compile_features(fixed_lag_innovation_mpc_same_input_isolation PUBLIC cxx_std_17)
target_link_libraries(fixed_lag_innovation_mpc_same_input_isolation aruco_landing_math)

add_executable(
  relative_mpc_capture_weight_counterfactual
  src/relative_mpc_capture_weight_counterfactual.cpp
)
target_compile_features(relative_mpc_capture_weight_counterfactual PUBLIC cxx_std_17)
target_link_libraries(relative_mpc_capture_weight_counterfactual aruco_landing_math)

add_executable(
  relative_mpc_capture_balance_counterfactual
  src/relative_mpc_capture_balance_counterfactual.cpp
)
target_compile_features(relative_mpc_capture_balance_counterfactual PUBLIC cxx_std_17)
target_link_libraries(relative_mpc_capture_balance_counterfactual aruco_landing_math)

add_executable(
  relative_mpc_speed_envelope_counterfactual
  src/relative_mpc_speed_envelope_counterfactual.cpp
)
target_compile_features(relative_mpc_speed_envelope_counterfactual PUBLIC cxx_std_17)
target_link_libraries(relative_mpc_speed_envelope_counterfactual aruco_landing_math)

add_executable(
  relative_mpc_trajectory_reference_counterfactual
  src/relative_mpc_trajectory_reference_counterfactual.cpp
)
target_compile_features(relative_mpc_trajectory_reference_counterfactual PUBLIC cxx_std_17)
target_link_libraries(relative_mpc_trajectory_reference_counterfactual aruco_landing_math)

add_executable(
  relative_velocity_mpc_counterfactual
  src/relative_velocity_mpc_counterfactual.cpp
)
target_compile_features(relative_velocity_mpc_counterfactual PUBLIC cxx_std_17)
target_link_libraries(relative_velocity_mpc_counterfactual aruco_landing_math)
target_include_directories(
  px4_aruco_landing_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(
  px4_aruco_landing_node
  rclcpp
  px4_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
)

install(
  TARGETS aruco_landing_math
  EXPORT export_aruco_landing_math
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS
    px4_aruco_landing_node
    deck_motion_estimator_replay
    relative_mpc_reference_counterfactual
    fixed_lag_innovation_mpc_same_input_isolation
    relative_mpc_capture_weight_counterfactual
    relative_mpc_capture_balance_counterfactual
    relative_mpc_speed_envelope_counterfactual
    relative_mpc_trajectory_reference_counterfactual
    relative_velocity_mpc_counterfactual
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  ament_add_gtest(
    coordinate_transform_test
    test/coordinate_transform_test.cpp
  )
  target_link_libraries(coordinate_transform_test aruco_landing_math)

  ament_add_gtest(
    geodetic_converter_test
    test/geodetic_converter_test.cpp
  )
  target_link_libraries(geodetic_converter_test aruco_landing_math)

  ament_add_gtest(
    gnss_rendezvous_guidance_test
    test/gnss_rendezvous_guidance_test.cpp
  )
  target_link_libraries(gnss_rendezvous_guidance_test aruco_landing_math)

  ament_add_gtest(
    visual_handover_guidance_test
    test/visual_handover_guidance_test.cpp
  )
  target_link_libraries(visual_handover_guidance_test aruco_landing_math)

  ament_add_gtest(
    target_state_estimator_test
    test/target_state_estimator_test.cpp
  )
  target_link_libraries(target_state_estimator_test aruco_landing_math)

  ament_add_gtest(
    fixed_lag_innovation_reconstruction_test
    test/test_fixed_lag_innovation_reconstruction.cpp
  )
  target_link_libraries(fixed_lag_innovation_reconstruction_test aruco_landing_math)

  ament_add_gtest(
    motion_predictor_test
    test/motion_predictor_test.cpp
  )
  target_link_libraries(motion_predictor_test aruco_landing_math)

  ament_add_gtest(
    moving_target_tracking_controller_test
    test/moving_target_tracking_controller_test.cpp
  )
  target_link_libraries(moving_target_tracking_controller_test aruco_landing_math)

  ament_add_gtest(
    vehicle_pose_history_test
    test/vehicle_pose_history_test.cpp
  )
  target_link_libraries(vehicle_pose_history_test aruco_landing_math)

  ament_add_gtest(
    px4_ros_time_mapper_test
    test/px4_ros_time_mapper_test.cpp
  )
  target_link_libraries(px4_ros_time_mapper_test aruco_landing_math)

  ament_add_gtest(
    adaptive_relative_velocity_gain_test
    test/adaptive_relative_velocity_gain_test.cpp
  )
  target_link_libraries(adaptive_relative_velocity_gain_test aruco_landing_math)

  ament_add_gtest(
    landing_window_test
    test/landing_window_test.cpp
  )
  target_link_libraries(landing_window_test aruco_landing_math)

  ament_add_gtest(
    predictive_landing_window_test
    test/predictive_landing_window_test.cpp
  )
  target_link_libraries(predictive_landing_window_test aruco_landing_math)

  ament_add_gtest(
    prediction_informed_reference_test
    test/prediction_informed_reference_test.cpp
  )
  target_link_libraries(prediction_informed_reference_test aruco_landing_math)

  ament_add_gtest(
    deck_attitude_estimator_test
    test/deck_attitude_estimator_test.cpp
  )
  target_link_libraries(deck_attitude_estimator_test aruco_landing_math)

  ament_add_gtest(
    deck_motion_estimator_test
    test/deck_motion_estimator_test.cpp
  )
  target_link_libraries(deck_motion_estimator_test aruco_landing_math)

  ament_add_gtest(
    deck_plane_geometry_test
    test/deck_plane_geometry_test.cpp
  )
  target_link_libraries(deck_plane_geometry_test aruco_landing_math)

  ament_add_gtest(
    contact_relative_state_test
    test/contact_relative_state_test.cpp
  )
  target_link_libraries(contact_relative_state_test aruco_landing_math)

  ament_add_gtest(
    terminal_nominal_model_test
    test/terminal_nominal_model_test.cpp
  )
  target_link_libraries(terminal_nominal_model_test aruco_landing_math)

  ament_add_gtest(
    contact_approach_coverage_test
    test/contact_approach_coverage_test.cpp
  )
  target_link_libraries(contact_approach_coverage_test aruco_landing_math)

  ament_add_gtest(
    contact_candidate_rollout_test
    test/contact_candidate_rollout_test.cpp
  )
  target_link_libraries(contact_candidate_rollout_test aruco_landing_math)

  ament_add_gtest(
    contact_prediction_guard_test
    test/contact_prediction_guard_test.cpp
  )
  target_link_libraries(contact_prediction_guard_test aruco_landing_math)

  ament_add_gtest(
    contact_uncertainty_tightening_test
    test/contact_uncertainty_tightening_test.cpp
  )
  target_link_libraries(contact_uncertainty_tightening_test aruco_landing_math)

  ament_add_gtest(
    relative_descent_controller_test
    test/relative_descent_controller_test.cpp
  )
  target_link_libraries(relative_descent_controller_test aruco_landing_math)

  ament_add_gtest(
    vertical_state_estimator_test
    test/vertical_state_estimator_test.cpp
  )
  target_link_libraries(vertical_state_estimator_test aruco_landing_math)

  ament_add_gtest(
    touchdown_detector_test
    test/touchdown_detector_test.cpp
  )
  target_link_libraries(touchdown_detector_test aruco_landing_math)

  ament_add_gtest(
    final_descent_controller_test
    test/final_descent_controller_test.cpp
  )
  target_link_libraries(final_descent_controller_test aruco_landing_math)

  ament_add_gtest(
    touchdown_hold_controller_test
    test/touchdown_hold_controller_test.cpp
  )
  target_link_libraries(touchdown_hold_controller_test aruco_landing_math)

  ament_add_gtest(
    relative_mpc_controller_test
    test/relative_mpc_controller_test.cpp
  )
  target_link_libraries(relative_mpc_controller_test aruco_landing_math)

  ament_add_gtest(
    runtime_control_ownership_state_machine_test
    test/runtime_control_ownership_state_machine_test.cpp
    test/runtime_control_ownership_regression_test.cpp
  )
  target_link_libraries(runtime_control_ownership_state_machine_test aruco_landing_math)

  ament_add_gtest(
    relative_velocity_mpc_controller_test
    test/relative_velocity_mpc_controller_test.cpp
  )
  target_link_libraries(relative_velocity_mpc_controller_test aruco_landing_math)

  ament_add_gtest(
    terminal_contact_stabilization_test
    test/terminal_contact_stabilization_test.cpp
  )
  target_link_libraries(terminal_contact_stabilization_test aruco_landing_math)

  ament_add_gtest(
    time_source_guard_test
    test/time_source_guard_test.cpp
  )
  target_link_libraries(time_source_guard_test aruco_landing_math)
  ament_target_dependencies(time_source_guard_test rclcpp)

  add_test(
    NAME experiment_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_experiments.py
  )
  set_tests_properties(
    experiment_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME heave_touchdown_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_heave_touchdown.py
  )
  set_tests_properties(
    heave_touchdown_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME tilted_deck_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_tilted_deck.py
  )
  set_tests_properties(
    tilted_deck_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_shadow_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_shadow.py
  )
  set_tests_properties(
    deck_motion_shadow_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME prediction_dataset_separation_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_prediction_dataset_separation.py
  )
  set_tests_properties(
    prediction_dataset_separation_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME prediction_uncertainty_calibration_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_prediction_uncertainty_calibration.py
  )
  set_tests_properties(
    prediction_uncertainty_calibration_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME predictive_landing_window_evaluator_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_predictive_landing_window_evaluator.py
  )
  set_tests_properties(
    predictive_landing_window_evaluator_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME predictive_window_guard_margin_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_predictive_window_guard_margin.py
  )
  set_tests_properties(
    predictive_window_guard_margin_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME prediction_informed_reference_evaluator_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_prediction_informed_reference_evaluator.py
  )
  set_tests_properties(
    prediction_informed_reference_evaluator_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_landing_window_truth_gate_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_landing_window_truth_gate.py
  )
  set_tests_properties(
    dynamic_landing_window_truth_gate_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME readiness_break_local_dynamics_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_readiness_break_local_dynamics.py
  )
  set_tests_properties(
    readiness_break_local_dynamics_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME readiness_acceleration_direction_governor_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_readiness_acceleration_direction_governor.py
  )
  set_tests_properties(
    readiness_acceleration_direction_governor_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME readiness_direction_constraint_feasibility_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_readiness_direction_constraint_feasibility.py
  )
  set_tests_properties(
    readiness_direction_constraint_feasibility_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME readiness_relative_mpc_oracle_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_readiness_relative_mpc_oracle_decomposition.py
  )
  set_tests_properties(
    readiness_relative_mpc_oracle_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME readiness_sequential_oracle_command_history_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_readiness_sequential_oracle_command_history.py
  )
  set_tests_properties(
    readiness_sequential_oracle_command_history_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_relative_velocity_innovation_lead_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_relative_velocity_innovation_lead.py
  )
  set_tests_properties(
    causal_relative_velocity_innovation_lead_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_relative_velocity_innovation_history_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_relative_velocity_innovation_history.py
  )
  set_tests_properties(
    causal_relative_velocity_innovation_history_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_fixed_lag_innovation_reconstruction_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_fixed_lag_innovation_reconstruction.py
  )
  set_tests_properties(
    causal_fixed_lag_innovation_reconstruction_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME fixed_lag_innovation_mpc_shadow_contract_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_lag_innovation_mpc_shadow_contract.py
  )
  set_tests_properties(
    fixed_lag_innovation_mpc_shadow_contract_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME fixed_lag_control_authority_residual_readiness_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_lag_control_authority_residual_readiness.py
  )
  set_tests_properties(
    fixed_lag_control_authority_residual_readiness_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME fixed_lag_control_authority_residual_speed_headroom_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_lag_control_authority_residual_speed_headroom.py
  )
  set_tests_properties(
    fixed_lag_control_authority_residual_speed_headroom_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_readiness_constrained_oracle_feasibility_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_readiness_constrained_oracle_feasibility.py
  )
  set_tests_properties(
    dynamic_readiness_constrained_oracle_feasibility_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_readiness_minimum_preview_horizon_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_readiness_minimum_preview_horizon.py
  )
  set_tests_properties(
    dynamic_readiness_minimum_preview_horizon_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_readiness_causal_zoh_shared_sequence_feasibility_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_readiness_causal_zoh_shared_sequence_feasibility.py
  )
  set_tests_properties(
    dynamic_readiness_causal_zoh_shared_sequence_feasibility_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_readiness_shared_sequence_preview_robustness_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_readiness_shared_sequence_preview_robustness.py
  )
  set_tests_properties(
    dynamic_readiness_shared_sequence_preview_robustness_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_readiness_online_predictor_0p20s_acceleration_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_readiness_online_predictor_0p20s_acceleration.py
  )
  set_tests_properties(
    dynamic_readiness_online_predictor_0p20s_acceleration_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME dynamic_readiness_causal_acceleration_evolution_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dynamic_readiness_causal_acceleration_evolution.py
  )
  set_tests_properties(
    dynamic_readiness_causal_acceleration_evolution_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_acceleration_source_architecture_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_acceleration_source_architecture.py
  )
  set_tests_properties(
    deck_motion_acceleration_source_architecture_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_kf_acceleration_causal_forecast_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_kf_acceleration_causal_forecast.py
  )
  set_tests_properties(
    deck_motion_kf_acceleration_causal_forecast_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_kf_acceleration_temporal_error_structure_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_kf_acceleration_temporal_error_structure.py
  )
  set_tests_properties(
    deck_motion_kf_acceleration_temporal_error_structure_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_velocity_assisted_acceleration_observer_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_velocity_assisted_acceleration_observer.py
  )
  set_tests_properties(
    deck_motion_velocity_assisted_acceleration_observer_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_fitted_velocity_measurement_semantics_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_fitted_velocity_measurement_semantics.py
  )
  set_tests_properties(
    deck_motion_fitted_velocity_measurement_semantics_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_velocity_source_architecture_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_velocity_source_architecture.py
  )
  set_tests_properties(
    deck_motion_velocity_source_architecture_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_position_innovation_acceleration_information_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_position_innovation_acceleration_information.py
  )
  set_tests_properties(
    deck_motion_position_innovation_acceleration_information_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_singer_acceleration_model_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_singer_acceleration_model.py
  )
  set_tests_properties(
    deck_motion_singer_acceleration_model_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_ideal_relative_position_information_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_ideal_relative_position_information.py
  )
  set_tests_properties(
    deck_motion_ideal_relative_position_information_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_uav_origin_input_consistency_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_uav_origin_input_consistency.py
  )
  set_tests_properties(
    deck_motion_uav_origin_input_consistency_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_ideal_deck_velocity_observation_information_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_ideal_deck_velocity_observation_information.py
  )
  set_tests_properties(
    deck_motion_ideal_deck_velocity_observation_information_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_raw_gnss_velocity_source_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_raw_gnss_velocity_source.py
  )
  set_tests_properties(
    deck_motion_raw_gnss_velocity_source_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_fixed_lag_oos_gnss_velocity_ca_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_fixed_lag_oos_gnss_velocity_ca.py
  )
  set_tests_properties(
    deck_motion_fixed_lag_oos_gnss_velocity_ca_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_motion_visual_first_derivative_ca_observation_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_motion_visual_first_derivative_ca_observation.py
  )
  set_tests_properties(
    deck_motion_visual_first_derivative_ca_observation_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME raw_visual_evidence_capture_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_raw_visual_evidence_capture.py
  )
  set_tests_properties(
    raw_visual_evidence_capture_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME raw_image_multiframe_planar_board_twist_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_raw_image_multiframe_planar_board_twist.py
  )
  set_tests_properties(
    raw_image_multiframe_planar_board_twist_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME joint_image_space_planar_board_pose_twist_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_joint_image_space_planar_board_pose_twist.py
  )
  set_tests_properties(
    joint_image_space_planar_board_pose_twist_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME joint_visual_twist_error_source_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_joint_visual_twist_error_source_oracle.py
  )
  set_tests_properties(
    joint_visual_twist_error_source_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME constant_twist_endpoint_time_semantics_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_constant_twist_endpoint_time_semantics.py
  )
  set_tests_properties(
    constant_twist_endpoint_time_semantics_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME constant_acceleration_joint_image_space_endpoint_velocity_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_constant_acceleration_joint_image_space_endpoint_velocity.py
  )
  set_tests_properties(
    constant_acceleration_joint_image_space_endpoint_velocity_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME runtime_camera_motion_compensation_consistency_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_runtime_camera_motion_compensation_consistency.py
  )
  set_tests_properties(
    runtime_camera_motion_compensation_consistency_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME vehicle_odometry_translational_motion_source_consistency_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vehicle_odometry_translational_motion_source_consistency.py
  )
  set_tests_properties(
    vehicle_odometry_translational_motion_source_consistency_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME vehicle_odometry_velocity_assisted_camera_motion_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vehicle_odometry_velocity_assisted_camera_motion.py
  )
  set_tests_properties(
    vehicle_odometry_velocity_assisted_camera_motion_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME velocity_assisted_ca_endpoint_residual_error_source_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_velocity_assisted_ca_endpoint_residual_error_source_oracle.py
  )
  set_tests_properties(
    velocity_assisted_ca_endpoint_residual_error_source_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME vehicle_odometry_angular_rate_assisted_camera_attitude_history_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py
  )
  set_tests_properties(
    vehicle_odometry_angular_rate_assisted_camera_attitude_history_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME velocity_assisted_ca_attitude_anchor_history_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_velocity_assisted_ca_attitude_anchor_history_oracle.py
  )
  set_tests_properties(
    velocity_assisted_ca_attitude_anchor_history_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME runtime_historical_relative_attitude_source_audit_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_runtime_historical_relative_attitude_source_audit.py
  )
  set_tests_properties(
    runtime_historical_relative_attitude_source_audit_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME runtime_attitude_source_recording_contract_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_runtime_attitude_source_recording_contract.py
  )
  set_tests_properties(
    runtime_attitude_source_recording_contract_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME vehicle_attitude_historical_relative_attitude_ca_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vehicle_attitude_historical_relative_attitude_ca.py
  )
  set_tests_properties(
    vehicle_attitude_historical_relative_attitude_ca_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME sensor_combined_gyro_historical_relative_attitude_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sensor_combined_gyro_historical_relative_attitude.py
  )
  set_tests_properties(
    sensor_combined_gyro_historical_relative_attitude_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME sensor_combined_gyro_image_time_consistency_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sensor_combined_gyro_image_time_consistency.py
  )
  set_tests_properties(
    sensor_combined_gyro_image_time_consistency_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME sensor_combined_native_time_gyro_relative_attitude_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sensor_combined_native_time_gyro_relative_attitude.py
  )
  set_tests_properties(
    sensor_combined_native_time_gyro_relative_attitude_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME vehicle_angular_velocity_upstream_provenance_audit_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vehicle_angular_velocity_upstream_provenance_audit.py
  )
  set_tests_properties(
    vehicle_angular_velocity_upstream_provenance_audit_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME vehicle_angular_velocity_historical_relative_attitude_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vehicle_angular_velocity_historical_relative_attitude.py
  )
  set_tests_properties(
    vehicle_angular_velocity_historical_relative_attitude_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME visual_inertial_historical_camera_relative_rotation_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_visual_inertial_historical_camera_relative_rotation.py
  )
  set_tests_properties(
    visual_inertial_historical_camera_relative_rotation_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME visual_inertial_relative_rotation_error_source_oracle_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_visual_inertial_relative_rotation_error_source_oracle_decomposition.py
  )
  set_tests_properties(
    visual_inertial_relative_rotation_error_source_oracle_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME raw_board_orientation_current_history_oracle_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_raw_board_orientation_current_history_oracle_decomposition.py
  )
  set_tests_properties(
    raw_board_orientation_current_history_oracle_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME historical_raw_board_orientation_temporal_structure_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_historical_raw_board_orientation_temporal_structure.py
  )
  set_tests_properties(
    historical_raw_board_orientation_temporal_structure_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME framewise_board_orientation_runtime_quality_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_framewise_board_orientation_runtime_quality.py
  )
  set_tests_properties(
    framewise_board_orientation_runtime_quality_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_multiframe_board_orientation_estimator_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_multiframe_board_orientation_estimator.py
  )
  set_tests_properties(
    causal_multiframe_board_orientation_estimator_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME tracked_board_optical_flow_deck_velocity_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_tracked_board_optical_flow_deck_velocity.py
  )
  set_tests_properties(
    tracked_board_optical_flow_deck_velocity_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME tracked_board_optical_flow_velocity_error_source_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_tracked_board_optical_flow_velocity_error_source_oracle.py
  )
  set_tests_properties(
    tracked_board_optical_flow_velocity_error_source_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME tracked_board_optical_flow_camera_motion_subchannel_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_tracked_board_optical_flow_camera_motion_subchannel_oracle.py
  )
  set_tests_properties(
    tracked_board_optical_flow_camera_motion_subchannel_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_camera_twist_visual_deck_velocity_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_camera_twist_visual_deck_velocity.py
  )
  set_tests_properties(
    instantaneous_camera_twist_visual_deck_velocity_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_camera_twist_visual_velocity_residual_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_camera_twist_visual_velocity_residual_oracle.py
  )
  set_tests_properties(
    instantaneous_camera_twist_visual_velocity_residual_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME frame_pair_interval_camera_twist_visual_deck_velocity_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_frame_pair_interval_camera_twist_visual_deck_velocity.py
  )
  set_tests_properties(
    frame_pair_interval_camera_twist_visual_deck_velocity_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME current_interval_camera_twist_subchannel_ablation_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_current_interval_camera_twist_subchannel_ablation.py
  )
  set_tests_properties(
    current_interval_camera_twist_subchannel_ablation_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_current_camera_linear_velocity_source_audit_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_current_camera_linear_velocity_source_audit.py
  )
  set_tests_properties(
    causal_current_camera_linear_velocity_source_audit_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle.py
  )
  set_tests_properties(
    instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_deck_velocity_sample_time_native_gt_linear_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_deck_velocity_sample_time_native_gt_linear_oracle.py
  )
  set_tests_properties(
    instantaneous_visual_deck_velocity_sample_time_native_gt_linear_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_native_gt_camera_twist_interaction_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_native_gt_camera_twist_interaction_decomposition.py
  )
  set_tests_properties(
    instantaneous_native_gt_camera_twist_interaction_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_physical_camera_visual_interaction_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_physical_camera_visual_interaction_decomposition.py
  )
  set_tests_properties(
    instantaneous_physical_camera_visual_interaction_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_flow_endpoint_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_flow_endpoint_decomposition.py
  )
  set_tests_properties(
    instantaneous_visual_flow_endpoint_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_flow_endpoint_semantics_differential_error_diagnosis_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_flow_endpoint_semantics_differential_error_diagnosis.py
  )
  set_tests_properties(
    instantaneous_visual_flow_endpoint_semantics_differential_error_diagnosis_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_flow_detector_vs_klt_differential_flow_diagnosis_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_flow_detector_vs_klt_differential_flow_diagnosis.py
  )
  set_tests_properties(
    instantaneous_visual_flow_detector_vs_klt_differential_flow_diagnosis_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_flow_current_anchor_relative_motion_reanchor_diagnosis_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_flow_current_anchor_relative_motion_reanchor_diagnosis.py
  )
  set_tests_properties(
    instantaneous_visual_flow_current_anchor_relative_motion_reanchor_diagnosis_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME absolute_projection_deck_camera_relative_pose_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_absolute_projection_deck_camera_relative_pose_decomposition.py
  )
  set_tests_properties(
    absolute_projection_deck_camera_relative_pose_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME deck_camera_relative_z_origin_contract_audit_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_deck_camera_relative_z_origin_contract_audit.py
  )
  set_tests_properties(
    deck_camera_relative_z_origin_contract_audit_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME offline_gt_pose_origin_alignment_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_offline_gt_pose_origin_alignment_oracle.py
  )
  set_tests_properties(
    offline_gt_pose_origin_alignment_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME corrected_pose_camera_twist_reference_point_consistency_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_corrected_pose_camera_twist_reference_point_consistency.py
  )
  set_tests_properties(
    corrected_pose_camera_twist_reference_point_consistency_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME corrected_physical_flow_measured_differential_rebaseline_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_corrected_physical_flow_measured_differential_rebaseline.py
  )
  set_tests_properties(
    corrected_physical_flow_measured_differential_rebaseline_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME corrected_oracle_runtime_camera_twist_decomposition_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_corrected_oracle_runtime_camera_twist_decomposition.py
  )
  set_tests_properties(
    corrected_oracle_runtime_camera_twist_decomposition_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME corrected_oracle_runtime_camera_linear_velocity_source_requalification_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_corrected_oracle_runtime_camera_linear_velocity_source_requalification.py
  )
  set_tests_properties(
    corrected_oracle_runtime_camera_linear_velocity_source_requalification_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME instantaneous_visual_relative_velocity_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_instantaneous_visual_relative_velocity.py
  )
  set_tests_properties(
    instantaneous_visual_relative_velocity_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_camera_linear_velocity_smoothing_fusion_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_camera_linear_velocity_smoothing_fusion.py
  )
  set_tests_properties(
    causal_camera_linear_velocity_smoothing_fusion_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME causal_vehicle_odometry_linear_velocity_extrapolator_qualification_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_causal_vehicle_odometry_linear_velocity_extrapolator_qualification.py
  )
  set_tests_properties(
    causal_vehicle_odometry_linear_velocity_extrapolator_qualification_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME pose_derived_physical_camera_linear_velocity_oracle_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pose_derived_physical_camera_linear_velocity_oracle.py
  )
  set_tests_properties(
    pose_derived_physical_camera_linear_velocity_oracle_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME simulator_gt_velocity_capture_contract_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_simulator_gt_velocity_capture_contract.py
  )
  set_tests_properties(
    simulator_gt_velocity_capture_contract_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME coherent_runtime_camera_relative_motion_source_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_coherent_runtime_camera_relative_motion_source.py
  )
  set_tests_properties(
    coherent_runtime_camera_relative_motion_source_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME raw_visual_sensor_input_contract_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_raw_visual_sensor_input_contract.py
  )
  set_tests_properties(
    raw_visual_sensor_input_contract_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME fixed_lag_innovation_mpc_same_input_isolation_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_lag_innovation_mpc_same_input_isolation.py
  )
  set_tests_properties(
    fixed_lag_innovation_mpc_same_input_isolation_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME landing_window_baseline_false_open_reproducibility_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_landing_window_baseline_false_open_reproducibility.py
  )
  set_tests_properties(
    landing_window_baseline_false_open_reproducibility_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME fixed_lag_landing_window_relative_speed_veto_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_lag_landing_window_relative_speed_veto.py
  )
  set_tests_properties(
    fixed_lag_landing_window_relative_speed_veto_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME landing_window_multi_channel_false_safe_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_landing_window_multi_channel_false_safe.py
  )
  set_tests_properties(
    landing_window_multi_channel_false_safe_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME landing_window_split_channel_causal_safety_guard_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_landing_window_split_channel_causal_safety_guard.py
  )
  set_tests_properties(
    landing_window_split_channel_causal_safety_guard_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME landing_window_marker_event_position_envelope_guard_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_landing_window_marker_event_position_envelope_guard.py
  )
  set_tests_properties(
    landing_window_marker_event_position_envelope_guard_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME landing_window_combined_residual_false_open_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_landing_window_combined_residual_false_open.py
  )
  set_tests_properties(
    landing_window_combined_residual_false_open_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME target_state_estimator_joint_fixed_lag_innovation_state_reconstruction_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py
  )
  set_tests_properties(
    target_state_estimator_joint_fixed_lag_innovation_state_reconstruction_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME fixed_lag_velocity_safety_confidence_discrimination_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_lag_velocity_safety_confidence_discrimination.py
  )
  set_tests_properties(
    fixed_lag_velocity_safety_confidence_discrimination_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )

  add_test(
    NAME paper_results_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_paper_results.py
  )
  set_tests_properties(
    paper_results_tests
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )
endif()

ament_export_dependencies(Eigen3 OsqpEigen osqp)
ament_export_targets(export_aruco_landing_math HAS_LIBRARY_TARGET)
ament_package()
