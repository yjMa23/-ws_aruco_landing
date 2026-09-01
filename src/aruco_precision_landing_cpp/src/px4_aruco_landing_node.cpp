// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/px4_aruco_landing_node.hpp"
#include "aruco_precision_landing_cpp/time_source_guard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace aruco_precision_landing_cpp
{

namespace
{

constexpr double kMinimumQuaternionNorm = 1.0e-6;
constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

bool is_positive_finite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

template<std::size_t Size>
std::array<double, Size> to_array(
  const std::vector<double> & values,
  const std::string & parameter_name)
{
  if (values.size() != Size) {
    throw std::invalid_argument(
            parameter_name + " must contain " + std::to_string(Size) + " values");
  }

  std::array<double, Size> result{};
  for (std::size_t index = 0; index < Size; ++index) {
    result[index] = values[index];
  }
  return result;
}

}  // namespace

Px4ArucoLandingNode::Px4ArucoLandingNode()
: Node("px4_aruco_landing_node")
{
  declare_and_load_parameters();
  validate_parameters();

  GnssRendezvousParameters gnss_parameters;
  gnss_parameters.fix_timeout_s = gnss_fix_timeout_s_;
  gnss_parameters.velocity_timeout_s = gnss_velocity_timeout_s_;
  gnss_parameters.stable_duration_s = gnss_stable_duration_s_;
  gnss_parameters.max_fix_jump_m = max_gnss_jump_m_;
  gnss_parameters.max_target_step_m = max_target_step_m_;
  gnss_parameters.max_target_speed_mps = max_rendezvous_speed_mps_;
  gnss_parameters.search_offset_m = search_offset_m_;
  gnss_parameters.search_point_hold_s = search_point_hold_s_;
  gnss_parameters.max_geodetic_range_m = gnss_max_geodetic_range_m_;
  gnss_guidance_ = std::make_unique<GnssRendezvousGuidance>(gnss_parameters);

  VisualHandoverParameters visual_parameters;
  visual_parameters.handover_duration_s = visual_handover_duration_s_;
  visual_parameters.max_gnss_visual_difference_m =
    handover_max_horizontal_difference_m_;
  visual_parameters.max_visual_measurement_jump_m = max_visual_measurement_jump_m_;
  visual_parameters.visual_loss_short_timeout_s = visual_loss_short_timeout_s_;
  visual_parameters.visual_loss_long_timeout_s = visual_loss_long_timeout_s_;
  visual_parameters.max_target_speed_mps = max_rendezvous_speed_mps_;
  visual_parameters.max_target_step_m = max_target_step_m_;
  visual_guidance_ = std::make_unique<VisualHandoverGuidance>(visual_parameters);

  TargetStateEstimatorParameters estimator_parameters;
  estimator_parameters.process_acceleration_std_mps2 =
    estimator_process_acceleration_std_mps2_;
  estimator_parameters.measurement_horizontal_std_m =
    estimator_measurement_horizontal_std_m_;
  estimator_parameters.measurement_vertical_std_m =
    estimator_measurement_vertical_std_m_;
  estimator_parameters.initial_position_std_m = estimator_initial_position_std_m_;
  estimator_parameters.initial_velocity_std_mps = estimator_initial_velocity_std_mps_;
  estimator_parameters.minimum_sample_dt_s = estimator_minimum_sample_dt_s_;
  estimator_parameters.maximum_sample_dt_s = estimator_maximum_sample_dt_s_;
  estimator_parameters.reinitialize_gap_s = estimator_reinitialize_gap_s_;
  estimator_parameters.innovation_gate_mahalanobis =
    estimator_innovation_gate_mahalanobis_;
  target_state_estimator_ =
    std::make_unique<TargetStateEstimator>(estimator_parameters);
  fixed_lag_innovation_reconstruction_ =
    std::make_unique<FixedLagInnovationReconstruction>();

  deck_motion_estimator_ =
    std::make_unique<DeckMotionEstimator>(deck_motion_shadow_parameters_);

  VerticalStateEstimatorParameters vertical_parameters;
  vertical_parameters.process_acceleration_std_mps2 =
    vertical_process_acceleration_std_mps2_;
  vertical_parameters.measurement_std_m = vertical_measurement_std_m_;
  vertical_parameters.measurement_bias_m = vertical_measurement_bias_m_;
  vertical_parameters.initial_position_std_m = vertical_initial_position_std_m_;
  vertical_parameters.initial_velocity_std_mps = vertical_initial_velocity_std_mps_;
  vertical_parameters.minimum_sample_dt_s = vertical_minimum_sample_dt_s_;
  vertical_parameters.maximum_sample_dt_s = vertical_maximum_sample_dt_s_;
  vertical_parameters.reinitialize_gap_s = vertical_reinitialize_gap_s_;
  vertical_parameters.innovation_gate_mahalanobis =
    vertical_innovation_gate_mahalanobis_;
  vertical_state_estimator_ =
    std::make_unique<VerticalStateEstimator>(vertical_parameters);

  MotionPredictorParameters predictor_parameters;
  predictor_parameters.additional_prediction_horizon_s =
    additional_prediction_horizon_s_;
  predictor_parameters.max_prediction_horizon_s = max_prediction_horizon_s_;
  motion_predictor_ = std::make_unique<MotionPredictor>(predictor_parameters);

  const auto tracking_mode = tracking_control_mode_from_string(tracking_mode_string_);
  if (!tracking_mode.has_value()) {
    throw std::invalid_argument("Unsupported tracking.mode: " + tracking_mode_string_);
  }
  MovingTargetTrackingParameters tracking_parameters;
  tracking_parameters.mode = *tracking_mode;
  tracking_parameters.max_position_target_speed_mps =
    tracking_max_position_target_speed_mps_;
  tracking_parameters.max_position_target_step_m =
    tracking_max_position_target_step_m_;
  tracking_parameters.velocity_feedforward_gain =
    tracking_velocity_feedforward_gain_;
  tracking_parameters.relative_velocity_gain = tracking_relative_velocity_gain_;
  tracking_parameters.gnss_visual_position_gain = tracking_gnss_visual_position_gain_;
  tracking_parameters.adaptive_relative_velocity_gain_enabled =
    tracking_adaptive_relative_velocity_gain_enabled_;
  tracking_parameters.adaptive_relative_velocity_gain_parameters.min_gain =
    tracking_adaptive_relative_velocity_gain_min_;
  tracking_parameters.adaptive_relative_velocity_gain_parameters.max_gain =
    tracking_adaptive_relative_velocity_gain_max_;
  tracking_parameters.adaptive_relative_velocity_gain_parameters.
  acceleration_low_threshold_mps2 =
    tracking_adaptive_acceleration_low_threshold_mps2_;
  tracking_parameters.adaptive_relative_velocity_gain_parameters.
  acceleration_high_threshold_mps2 =
    tracking_adaptive_acceleration_high_threshold_mps2_;
  tracking_parameters.adaptive_relative_velocity_gain_parameters.max_acceleration_mps2 =
    tracking_adaptive_max_acceleration_mps2_;
  tracking_parameters.adaptive_relative_velocity_gain_parameters.acceleration_filter_gain =
    tracking_adaptive_acceleration_filter_gain_;
  tracking_parameters.max_velocity_feedforward_mps =
    tracking_max_velocity_feedforward_mps_;
  tracking_parameters.max_velocity_feedforward_acceleration_mps2 =
    tracking_max_velocity_feedforward_acceleration_mps2_;
  tracking_parameters.max_prediction_age_s = tracking_max_prediction_age_s_;
  tracking_controller_ =
    std::make_unique<MovingTargetTrackingController>(tracking_parameters);

  const bool relative_mpc_tracking =
    *tracking_mode == TrackingControlMode::kRelativeMpc ||
    *tracking_mode == TrackingControlMode::kRelativeMpcAccelerationOnlyXy ||
    *tracking_mode == TrackingControlMode::kPredictionInformedReferenceMpc;
  if (relative_mpc_tracking) {
    auto rule_based_fallback_parameters = tracking_parameters;
    rule_based_fallback_parameters.mode =
      TrackingControlMode::kPredictedPositionVelocityFeedforward;
    rule_based_fallback_controller_ =
      std::make_unique<MovingTargetTrackingController>(rule_based_fallback_parameters);

    RelativeMpcParameters mpc_parameters;
    mpc_parameters.sample_period_s = relative_mpc_sample_period_s_;
    mpc_parameters.horizon_steps = relative_mpc_horizon_steps_;
    mpc_parameters.state_weights = Eigen::Map<const Eigen::Vector4d>(
      relative_mpc_state_weights_.data());
    mpc_parameters.terminal_state_weights = Eigen::Map<const Eigen::Vector4d>(
      relative_mpc_terminal_state_weights_.data());
    mpc_parameters.state_weights.head<2>() *= relative_mpc_position_state_weight_scale_;
    mpc_parameters.terminal_state_weights.head<2>() *=
      relative_mpc_position_state_weight_scale_;
    mpc_parameters.state_weights.tail<2>() *= relative_mpc_velocity_state_weight_scale_;
    mpc_parameters.terminal_state_weights.tail<2>() *=
      relative_mpc_velocity_state_weight_scale_;
    mpc_parameters.control_weights = Eigen::Map<const Eigen::Vector2d>(
      relative_mpc_control_weights_.data());
    mpc_parameters.control_increment_weights = Eigen::Map<const Eigen::Vector2d>(
      relative_mpc_control_increment_weights_.data());
    mpc_parameters.speed_slack_weight = relative_mpc_speed_slack_weight_;
    mpc_parameters.maximum_uav_speed_mps = relative_mpc_maximum_uav_speed_mps_;
    mpc_parameters.maximum_acceleration_mps2 =
      relative_mpc_maximum_acceleration_mps2_;
    mpc_parameters.maximum_acceleration_increment_mps2 =
      relative_mpc_maximum_acceleration_increment_mps2_;
    mpc_parameters.deck_acceleration_disturbance_scale =
      relative_mpc_deck_acceleration_disturbance_scale_;
    mpc_parameters.maximum_speed_slack_mps = relative_mpc_maximum_speed_slack_mps_;
    mpc_parameters.maximum_iterations = relative_mpc_maximum_iterations_;
    mpc_parameters.absolute_tolerance = relative_mpc_absolute_tolerance_;
    mpc_parameters.relative_tolerance = relative_mpc_relative_tolerance_;
    mpc_parameters.time_limit_s = relative_mpc_time_limit_s_;
    mpc_parameters.warm_start_enabled = relative_mpc_warm_start_enabled_;
    mpc_parameters.active_constraint_tolerance =
      relative_mpc_active_constraint_tolerance_;
    relative_mpc_controller_ = std::make_unique<RelativeMpcController>(mpc_parameters);
    if (!relative_mpc_controller_->initialize()) {
      RCLCPP_ERROR(
        get_logger(),
        "RELATIVE_MPC was explicitly selected but OSQP initialization failed; "
        "adaptive rule-based tracking fallback will remain active");
    }
    if (fixed_lag_innovation_mpc_shadow_enabled_ ||
      fixed_lag_innovation_mpc_control_authority_enabled_)
    {
      fixed_lag_innovation_shadow_mpc_controller_ =
        std::make_unique<RelativeMpcController>(mpc_parameters);
      if (!fixed_lag_innovation_shadow_mpc_controller_->initialize()) {
        RCLCPP_ERROR(
          get_logger(),
          "Fixed-lag innovation MPC shadow was enabled but its independent OSQP "
          "workspace failed to initialize; production control remains unchanged");
      }
    }
  }

  VehiclePoseHistoryParameters pose_history_parameters;
  pose_history_parameters.history_duration_s = vehicle_pose_history_duration_s_;
  pose_history_parameters.max_endpoint_hold_s =
    vehicle_pose_history_max_endpoint_hold_s_;
  vehicle_pose_history_ =
    std::make_unique<VehiclePoseHistory>(pose_history_parameters);
  px4_ros_time_mapper_ = std::make_unique<Px4RosTimeMapper>(
    Px4RosTimeMapperParameters{
      px4_clock_offset_filter_gain_, px4_clock_offset_max_jump_s_});

  DeckAttitudeEstimatorParameters attitude_parameters;
  attitude_parameters.filter_gain = deck_attitude_filter_gain_;
  attitude_parameters.minimum_upward_normal_component =
    deck_attitude_minimum_upward_normal_component_;
  deck_attitude_estimator_ =
    std::make_unique<DeckAttitudeEstimator>(attitude_parameters);

  DeckAttitudeEstimatorParameters shadow_attitude_parameters = attitude_parameters;
  shadow_attitude_parameters.filter_gain = deck_plane_geometry_normal_filter_gain_;
  deck_plane_shadow_attitude_estimator_ =
    std::make_unique<DeckAttitudeEstimator>(shadow_attitude_parameters);

  LandingWindowParameters landing_window_parameters;
  landing_window_parameters.enter_horizontal_error_m =
    landing_window_enter_horizontal_error_m_;
  landing_window_parameters.exit_horizontal_error_m =
    landing_window_exit_horizontal_error_m_;
  landing_window_parameters.enter_relative_speed_mps =
    landing_window_enter_relative_speed_mps_;
  landing_window_parameters.exit_relative_speed_mps =
    landing_window_exit_relative_speed_mps_;
  landing_window_parameters.enter_max_tilt_rad =
    landing_window_enter_max_tilt_deg_ * kDegreesToRadians;
  landing_window_parameters.exit_max_tilt_rad =
    landing_window_exit_max_tilt_deg_ * kDegreesToRadians;
  landing_window_parameters.max_visual_age_s = landing_window_max_visual_age_s_;
  landing_window_parameters.minimum_relative_height_m =
    landing_window_minimum_relative_height_m_;
  landing_window_parameters.maximum_relative_height_m =
    landing_window_maximum_relative_height_m_;
  landing_window_parameters.required_duration_s = landing_window_required_duration_s_;
  landing_window_ = std::make_unique<LandingWindow>(landing_window_parameters);

  PredictiveLandingWindowParameters predictive_window_parameters;
  predictive_window_parameters.max_prediction_age_s = landing_window_max_visual_age_s_;
  predictive_window_parameters.future_tilt_enabled = predictive_future_tilt_enabled_;
  predictive_window_parameters.future_tilt_trusted_horizon_s =
    predictive_future_tilt_trusted_horizon_s_;
  predictive_window_parameters.future_max_tilt_rad =
    landing_window_enter_max_tilt_deg_ * kDegreesToRadians;
  predictive_window_parameters.future_tilt_guard_margin_start_rad =
    predictive_future_tilt_guard_margin_start_deg_ * kDegreesToRadians;
  predictive_window_parameters.future_tilt_guard_margin_end_rad =
    predictive_future_tilt_guard_margin_end_deg_ * kDegreesToRadians;
  predictive_window_parameters.future_vertical_velocity_enabled =
    predictive_future_vertical_velocity_enabled_;
  predictive_window_parameters.future_vertical_velocity_trusted_horizon_s =
    predictive_future_vertical_velocity_trusted_horizon_s_;
  predictive_window_parameters.future_max_abs_vertical_velocity_mps =
    vertical_velocity_feedforward_max_mps_;
  predictive_window_parameters.future_angular_velocity_enabled =
    predictive_future_angular_velocity_enabled_;
  predictive_window_parameters.future_angular_velocity_trusted_horizon_s =
    predictive_future_angular_velocity_trusted_horizon_s_;
  predictive_window_parameters.future_max_angular_speed_radps =
    terminal_contact_angular_rate_trigger_degps_ * kDegreesToRadians;
  predictive_landing_window_ =
    std::make_unique<PredictiveLandingWindow>(predictive_window_parameters);

  PredictionInformedReferenceParameters prediction_reference_parameters;
  prediction_reference_parameters.lookahead_s =
    prediction_informed_reference_lookahead_s_;
  prediction_reference_parameters.horizontal_position_trusted_horizon_s =
    prediction_informed_reference_horizontal_trusted_horizon_s_;
  prediction_reference_parameters.max_prediction_age_s =
    prediction_informed_reference_max_prediction_age_s_;
  prediction_informed_reference_ =
    std::make_unique<PredictionInformedReference>(prediction_reference_parameters);

  RelativeDescentParameters descent_parameters;
  descent_parameters.minimum_test_height_m = descent_minimum_test_height_m_;
  descent_parameters.fast_height_threshold_m = descent_fast_height_threshold_m_;
  descent_parameters.slow_height_threshold_m = descent_slow_height_threshold_m_;
  descent_parameters.fast_rate_mps = descent_fast_rate_mps_;
  descent_parameters.medium_rate_mps = descent_medium_rate_mps_;
  descent_parameters.slow_rate_mps = descent_slow_rate_mps_;
  descent_parameters.recovery_height_m = descent_recovery_height_m_;
  descent_parameters.recovery_rate_mps = descent_recovery_rate_mps_;
  descent_parameters.max_reference_tracking_error_m =
    descent_max_reference_tracking_error_m_;
  relative_descent_controller_ =
    std::make_unique<RelativeDescentController>(descent_parameters);

  TouchdownDetectorParameters touchdown_parameters;
  touchdown_parameters.px4_status_timeout_s = touchdown_px4_status_timeout_s_;
  touchdown_parameters.visual_timeout_s = touchdown_visual_timeout_s_;
  touchdown_parameters.low_height_enter_m = touchdown_low_height_enter_m_;
  touchdown_parameters.low_height_exit_m = touchdown_low_height_exit_m_;
  touchdown_parameters.max_relative_vertical_speed_mps =
    touchdown_max_relative_vertical_speed_mps_;
  touchdown_parameters.max_uav_vertical_speed_mps =
    touchdown_max_uav_vertical_speed_mps_;
  touchdown_parameters.max_relative_horizontal_speed_mps =
    touchdown_max_relative_horizontal_speed_mps_;
  touchdown_parameters.terminal_contact_max_height_m =
    touchdown_terminal_contact_max_height_m_;
  touchdown_parameters.terminal_contact_min_reference_error_m =
    touchdown_terminal_contact_min_reference_error_m_;
  touchdown_parameters.terminal_contact_max_geometry_gap_m =
    touchdown_terminal_contact_max_geometry_gap_m_;
  touchdown_parameters.terminal_contact_max_vertical_speed_mps =
    touchdown_terminal_contact_max_vertical_speed_mps_;
  touchdown_parameters.terminal_contact_px4_status_timeout_s =
    touchdown_terminal_contact_px4_status_timeout_s_;
  touchdown_parameters.candidate_required_duration_s =
    touchdown_candidate_required_duration_s_;
  touchdown_detector_ = std::make_unique<TouchdownDetector>(touchdown_parameters);

  FinalDescentParameters final_descent_parameters;
  final_descent_parameters.entry_height_m = final_descent_entry_height_m_;
  final_descent_parameters.approach_rate_mps = final_descent_approach_rate_mps_;
  final_descent_parameters.contact_rate_mps = final_descent_contact_rate_mps_;
  final_descent_parameters.contact_slowdown_height_m =
    final_descent_contact_slowdown_height_m_;
  final_descent_parameters.terminal_descent_entry_height_m =
    final_descent_terminal_entry_height_m_;
  final_descent_parameters.minimum_command_height_m =
    final_descent_minimum_command_height_m_;
  final_descent_parameters.maximum_reference_tracking_error_m =
    final_descent_max_reference_tracking_error_m_;
  final_descent_controller_ =
    std::make_unique<FinalDescentController>(final_descent_parameters);

  TouchdownHoldParameters touchdown_hold_parameters;
  touchdown_hold_parameters.max_target_rate_mps = touchdown_hold_max_target_rate_mps_;
  touchdown_hold_parameters.max_reference_preload_rate_mps =
    touchdown_hold_max_reference_preload_rate_mps_;
  touchdown_hold_parameters.motion_enter_speed_mps =
    touchdown_hold_motion_enter_speed_mps_;
  touchdown_hold_parameters.motion_exit_speed_mps =
    touchdown_hold_motion_exit_speed_mps_;
  touchdown_hold_controller_ =
    std::make_unique<TouchdownHoldController>(touchdown_hold_parameters);

  TerminalDeckNormalParameters terminal_normal_parameters;
  terminal_normal_parameters.maximum_target_tilt_rad =
    terminal_contact_maximum_target_tilt_deg_ * kDegreesToRadians;
  terminal_normal_parameters.normal_freshness_timeout_s =
    terminal_contact_normal_freshness_timeout_s_;
  terminal_normal_parameters.short_loss_hold_s = terminal_contact_short_loss_hold_s_;
  terminal_normal_parameters.marker_switch_jump_gate_rad =
    terminal_contact_marker_switch_jump_gate_deg_ * kDegreesToRadians;
  terminal_normal_parameters.tilt_slew_rate_radps =
    terminal_contact_tilt_slew_rate_degps_ * kDegreesToRadians;
  terminal_normal_parameters.acceleration_bias_limit_mps2 =
    terminal_contact_acceleration_bias_limit_mps2_;
  terminal_normal_parameters.acceleration_bias_slew_rate_mps3 =
    terminal_contact_acceleration_bias_slew_rate_mps3_;
  terminal_normal_parameters.activation_duration_s =
    terminal_contact_activation_duration_s_;
  terminal_normal_parameters.deactivation_duration_s =
    terminal_contact_deactivation_duration_s_;
  terminal_normal_stabilizer_ =
    std::make_unique<TerminalDeckNormalStabilizer>(terminal_normal_parameters);

  TerminalContactComplianceParameters terminal_compliance_parameters;
  terminal_compliance_parameters.horizontal_deadband_m =
    terminal_contact_compliance_deadband_m_;
  terminal_compliance_parameters.maximum_allowance_m =
    terminal_contact_compliance_maximum_allowance_m_;
  terminal_compliance_parameters.maximum_target_rate_mps =
    terminal_contact_compliance_target_rate_mps_;
  terminal_compliance_parameters.maximum_anchor_correction_rate_mps =
    terminal_contact_compliance_anchor_correction_rate_mps_;
  terminal_compliance_parameters.deck_velocity_deadband_mps =
    terminal_contact_compliance_deck_velocity_deadband_mps_;
  terminal_compliance_parameters.relative_velocity_damping_s =
    terminal_contact_compliance_velocity_damping_s_;
  terminal_compliance_parameters.maximum_damping_offset_m =
    terminal_contact_compliance_maximum_damping_offset_m_;
  terminal_compliance_controller_ =
    std::make_unique<TerminalContactComplianceController>(terminal_compliance_parameters);

  TerminalAttitudeSafetyParameters terminal_safety_parameters;
  terminal_safety_parameters.attitude_trigger_rad =
    terminal_contact_attitude_trigger_deg_ * kDegreesToRadians;
  terminal_safety_parameters.attitude_clear_rad =
    terminal_contact_attitude_clear_deg_ * kDegreesToRadians;
  terminal_safety_parameters.angular_rate_trigger_radps =
    terminal_contact_angular_rate_trigger_degps_ * kDegreesToRadians;
  terminal_safety_parameters.required_duration_s =
    terminal_contact_safety_required_duration_s_;
  terminal_safety_parameters.clear_duration_s =
    terminal_contact_safety_clear_duration_s_;
  terminal_attitude_safety_monitor_ =
    std::make_unique<TerminalAttitudeSafetyMonitor>(terminal_safety_parameters);

  body_camera_pose_.translation = Eigen::Vector3d{
    camera_translation_frd_m_[0],
    camera_translation_frd_m_[1],
    camera_translation_frd_m_[2]};
  body_camera_pose_.rotation = Eigen::Quaterniond{
    camera_rotation_wxyz_[0],
    camera_rotation_wxyz_[1],
    camera_rotation_wxyz_[2],
    camera_rotation_wxyz_[3]};
  body_camera_pose_.rotation.normalize();

  create_ros_interfaces();

  last_control_time_ = get_clock()->now();
  const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / control_rate_hz_));
  control_timer_ = create_wall_timer(
    timer_period,
    std::bind(&Px4ArucoLandingNode::control_timer_callback, this));

  RCLCPP_INFO(
    get_logger(),
    "PX4 landing controller started at %.1f Hz; GNSS rendezvous altitude %.2f m, "
    "radius %.2f m; tracking mode %s",
    control_rate_hz_,
    rendezvous_altitude_m_,
    rendezvous_radius_m_,
    tracking_control_mode_name(tracking_controller_->mode()));
}

void Px4ArucoLandingNode::declare_and_load_parameters()
{
  control_rate_hz_ = declare_parameter<double>("control_rate_hz", 20.0);
  takeoff_alt_ = declare_parameter<double>("takeoff_alt", 3.0);
  search_x_ = declare_parameter<double>("search_x", 0.0);
  search_y_ = declare_parameter<double>("search_y", 0.0);
  search_alt_ = declare_parameter<double>("search_alt", 3.0);
  abort_hover_alt_ = declare_parameter<double>("abort_hover_alt", 3.0);
  rendezvous_altitude_m_ = declare_parameter<double>("rendezvous_altitude_m", 5.0);
  rendezvous_radius_m_ = declare_parameter<double>("rendezvous_radius_m", 2.0);
  gnss_fix_timeout_s_ = declare_parameter<double>("gnss_fix_timeout_s", 1.0);
  gnss_velocity_timeout_s_ = declare_parameter<double>("gnss_velocity_timeout_s", 1.0);
  gnss_stable_duration_s_ = declare_parameter<double>("gnss_stable_duration_s", 1.0);
  max_gnss_jump_m_ = declare_parameter<double>("max_gnss_jump_m", 5.0);
  max_rendezvous_speed_mps_ =
    declare_parameter<double>("max_rendezvous_speed_mps", 2.0);
  max_target_step_m_ = declare_parameter<double>("max_target_step_m", 0.20);
  search_offset_m_ = declare_parameter<double>("search_offset_m", 1.0);
  search_point_hold_s_ = declare_parameter<double>("search_point_hold_s", 1.0);
  aruco_acquire_duration_s_ =
    declare_parameter<double>("aruco_acquire_duration_s", 0.5);
  gnss_max_geodetic_range_m_ =
    declare_parameter<double>("gnss_max_geodetic_range_m", 10000.0);
  visual_handover_duration_s_ =
    declare_parameter<double>("visual_handover_duration_s", 0.5);
  handover_max_horizontal_difference_m_ = declare_parameter<double>(
    "handover_max_horizontal_difference_m", 3.0);
  max_visual_measurement_jump_m_ =
    declare_parameter<double>("max_visual_measurement_jump_m", 0.5);
  visual_loss_short_timeout_s_ =
    declare_parameter<double>("visual_loss_short_timeout_s", 0.5);
  visual_loss_long_timeout_s_ =
    declare_parameter<double>("visual_loss_long_timeout_s", 2.0);
  estimator_process_acceleration_std_mps2_ = declare_parameter<double>(
    "target_state_estimator.process_acceleration_std_mps2", 1.0);
  estimator_measurement_horizontal_std_m_ = declare_parameter<double>(
    "target_state_estimator.measurement_horizontal_std_m", 0.08);
  estimator_measurement_vertical_std_m_ = declare_parameter<double>(
    "target_state_estimator.measurement_vertical_std_m", 0.12);
  estimator_initial_position_std_m_ = declare_parameter<double>(
    "target_state_estimator.initial_position_std_m", 0.20);
  estimator_initial_velocity_std_mps_ = declare_parameter<double>(
    "target_state_estimator.initial_velocity_std_mps", 1.0);
  estimator_minimum_sample_dt_s_ = declare_parameter<double>(
    "target_state_estimator.minimum_sample_dt_s", 0.001);
  estimator_maximum_sample_dt_s_ = declare_parameter<double>(
    "target_state_estimator.maximum_sample_dt_s", 0.50);
  estimator_reinitialize_gap_s_ = declare_parameter<double>(
    "target_state_estimator.reinitialize_gap_s", 2.0);
  estimator_innovation_gate_mahalanobis_ = declare_parameter<double>(
    "target_state_estimator.innovation_gate_mahalanobis", 5.0);
  deck_motion_shadow_enabled_ = declare_parameter<bool>(
    "deck_motion_shadow.enabled", true);
  deck_motion_shadow_parameters_.linear_jerk_std_mps3 = declare_parameter<double>(
    "deck_motion_shadow.linear_jerk_std_mps3", 1.0);
  deck_motion_shadow_parameters_.angular_jerk_std_radps3 = declare_parameter<double>(
    "deck_motion_shadow.angular_jerk_std_radps3", 0.20);
  deck_motion_shadow_parameters_.measurement_horizontal_std_m = declare_parameter<double>(
    "deck_motion_shadow.measurement_horizontal_std_m", 0.08);
  deck_motion_shadow_parameters_.measurement_vertical_std_m = declare_parameter<double>(
    "deck_motion_shadow.measurement_vertical_std_m", 0.12);
  deck_motion_shadow_parameters_.measurement_orientation_std_rad = declare_parameter<double>(
    "deck_motion_shadow.measurement_orientation_std_rad", 0.02617993877991494);
  deck_motion_shadow_parameters_.initial_position_std_m = declare_parameter<double>(
    "deck_motion_shadow.initial_position_std_m", 0.20);
  deck_motion_shadow_parameters_.initial_velocity_std_mps = declare_parameter<double>(
    "deck_motion_shadow.initial_velocity_std_mps", 1.0);
  deck_motion_shadow_parameters_.initial_acceleration_std_mps2 = declare_parameter<double>(
    "deck_motion_shadow.initial_acceleration_std_mps2", 1.0);
  deck_motion_shadow_parameters_.initial_orientation_std_rad = declare_parameter<double>(
    "deck_motion_shadow.initial_orientation_std_rad", 0.05235987755982988);
  deck_motion_shadow_parameters_.initial_angular_velocity_std_radps =
    declare_parameter<double>(
    "deck_motion_shadow.initial_angular_velocity_std_radps", 0.17453292519943295);
  deck_motion_shadow_parameters_.initial_angular_acceleration_std_radps2 =
    declare_parameter<double>(
    "deck_motion_shadow.initial_angular_acceleration_std_radps2", 0.17453292519943295);
  deck_motion_shadow_parameters_.minimum_sample_dt_s = declare_parameter<double>(
    "deck_motion_shadow.minimum_sample_dt_s", 0.001);
  deck_motion_shadow_parameters_.maximum_sample_dt_s = declare_parameter<double>(
    "deck_motion_shadow.maximum_sample_dt_s", 0.25);
  deck_motion_shadow_parameters_.reinitialize_gap_s = declare_parameter<double>(
    "deck_motion_shadow.reinitialize_gap_s", 2.0);
  deck_motion_shadow_parameters_.position_innovation_gate_mahalanobis =
    declare_parameter<double>(
    "deck_motion_shadow.position_innovation_gate_mahalanobis", 5.0);
  deck_motion_shadow_parameters_.orientation_innovation_gate_mahalanobis =
    declare_parameter<double>(
    "deck_motion_shadow.orientation_innovation_gate_mahalanobis", 5.0);
  deck_motion_shadow_parameters_.minimum_upward_normal_component = declare_parameter<double>(
    "deck_motion_shadow.minimum_upward_normal_component", 0.50);
  deck_motion_shadow_parameters_.prediction_sample_period_s = declare_parameter<double>(
    "deck_motion_shadow.prediction_sample_period_s", 0.05);
  deck_motion_shadow_parameters_.trusted_prediction_horizon_s = declare_parameter<double>(
    "deck_motion_shadow.trusted_prediction_horizon_s", 0.50);
  deck_motion_shadow_parameters_.maximum_prediction_horizon_s = declare_parameter<double>(
    "deck_motion_shadow.maximum_prediction_horizon_s", 1.00);
  deck_motion_shadow_parameters_.kinematic_fit_window_s = declare_parameter<double>(
    "deck_motion_shadow.kinematic_fit_window_s", 0.30);
  vertical_state_estimator_enabled_ = declare_parameter<bool>(
    "vertical_state_estimator.enabled", true);
  vertical_process_acceleration_std_mps2_ = declare_parameter<double>(
    "vertical_state_estimator.process_acceleration_std_mps2", 0.40);
  vertical_measurement_std_m_ = declare_parameter<double>(
    "vertical_state_estimator.measurement_std_m", 0.05);
  vertical_measurement_bias_m_ = declare_parameter<double>(
    "vertical_state_estimator.measurement_bias_m", 0.0);
  vertical_initial_position_std_m_ = declare_parameter<double>(
    "vertical_state_estimator.initial_position_std_m", 0.10);
  vertical_initial_velocity_std_mps_ = declare_parameter<double>(
    "vertical_state_estimator.initial_velocity_std_mps", 0.50);
  vertical_minimum_sample_dt_s_ = declare_parameter<double>(
    "vertical_state_estimator.minimum_sample_dt_s", 0.001);
  vertical_maximum_sample_dt_s_ = declare_parameter<double>(
    "vertical_state_estimator.maximum_sample_dt_s", 0.25);
  vertical_reinitialize_gap_s_ = declare_parameter<double>(
    "vertical_state_estimator.reinitialize_gap_s", 2.0);
  vertical_innovation_gate_mahalanobis_ = declare_parameter<double>(
    "vertical_state_estimator.innovation_gate_mahalanobis", 5.0);
  vertical_prediction_horizon_s_ = declare_parameter<double>(
    "vertical_state_estimator.prediction_horizon_s", 0.10);
  vertical_velocity_feedforward_enabled_ = declare_parameter<bool>(
    "vertical_velocity_feedforward.enabled", true);
  vertical_velocity_feedforward_gain_ = declare_parameter<double>(
    "vertical_velocity_feedforward.deck_velocity_gain", 1.0);
  vertical_velocity_feedforward_max_mps_ = declare_parameter<double>(
    "vertical_velocity_feedforward.max_abs_mps", 0.60);
  touchdown_detector_enabled_ = declare_parameter<bool>(
    "touchdown_detector.enabled", true);
  touchdown_px4_status_timeout_s_ = declare_parameter<double>(
    "touchdown_detector.px4_status_timeout_s", 0.20);
  touchdown_visual_timeout_s_ = declare_parameter<double>(
    "touchdown_detector.visual_timeout_s", 0.20);
  touchdown_low_height_enter_m_ = declare_parameter<double>(
    "touchdown_detector.low_height_enter_m", 0.18);
  touchdown_low_height_exit_m_ = declare_parameter<double>(
    "touchdown_detector.low_height_exit_m", 0.28);
  touchdown_max_relative_vertical_speed_mps_ = declare_parameter<double>(
    "touchdown_detector.max_relative_vertical_speed_mps", 0.12);
  touchdown_max_uav_vertical_speed_mps_ = declare_parameter<double>(
    "touchdown_detector.max_uav_vertical_speed_mps", 0.15);
  touchdown_max_relative_horizontal_speed_mps_ = declare_parameter<double>(
    "touchdown_detector.max_relative_horizontal_speed_mps", 0.15);
  touchdown_terminal_contact_max_height_m_ = declare_parameter<double>(
    "touchdown_detector.terminal_contact_max_height_m", 0.24);
  touchdown_terminal_contact_min_reference_error_m_ = declare_parameter<double>(
    "touchdown_detector.terminal_contact_min_reference_error_m", 0.10);
  touchdown_terminal_contact_max_geometry_gap_m_ = declare_parameter<double>(
    "touchdown_detector.terminal_contact_max_geometry_gap_m", 0.03);
  touchdown_terminal_contact_max_vertical_speed_mps_ = declare_parameter<double>(
    "touchdown_detector.terminal_contact_max_vertical_speed_mps", 0.05);
  touchdown_terminal_contact_px4_status_timeout_s_ = declare_parameter<double>(
    "touchdown_detector.terminal_contact_px4_status_timeout_s", 2.0);
  touchdown_candidate_required_duration_s_ = declare_parameter<double>(
    "touchdown_detector.candidate_required_duration_s", 0.50);
  touchdown_hold_max_target_rate_mps_ = declare_parameter<double>(
    "touchdown_hold.max_target_rate_mps", 0.60);
  touchdown_hold_max_reference_preload_rate_mps_ = declare_parameter<double>(
    "touchdown_hold.max_reference_preload_rate_mps", 0.05);
  touchdown_hold_motion_enter_speed_mps_ = declare_parameter<double>(
    "touchdown_hold.motion_enter_speed_mps", 0.04);
  touchdown_hold_motion_exit_speed_mps_ = declare_parameter<double>(
    "touchdown_hold.motion_exit_speed_mps", 0.02);
  final_descent_enabled_ = declare_parameter<bool>(
    "final_descent.enabled", false);
  final_descent_entry_height_m_ = declare_parameter<double>(
    "final_descent.entry_height_m", 0.50);
  final_descent_approach_rate_mps_ = declare_parameter<double>(
    "final_descent.approach_rate_mps", 0.12);
  final_descent_contact_rate_mps_ = declare_parameter<double>(
    "final_descent.contact_rate_mps", 0.03);
  final_descent_contact_slowdown_height_m_ = declare_parameter<double>(
    "final_descent.contact_slowdown_height_m", 0.25);
  final_descent_terminal_entry_height_m_ = declare_parameter<double>(
    "final_descent.terminal_descent_entry_height_m", 0.20);
  final_descent_minimum_command_height_m_ = declare_parameter<double>(
    "final_descent.minimum_command_height_m", 0.05);
  final_descent_max_reference_tracking_error_m_ = declare_parameter<double>(
    "final_descent.max_reference_tracking_error_m", 0.20);
  additional_prediction_horizon_s_ = declare_parameter<double>(
    "motion_predictor.additional_prediction_horizon_s", 0.10);
  max_prediction_horizon_s_ = declare_parameter<double>(
    "motion_predictor.max_prediction_horizon_s", 0.50);
  estimator_output_timeout_s_ =
    declare_parameter<double>("estimator_output_timeout_s", 2.0);
  tracking_mode_string_ = declare_parameter<std::string>(
    "tracking.mode", "PREDICTED_POSITION_VELOCITY_FF");
  tracking_max_position_target_speed_mps_ = declare_parameter<double>(
    "tracking.max_position_target_speed_mps", 2.0);
  tracking_max_position_target_step_m_ = declare_parameter<double>(
    "tracking.max_position_target_step_m", 0.20);
  tracking_velocity_feedforward_gain_ = declare_parameter<double>(
    "tracking.velocity_feedforward_gain", 1.0);
  tracking_relative_velocity_gain_ = declare_parameter<double>(
    "tracking.relative_velocity_gain", 0.25);
  tracking_gnss_visual_position_gain_ = declare_parameter<double>(
    "tracking.gnss_visual_position_gain", 0.95);
  tracking_gnss_capture_damping_enabled_ = declare_parameter<bool>(
    "tracking.gnss_capture_damping.enabled", false);
  tracking_gnss_capture_damping_gain_ = declare_parameter<double>(
    "tracking.gnss_capture_damping.gain", 0.25);
  tracking_gnss_capture_max_relative_speed_mps_ = declare_parameter<double>(
    "tracking.gnss_capture_damping.max_relative_speed_mps", 0.20);
  tracking_gnss_capture_max_extra_velocity_mps_ = declare_parameter<double>(
    "tracking.gnss_capture_damping.max_extra_velocity_mps", 0.05);
  tracking_adaptive_relative_velocity_gain_enabled_ = declare_parameter<bool>(
    "tracking.adaptive_relative_velocity_gain.enabled", true);
  tracking_adaptive_relative_velocity_gain_min_ = declare_parameter<double>(
    "tracking.adaptive_relative_velocity_gain.min_gain", 0.25);
  tracking_adaptive_relative_velocity_gain_max_ = declare_parameter<double>(
    "tracking.adaptive_relative_velocity_gain.max_gain", 1.2);
  tracking_adaptive_acceleration_low_threshold_mps2_ = declare_parameter<double>(
    "tracking.adaptive_relative_velocity_gain.acceleration_low_threshold_mps2", 0.05);
  tracking_adaptive_acceleration_high_threshold_mps2_ = declare_parameter<double>(
    "tracking.adaptive_relative_velocity_gain.acceleration_high_threshold_mps2", 0.35);
  tracking_adaptive_max_acceleration_mps2_ = declare_parameter<double>(
    "tracking.adaptive_relative_velocity_gain.max_acceleration_mps2", 1.50);
  tracking_adaptive_acceleration_filter_gain_ = declare_parameter<double>(
    "tracking.adaptive_relative_velocity_gain.acceleration_filter_gain", 0.20);
  tracking_max_velocity_feedforward_mps_ = declare_parameter<double>(
    "tracking.max_velocity_feedforward_mps", 1.5);
  tracking_max_velocity_feedforward_acceleration_mps2_ = declare_parameter<double>(
    "tracking.max_velocity_feedforward_acceleration_mps2", 1.0);
  tracking_max_prediction_age_s_ = declare_parameter<double>(
    "tracking.max_prediction_age_s", 0.75);
  relative_mpc_sample_period_s_ = declare_parameter<double>(
    "relative_mpc.sample_period_s", 0.05);
  relative_mpc_horizon_steps_ = declare_parameter<int>(
    "relative_mpc.horizon_steps", 20);
  relative_mpc_state_weights_ = to_array<4>(
    declare_parameter<std::vector<double>>(
      "relative_mpc.state_weights", {8.0, 8.0, 2.0, 2.0}),
    "relative_mpc.state_weights");
  relative_mpc_terminal_state_weights_ = to_array<4>(
    declare_parameter<std::vector<double>>(
      "relative_mpc.terminal_state_weights", {16.0, 16.0, 4.0, 4.0}),
    "relative_mpc.terminal_state_weights");
  relative_mpc_position_state_weight_scale_ = declare_parameter<double>(
    "relative_mpc.position_state_weight_scale", 1.0);
  relative_mpc_velocity_state_weight_scale_ = declare_parameter<double>(
    "relative_mpc.velocity_state_weight_scale", 1.0);
  relative_mpc_control_weights_ = to_array<2>(
    declare_parameter<std::vector<double>>(
      "relative_mpc.control_weights", {0.20, 0.20}),
    "relative_mpc.control_weights");
  relative_mpc_control_increment_weights_ = to_array<2>(
    declare_parameter<std::vector<double>>(
      "relative_mpc.control_increment_weights", {1.0, 1.0}),
    "relative_mpc.control_increment_weights");
  relative_mpc_speed_slack_weight_ = declare_parameter<double>(
    "relative_mpc.speed_slack_weight", 1000.0);
  relative_mpc_maximum_uav_speed_mps_ = declare_parameter<double>(
    "relative_mpc.maximum_uav_speed_mps", 2.0);
  relative_mpc_maximum_acceleration_mps2_ = declare_parameter<double>(
    "relative_mpc.maximum_acceleration_mps2", 1.5);
  relative_mpc_maximum_acceleration_increment_mps2_ = declare_parameter<double>(
    "relative_mpc.maximum_acceleration_increment_mps2", 0.25);
  relative_mpc_acceleration_feedforward_scale_ = declare_parameter<double>(
    "relative_mpc.acceleration_feedforward_scale", 1.0);
  relative_mpc_deck_acceleration_disturbance_scale_ = declare_parameter<double>(
    "relative_mpc.deck_acceleration_disturbance_scale", 1.0);
  relative_mpc_use_deck_acceleration_disturbance_ = declare_parameter<bool>(
    "relative_mpc.use_deck_acceleration_disturbance", true);
  relative_mpc_maximum_speed_slack_mps_ = declare_parameter<double>(
    "relative_mpc.maximum_speed_slack_mps", 2.0);
  relative_mpc_maximum_iterations_ = declare_parameter<int>(
    "relative_mpc.maximum_iterations", 1000);
  relative_mpc_absolute_tolerance_ = declare_parameter<double>(
    "relative_mpc.absolute_tolerance", 1.0e-4);
  relative_mpc_relative_tolerance_ = declare_parameter<double>(
    "relative_mpc.relative_tolerance", 1.0e-4);
  relative_mpc_time_limit_s_ = declare_parameter<double>(
    "relative_mpc.time_limit_s", 0.02);
  relative_mpc_warm_start_enabled_ = declare_parameter<bool>(
    "relative_mpc.warm_start_enabled", true);
  relative_mpc_active_constraint_tolerance_ = declare_parameter<double>(
    "relative_mpc.active_constraint_tolerance", 1.0e-3);
  fixed_lag_innovation_mpc_shadow_enabled_ = declare_parameter<bool>(
    "fixed_lag_innovation_mpc_shadow.enabled", false);
  fixed_lag_innovation_mpc_control_authority_enabled_ = declare_parameter<bool>(
    "fixed_lag_innovation_mpc_control_authority.enabled", false);
  deck_attitude_filter_gain_ = declare_parameter<double>(
    "deck_attitude.filter_gain", 0.20);
  deck_attitude_minimum_upward_normal_component_ = declare_parameter<double>(
    "deck_attitude.minimum_upward_normal_component", 0.50);
  deck_plane_geometry_enabled_ = declare_parameter<bool>(
    "deck_plane_geometry.enabled", true);
  deck_plane_geometry_normal_filter_gain_ = declare_parameter<double>(
    "deck_plane_geometry.normal_filter_gain", 0.08);
  deck_plane_geometry_shadow_only_ = declare_parameter<bool>(
    "deck_plane_geometry.shadow_only", true);
  deck_plane_geometry_minimum_normal_norm_ = declare_parameter<double>(
    "deck_plane_geometry.minimum_normal_norm", 1.0e-6);
  deck_plane_geometry_minimum_upward_component_ = declare_parameter<double>(
    "deck_plane_geometry.minimum_upward_component", 0.50);
  deck_plane_geometry_apply_marker_plane_offset_ = declare_parameter<bool>(
    "deck_plane_geometry.apply_marker_plane_offset", true);
  deck_plane_geometry_contact_points_body_frd_m_ = to_array<12>(
    declare_parameter<std::vector<double>>(
      "deck_plane_geometry.contact_points_body_frd_m",
      {-0.125, -0.132, 0.227,
        0.125, -0.132, 0.227,
       -0.125,  0.132, 0.227,
        0.125,  0.132, 0.227}),
    "deck_plane_geometry.contact_points_body_frd_m");
  deck_plane_geometry_marker_plane_offsets_m_ = to_array<4>(
    declare_parameter<std::vector<double>>(
      "deck_plane_geometry.marker_plane_offsets_m", {0.001, 0.002, 0.003, 0.004}),
    "deck_plane_geometry.marker_plane_offsets_m");
  terminal_contact_stabilization_enabled_ = declare_parameter<bool>(
    "terminal_contact_stabilization.enabled", false);
  terminal_contact_stabilization_shadow_only_ = declare_parameter<bool>(
    "terminal_contact_stabilization.shadow_only", true);
  terminal_contact_stabilization_rehearsal_enabled_ = declare_parameter<bool>(
    "terminal_contact_stabilization.rehearsal_enabled", false);
  terminal_contact_stabilization_scenario_ = declare_parameter<std::string>(
    "terminal_contact_stabilization.scenario", "none");
  terminal_contact_maximum_target_tilt_deg_ = declare_parameter<double>(
    "terminal_contact_stabilization.maximum_target_tilt_deg", 2.5);
  terminal_contact_normal_freshness_timeout_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.normal_freshness_timeout_s", 0.20);
  terminal_contact_short_loss_hold_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.short_loss_hold_s", 0.10);
  terminal_contact_marker_switch_jump_gate_deg_ = declare_parameter<double>(
    "terminal_contact_stabilization.marker_switch_jump_gate_deg", 1.0);
  terminal_contact_tilt_slew_rate_degps_ = declare_parameter<double>(
    "terminal_contact_stabilization.tilt_slew_rate_degps", 4.0);
  terminal_contact_acceleration_bias_limit_mps2_ = declare_parameter<double>(
    "terminal_contact_stabilization.acceleration_bias_limit_mps2", 0.45);
  terminal_contact_acceleration_bias_slew_rate_mps3_ = declare_parameter<double>(
    "terminal_contact_stabilization.acceleration_bias_slew_rate_mps3", 0.80);
  terminal_contact_activation_duration_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.activation_duration_s", 0.50);
  terminal_contact_deactivation_duration_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.deactivation_duration_s", 0.30);
  terminal_contact_total_acceleration_limit_mps2_ = declare_parameter<double>(
    "terminal_contact_stabilization.total_acceleration_limit_mps2", 1.50);
  terminal_contact_rehearsal_max_duration_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.rehearsal_max_duration_s", 1.0);
  terminal_contact_preload_relative_height_m_ = declare_parameter<double>(
    "terminal_contact_stabilization.preload_relative_height_m", 0.20);
  terminal_contact_preload_acceleration_mps2_ = declare_parameter<double>(
    "terminal_contact_stabilization.preload_acceleration_mps2", 1.0);
  terminal_contact_preload_acceleration_slew_mps3_ = declare_parameter<double>(
    "terminal_contact_stabilization.preload_acceleration_slew_mps3", 1.0);
  terminal_contact_compliance_enabled_ = declare_parameter<bool>(
    "terminal_contact_stabilization.compliance.enabled", true);
  terminal_contact_compliance_deadband_m_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.horizontal_deadband_m", 0.015);
  terminal_contact_compliance_maximum_allowance_m_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.maximum_allowance_m", 0.040);
  terminal_contact_compliance_target_rate_mps_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.maximum_target_rate_mps", 0.10);
  terminal_contact_compliance_anchor_correction_rate_mps_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.maximum_anchor_correction_rate_mps", 0.05);
  terminal_contact_compliance_deck_velocity_deadband_mps_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.deck_velocity_deadband_mps", 0.035);
  terminal_contact_compliance_velocity_damping_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.relative_velocity_damping_s", 0.12);
  terminal_contact_compliance_maximum_damping_offset_m_ = declare_parameter<double>(
    "terminal_contact_stabilization.compliance.maximum_damping_offset_m", 0.020);
  terminal_contact_attitude_safety_enabled_ = declare_parameter<bool>(
    "terminal_contact_stabilization.attitude_safety.enabled", true);
  terminal_contact_attitude_trigger_deg_ = declare_parameter<double>(
    "terminal_contact_stabilization.attitude_safety.trigger_deg", 6.0);
  terminal_contact_attitude_clear_deg_ = declare_parameter<double>(
    "terminal_contact_stabilization.attitude_safety.clear_deg", 4.0);
  terminal_contact_angular_rate_trigger_degps_ = declare_parameter<double>(
    "terminal_contact_stabilization.attitude_safety.angular_rate_trigger_degps", 45.0);
  terminal_contact_safety_required_duration_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.attitude_safety.required_duration_s", 0.20);
  terminal_contact_safety_clear_duration_s_ = declare_parameter<double>(
    "terminal_contact_stabilization.attitude_safety.clear_duration_s", 0.30);
  landing_window_enter_horizontal_error_m_ = declare_parameter<double>(
    "landing_window.enter_horizontal_error_m", 0.15);
  landing_window_exit_horizontal_error_m_ = declare_parameter<double>(
    "landing_window.exit_horizontal_error_m", 0.25);
  landing_window_enter_relative_speed_mps_ = declare_parameter<double>(
    "landing_window.enter_relative_speed_mps", 0.15);
  landing_window_exit_relative_speed_mps_ = declare_parameter<double>(
    "landing_window.exit_relative_speed_mps", 0.25);
  landing_window_enter_max_tilt_deg_ = declare_parameter<double>(
    "landing_window.enter_max_tilt_deg", 5.0);
  landing_window_exit_max_tilt_deg_ = declare_parameter<double>(
    "landing_window.exit_max_tilt_deg", 8.0);
  landing_window_max_visual_age_s_ = declare_parameter<double>(
    "landing_window.max_visual_age_s", 0.20);
  landing_window_minimum_relative_height_m_ = declare_parameter<double>(
    "landing_window.minimum_relative_height_m", 0.08);
  landing_window_maximum_relative_height_m_ = declare_parameter<double>(
    "landing_window.maximum_relative_height_m", 6.00);
  landing_window_required_duration_s_ = declare_parameter<double>(
    "landing_window.required_duration_s", 1.00);
  predictive_landing_window_shadow_only_ = declare_parameter<bool>(
    "predictive_landing_window.shadow_only", true);
  predictive_future_tilt_enabled_ = declare_parameter<bool>(
    "predictive_landing_window.future_tilt.enabled", false);
  predictive_future_tilt_trusted_horizon_s_ = declare_parameter<double>(
    "predictive_landing_window.future_tilt.trusted_horizon_s", 0.70);
  predictive_future_tilt_guard_margin_start_deg_ = declare_parameter<double>(
    "predictive_landing_window.future_tilt.guard_margin_start_deg", 0.50);
  predictive_future_tilt_guard_margin_end_deg_ = declare_parameter<double>(
    "predictive_landing_window.future_tilt.guard_margin_end_deg", 2.00);
  predictive_future_vertical_velocity_enabled_ = declare_parameter<bool>(
    "predictive_landing_window.future_vertical_velocity.enabled", false);
  predictive_future_vertical_velocity_trusted_horizon_s_ = declare_parameter<double>(
    "predictive_landing_window.future_vertical_velocity.trusted_horizon_s", 0.25);
  predictive_future_angular_velocity_enabled_ = declare_parameter<bool>(
    "predictive_landing_window.future_angular_velocity.enabled", false);
  predictive_future_angular_velocity_trusted_horizon_s_ = declare_parameter<double>(
    "predictive_landing_window.future_angular_velocity.trusted_horizon_s", 0.20);
  prediction_informed_reference_shadow_only_ = declare_parameter<bool>(
    "prediction_informed_reference.shadow_only", true);
  prediction_informed_reference_lookahead_s_ = declare_parameter<double>(
    "prediction_informed_reference.lookahead_s", 0.45);
  prediction_informed_reference_horizontal_trusted_horizon_s_ = declare_parameter<double>(
    "prediction_informed_reference.horizontal_position_trusted_horizon_s", 0.55);
  prediction_informed_reference_max_prediction_age_s_ = declare_parameter<double>(
    "prediction_informed_reference.max_prediction_age_s", 0.20);
  relative_descent_enabled_ = declare_parameter<bool>("descent.enabled", false);
  descent_minimum_test_height_m_ = declare_parameter<double>(
    "descent.minimum_test_height_m", 0.50);
  descent_fast_height_threshold_m_ = declare_parameter<double>(
    "descent.fast_height_threshold_m", 2.00);
  descent_slow_height_threshold_m_ = declare_parameter<double>(
    "descent.slow_height_threshold_m", 0.80);
  descent_fast_rate_mps_ = declare_parameter<double>("descent.fast_rate_mps", 0.50);
  descent_medium_rate_mps_ = declare_parameter<double>("descent.medium_rate_mps", 0.30);
  descent_slow_rate_mps_ = declare_parameter<double>("descent.slow_rate_mps", 0.12);
  descent_recovery_height_m_ = declare_parameter<double>(
    "descent.recovery_height_m", 2.00);
  descent_recovery_rate_mps_ = declare_parameter<double>(
    "descent.recovery_rate_mps", 0.30);
  descent_max_reference_tracking_error_m_ = declare_parameter<double>(
    "descent.max_reference_tracking_error_m", 0.50);
  vehicle_pose_history_duration_s_ = declare_parameter<double>(
    "vehicle_pose_history.history_duration_s", 2.0);
  vehicle_pose_history_max_endpoint_hold_s_ = declare_parameter<double>(
    "vehicle_pose_history.max_endpoint_hold_s", 0.03);
  px4_clock_offset_filter_gain_ = declare_parameter<double>(
    "vehicle_pose_history.clock_offset_filter_gain", 0.05);
  px4_clock_offset_max_jump_s_ = declare_parameter<double>(
    "vehicle_pose_history.max_clock_offset_jump_s", 0.10);
  offboard_prestream_count_ = declare_parameter<int>("offboard_prestream_count", 20);
  stable_detect_count_ = declare_parameter<int>("stable_detect_count", 10);
  camera_x_to_body_y_sign_ =
    declare_parameter<double>("camera_x_to_body_y_sign", 1.0);
  camera_y_to_body_x_sign_ =
    declare_parameter<double>("camera_y_to_body_x_sign", -1.0);
  max_xy_step_ = declare_parameter<double>("max_xy_step", 0.20);
  center_xy_threshold_ = declare_parameter<double>("center_xy_threshold", 0.15);
  max_descent_rate_ = declare_parameter<double>("max_descent_rate", 0.20);
  final_alt_ = declare_parameter<double>("final_alt", 0.30);
  marker_lost_timeout_ = declare_parameter<double>("marker_lost_timeout", 1.0);
  aruco_pose_timeout_ = declare_parameter<double>("aruco_pose_timeout", 0.5);
  takeoff_z_threshold_ = declare_parameter<double>("takeoff_z_threshold", 0.20);
  search_xy_threshold_ = declare_parameter<double>("search_xy_threshold", 0.25);
  search_z_threshold_ = declare_parameter<double>("search_z_threshold", 0.20);
  command_retry_interval_ = declare_parameter<double>("command_retry_interval", 1.0);
  enable_auto_land_ = declare_parameter<bool>("enable_auto_land", false);
  target_pose_frame_id_ =
    declare_parameter<std::string>("target_pose_frame_id", "local_ned");
  deck_gnss_velocity_frame_id_ =
    declare_parameter<std::string>("deck_gnss_velocity_frame_id", "world_enu");
  expected_aruco_pose_frame_id_ =
    declare_parameter<std::string>("expected_aruco_pose_frame_id", "camera_link");
  estimated_deck_child_frame_id_ = declare_parameter<std::string>(
    "estimated_deck_child_frame_id", "estimated_deck");
  camera_translation_frd_m_ = to_array<3>(
    declare_parameter<std::vector<double>>(
      "camera_extrinsic.translation_frd_m", {0.0, 0.0, 0.14}),
    "camera_extrinsic.translation_frd_m");
  camera_rotation_wxyz_ = to_array<4>(
    declare_parameter<std::vector<double>>(
      "camera_extrinsic.rotation_wxyz", {0.70710678, 0.0, 0.0, 0.70710678}),
    "camera_extrinsic.rotation_wxyz");
}

void Px4ArucoLandingNode::validate_parameters() const
{
  const auto require_positive = [this](const char * name, double value) {
      if (!is_positive_finite(value)) {
        throw std::invalid_argument(
                std::string("Parameter '") + name + "' must be finite and positive");
      }
    };

  require_positive("control_rate_hz", control_rate_hz_);
  require_positive("takeoff_alt", takeoff_alt_);
  require_positive("search_alt", search_alt_);
  require_positive("abort_hover_alt", abort_hover_alt_);
  require_positive("rendezvous_altitude_m", rendezvous_altitude_m_);
  require_positive("rendezvous_radius_m", rendezvous_radius_m_);
  require_positive("gnss_fix_timeout_s", gnss_fix_timeout_s_);
  require_positive("gnss_velocity_timeout_s", gnss_velocity_timeout_s_);
  require_positive("max_gnss_jump_m", max_gnss_jump_m_);
  require_positive("max_rendezvous_speed_mps", max_rendezvous_speed_mps_);
  require_positive("max_target_step_m", max_target_step_m_);
  require_positive("search_point_hold_s", search_point_hold_s_);
  require_positive("gnss_max_geodetic_range_m", gnss_max_geodetic_range_m_);
  require_positive("visual_handover_duration_s", visual_handover_duration_s_);
  require_positive(
    "handover_max_horizontal_difference_m", handover_max_horizontal_difference_m_);
  require_positive("max_visual_measurement_jump_m", max_visual_measurement_jump_m_);
  require_positive("visual_loss_short_timeout_s", visual_loss_short_timeout_s_);
  require_positive("visual_loss_long_timeout_s", visual_loss_long_timeout_s_);
  require_positive(
    "target_state_estimator.process_acceleration_std_mps2",
    estimator_process_acceleration_std_mps2_);
  require_positive(
    "target_state_estimator.measurement_horizontal_std_m",
    estimator_measurement_horizontal_std_m_);
  require_positive(
    "target_state_estimator.measurement_vertical_std_m",
    estimator_measurement_vertical_std_m_);
  require_positive(
    "target_state_estimator.initial_position_std_m",
    estimator_initial_position_std_m_);
  require_positive(
    "target_state_estimator.initial_velocity_std_mps",
    estimator_initial_velocity_std_mps_);
  require_positive(
    "target_state_estimator.minimum_sample_dt_s",
    estimator_minimum_sample_dt_s_);
  require_positive(
    "target_state_estimator.maximum_sample_dt_s",
    estimator_maximum_sample_dt_s_);
  require_positive(
    "target_state_estimator.reinitialize_gap_s",
    estimator_reinitialize_gap_s_);
  require_positive(
    "target_state_estimator.innovation_gate_mahalanobis",
    estimator_innovation_gate_mahalanobis_);
  (void)DeckMotionEstimator{deck_motion_shadow_parameters_};
  require_positive(
    "vertical_state_estimator.process_acceleration_std_mps2",
    vertical_process_acceleration_std_mps2_);
  require_positive(
    "vertical_state_estimator.measurement_std_m", vertical_measurement_std_m_);
  require_positive(
    "vertical_state_estimator.initial_position_std_m",
    vertical_initial_position_std_m_);
  require_positive(
    "vertical_state_estimator.initial_velocity_std_mps",
    vertical_initial_velocity_std_mps_);
  require_positive(
    "vertical_state_estimator.minimum_sample_dt_s",
    vertical_minimum_sample_dt_s_);
  require_positive(
    "vertical_state_estimator.maximum_sample_dt_s",
    vertical_maximum_sample_dt_s_);
  require_positive(
    "vertical_state_estimator.reinitialize_gap_s",
    vertical_reinitialize_gap_s_);
  require_positive(
    "vertical_state_estimator.innovation_gate_mahalanobis",
    vertical_innovation_gate_mahalanobis_);
  require_positive("motion_predictor.max_prediction_horizon_s", max_prediction_horizon_s_);
  require_positive("estimator_output_timeout_s", estimator_output_timeout_s_);
  require_positive(
    "tracking.max_position_target_speed_mps",
    tracking_max_position_target_speed_mps_);
  require_positive(
    "tracking.max_position_target_step_m",
    tracking_max_position_target_step_m_);
  require_positive(
    "tracking.max_velocity_feedforward_mps",
    tracking_max_velocity_feedforward_mps_);
  require_positive(
    "tracking.max_velocity_feedforward_acceleration_mps2",
    tracking_max_velocity_feedforward_acceleration_mps2_);
  require_positive("tracking.max_prediction_age_s", tracking_max_prediction_age_s_);
  require_positive(
    "vehicle_pose_history.history_duration_s", vehicle_pose_history_duration_s_);
  require_positive(
    "vehicle_pose_history.max_clock_offset_jump_s", px4_clock_offset_max_jump_s_);
  require_positive("max_xy_step", max_xy_step_);
  require_positive("center_xy_threshold", center_xy_threshold_);
  require_positive("max_descent_rate", max_descent_rate_);
  require_positive("final_alt", final_alt_);
  require_positive("marker_lost_timeout", marker_lost_timeout_);
  require_positive("aruco_pose_timeout", aruco_pose_timeout_);
  require_positive("takeoff_z_threshold", takeoff_z_threshold_);
  require_positive("search_xy_threshold", search_xy_threshold_);
  require_positive("search_z_threshold", search_z_threshold_);
  require_positive("command_retry_interval", command_retry_interval_);

  if (!std::isfinite(search_x_) || !std::isfinite(search_y_)) {
    throw std::invalid_argument("Parameters 'search_x' and 'search_y' must be finite");
  }
  if (!std::isfinite(gnss_stable_duration_s_) || gnss_stable_duration_s_ < 0.0) {
    throw std::invalid_argument(
            "Parameter 'gnss_stable_duration_s' must be finite and non-negative");
  }
  if (!std::isfinite(search_offset_m_) || search_offset_m_ < 0.0) {
    throw std::invalid_argument(
            "Parameter 'search_offset_m' must be finite and non-negative");
  }
  if (!std::isfinite(aruco_acquire_duration_s_) || aruco_acquire_duration_s_ < 0.0) {
    throw std::invalid_argument(
            "Parameter 'aruco_acquire_duration_s' must be finite and non-negative");
  }
  if (offboard_prestream_count_ < 1) {
    throw std::invalid_argument("Parameter 'offboard_prestream_count' must be at least 1");
  }
  if (stable_detect_count_ < 1) {
    throw std::invalid_argument("Parameter 'stable_detect_count' must be at least 1");
  }
  if (std::abs(std::abs(camera_x_to_body_y_sign_) - 1.0) > 1.0e-6 ||
    std::abs(std::abs(camera_y_to_body_x_sign_) - 1.0) > 1.0e-6)
  {
    throw std::invalid_argument(
            "Camera-to-body sign parameters must each be either -1.0 or 1.0");
  }
  if (final_alt_ >= takeoff_alt_ || final_alt_ >= search_alt_) {
    throw std::invalid_argument(
            "Parameter 'final_alt' must be lower than takeoff_alt and search_alt");
  }
  if (visual_loss_long_timeout_s_ <= visual_loss_short_timeout_s_) {
    throw std::invalid_argument(
            "visual_loss_long_timeout_s must be greater than visual_loss_short_timeout_s");
  }
  if (estimator_maximum_sample_dt_s_ < estimator_minimum_sample_dt_s_) {
    throw std::invalid_argument(
            "target_state_estimator.maximum_sample_dt_s must not be smaller than minimum_sample_dt_s");
  }
  if (estimator_reinitialize_gap_s_ <= estimator_maximum_sample_dt_s_) {
    throw std::invalid_argument(
            "target_state_estimator.reinitialize_gap_s must be greater than maximum_sample_dt_s");
  }
  if (!std::isfinite(additional_prediction_horizon_s_) ||
    additional_prediction_horizon_s_ < 0.0 ||
    additional_prediction_horizon_s_ > max_prediction_horizon_s_)
  {
    throw std::invalid_argument(
            "motion_predictor.additional_prediction_horizon_s must be finite and within the maximum horizon");
  }
  if (!std::isfinite(tracking_velocity_feedforward_gain_) ||
    tracking_velocity_feedforward_gain_ < 0.0 ||
    !std::isfinite(tracking_relative_velocity_gain_) ||
    tracking_relative_velocity_gain_ < 0.0 ||
    !std::isfinite(tracking_gnss_visual_position_gain_) ||
    tracking_gnss_visual_position_gain_ < 0.0 ||
    !std::isfinite(tracking_gnss_capture_damping_gain_) ||
    tracking_gnss_capture_damping_gain_ < 0.0)
  {
    throw std::invalid_argument("Tracking velocity gains must be finite and non-negative");
  }
  if (!std::isfinite(tracking_gnss_capture_max_relative_speed_mps_) ||
    tracking_gnss_capture_max_relative_speed_mps_ <= 0.0 ||
    !std::isfinite(tracking_gnss_capture_max_extra_velocity_mps_) ||
    tracking_gnss_capture_max_extra_velocity_mps_ <= 0.0)
  {
    throw std::invalid_argument(
            "GNSS capture damping speed and command bounds must be finite and positive");
  }
  AdaptiveRelativeVelocityGainParameters adaptive_gain_parameters;
  adaptive_gain_parameters.min_gain = tracking_adaptive_relative_velocity_gain_min_;
  adaptive_gain_parameters.max_gain = tracking_adaptive_relative_velocity_gain_max_;
  adaptive_gain_parameters.acceleration_low_threshold_mps2 =
    tracking_adaptive_acceleration_low_threshold_mps2_;
  adaptive_gain_parameters.acceleration_high_threshold_mps2 =
    tracking_adaptive_acceleration_high_threshold_mps2_;
  adaptive_gain_parameters.max_acceleration_mps2 =
    tracking_adaptive_max_acceleration_mps2_;
  adaptive_gain_parameters.acceleration_filter_gain =
    tracking_adaptive_acceleration_filter_gain_;
  static_cast<void>(AdaptiveRelativeVelocityGain(adaptive_gain_parameters));

  DeckAttitudeEstimatorParameters attitude_parameters;
  attitude_parameters.filter_gain = deck_attitude_filter_gain_;
  attitude_parameters.minimum_upward_normal_component =
    deck_attitude_minimum_upward_normal_component_;
  static_cast<void>(DeckAttitudeEstimator(attitude_parameters));

  DeckAttitudeEstimatorParameters shadow_attitude_parameters = attitude_parameters;
  shadow_attitude_parameters.filter_gain = deck_plane_geometry_normal_filter_gain_;
  static_cast<void>(DeckAttitudeEstimator(shadow_attitude_parameters));

  if (!deck_plane_geometry_shadow_only_) {
    throw std::invalid_argument(
            "deck_plane_geometry.shadow_only must remain true during deck-geometry shadow");
  }
  DeckPlaneGeometryInput geometry_validation_input;
  for (std::size_t index = 0; index < geometry_validation_input.contact_points_body_frd_m.size();
    ++index)
  {
    geometry_validation_input.contact_points_body_frd_m[index] = Eigen::Vector3d{
      deck_plane_geometry_contact_points_body_frd_m_[3 * index],
      deck_plane_geometry_contact_points_body_frd_m_[3 * index + 1],
      deck_plane_geometry_contact_points_body_frd_m_[3 * index + 2]};
  }
  const auto geometry_validation = DeckPlaneGeometry::compute(
    geometry_validation_input,
    {deck_plane_geometry_minimum_normal_norm_,
      deck_plane_geometry_minimum_upward_component_});
  if (!geometry_validation.valid) {
    throw std::invalid_argument(
            "Invalid deck_plane_geometry parameters: " + geometry_validation.failure_reason);
  }
  for (double marker_plane_offset_m : deck_plane_geometry_marker_plane_offsets_m_) {
    if (!std::isfinite(marker_plane_offset_m) || marker_plane_offset_m < 0.0) {
      throw std::invalid_argument(
              "deck_plane_geometry.marker_plane_offsets_m must be finite and non-negative");
    }
  }

  TerminalDeckNormalParameters terminal_normal_parameters;
  terminal_normal_parameters.maximum_target_tilt_rad =
    terminal_contact_maximum_target_tilt_deg_ * kDegreesToRadians;
  terminal_normal_parameters.normal_freshness_timeout_s =
    terminal_contact_normal_freshness_timeout_s_;
  terminal_normal_parameters.short_loss_hold_s = terminal_contact_short_loss_hold_s_;
  terminal_normal_parameters.marker_switch_jump_gate_rad =
    terminal_contact_marker_switch_jump_gate_deg_ * kDegreesToRadians;
  terminal_normal_parameters.tilt_slew_rate_radps =
    terminal_contact_tilt_slew_rate_degps_ * kDegreesToRadians;
  terminal_normal_parameters.acceleration_bias_limit_mps2 =
    terminal_contact_acceleration_bias_limit_mps2_;
  terminal_normal_parameters.acceleration_bias_slew_rate_mps3 =
    terminal_contact_acceleration_bias_slew_rate_mps3_;
  terminal_normal_parameters.activation_duration_s =
    terminal_contact_activation_duration_s_;
  terminal_normal_parameters.deactivation_duration_s =
    terminal_contact_deactivation_duration_s_;
  static_cast<void>(TerminalDeckNormalStabilizer(terminal_normal_parameters));

  TerminalContactComplianceParameters terminal_compliance_parameters;
  terminal_compliance_parameters.horizontal_deadband_m =
    terminal_contact_compliance_deadband_m_;
  terminal_compliance_parameters.maximum_allowance_m =
    terminal_contact_compliance_maximum_allowance_m_;
  terminal_compliance_parameters.maximum_target_rate_mps =
    terminal_contact_compliance_target_rate_mps_;
  terminal_compliance_parameters.maximum_anchor_correction_rate_mps =
    terminal_contact_compliance_anchor_correction_rate_mps_;
  terminal_compliance_parameters.deck_velocity_deadband_mps =
    terminal_contact_compliance_deck_velocity_deadband_mps_;
  terminal_compliance_parameters.relative_velocity_damping_s =
    terminal_contact_compliance_velocity_damping_s_;
  terminal_compliance_parameters.maximum_damping_offset_m =
    terminal_contact_compliance_maximum_damping_offset_m_;
  static_cast<void>(TerminalContactComplianceController(terminal_compliance_parameters));

  TerminalAttitudeSafetyParameters terminal_safety_parameters;
  terminal_safety_parameters.attitude_trigger_rad =
    terminal_contact_attitude_trigger_deg_ * kDegreesToRadians;
  terminal_safety_parameters.attitude_clear_rad =
    terminal_contact_attitude_clear_deg_ * kDegreesToRadians;
  terminal_safety_parameters.angular_rate_trigger_radps =
    terminal_contact_angular_rate_trigger_degps_ * kDegreesToRadians;
  terminal_safety_parameters.required_duration_s =
    terminal_contact_safety_required_duration_s_;
  terminal_safety_parameters.clear_duration_s =
    terminal_contact_safety_clear_duration_s_;
  static_cast<void>(TerminalAttitudeSafetyMonitor(terminal_safety_parameters));
  require_positive(
    "terminal_contact_stabilization.total_acceleration_limit_mps2",
    terminal_contact_total_acceleration_limit_mps2_);
  require_positive(
    "terminal_contact_stabilization.rehearsal_max_duration_s",
    terminal_contact_rehearsal_max_duration_s_);
  require_positive(
    "terminal_contact_stabilization.preload_relative_height_m",
    terminal_contact_preload_relative_height_m_);
  require_positive(
    "terminal_contact_stabilization.preload_acceleration_mps2",
    terminal_contact_preload_acceleration_mps2_);
  require_positive(
    "terminal_contact_stabilization.preload_acceleration_slew_mps3",
    terminal_contact_preload_acceleration_slew_mps3_);
  if (terminal_contact_preload_relative_height_m_ >
    touchdown_terminal_contact_max_height_m_)
  {
    throw std::invalid_argument(
            "terminal contact preload height must not exceed the terminal contact height gate");
  }
  const bool positive_fixed_tilt =
    terminal_contact_stabilization_scenario_ == "tilt_roll_pos_2deg" ||
    terminal_contact_stabilization_scenario_ == "tilt_pitch_pos_2deg";
  if (terminal_contact_stabilization_enabled_ && !positive_fixed_tilt) {
    throw std::invalid_argument(
            "terminal_contact_stabilization is only allowed for fixed positive +2 degree roll/pitch scenarios");
  }
  if (terminal_contact_stabilization_shadow_only_ &&
    terminal_contact_stabilization_rehearsal_enabled_)
  {
    throw std::invalid_argument(
            "terminal rehearsal cannot run with shadow_only=true");
  }
  if (terminal_contact_stabilization_enabled_ &&
    relative_descent_enabled_ &&
    std::abs(descent_minimum_test_height_m_ - 0.50) > 1.0e-9)
  {
    throw std::invalid_argument(
            "terminal contact stabilization relative descent requires exactly 0.50 m test height");
  }
  if (terminal_contact_stabilization_rehearsal_enabled_) {
    if (!relative_descent_enabled_ ||
      std::abs(descent_minimum_test_height_m_ - 0.50) > 1.0e-9)
    {
      throw std::invalid_argument(
              "terminal rehearsal requires relative descent and exactly 0.50 m test height");
    }
    if (!terminal_contact_stabilization_enabled_ ||
      terminal_contact_stabilization_shadow_only_ || final_descent_enabled_)
    {
      throw std::invalid_argument(
              "terminal rehearsal requires active output, explicit enable, and final descent disabled");
    }
  } else if (terminal_contact_stabilization_enabled_ &&
    !terminal_contact_stabilization_shadow_only_)
  {
    if (!relative_descent_enabled_ ||
      std::abs(descent_minimum_test_height_m_ - 0.50) > 1.0e-9 ||
      !final_descent_enabled_)
    {
      throw std::invalid_argument(
              "active terminal contact stabilization requires relative descent, exactly 0.50 m, and final descent");
    }
  }

  LandingWindowParameters landing_window_parameters;
  landing_window_parameters.enter_horizontal_error_m =
    landing_window_enter_horizontal_error_m_;
  landing_window_parameters.exit_horizontal_error_m =
    landing_window_exit_horizontal_error_m_;
  landing_window_parameters.enter_relative_speed_mps =
    landing_window_enter_relative_speed_mps_;
  landing_window_parameters.exit_relative_speed_mps =
    landing_window_exit_relative_speed_mps_;
  landing_window_parameters.enter_max_tilt_rad =
    landing_window_enter_max_tilt_deg_ * kDegreesToRadians;
  landing_window_parameters.exit_max_tilt_rad =
    landing_window_exit_max_tilt_deg_ * kDegreesToRadians;
  landing_window_parameters.max_visual_age_s = landing_window_max_visual_age_s_;
  landing_window_parameters.minimum_relative_height_m =
    landing_window_minimum_relative_height_m_;
  landing_window_parameters.maximum_relative_height_m =
    landing_window_maximum_relative_height_m_;
  landing_window_parameters.required_duration_s = landing_window_required_duration_s_;
  static_cast<void>(LandingWindow(landing_window_parameters));

  if (!predictive_landing_window_shadow_only_) {
    throw std::invalid_argument(
            "predictive_landing_window.shadow_only must remain true in this stage");
  }
  PredictiveLandingWindowParameters predictive_window_parameters;
  predictive_window_parameters.max_prediction_age_s = landing_window_max_visual_age_s_;
  predictive_window_parameters.future_tilt_enabled = predictive_future_tilt_enabled_;
  predictive_window_parameters.future_tilt_trusted_horizon_s =
    predictive_future_tilt_trusted_horizon_s_;
  predictive_window_parameters.future_max_tilt_rad =
    landing_window_enter_max_tilt_deg_ * kDegreesToRadians;
  predictive_window_parameters.future_tilt_guard_margin_start_rad =
    predictive_future_tilt_guard_margin_start_deg_ * kDegreesToRadians;
  predictive_window_parameters.future_tilt_guard_margin_end_rad =
    predictive_future_tilt_guard_margin_end_deg_ * kDegreesToRadians;
  predictive_window_parameters.future_vertical_velocity_enabled =
    predictive_future_vertical_velocity_enabled_;
  predictive_window_parameters.future_vertical_velocity_trusted_horizon_s =
    predictive_future_vertical_velocity_trusted_horizon_s_;
  predictive_window_parameters.future_max_abs_vertical_velocity_mps =
    vertical_velocity_feedforward_max_mps_;
  predictive_window_parameters.future_angular_velocity_enabled =
    predictive_future_angular_velocity_enabled_;
  predictive_window_parameters.future_angular_velocity_trusted_horizon_s =
    predictive_future_angular_velocity_trusted_horizon_s_;
  predictive_window_parameters.future_max_angular_speed_radps =
    terminal_contact_angular_rate_trigger_degps_ * kDegreesToRadians;
  static_cast<void>(PredictiveLandingWindow(predictive_window_parameters));

  PredictionInformedReferenceParameters prediction_reference_parameters;
  prediction_reference_parameters.lookahead_s =
    prediction_informed_reference_lookahead_s_;
  prediction_reference_parameters.horizontal_position_trusted_horizon_s =
    prediction_informed_reference_horizontal_trusted_horizon_s_;
  prediction_reference_parameters.max_prediction_age_s =
    prediction_informed_reference_max_prediction_age_s_;
  static_cast<void>(PredictionInformedReference(prediction_reference_parameters));

  VerticalStateEstimatorParameters vertical_parameters;
  vertical_parameters.process_acceleration_std_mps2 =
    vertical_process_acceleration_std_mps2_;
  vertical_parameters.measurement_std_m = vertical_measurement_std_m_;
  vertical_parameters.measurement_bias_m = vertical_measurement_bias_m_;
  vertical_parameters.initial_position_std_m = vertical_initial_position_std_m_;
  vertical_parameters.initial_velocity_std_mps = vertical_initial_velocity_std_mps_;
  vertical_parameters.minimum_sample_dt_s = vertical_minimum_sample_dt_s_;
  vertical_parameters.maximum_sample_dt_s = vertical_maximum_sample_dt_s_;
  vertical_parameters.reinitialize_gap_s = vertical_reinitialize_gap_s_;
  vertical_parameters.innovation_gate_mahalanobis =
    vertical_innovation_gate_mahalanobis_;
  static_cast<void>(VerticalStateEstimator(vertical_parameters));
  if (!std::isfinite(vertical_prediction_horizon_s_) ||
    vertical_prediction_horizon_s_ < 0.0 || vertical_prediction_horizon_s_ > 0.50)
  {
    throw std::invalid_argument(
            "vertical_state_estimator.prediction_horizon_s must be within [0, 0.50]");
  }
  if (!std::isfinite(vertical_velocity_feedforward_gain_) ||
    vertical_velocity_feedforward_gain_ < 0.0)
  {
    throw std::invalid_argument(
            "vertical_velocity_feedforward.deck_velocity_gain must be finite and non-negative");
  }
  require_positive(
    "vertical_velocity_feedforward.max_abs_mps",
    vertical_velocity_feedforward_max_mps_);

  TouchdownDetectorParameters touchdown_parameters;
  touchdown_parameters.px4_status_timeout_s = touchdown_px4_status_timeout_s_;
  touchdown_parameters.visual_timeout_s = touchdown_visual_timeout_s_;
  touchdown_parameters.low_height_enter_m = touchdown_low_height_enter_m_;
  touchdown_parameters.low_height_exit_m = touchdown_low_height_exit_m_;
  touchdown_parameters.max_relative_vertical_speed_mps =
    touchdown_max_relative_vertical_speed_mps_;
  touchdown_parameters.max_uav_vertical_speed_mps =
    touchdown_max_uav_vertical_speed_mps_;
  touchdown_parameters.max_relative_horizontal_speed_mps =
    touchdown_max_relative_horizontal_speed_mps_;
  touchdown_parameters.terminal_contact_max_height_m =
    touchdown_terminal_contact_max_height_m_;
  touchdown_parameters.terminal_contact_min_reference_error_m =
    touchdown_terminal_contact_min_reference_error_m_;
  touchdown_parameters.terminal_contact_max_geometry_gap_m =
    touchdown_terminal_contact_max_geometry_gap_m_;
  touchdown_parameters.terminal_contact_max_vertical_speed_mps =
    touchdown_terminal_contact_max_vertical_speed_mps_;
  touchdown_parameters.terminal_contact_px4_status_timeout_s =
    touchdown_terminal_contact_px4_status_timeout_s_;
  touchdown_parameters.candidate_required_duration_s =
    touchdown_candidate_required_duration_s_;
  static_cast<void>(TouchdownDetector(touchdown_parameters));

  TouchdownHoldParameters touchdown_hold_parameters;
  touchdown_hold_parameters.max_target_rate_mps = touchdown_hold_max_target_rate_mps_;
  touchdown_hold_parameters.max_reference_preload_rate_mps =
    touchdown_hold_max_reference_preload_rate_mps_;
  touchdown_hold_parameters.motion_enter_speed_mps =
    touchdown_hold_motion_enter_speed_mps_;
  touchdown_hold_parameters.motion_exit_speed_mps =
    touchdown_hold_motion_exit_speed_mps_;
  static_cast<void>(TouchdownHoldController(touchdown_hold_parameters));

  FinalDescentParameters final_descent_parameters;
  final_descent_parameters.entry_height_m = final_descent_entry_height_m_;
  final_descent_parameters.approach_rate_mps = final_descent_approach_rate_mps_;
  final_descent_parameters.contact_rate_mps = final_descent_contact_rate_mps_;
  final_descent_parameters.contact_slowdown_height_m =
    final_descent_contact_slowdown_height_m_;
  final_descent_parameters.terminal_descent_entry_height_m =
    final_descent_terminal_entry_height_m_;
  final_descent_parameters.minimum_command_height_m =
    final_descent_minimum_command_height_m_;
  final_descent_parameters.maximum_reference_tracking_error_m =
    final_descent_max_reference_tracking_error_m_;
  static_cast<void>(FinalDescentController(final_descent_parameters));
  if (final_descent_enabled_ && !relative_descent_enabled_) {
    throw std::invalid_argument(
            "final_descent.enabled requires descent.enabled to be true");
  }

  RelativeDescentParameters descent_parameters;
  descent_parameters.minimum_test_height_m = descent_minimum_test_height_m_;
  descent_parameters.fast_height_threshold_m = descent_fast_height_threshold_m_;
  descent_parameters.slow_height_threshold_m = descent_slow_height_threshold_m_;
  descent_parameters.fast_rate_mps = descent_fast_rate_mps_;
  descent_parameters.medium_rate_mps = descent_medium_rate_mps_;
  descent_parameters.slow_rate_mps = descent_slow_rate_mps_;
  descent_parameters.recovery_height_m = descent_recovery_height_m_;
  descent_parameters.recovery_rate_mps = descent_recovery_rate_mps_;
  descent_parameters.max_reference_tracking_error_m =
    descent_max_reference_tracking_error_m_;
  static_cast<void>(RelativeDescentController(descent_parameters));

  if (!std::isfinite(vehicle_pose_history_max_endpoint_hold_s_) ||
    vehicle_pose_history_max_endpoint_hold_s_ < 0.0 ||
    vehicle_pose_history_max_endpoint_hold_s_ > vehicle_pose_history_duration_s_)
  {
    throw std::invalid_argument(
            "vehicle_pose_history.max_endpoint_hold_s must be finite, non-negative, and not exceed history_duration_s");
  }
  if (!std::isfinite(px4_clock_offset_filter_gain_) ||
    px4_clock_offset_filter_gain_ <= 0.0 || px4_clock_offset_filter_gain_ > 1.0)
  {
    throw std::invalid_argument(
            "vehicle_pose_history.clock_offset_filter_gain must be within (0, 1]");
  }
  const auto tracking_mode = tracking_control_mode_from_string(tracking_mode_string_);
  if (!tracking_mode.has_value()) {
    throw std::invalid_argument("Parameter 'tracking.mode' is unsupported");
  }
  const bool prediction_informed_tracking =
    *tracking_mode == TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward ||
    *tracking_mode == TrackingControlMode::kPredictionInformedReferenceMpc;
  const bool gnss_visual_velocity_tracking =
    *tracking_mode == TrackingControlMode::kGnssVisualRelativeVelocity;
  const bool acceleration_only_relative_mpc_tracking =
    *tracking_mode == TrackingControlMode::kRelativeMpcAccelerationOnlyXy;
  if (fixed_lag_innovation_mpc_control_authority_enabled_) {
    if (*tracking_mode != TrackingControlMode::kPredictionInformedReferenceMpc) {
      throw std::invalid_argument(
              "fixed_lag_innovation_mpc_control_authority.enabled requires PREDICTION_INFORMED_REFERENCE_MPC");
    }
    if (prediction_informed_reference_shadow_only_) {
      throw std::invalid_argument(
              "fixed-lag MPC control authority requires production prediction-informed reference");
    }
    if (relative_descent_enabled_ || final_descent_enabled_) {
      throw std::invalid_argument(
              "fixed-lag MPC control authority is safe-altitude-only and forbids descent");
    }
    if (terminal_contact_stabilization_enabled_ ||
      terminal_contact_stabilization_rehearsal_enabled_)
    {
      throw std::invalid_argument(
              "fixed-lag MPC control authority forbids terminal contact control/rehearsal");
    }
    if (enable_auto_land_) {
      throw std::invalid_argument(
              "fixed-lag MPC control authority forbids NAV_LAND/automatic landing");
    }
    if (!std::isfinite(rendezvous_altitude_m_) || rendezvous_altitude_m_ < 7.0) {
      throw std::invalid_argument(
              "fixed-lag MPC control authority requires rendezvous_altitude_m >= 7.0");
    }
  }
  if (prediction_informed_tracking) {
    if (prediction_informed_reference_shadow_only_) {
      throw std::invalid_argument(
              "Prediction-informed tracking requires prediction_informed_reference.shadow_only=false");
    }
    if (relative_descent_enabled_ || final_descent_enabled_) {
      throw std::invalid_argument(
              "Prediction-informed tracking is safe-altitude-only and forbids descent in this stage");
    }
  } else if (!prediction_informed_reference_shadow_only_) {
    throw std::invalid_argument(
            "prediction_informed_reference.shadow_only=false is only valid with prediction-informed tracking modes");
  }
  if (gnss_visual_velocity_tracking &&
    (relative_descent_enabled_ || final_descent_enabled_))
  {
    throw std::invalid_argument(
            "GNSS visual relative-velocity tracking is safe-altitude-only and forbids descent in this stage");
  }
  if (tracking_gnss_capture_damping_enabled_ &&
    *tracking_mode != TrackingControlMode::kPredictionInformedReferenceMpc)
  {
    throw std::invalid_argument(
            "tracking.gnss_capture_damping.enabled requires PREDICTION_INFORMED_REFERENCE_MPC");
  }
  if (acceleration_only_relative_mpc_tracking &&
    (relative_descent_enabled_ || final_descent_enabled_))
  {
    throw std::invalid_argument(
            "Relative-MPC XY acceleration-only tracking is safe-altitude-only and forbids descent in this stage");
  }
  if (!std::isfinite(relative_mpc_position_state_weight_scale_) ||
    relative_mpc_position_state_weight_scale_ < 0.25 ||
    relative_mpc_position_state_weight_scale_ > 8.0)
  {
    throw std::invalid_argument(
            "relative_mpc.position_state_weight_scale must be within [0.25, 8.0]");
  }
  if (!std::isfinite(relative_mpc_velocity_state_weight_scale_) ||
    relative_mpc_velocity_state_weight_scale_ < 0.25 ||
    relative_mpc_velocity_state_weight_scale_ > 8.0)
  {
    throw std::invalid_argument(
            "relative_mpc.velocity_state_weight_scale must be within [0.25, 8.0]");
  }
  if (!std::isfinite(relative_mpc_acceleration_feedforward_scale_) ||
    relative_mpc_acceleration_feedforward_scale_ < 0.0 ||
    relative_mpc_acceleration_feedforward_scale_ > 1.0)
  {
    throw std::invalid_argument(
            "relative_mpc.acceleration_feedforward_scale must be within [0, 1]");
  }
  if (!std::isfinite(relative_mpc_deck_acceleration_disturbance_scale_) ||
    relative_mpc_deck_acceleration_disturbance_scale_ < 0.25 ||
    relative_mpc_deck_acceleration_disturbance_scale_ > 1.0)
  {
    throw std::invalid_argument(
            "relative_mpc.deck_acceleration_disturbance_scale must be within [0.25, 1]");
  }
  RelativeMpcParameters mpc_parameters;
  mpc_parameters.sample_period_s = relative_mpc_sample_period_s_;
  mpc_parameters.horizon_steps = relative_mpc_horizon_steps_;
  mpc_parameters.state_weights = Eigen::Map<const Eigen::Vector4d>(
    relative_mpc_state_weights_.data());
  mpc_parameters.terminal_state_weights = Eigen::Map<const Eigen::Vector4d>(
    relative_mpc_terminal_state_weights_.data());
  mpc_parameters.state_weights.head<2>() *= relative_mpc_position_state_weight_scale_;
  mpc_parameters.terminal_state_weights.head<2>() *=
    relative_mpc_position_state_weight_scale_;
  mpc_parameters.state_weights.tail<2>() *= relative_mpc_velocity_state_weight_scale_;
  mpc_parameters.terminal_state_weights.tail<2>() *=
    relative_mpc_velocity_state_weight_scale_;
  mpc_parameters.control_weights = Eigen::Map<const Eigen::Vector2d>(
    relative_mpc_control_weights_.data());
  mpc_parameters.control_increment_weights = Eigen::Map<const Eigen::Vector2d>(
    relative_mpc_control_increment_weights_.data());
  mpc_parameters.speed_slack_weight = relative_mpc_speed_slack_weight_;
  mpc_parameters.maximum_uav_speed_mps = relative_mpc_maximum_uav_speed_mps_;
  mpc_parameters.maximum_acceleration_mps2 = relative_mpc_maximum_acceleration_mps2_;
  mpc_parameters.maximum_acceleration_increment_mps2 =
    relative_mpc_maximum_acceleration_increment_mps2_;
  mpc_parameters.deck_acceleration_disturbance_scale =
    relative_mpc_deck_acceleration_disturbance_scale_;
  mpc_parameters.maximum_speed_slack_mps = relative_mpc_maximum_speed_slack_mps_;
  mpc_parameters.maximum_iterations = relative_mpc_maximum_iterations_;
  mpc_parameters.absolute_tolerance = relative_mpc_absolute_tolerance_;
  mpc_parameters.relative_tolerance = relative_mpc_relative_tolerance_;
  mpc_parameters.time_limit_s = relative_mpc_time_limit_s_;
  mpc_parameters.warm_start_enabled = relative_mpc_warm_start_enabled_;
  mpc_parameters.active_constraint_tolerance =
    relative_mpc_active_constraint_tolerance_;
  static_cast<void>(RelativeMpcController(mpc_parameters));
  const bool relative_mpc_tracking =
    *tracking_mode == TrackingControlMode::kRelativeMpc ||
    *tracking_mode == TrackingControlMode::kRelativeMpcAccelerationOnlyXy ||
    *tracking_mode == TrackingControlMode::kPredictionInformedReferenceMpc;
  if (relative_mpc_tracking &&
    std::abs(relative_mpc_sample_period_s_ - 1.0 / control_rate_hz_) > 1.0e-6)
  {
    throw std::invalid_argument(
            "relative_mpc.sample_period_s must equal the configured control period");
  }
  if (tracking_max_prediction_age_s_ > visual_loss_long_timeout_s_) {
    throw std::invalid_argument(
            "tracking.max_prediction_age_s must not exceed visual_loss_long_timeout_s");
  }
  if (target_pose_frame_id_.empty()) {
    throw std::invalid_argument("Parameter 'target_pose_frame_id' must not be empty");
  }
  if (expected_aruco_pose_frame_id_.empty()) {
    throw std::invalid_argument(
            "Parameter 'expected_aruco_pose_frame_id' must not be empty");
  }
  if (estimated_deck_child_frame_id_.empty()) {
    throw std::invalid_argument(
            "Parameter 'estimated_deck_child_frame_id' must not be empty");
  }
  if (deck_gnss_velocity_frame_id_.empty()) {
    throw std::invalid_argument(
            "Parameter 'deck_gnss_velocity_frame_id' must not be empty");
  }

  const Pose3d body_camera_pose{
    Eigen::Vector3d{
      camera_translation_frd_m_[0],
      camera_translation_frd_m_[1],
      camera_translation_frd_m_[2]},
    Eigen::Quaterniond{
      camera_rotation_wxyz_[0],
      camera_rotation_wxyz_[1],
      camera_rotation_wxyz_[2],
      camera_rotation_wxyz_[3]}};
  if (!make_isometry(body_camera_pose.translation, body_camera_pose.rotation).has_value()) {
    throw std::invalid_argument("Camera extrinsic contains invalid translation or quaternion");
  }
}

void Px4ArucoLandingNode::create_ros_interfaces()
{
  const auto aruco_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  const auto deck_gnss_qos = rclcpp::SensorDataQoS();
  const auto px4_qos =
    rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();

  aruco_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/aruco/pose",
    aruco_qos,
    std::bind(
      &Px4ArucoLandingNode::aruco_pose_callback,
      this,
      std::placeholders::_1));
  aruco_visible_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/aruco/visible",
    aruco_qos,
    std::bind(
      &Px4ArucoLandingNode::aruco_visible_callback,
      this,
      std::placeholders::_1));
  aruco_id_sub_ = create_subscription<std_msgs::msg::Int32>(
    "/aruco/id",
    aruco_qos,
    std::bind(
      &Px4ArucoLandingNode::aruco_id_callback,
      this,
      std::placeholders::_1));
  deck_gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
    "/deck/gps/fix",
    deck_gnss_qos,
    std::bind(
      &Px4ArucoLandingNode::deck_gps_fix_callback,
      this,
      std::placeholders::_1));
  deck_gps_velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "/deck/gps/velocity",
    deck_gnss_qos,
    std::bind(
      &Px4ArucoLandingNode::deck_gps_velocity_callback,
      this,
      std::placeholders::_1));
  vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status",
    px4_qos,
    std::bind(
      &Px4ArucoLandingNode::vehicle_status_callback,
      this,
      std::placeholders::_1));
  vehicle_land_detected_sub_ =
    create_subscription<px4_msgs::msg::VehicleLandDetected>(
    "/fmu/out/vehicle_land_detected",
    px4_qos,
    std::bind(
      &Px4ArucoLandingNode::vehicle_land_detected_callback,
      this,
      std::placeholders::_1));
  vehicle_local_position_sub_ =
    create_subscription<px4_msgs::msg::VehicleLocalPosition>(
    "/fmu/out/vehicle_local_position",
    px4_qos,
    std::bind(
      &Px4ArucoLandingNode::vehicle_local_position_callback,
      this,
      std::placeholders::_1));
  vehicle_odometry_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
    "/fmu/out/vehicle_odometry",
    px4_qos,
    std::bind(
      &Px4ArucoLandingNode::vehicle_odometry_callback,
      this,
      std::placeholders::_1));

  offboard_control_mode_pub_ =
    create_publisher<px4_msgs::msg::OffboardControlMode>(
    "/fmu/in/offboard_control_mode",
    px4_qos);
  trajectory_setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
    "/fmu/in/trajectory_setpoint",
    px4_qos);
  vehicle_command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
    "/fmu/in/vehicle_command",
    px4_qos);
  landing_state_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/state",
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  target_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/landing/target_pose",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_gnss_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/landing/deck_gnss_pose_ned",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  marker_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/landing/marker_pose_ned",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  active_marker_id_pub_ = create_publisher<std_msgs::msg::Int32>(
    "/landing/active_marker_id",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  estimated_deck_odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "/landing/estimated_deck_odometry",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predicted_deck_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/landing/predicted_deck_pose",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  tracking_velocity_setpoint_pub_ =
    create_publisher<geometry_msgs::msg::TwistStamped>(
    "/landing/tracking_velocity_setpoint",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/relative_mpc/status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_solve_time_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/relative_mpc/solve_time_ms",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_iteration_count_pub_ = create_publisher<std_msgs::msg::Int32>(
    "/landing/relative_mpc/iteration_count",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_objective_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/relative_mpc/objective",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_fallback_count_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/landing/relative_mpc/fallback_count",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_first_control_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/relative_mpc/first_control",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_active_constraints_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/landing/relative_mpc/active_constraints",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_state_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "/landing/relative_mpc/current_state",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_mpc_predicted_path_pub_ = create_publisher<nav_msgs::msg::Path>(
    "/landing/relative_mpc/predicted_path",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  fixed_lag_innovation_shadow_control_replay_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control",
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
  fixed_lag_innovation_shadow_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/fixed_lag_innovation_mpc_shadow/status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  fixed_lag_innovation_control_authority_replay_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/fixed_lag_innovation_mpc_control_authority/replay_provenance/control",
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
  fixed_lag_innovation_control_authority_status_pub_ =
    create_publisher<std_msgs::msg::String>(
    "/landing/fixed_lag_innovation_mpc_control_authority/status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  effective_relative_velocity_gain_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/effective_relative_velocity_gain",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  estimated_deck_acceleration_pub_ =
    create_publisher<geometry_msgs::msg::TwistStamped>(
    "/landing/estimated_deck_acceleration",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  estimated_deck_attitude_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/estimated_deck_attitude",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_motion_shadow_state_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "/landing/deck_motion_shadow/state",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_motion_shadow_trajectory_pub_ =
    create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
    "/landing/deck_motion_shadow/trajectory",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_motion_shadow_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/deck_motion_shadow/status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_motion_shadow_trusted_horizon_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_motion_shadow/trusted_horizon_s",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_motion_shadow_odometry_timing_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/deck_motion_shadow/replay_provenance/odometry_timing",
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
  deck_motion_shadow_update_input_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/deck_motion_shadow/replay_provenance/update_input",
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
  deck_motion_shadow_trajectory_origin_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/deck_motion_shadow/replay_provenance/trajectory_origin",
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
  target_state_estimator_replay_update_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/target_state_estimator/replay_provenance/update",
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
  deck_plane_upward_normal_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/deck_plane/upward_normal_ned",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_body_clearance_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/body_clearance",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_skid_clearances_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/deck_plane/skid_clearances",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_minimum_skid_clearance_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/minimum_skid_clearance",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_maximum_skid_clearance_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/maximum_skid_clearance",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_clearance_spread_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/clearance_spread",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_first_contact_point_index_pub_ = create_publisher<std_msgs::msg::Int32>(
    "/landing/deck_plane/first_contact_point_index",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_normal_relative_velocity_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/normal_relative_velocity",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_skid_normal_relative_velocities_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/deck_plane/skid_normal_relative_velocities",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_tangential_position_error_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/deck_plane/tangential_position_error",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_tangential_relative_velocity_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/deck_plane/tangential_relative_velocity",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_plane_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/deck_plane/status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  deck_normal_rate_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/normal_rate_degps",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  marker_switch_normal_jump_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/deck_plane/marker_switch_normal_jump_deg",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  marker_normals_by_id_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/deck_plane/marker_normals_by_id",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  marker_normal_valid_mask_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/landing/deck_plane/marker_normal_valid_mask",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_stabilization_enabled_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/landing/terminal_stabilization/enabled",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_stabilization_mode_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/terminal_stabilization/mode",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_stabilization_reason_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/terminal_stabilization/reason",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_desired_normal_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/desired_normal",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_desired_roll_pitch_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/desired_roll_pitch",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_actual_roll_pitch_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/actual_roll_pitch",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_attitude_error_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/attitude_error",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_acceleration_bias_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/acceleration_bias_ned",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_combined_acceleration_ff_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/combined_acceleration_ff_ned",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_contact_anchor_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/contact_anchor",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_compliant_target_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
    "/landing/terminal_stabilization/compliant_target",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  terminal_divergence_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/terminal_stabilization/divergence_status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  landing_window_open_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/landing/window_open",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  landing_window_reject_reasons_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/landing/window_reject_reasons",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  landing_window_satisfied_duration_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/window_satisfied_duration",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_open_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/landing/predictive_window/open",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_reject_reasons_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/landing/predictive_window/reject_reasons",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_earliest_unsafe_time_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/earliest_unsafe_time_s",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_safe_duration_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/future_safe_duration_s",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_evaluated_horizon_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/evaluated_horizon_s",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_prediction_age_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/prediction_age_s",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_max_tilt_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/future_max_tilt_deg",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_max_vertical_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/future_max_vertical_mps",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_max_angular_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/predictive_window/future_max_angular_degps",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_disagreement_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/landing/predictive_window/reactive_disagreement",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  predictive_window_decision_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/predictive_window/decision",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  prediction_informed_reference_candidate_pose_pub_ =
    create_publisher<geometry_msgs::msg::PoseStamped>(
    "/landing/prediction_informed_reference/candidate_pose",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  prediction_informed_reference_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/prediction_informed_reference/status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  prediction_informed_reference_decision_pub_ =
    create_publisher<std_msgs::msg::Float64MultiArray>(
    "/landing/prediction_informed_reference/decision",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_height_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/relative_height",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_height_reference_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/relative_height_reference",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  descent_phase_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/descent_phase",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  vertical_state_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "/landing/vertical_state",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  raw_relative_height_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/raw_relative_height",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  relative_vertical_velocity_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/relative_vertical_velocity",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  uav_vertical_velocity_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/uav_vertical_velocity",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_hold_relative_height_reference_pub_ =
    create_publisher<std_msgs::msg::Float64>(
    "/landing/touchdown_hold_relative_height_reference",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_hold_vertical_target_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/touchdown_hold_vertical_target",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_hold_mode_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/touchdown_hold_mode",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_hold_reason_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/touchdown_hold_reason",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/touchdown_status",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_evidence_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/landing/touchdown_evidence",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_candidate_duration_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/landing/touchdown_candidate_duration",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  touchdown_confirmed_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/landing/touchdown_confirmed",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  final_descent_phase_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/final_descent_phase",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  guidance_source_pub_ = create_publisher<std_msgs::msg::String>(
    "/landing/guidance_source",
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
}

void Px4ArucoLandingNode::aruco_pose_callback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  const rclcpp::Time receipt_time = get_clock()->now();

  if (msg->header.frame_id != expected_aruco_pose_frame_id_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected ArUco frame '%s'; expected '%s' with camera_optical numeric semantics",
      msg->header.frame_id.c_str(), expected_aruco_pose_frame_id_.c_str());
    return;
  }

  const int64_t sample_stamp_ns =
    static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
    static_cast<int64_t>(msg->header.stamp.nanosec);
  if (sample_stamp_ns <= 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected ArUco pose because the image sample timestamp is invalid");
    return;
  }
  if (have_last_aruco_sample_stamp_ && sample_stamp_ns <= last_aruco_sample_stamp_ns_)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Rejected repeated or out-of-order ArUco sample");
    return;
  }

  const double sample_time_s = static_cast<double>(sample_stamp_ns) * 1.0e-9;
  aruco_pose_ = *msg;
  have_aruco_pose_ = true;

  Pose3d marker_pose_ned;
  if (!compute_marker_pose_ned(sample_time_s, marker_pose_ned)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected ArUco pose because full camera-to-NED transform failed");
    return;
  }

  const bool visual_state =
    state_ == LandingState::ACQUIRE_ARUCO ||
    state_ == LandingState::VISUAL_HANDOVER ||
    state_ == LandingState::TRACK_TARGET ||
    state_ == LandingState::WAIT_LANDING_WINDOW ||
    state_ == LandingState::DESCEND ||
    state_ == LandingState::TEST_HEIGHT_HOLD ||
    state_ == LandingState::FINAL_DESCENT ||
    state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
    state_ == LandingState::TOUCHDOWN_HOLD ||
    state_ == LandingState::RECOVER_CLIMB;
  if (!visual_state) {
    return;
  }

  if (state_ != LandingState::TRACK_TARGET &&
    state_ != LandingState::WAIT_LANDING_WINDOW &&
    state_ != LandingState::DESCEND &&
    state_ != LandingState::TEST_HEIGHT_HOLD &&
    state_ != LandingState::FINAL_DESCENT &&
    state_ != LandingState::TOUCHDOWN_CANDIDATE_HOLD &&
    state_ != LandingState::TOUCHDOWN_HOLD &&
    state_ != LandingState::RECOVER_CLIMB)
  {
    const auto gnss_estimate = gnss_guidance_->estimate(receipt_time.seconds());
    if (!gnss_estimate.has_value() ||
      !visual_guidance_->consistent_with_gnss(
        marker_pose_ned.translation, gnss_estimate->position_ned))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected visual candidate inconsistent with deck GNSS during handover");
      return;
    }
  }

  if (!visual_guidance_->update_visual_position(
      marker_pose_ned.translation, receipt_time.seconds()))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected visual candidate due to invalid time or excessive measurement jump");
    return;
  }

  update_estimated_deck_attitude(marker_pose_ned.rotation, receipt_time);

  if (deck_motion_shadow_enabled_) {
    Pose3d relative_deck_pose_ned;
    Eigen::Vector3d uav_velocity_ned_mps;
    const bool relative_pose_valid =
      compute_relative_deck_pose_ned(
        sample_time_s, relative_deck_pose_ned, uav_velocity_ned_mps);
    if (!relative_pose_valid) {
      deck_motion_shadow_status_ = "REJECTED_INVALID_INPUT";
    } else {
      const int32_t marker_id = have_aruco_id_ ? aruco_id_ : -1;
      const DeckMotionUpdateResult shadow_result =
        deck_motion_estimator_->update(
          relative_deck_pose_ned, uav_velocity_ned_mps, marker_id, sample_time_s);

      // 仅在 estimator 已消费该原子输入后发布 replay provenance；不回写 estimator/controller。
      std_msgs::msg::Float64MultiArray update_input_msg;
      update_input_msg.data = {
        static_cast<double>(deck_motion_shadow_replay_event_sequence_++),
        receipt_time.seconds(), sample_time_s,
        relative_deck_pose_ned.translation.x(),
        relative_deck_pose_ned.translation.y(),
        relative_deck_pose_ned.translation.z(),
        relative_deck_pose_ned.rotation.w(),
        relative_deck_pose_ned.rotation.x(),
        relative_deck_pose_ned.rotation.y(),
        relative_deck_pose_ned.rotation.z(),
        uav_velocity_ned_mps.x(),
        uav_velocity_ned_mps.y(),
        uav_velocity_ned_mps.z(),
        static_cast<double>(marker_id)};
      deck_motion_shadow_update_input_pub_->publish(update_input_msg);

      switch (shadow_result.status) {
        case DeckMotionUpdateStatus::kInitialized:
          deck_motion_shadow_status_ = "INITIALIZED";
          break;
        case DeckMotionUpdateStatus::kUpdated:
          deck_motion_shadow_status_ = "UPDATED";
          break;
        case DeckMotionUpdateStatus::kReinitialized:
          deck_motion_shadow_status_ = "REINITIALIZED";
          break;
        case DeckMotionUpdateStatus::kRejectedInvalidInput:
          deck_motion_shadow_status_ = "REJECTED_INVALID_INPUT";
          break;
        case DeckMotionUpdateStatus::kRejectedNonMonotonicTime:
          deck_motion_shadow_status_ = "REJECTED_NON_MONOTONIC_TIME";
          break;
        case DeckMotionUpdateStatus::kRejectedOutlier:
          deck_motion_shadow_status_ = "REJECTED_OUTLIER";
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Rejected deck-motion shadow outlier with position/orientation NIS %.3f/%.3f",
            shadow_result.position_normalized_innovation_squared,
            shadow_result.orientation_normalized_innovation_squared);
          break;
      }
    }
  }

  const TargetStateUpdateResult estimator_result =
    target_state_estimator_->update(marker_pose_ned.translation, sample_time_s);
  const std::uint64_t estimator_replay_sequence = target_state_estimator_replay_sequence_++;
  const bool replay_estimate_valid = estimator_result.estimate.has_value();
  const Eigen::Vector3d replay_estimate_position = replay_estimate_valid ?
    estimator_result.estimate->position_ned : Eigen::Vector3d::Zero();
  const Eigen::Vector3d replay_estimate_velocity = replay_estimate_valid ?
    estimator_result.estimate->velocity_ned : Eigen::Vector3d::Zero();
  const std::optional<Eigen::Vector2d> posterior_velocity_xy = replay_estimate_valid ?
    std::optional<Eigen::Vector2d>{replay_estimate_velocity.head<2>()} : std::nullopt;
  fixed_lag_innovation_reconstruction_->observe(
    estimator_replay_sequence,
    receipt_time.seconds(),
    sample_time_s,
    estimator_result.status,
    posterior_velocity_xy);
  std_msgs::msg::Float64MultiArray target_estimator_replay_msg;
  target_estimator_replay_msg.data = {
    static_cast<double>(estimator_replay_sequence),
    receipt_time.seconds(),
    sample_time_s,
    marker_pose_ned.translation.x(),
    marker_pose_ned.translation.y(),
    marker_pose_ned.translation.z(),
    static_cast<double>(static_cast<int>(estimator_result.status)),
    replay_estimate_valid ? 1.0 : 0.0,
    replay_estimate_position.x(),
    replay_estimate_position.y(),
    replay_estimate_position.z(),
    replay_estimate_velocity.x(),
    replay_estimate_velocity.y(),
    replay_estimate_velocity.z()};
  target_state_estimator_replay_update_pub_->publish(target_estimator_replay_msg);
  switch (estimator_result.status) {
    case TargetStateUpdateStatus::kInitialized:
    case TargetStateUpdateStatus::kUpdated:
    case TargetStateUpdateStatus::kReinitialized:
      last_estimator_measurement_receipt_time_s_ = receipt_time.seconds();
      last_estimator_state_receipt_time_s_ = receipt_time.seconds();
      have_estimator_measurement_receipt_time_ = true;
      break;
    case TargetStateUpdateStatus::kRejectedOutlier:
      last_estimator_state_receipt_time_s_ = receipt_time.seconds();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected visual state-estimator outlier with NIS %.3f",
        estimator_result.normalized_innovation_squared);
      break;
    case TargetStateUpdateStatus::kRejectedInvalidInput:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected invalid visual state-estimator input");
      break;
    case TargetStateUpdateStatus::kRejectedNonMonotonicTime:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected non-monotonic visual state-estimator sample time");
      break;
  }

  if (vertical_state_estimator_enabled_) {
    const VerticalStateUpdateResult vertical_result =
      vertical_state_estimator_->update(marker_pose_ned.translation.z(), sample_time_s);
    switch (vertical_result.status) {
      case VerticalStateUpdateStatus::kInitialized:
      case VerticalStateUpdateStatus::kUpdated:
      case VerticalStateUpdateStatus::kReinitialized:
        last_vertical_state_measurement_receipt_time_s_ = receipt_time.seconds();
        vertical_state_measurement_valid_ = true;
        break;
      case VerticalStateUpdateStatus::kRejectedOutlier:
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Rejected vertical state-estimator outlier with NIS %.3f",
          vertical_result.normalized_innovation_squared);
        break;
      case VerticalStateUpdateStatus::kRejectedInvalidInput:
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Rejected invalid vertical state-estimator input");
        break;
      case VerticalStateUpdateStatus::kRejectedNonMonotonicTime:
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Rejected non-monotonic vertical state-estimator sample time");
        break;
    }
  }

  const auto sample_body_pose = vehicle_pose_history_->lookup(sample_time_s);
  if (sample_body_pose.has_value()) {
    raw_relative_height_m_ =
      marker_pose_ned.translation.z() - sample_body_pose->translation.z();
    raw_relative_height_valid_ = std::isfinite(raw_relative_height_m_);
    deck_plane_geometry_sample_body_pose_ = *sample_body_pose;
    deck_plane_geometry_sample_deck_position_ned_m_ = marker_pose_ned.translation;
    deck_plane_geometry_sample_marker_id_ =
      have_aruco_id_ && aruco_id_ >= 0 && aruco_id_ < 4 ? aruco_id_ : -1;
    last_deck_plane_geometry_sample_time_ = receipt_time;
    have_deck_plane_geometry_sample_ = true;
  } else {
    raw_relative_height_valid_ = false;
    have_deck_plane_geometry_sample_ = false;
  }

  marker_pose_ned_.header.stamp = receipt_time;
  marker_pose_ned_.header.frame_id = target_pose_frame_id_;
  marker_pose_ned_.pose.position.x = marker_pose_ned.translation.x();
  marker_pose_ned_.pose.position.y = marker_pose_ned.translation.y();
  marker_pose_ned_.pose.position.z = marker_pose_ned.translation.z();
  marker_pose_ned_.pose.orientation.w = marker_pose_ned.rotation.w();
  marker_pose_ned_.pose.orientation.x = marker_pose_ned.rotation.x();
  marker_pose_ned_.pose.orientation.y = marker_pose_ned.rotation.y();
  marker_pose_ned_.pose.orientation.z = marker_pose_ned.rotation.z();
  have_marker_pose_ned_ = true;
  last_aruco_pose_time_ = receipt_time;

  last_aruco_sample_stamp_ns_ = sample_stamp_ns;
  have_last_aruco_sample_stamp_ = true;
}

void Px4ArucoLandingNode::aruco_visible_callback(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  const bool was_visible = aruco_visible_;
  const rclcpp::Time receipt_time = get_clock()->now();
  const bool clock_source_changed =
    have_aruco_visible_since_ &&
    aruco_visible_since_.get_clock_type() != receipt_time.get_clock_type();
  aruco_visible_ = msg->data;
  last_aruco_visible_time_ = receipt_time;

  if (aruco_visible_) {
    if (!was_visible || !have_aruco_visible_since_ || clock_source_changed) {
      // use_sim_time 接管时重新累计稳定可见时长，禁止混用 SYSTEM_TIME 与 ROS_TIME。
      aruco_visible_since_ = receipt_time;
      have_aruco_visible_since_ = true;
      stable_visible_count_ = 0;
    }
    if (stable_visible_count_ < stable_detect_count_) {
      ++stable_visible_count_;
    }
  } else {
    stable_visible_count_ = 0;
    have_aruco_visible_since_ = false;
  }
}

void Px4ArucoLandingNode::aruco_id_callback(
  const std_msgs::msg::Int32::SharedPtr msg)
{
  aruco_id_ = msg->data;
  have_aruco_id_ = true;
}

void Px4ArucoLandingNode::deck_gps_fix_callback(
  const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
    return;
  }

  const Wgs84Position fix{msg->latitude, msg->longitude, msg->altitude};
  if (!gnss_guidance_->ingest_fix(fix, get_clock()->now().seconds())) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected deck GNSS fix: invalid, out of range, or excessive jump");
  }
}

void Px4ArucoLandingNode::deck_gps_velocity_callback(
  const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  if (!msg->header.frame_id.empty() &&
    msg->header.frame_id != deck_gnss_velocity_frame_id_)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected deck GNSS velocity frame '%s'; expected '%s'",
      msg->header.frame_id.c_str(), deck_gnss_velocity_frame_id_.c_str());
    return;
  }

  const Eigen::Vector3d velocity_enu{
    msg->twist.linear.x,
    msg->twist.linear.y,
    msg->twist.linear.z};
  if (!gnss_guidance_->ingest_velocity_enu(
      velocity_enu, get_clock()->now().seconds()))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Rejected invalid deck GNSS velocity");
  }
}

void Px4ArucoLandingNode::vehicle_status_callback(
  const px4_msgs::msg::VehicleStatus::SharedPtr msg)
{
  vehicle_status_ = *msg;
  have_vehicle_status_ = true;
}

void Px4ArucoLandingNode::vehicle_land_detected_callback(
  const px4_msgs::msg::VehicleLandDetected::SharedPtr msg)
{
  vehicle_land_detected_ = *msg;
  have_vehicle_land_detected_ = true;
  last_vehicle_land_detected_receipt_time_s_ = get_clock()->now().seconds();
}

void Px4ArucoLandingNode::vehicle_local_position_callback(
  const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
{
  local_position_ = *msg;
  have_local_position_ = true;

  if (local_position_.xy_global && local_position_.z_global &&
    std::isfinite(local_position_.ref_lat) &&
    std::isfinite(local_position_.ref_lon) &&
    std::isfinite(local_position_.ref_alt))
  {
    const Wgs84Position reference{
      local_position_.ref_lat,
      local_position_.ref_lon,
      local_position_.ref_alt};
    if (!gnss_guidance_->set_local_reference(reference)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Rejected invalid PX4 local geodetic reference");
    }
  }
}

void Px4ArucoLandingNode::vehicle_odometry_callback(
  const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
{
  const rclcpp::Time receipt_time = get_clock()->now();
  vehicle_odometry_ = *msg;
  have_vehicle_odometry_ = true;

  const bool position_valid =
    std::isfinite(vehicle_odometry_.position[0]) &&
    std::isfinite(vehicle_odometry_.position[1]) &&
    std::isfinite(vehicle_odometry_.position[2]);
  if (vehicle_odometry_.pose_frame !=
      px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED ||
    !position_valid || !quaternion_is_valid(vehicle_odometry_.q.data()))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected PX4 odometry sample with invalid NED pose");
    return;
  }

  current_yaw_ = quaternion_to_yaw(vehicle_odometry_.q.data());
  const auto time_mapper_state_before = px4_ros_time_mapper_->state();
  const auto time_mapping = update_px4_to_ros_time_offset(*msg, receipt_time);
  if (!time_mapping.has_value()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected PX4 odometry sample because timestamp synchronization failed");
    return;
  }

  const Pose3d local_body_pose{
    Eigen::Vector3d{
      vehicle_odometry_.position[0],
      vehicle_odometry_.position[1],
      vehicle_odometry_.position[2]},
    Eigen::Quaterniond{
      vehicle_odometry_.q[0],
      vehicle_odometry_.q[1],
      vehicle_odometry_.q[2],
      vehicle_odometry_.q[3]}};
  const bool velocity_valid =
    vehicle_odometry_.velocity_frame ==
    px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED &&
    std::isfinite(vehicle_odometry_.velocity[0]) &&
    std::isfinite(vehicle_odometry_.velocity[1]) &&
    std::isfinite(vehicle_odometry_.velocity[2]);
  const VehicleKinematicState kinematic_state{
    local_body_pose,
    velocity_valid ?
    Eigen::Vector3d{
      vehicle_odometry_.velocity[0],
      vehicle_odometry_.velocity[1],
      vehicle_odometry_.velocity[2]} : Eigen::Vector3d::Zero(),
    velocity_valid};
  const bool history_inserted =
    vehicle_pose_history_->add_sample(kinematic_state, time_mapping->sample_time_s);
  if (!history_inserted) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected PX4 odometry sample because pose history insertion failed");
  }

  if (deck_motion_shadow_enabled_) {
    const uint64_t sample_timestamp_us =
      msg->timestamp_sample > 0U ? msg->timestamp_sample : msg->timestamp;
    const uint64_t sync_timestamp_us =
      msg->timestamp > 0U ? msg->timestamp : sample_timestamp_us;
    // 记录 update 前完整 mapper 状态和严格 callback 序号。这样即使 rosbag 在 publisher
    // 已运行后才完成 topic matching，首个已录 event 也能作为确定性 replay checkpoint。
    std_msgs::msg::Float64MultiArray timing_msg;
    timing_msg.data = {
      static_cast<double>(deck_motion_shadow_odometry_timing_sequence_++),
      receipt_time.seconds(),
      static_cast<double>(sample_timestamp_us),
      static_cast<double>(sync_timestamp_us),
      time_mapping->sample_time_s,
      time_mapping->filtered_offset_s,
      time_mapping->history_reset_required ? 1.0 : 0.0,
      history_inserted ? 1.0 : 0.0,
      time_mapper_state_before.filtered_offset_s,
      time_mapper_state_before.last_receipt_time_s,
      static_cast<double>(time_mapper_state_before.last_sync_timestamp_us),
      time_mapper_state_before.have_filtered_offset ? 1.0 : 0.0,
      time_mapper_state_before.have_last_observation ? 1.0 : 0.0};
    deck_motion_shadow_odometry_timing_pub_->publish(timing_msg);
  }
}

void Px4ArucoLandingNode::control_timer_callback()
{
  const auto now = get_clock()->now();
  double dt = 1.0 / control_rate_hz_;
  const auto elapsed_s = elapsed_seconds_same_clock(now, last_control_time_);
  if (elapsed_s.has_value() && *elapsed_s > 0.0) {
    dt = *elapsed_s;
  }
  last_control_time_ = now;

  if (!std::isfinite(dt) || dt <= 0.0) {
    dt = 1.0 / control_rate_hz_;
  }
  dt = std::min(dt, 0.5);

  clear_velocity_feedforward();
  horizontal_position_setpoint_enabled_ = true;
  horizontal_velocity_setpoint_enabled_ = true;
  relative_mpc_debug_valid_ = false;
  landing_window_result_valid_ = false;
  predictive_landing_window_result_valid_ = false;
  prediction_informed_reference_result_valid_ = false;
  relative_descent_debug_valid_ = false;
  final_descent_debug_valid_ = false;
  touchdown_hold_debug_valid_ = false;
  terminal_stabilization_debug_valid_ = false;
  terminal_stabilization_applied_ = false;
  terminal_combined_acceleration_valid_ = false;
  terminal_base_acceleration_ff_xy_.setZero();
  terminal_combined_acceleration_ff_xy_.setZero();
  publish_offboard_control_mode();
  run_state_machine(now, dt);
  update_touchdown_detection(now);
  publish_trajectory_setpoint();
  // 6-DoF shadow 只在控制输出发布后读取自身状态并发布诊断，不能影响当前控制周期。
  publish_deck_motion_shadow(now);
  // Predictive Landing Window 与 6-DoF prediction 同属 setpoint 后的 shadow 层，不可驱动状态机。
  publish_predictive_landing_window_debug();
  // Prediction-informed reference 只比较本周期已发布的 B0 target 与 future-deck candidate。
  publish_prediction_informed_reference_debug(now);
  // deck-geometry shadow 几何在控制输出发布后计算，结果不会进入本周期或后续控制输入。
  update_deck_plane_geometry_shadow(now);
  publish_landing_state();
  publish_target_pose();
  publish_deck_gnss_pose(now);
  publish_marker_pose(now);
  publish_active_marker_id();
  publish_estimated_deck_odometry(now);
  publish_predicted_deck_pose(now);
  publish_tracking_velocity_setpoint(now);
  publish_relative_mpc_debug(now);
  publish_effective_relative_velocity_gain();
  publish_estimated_deck_acceleration(now);
  publish_estimated_deck_attitude();
  publish_deck_plane_geometry_shadow(now);
  publish_deck_normal_calibration_debug();
  publish_terminal_stabilization_debug(now);
  publish_landing_window_debug();
  publish_relative_descent_debug();
  publish_vertical_state(now);
  publish_raw_relative_height(now);
  publish_relative_vertical_velocity(now);
  publish_uav_vertical_velocity();
  publish_touchdown_hold_debug();
  publish_final_descent_debug();
  publish_touchdown_debug();
  publish_guidance_source();
}

void Px4ArucoLandingNode::run_state_machine(const rclcpp::Time & now, double dt)
{
  switch (state_) {
    case LandingState::INIT:
      transition_to(LandingState::WAIT_FOR_PX4, "controller initialized");
      break;

    case LandingState::WAIT_FOR_PX4:
      if (px4_data_ready()) {
        takeoff_start_x_ = local_position_.x;
        takeoff_start_y_ = local_position_.y;
        initial_yaw_ = current_yaw_;
        transition_to(
          LandingState::OFFBOARD_PRE_STREAM,
          "PX4 status, local position, and attitude are valid");
      }
      break;

    case LandingState::OFFBOARD_PRE_STREAM:
      if (prestream_setpoint_count_ >= offboard_prestream_count_) {
        publish_vehicle_command(
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
          1.0F,
          6.0F);
        publish_vehicle_command(
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
          1.0F);
        last_command_time_ = now;
        have_last_command_time_ = true;
        transition_to(
          LandingState::ARM_AND_TAKEOFF,
          "offboard pre-stream complete; mode and arm commands sent");
      } else {
        ++prestream_setpoint_count_;
      }
      break;

    case LandingState::ARM_AND_TAKEOFF:
      {
        const bool in_offboard =
          vehicle_status_.nav_state ==
          px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        const bool armed =
          vehicle_status_.arming_state ==
          px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;

        if ((!in_offboard || !armed) && should_retry_command(now)) {
          if (!in_offboard) {
            publish_vehicle_command(
              px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
              1.0F,
              6.0F);
          }
          if (!armed) {
            publish_vehicle_command(
              px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
              1.0F);
          }
          last_command_time_ = now;
          have_last_command_time_ = true;
        }

        if (in_offboard && armed &&
          std::abs(local_position_.z + takeoff_alt_) <= takeoff_z_threshold_)
        {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "takeoff complete; wait for stable deck GNSS");
        }
        break;
      }

    case LandingState::WAIT_DECK_GNSS:
      if (gnss_guidance_->ready(now.seconds())) {
        transition_to(
          LandingState::RENDEZVOUS_GNSS,
          "deck GNSS and PX4 geodetic reference are stable");
      }
      break;

    case LandingState::RENDEZVOUS_GNSS:
      {
        if (!gnss_guidance_->ready(now.seconds())) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS became stale or unstable during rendezvous");
          break;
        }

        const auto estimate = gnss_guidance_->estimate(now.seconds());
        if (!estimate.has_value()) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS estimate unavailable during rendezvous");
          break;
        }

        const Eigen::Vector2d current_target = target_valid_ ?
          Eigen::Vector2d{target_x_, target_y_} :
          Eigen::Vector2d{local_position_.x, local_position_.y};
        const Eigen::Vector2d desired_target = estimate->position_ned.head<2>();
        const auto limited_target = gnss_guidance_->limit_target_xy(
          current_target, desired_target, dt);
        if (!limited_target.has_value()) {
          transition_to(LandingState::ABORT, "invalid GNSS rendezvous target");
          break;
        }

        set_target(
          limited_target->x(),
          limited_target->y(),
          -rendezvous_altitude_m_,
          current_yaw_);

        const double horizontal_distance = std::hypot(
          local_position_.x - estimate->position_ned.x(),
          local_position_.y - estimate->position_ned.y());
        const double vertical_error =
          std::abs(local_position_.z + rendezvous_altitude_m_);
        if (horizontal_distance <= rendezvous_radius_m_ &&
          vertical_error <= search_z_threshold_)
        {
          transition_to(
            LandingState::ACQUIRE_ARUCO,
            "UAV reached GNSS rendezvous region above moving deck");
        }
        break;
      }

    case LandingState::ACQUIRE_ARUCO:
      {
        if (!gnss_guidance_->ready(now.seconds())) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS became stale while acquiring ArUco");
          break;
        }

        const auto estimate = gnss_guidance_->estimate(now.seconds());
        if (!estimate.has_value()) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS estimate unavailable while acquiring ArUco");
          break;
        }

        const auto visual_position = visual_guidance_->visual_position(now.seconds());
        if (marker_is_stably_visible(now) && visual_position.has_value() &&
          visual_guidance_->consistent_with_gnss(
            *visual_position, estimate->position_ned))
        {
          transition_to(
            LandingState::VISUAL_HANDOVER,
            "stable full-transform ArUco pose is consistent with deck GNSS");
          break;
        }

        Eigen::Vector2d desired_target = estimate->position_ned.head<2>();
        if (!have_search_pattern_start_time_) {
          search_pattern_start_time_ = now;
          have_search_pattern_start_time_ = true;
        }
        auto search_elapsed_s =
          elapsed_seconds_same_clock(now, search_pattern_start_time_);
        if (!search_elapsed_s.has_value() || *search_elapsed_s < 0.0) {
          search_pattern_start_time_ = now;
          search_elapsed_s = 0.0;
        }
        const auto offset = gnss_guidance_->search_offset(*search_elapsed_s);
        if (!offset.has_value()) {
          transition_to(LandingState::ABORT, "invalid GNSS-centered search offset");
          break;
        }
        desired_target += *offset;

        const Eigen::Vector2d current_target = target_valid_ ?
          Eigen::Vector2d{target_x_, target_y_} :
          Eigen::Vector2d{local_position_.x, local_position_.y};
        const auto limited_target = gnss_guidance_->limit_target_xy(
          current_target, desired_target, dt);
        if (!limited_target.has_value()) {
          transition_to(LandingState::ABORT, "invalid ArUco acquisition target");
          break;
        }

        set_target(
          limited_target->x(),
          limited_target->y(),
          -rendezvous_altitude_m_,
          current_yaw_);
        break;
      }

    case LandingState::VISUAL_HANDOVER:
      {
        if (!gnss_guidance_->ready(now.seconds())) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS became stale during GNSS-to-visual handover");
          break;
        }

        const auto estimate = gnss_guidance_->estimate(now.seconds());
        if (!estimate.has_value()) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS estimate unavailable during GNSS-to-visual handover");
          break;
        }

        const auto visual_position = visual_guidance_->visual_position(now.seconds());
        const bool visual_valid =
          visual_position.has_value() &&
          marker_is_fresh(now) &&
          visual_guidance_->consistent_with_gnss(
            *visual_position, estimate->position_ned);
        const VisualLossState loss_state =
          visual_guidance_->loss_state(visual_valid, now.seconds());

        if (loss_state == VisualLossState::kLongLoss) {
          transition_to(
            LandingState::RECOVER_TO_GNSS,
            "visual pose was lost or inconsistent for the long timeout during handover");
          break;
        }
        if (!visual_valid) {
          set_target(
            target_valid_ ? target_x_ : local_position_.x,
            target_valid_ ? target_y_ : local_position_.y,
            -rendezvous_altitude_m_,
            current_yaw_);
          break;
        }

        handover_progress_s_ += dt;
        const auto blended_target = visual_guidance_->blended_target_xy(
          estimate->position_ned.head<2>(),
          visual_position->head<2>(),
          handover_progress_s_);
        const Eigen::Vector2d current_target = target_valid_ ?
          Eigen::Vector2d{target_x_, target_y_} :
          Eigen::Vector2d{local_position_.x, local_position_.y};
        const auto limited_target = blended_target.has_value() ?
          visual_guidance_->limit_target_xy(current_target, *blended_target, dt) :
          std::nullopt;
        if (!limited_target.has_value()) {
          transition_to(LandingState::ABORT, "invalid blended visual handover target");
          break;
        }

        set_target(
          limited_target->x(),
          limited_target->y(),
          -rendezvous_altitude_m_,
          current_yaw_);

        const auto alpha = visual_guidance_->handover_alpha(handover_progress_s_);
        if (alpha.has_value() && *alpha >= 1.0) {
          transition_to(
            LandingState::TRACK_TARGET,
            "GNSS-to-visual handover weight reached one");
        }
        break;
      }

    case LandingState::TRACK_TARGET:
    case LandingState::WAIT_LANDING_WINDOW:
    case LandingState::DESCEND:
    case LandingState::TEST_HEIGHT_HOLD:
    case LandingState::FINAL_DESCENT:
    case LandingState::TOUCHDOWN_CANDIDATE_HOLD:
    case LandingState::TOUCHDOWN_HOLD:
    case LandingState::RECOVER_CLIMB:
      {
        const auto visual_position = visual_guidance_->visual_position(now.seconds());
        const bool visual_valid = visual_position.has_value() && marker_is_fresh(now);
        const VisualLossState loss_state =
          visual_guidance_->loss_state(visual_valid, now.seconds());

        if (loss_state == VisualLossState::kLongLoss) {
          const bool confirmed_touchdown_hold =
            state_ == LandingState::TOUCHDOWN_HOLD &&
            touchdown_result_valid_ && touchdown_result_.confirmed_latched;
          if (confirmed_touchdown_hold) {
            // 已确认接触后禁止因近距遮挡重新起飞。继续发布锁存的水平目标、
            // terminal contact stabilization 预压垂直目标和最后有效法向；不使用陈旧视觉更新顺应锚点。
            double vertical_target_z = target_valid_ ?
              target_z_ : static_cast<double>(local_position_.z);
            const auto touchdown_hold_output = update_touchdown_hold(now, dt);
            if (touchdown_hold_output.has_value()) {
              vertical_target_z = touchdown_hold_output->vertical_target_z_ned_m;
            }
            Eigen::Vector2d horizontal_target_xy = target_valid_ ?
              Eigen::Vector2d{target_x_, target_y_} :
              Eigen::Vector2d{local_position_.x, local_position_.y};
            std::optional<Eigen::Vector2d> uav_velocity_xy;
            if (local_position_.v_xy_valid &&
              std::isfinite(local_position_.vx) &&
              std::isfinite(local_position_.vy))
            {
              uav_velocity_xy = Eigen::Vector2d{local_position_.vx, local_position_.vy};
            }
            if (!update_terminal_contact_stabilization(
                now, dt, std::nullopt, uav_velocity_xy, horizontal_target_xy))
            {
              transition_to(
                LandingState::RECOVER_CLIMB,
                "terminal stabilization attitude safety monitor requested recovery");
              break;
            }
            set_target(
              horizontal_target_xy.x(), horizontal_target_xy.y(),
              vertical_target_z, current_yaw_);
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "Touchdown hold visual loss: holding latched contact targets");
            break;
          }
          transition_to(
            LandingState::RECOVER_TO_GNSS,
            "visual pose was lost for the long timeout during visual guidance");
          break;
        }

        const auto estimate = target_state_estimator_->estimate();
        std::optional<TargetStateEstimate> tracking_estimate = estimate;
        std::optional<Eigen::Vector2d> external_deck_velocity_xy;
        std::optional<Eigen::Vector2d> fresh_gnss_deck_velocity_xy;
        const bool gnss_velocity_needed =
          tracking_controller_->mode() == TrackingControlMode::kGnssVisualRelativeVelocity ||
          (tracking_gnss_capture_damping_enabled_ &&
          tracking_controller_->mode() == TrackingControlMode::kPredictionInformedReferenceMpc);
        if (gnss_velocity_needed) {
          const auto gnss_estimate = gnss_guidance_->estimate(now.seconds());
          if (gnss_estimate.has_value() && gnss_estimate->velocity_ned.head<2>().allFinite()) {
            fresh_gnss_deck_velocity_xy = gnss_estimate->velocity_ned.head<2>();
          }
        }
        if (tracking_controller_->mode() == TrackingControlMode::kGnssVisualRelativeVelocity) {
          if (tracking_estimate.has_value() && fresh_gnss_deck_velocity_xy.has_value()) {
            tracking_estimate->velocity_ned.head<2>() = *fresh_gnss_deck_velocity_xy;
            external_deck_velocity_xy = fresh_gnss_deck_velocity_xy;
          } else {
            tracking_estimate.reset();
          }
        }
        const double valid_measurement_age_s =
          estimate.has_value() && have_estimator_measurement_receipt_time_ ?
          now.seconds() - last_estimator_measurement_receipt_time_s_ :
          std::numeric_limits<double>::infinity();
        const double estimator_state_age_s =
          estimate.has_value() && have_estimator_measurement_receipt_time_ ?
          now.seconds() - last_estimator_state_receipt_time_s_ :
          std::numeric_limits<double>::infinity();
        std::optional<Eigen::Vector3d> predicted_position_ned;
        std::optional<Eigen::Vector2d> predicted_position_xy;
        if (estimate.has_value() &&
          std::isfinite(estimator_state_age_s) && estimator_state_age_s >= 0.0)
        {
          const auto prediction = motion_predictor_->predict(
            *estimate, estimator_state_age_s);
          if (prediction.has_value()) {
            predicted_position_ned = prediction->position_ned;
            predicted_position_xy = prediction->position_ned.head<2>();
          }
        }

        std::optional<Eigen::Vector2d> prediction_informed_position_xy;
        if (tracking_controller_->mode() ==
            TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward ||
          tracking_controller_->mode() == TrackingControlMode::kPredictionInformedReferenceMpc)
        {
          PredictionInformedReferenceInput reference_input;
          reference_input.uav_position_xy_ned =
            Eigen::Vector2d{local_position_.x, local_position_.y};
          reference_input.prediction = deck_motion_estimator_->predict(now.seconds());
          const auto reference_result = prediction_informed_reference_->evaluate(reference_input);
          if (reference_result.valid) {
            prediction_informed_position_xy = reference_result.reference_xy_ned;
          }
        }

        MovingTargetTrackingInput tracking_input;
        tracking_input.current_target_xy = target_valid_ ?
          Eigen::Vector2d{target_x_, target_y_} :
          Eigen::Vector2d{local_position_.x, local_position_.y};
        if (visual_position.has_value()) {
          tracking_input.raw_visual_position_xy = visual_position->head<2>();
        }
        tracking_input.estimated_state = tracking_estimate;
        tracking_input.predicted_position_xy = predicted_position_xy;
        tracking_input.external_deck_velocity_xy = external_deck_velocity_xy;
        tracking_input.prediction_informed_position_xy = prediction_informed_position_xy;
        tracking_input.uav_position_xy =
          Eigen::Vector2d{local_position_.x, local_position_.y};
        std::optional<Eigen::Vector2d> uav_velocity_xy;
        if (local_position_.v_xy_valid &&
          std::isfinite(local_position_.vx) &&
          std::isfinite(local_position_.vy))
        {
          uav_velocity_xy = Eigen::Vector2d{local_position_.vx, local_position_.vy};
          tracking_input.uav_velocity_xy = uav_velocity_xy;
        }
        tracking_input.visual_fresh = visual_valid;
        tracking_input.estimate_age_s = valid_measurement_age_s;
        tracking_input.dt_s = dt;

        if (state_ != LandingState::TRACK_TARGET) {
          update_landing_window(
            now,
            visual_valid,
            valid_measurement_age_s,
            tracking_estimate,
            predicted_position_xy,
            uav_velocity_xy);
        }

        const auto command = tracking_controller_->compute(tracking_input);
        if (!command.has_value()) {
          tracking_controller_->reset();
          if (rule_based_fallback_controller_) {
            rule_based_fallback_controller_->reset();
          }
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Moving target tracking input unavailable; holding the latest safe position target");
          const bool relative_descent_state =
            state_ == LandingState::DESCEND ||
            state_ == LandingState::TEST_HEIGHT_HOLD ||
            state_ == LandingState::FINAL_DESCENT ||
            state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
            state_ == LandingState::TOUCHDOWN_HOLD ||
            state_ == LandingState::RECOVER_CLIMB ||
            (state_ == LandingState::WAIT_LANDING_WINDOW &&
            relative_descent_enabled_ && relative_descent_controller_->initialized());
          set_target(
            target_valid_ ? target_x_ : local_position_.x,
            target_valid_ ? target_y_ : local_position_.y,
            relative_descent_state && target_valid_ ? target_z_ : -rendezvous_altitude_m_,
            current_yaw_);
          break;
        }

        std::optional<MovingTargetTrackingCommand> rule_based_command;
        if (rule_based_fallback_controller_) {
          rule_based_command = rule_based_fallback_controller_->compute(tracking_input);
        }
        const MovingTargetTrackingCommand * horizontal_command = &*command;

        double vertical_target_z = -rendezvous_altitude_m_;
        std::optional<RelativeDescentOutput> descent_output;
        std::optional<FinalDescentOutput> final_descent_output;
        std::optional<TouchdownHoldOutput> touchdown_hold_output;
        const bool descent_state =
          state_ == LandingState::DESCEND ||
          state_ == LandingState::TEST_HEIGHT_HOLD ||
          state_ == LandingState::RECOVER_CLIMB;
        const bool final_descent_state =
          state_ == LandingState::FINAL_DESCENT ||
          state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
          state_ == LandingState::TOUCHDOWN_HOLD;
        const bool may_start_descent =
          state_ == LandingState::WAIT_LANDING_WINDOW &&
          relative_descent_enabled_ &&
          !descent_reentry_locked_ &&
          landing_window_result_valid_ &&
          landing_window_result_.window_open;
        const bool continue_relative_height_hold =
          state_ == LandingState::WAIT_LANDING_WINDOW &&
          relative_descent_enabled_ &&
          relative_descent_controller_->initialized();
        if (descent_state || may_start_descent || continue_relative_height_hold) {
          descent_output = update_relative_descent(
            estimate, predicted_position_ned, visual_valid, loss_state, dt);
          if (descent_output.has_value() && predicted_position_ned.has_value()) {
            vertical_target_z =
              predicted_position_ned->z() - descent_output->height_reference_m;
          } else if (target_valid_) {
            vertical_target_z = target_z_;
          }
        } else if (final_descent_state) {
          final_descent_output = update_final_descent(estimate, visual_valid, dt);
          const bool terminal_stabilization_preload_state =
            terminal_contact_stabilization_enabled_ &&
            !terminal_contact_stabilization_shadow_only_ &&
            (state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
            state_ == LandingState::TOUCHDOWN_HOLD);
          if (state_ == LandingState::TOUCHDOWN_HOLD || terminal_stabilization_preload_state) {
            touchdown_hold_output = update_touchdown_hold(now, dt);
            if (touchdown_hold_output.has_value()) {
              vertical_target_z = touchdown_hold_output->vertical_target_z_ned_m;
            } else if (target_valid_) {
              vertical_target_z = target_z_;
            }
          } else if (final_descent_output.has_value() && predicted_position_ned.has_value()) {
            vertical_target_z =
              predicted_position_ned->z() -
              final_descent_output->relative_height_reference_m;
          } else if (target_valid_) {
            vertical_target_z = target_z_;
          }
        }

        std::optional<double> vertical_reference_velocity_ned_mps;
        if (descent_output.has_value()) {
          vertical_reference_velocity_ned_mps =
            descent_output->vertical_reference_velocity_ned_mps;
        } else if (final_descent_output.has_value()) {
          vertical_reference_velocity_ned_mps =
            final_descent_output->vertical_reference_velocity_ned_mps;
        }
        if (vertical_velocity_feedforward_enabled_) {
          if (touchdown_hold_output.has_value() &&
            touchdown_hold_output->deck_vertical_velocity_ned_mps.has_value())
          {
            const double requested_down_velocity_mps =
              vertical_velocity_feedforward_gain_ *
              *touchdown_hold_output->deck_vertical_velocity_ned_mps;
            set_vertical_velocity_feedforward(std::clamp(
              requested_down_velocity_mps,
              -vertical_velocity_feedforward_max_mps_,
              vertical_velocity_feedforward_max_mps_));
          } else if (vertical_reference_velocity_ned_mps.has_value() &&
            state_ != LandingState::TOUCHDOWN_HOLD)
          {
            const auto vertical_estimate = predicted_vertical_state(now);
            if (vertical_estimate.has_value()) {
              const double requested_down_velocity_mps =
                vertical_velocity_feedforward_gain_ *
                vertical_estimate->deck_vertical_velocity_ned_mps +
                *vertical_reference_velocity_ned_mps;
              set_vertical_velocity_feedforward(std::clamp(
                requested_down_velocity_mps,
                -vertical_velocity_feedforward_max_mps_,
                vertical_velocity_feedforward_max_mps_));
            }
          }
        }

        bool relative_mpc_acceleration_only_active = false;
        const TrackingControlMode tracking_mode = tracking_controller_->mode();
        const bool relative_mpc_family =
          tracking_mode == TrackingControlMode::kRelativeMpc ||
          tracking_mode == TrackingControlMode::kRelativeMpcAccelerationOnlyXy ||
          tracking_mode == TrackingControlMode::kPredictionInformedReferenceMpc;
        if ((fixed_lag_innovation_mpc_shadow_enabled_ ||
          fixed_lag_innovation_mpc_control_authority_enabled_) && !relative_mpc_family)
        {
          reset_fixed_lag_innovation_mpc_shadow_solver();
          if (fixed_lag_innovation_mpc_shadow_enabled_) {
            std_msgs::msg::String shadow_status_msg;
            shadow_status_msg.data = "NOT_SOLVED_NON_RELATIVE_MPC_MODE";
            fixed_lag_innovation_shadow_status_pub_->publish(shadow_status_msg);
          }
        }
        if (relative_mpc_family) {
          const bool terminal_phase =
            state_ == LandingState::FINAL_DESCENT ||
            state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
            state_ == LandingState::TOUCHDOWN_HOLD;
          RelativeMpcInput mpc_input;
          mpc_input.previous_control_xy = last_relative_mpc_control_xy_;
          mpc_input.dt_s = dt;
          if (estimate.has_value() && uav_velocity_xy.has_value()) {
            mpc_input.relative_state.head<2>() =
              estimate->position_ned.head<2>() -
              Eigen::Vector2d{local_position_.x, local_position_.y};
            mpc_input.relative_state.tail<2>() =
              estimate->velocity_ned.head<2>() - *uav_velocity_xy;
            mpc_input.deck_velocity_xy = estimate->velocity_ned.head<2>();
            mpc_input.deck_acceleration_xy = relative_mpc_use_deck_acceleration_disturbance_ ?
              command->estimated_deck_acceleration_xy : std::nullopt;
          } else {
            mpc_input.relative_state.x() = std::numeric_limits<double>::quiet_NaN();
          }

          if (terminal_phase) {
            relative_mpc_result_ = RelativeMpcResult{};
            relative_mpc_result_.status = RelativeMpcStatus::kTerminalPhaseDisengaged;
            relative_mpc_result_.solver_status = relative_mpc_status_name(
              relative_mpc_result_.status);
            relative_mpc_result_.fallback_reason = "terminal_rule_based_tracking";
            relative_mpc_result_.fallback_required = false;
            relative_mpc_result_.current_relative_state =
              mpc_input.relative_state.allFinite() ?
              mpc_input.relative_state : Eigen::Vector4d::Zero();
            relative_mpc_debug_valid_ = true;
            last_relative_mpc_control_xy_.setZero();
            if (relative_mpc_controller_) {
              relative_mpc_controller_->reset();
            }
            if (rule_based_command.has_value()) {
              horizontal_command = &*rule_based_command;
            }
          } else {
            relative_mpc_result_ = relative_mpc_controller_ ?
              relative_mpc_controller_->solve(mpc_input) : RelativeMpcResult{};
            const RelativeMpcResult production_mpc_result = relative_mpc_result_;
            bool candidate_contract_valid = false;
            bool candidate_active = false;
            if (fixed_lag_innovation_mpc_shadow_enabled_ ||
              fixed_lag_innovation_mpc_control_authority_enabled_)
            {
              update_fixed_lag_innovation_mpc_shadow(
                now, terminal_phase, tracking_mode, mpc_input);
              const bool candidate_result_finite =
                std::isfinite(fixed_lag_innovation_shadow_mpc_result_.solve_time_ms) &&
                fixed_lag_innovation_shadow_mpc_result_.first_control_xy.allFinite();
              if (fixed_lag_innovation_shadow_mpc_result_.success && candidate_result_finite) {
                const Eigen::Vector2d candidate_delta =
                  fixed_lag_innovation_shadow_mpc_result_.first_control_xy -
                  mpc_input.previous_control_xy;
                constexpr double kControlContractTolerance = 1.0e-9;
                candidate_contract_valid =
                  fixed_lag_innovation_shadow_mpc_result_.first_control_xy.cwiseAbs().maxCoeff() <=
                  relative_mpc_maximum_acceleration_mps2_ + kControlContractTolerance &&
                  candidate_delta.cwiseAbs().maxCoeff() <=
                  relative_mpc_maximum_acceleration_increment_mps2_ +
                  kControlContractTolerance;
              }
              candidate_active =
                fixed_lag_innovation_mpc_control_authority_enabled_ &&
                production_mpc_result.success &&
                production_mpc_result.first_control_xy.allFinite() &&
                fixed_lag_innovation_shadow_query_.valid &&
                candidate_contract_valid;
              if (candidate_active) {
                relative_mpc_result_ = fixed_lag_innovation_shadow_mpc_result_;
              }
            }
            relative_mpc_debug_valid_ = true;
            const bool acceleration_allowed =
              RelativeMpcController::acceleration_feedforward_allowed(
              relative_mpc_result_.success &&
              relative_mpc_result_.first_control_xy.allFinite(),
              terminal_phase);
            if (acceleration_allowed) {
              set_horizontal_acceleration_feedforward(
                relative_mpc_acceleration_feedforward_scale_ *
                relative_mpc_result_.first_control_xy.x(),
                relative_mpc_acceleration_feedforward_scale_ *
                relative_mpc_result_.first_control_xy.y());
              last_relative_mpc_control_xy_ = relative_mpc_result_.first_control_xy;
              relative_mpc_acceleration_only_active =
                tracking_mode == TrackingControlMode::kRelativeMpcAccelerationOnlyXy;
            } else {
              ++relative_mpc_fallback_count_;
              last_relative_mpc_control_xy_.setZero();
              if (relative_mpc_controller_) {
                relative_mpc_controller_->reset();
              }
              if (fixed_lag_innovation_mpc_control_authority_enabled_) {
                reset_fixed_lag_innovation_mpc_shadow_solver();
              }
              if (rule_based_command.has_value()) {
                horizontal_command = &*rule_based_command;
              }
              RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "RELATIVE_MPC fallback to adaptive rule-based tracking: %s",
                relative_mpc_result_.fallback_reason.c_str());
            }
            if (fixed_lag_innovation_mpc_control_authority_enabled_) {
              const Eigen::Vector2d selected_control_xy =
                acceleration_allowed ? relative_mpc_result_.first_control_xy :
                Eigen::Vector2d::Zero();
              publish_fixed_lag_innovation_mpc_control_authority(
                now, terminal_phase, tracking_mode, mpc_input, production_mpc_result,
                candidate_contract_valid, candidate_active, selected_control_xy);
            }
          }
        }

        horizontal_position_setpoint_enabled_ =
          relative_mpc_acceleration_only_active ? false :
          horizontal_command->horizontal_position_setpoint_enabled;
        horizontal_velocity_setpoint_enabled_ = !relative_mpc_acceleration_only_active;
        Eigen::Vector2d horizontal_target_xy = horizontal_command->position_target_xy;
        if (!update_terminal_contact_stabilization(
            now, dt, estimate, uav_velocity_xy, horizontal_target_xy))
        {
          transition_to(
            LandingState::RECOVER_CLIMB,
            "terminal stabilization attitude safety monitor requested recovery");
          break;
        }
        set_target(
          horizontal_target_xy.x(),
          horizontal_target_xy.y(),
          vertical_target_z,
          current_yaw_);
        // Nominal RELATIVE_MPC uses pure deck-velocity feedforward plus bounded acceleration.
        // Solver failures and contact-sensitive phases select the continuously updated adaptive rule-based tracking
        // command, while the vertical reference and landing state machine remain unchanged.
        if (horizontal_velocity_setpoint_enabled_ &&
          horizontal_command->velocity_feedforward_xy.has_value())
        {
          Eigen::Vector2d commanded_velocity = *horizontal_command->velocity_feedforward_xy;
          const bool gnss_capture_damping_active =
            tracking_gnss_capture_damping_enabled_ &&
            tracking_controller_->mode() == TrackingControlMode::kPredictionInformedReferenceMpc &&
            state_ == LandingState::WAIT_LANDING_WINDOW &&
            landing_window_result_valid_ &&
            landing_window_result_.reject_reasons == 0U &&
            fresh_gnss_deck_velocity_xy.has_value() &&
            uav_velocity_xy.has_value();
          if (gnss_capture_damping_active) {
            const Eigen::Vector2d relative_velocity =
              *fresh_gnss_deck_velocity_xy - *uav_velocity_xy;
            const double relative_speed = relative_velocity.norm();
            if (std::isfinite(relative_speed) &&
              relative_speed <= tracking_gnss_capture_max_relative_speed_mps_)
            {
              Eigen::Vector2d extra_velocity =
                tracking_gnss_capture_damping_gain_ * relative_velocity;
              const double extra_norm = extra_velocity.norm();
              if (extra_norm > tracking_gnss_capture_max_extra_velocity_mps_ && extra_norm > 0.0) {
                extra_velocity *= tracking_gnss_capture_max_extra_velocity_mps_ / extra_norm;
              }
              commanded_velocity += extra_velocity;
            }
          }
          const double commanded_norm = commanded_velocity.norm();
          if (commanded_norm > tracking_max_velocity_feedforward_mps_ && commanded_norm > 0.0) {
            commanded_velocity *= tracking_max_velocity_feedforward_mps_ / commanded_norm;
          }
          set_velocity_feedforward(commanded_velocity.x(), commanded_velocity.y());
        }
        set_adaptive_tracking_debug(
          horizontal_command->effective_relative_velocity_gain,
          horizontal_command->estimated_deck_acceleration_xy);

        if (state_ == LandingState::TRACK_TARGET) {
          transition_to(
            LandingState::WAIT_LANDING_WINDOW,
            "visual tracking command is valid; begin landing-window evaluation");
        } else if (may_start_descent && descent_output.has_value()) {
          transition_to(
            LandingState::DESCEND,
            "landing window opened and relative descent is explicitly enabled");
        } else if (state_ == LandingState::DESCEND && descent_output.has_value()) {
          if (descent_output->phase == RelativeDescentPhase::kTestHeightHold) {
            transition_to(
              LandingState::TEST_HEIGHT_HOLD,
              "minimum relative descent test height reached");
          } else if (descent_output->phase == RelativeDescentPhase::kRecovering) {
            transition_to(
              LandingState::RECOVER_CLIMB,
              "relative descent controller requested recovery climb");
          }
        } else if (state_ == LandingState::TEST_HEIGHT_HOLD &&
          final_descent_enabled_ &&
          descent_output.has_value() &&
          descent_output->phase == RelativeDescentPhase::kTestHeightHold &&
          landing_window_result_valid_ && landing_window_result_.window_open)
        {
          transition_to(
            LandingState::FINAL_DESCENT,
            "final descent is explicitly enabled at the relative descent test height");
        } else if (state_ == LandingState::TEST_HEIGHT_HOLD &&
          descent_output.has_value() &&
          descent_output->phase == RelativeDescentPhase::kRecovering)
        {
          transition_to(
            LandingState::RECOVER_CLIMB,
            "landing window became unsafe at the test height");
        } else if (state_ == LandingState::FINAL_DESCENT &&
          final_descent_output.has_value())
        {
          if (final_descent_output->phase == FinalDescentPhase::kCandidateHold) {
            transition_to(
              LandingState::TOUCHDOWN_CANDIDATE_HOLD,
              "touchdown candidate detected; freeze final descent reference");
          } else if (
            final_descent_output->phase == FinalDescentPhase::kTouchdownHold)
          {
            transition_to(
              LandingState::TOUCHDOWN_HOLD,
              "touchdown confirmation latched");
          } else if (
            final_descent_output->phase == FinalDescentPhase::kRecoveryRequested)
          {
            transition_to(
              LandingState::RECOVER_CLIMB,
              "final descent requested recovery");
          }
        } else if (state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD &&
          final_descent_output.has_value())
        {
          if (final_descent_output->phase == FinalDescentPhase::kTouchdownHold) {
            transition_to(
              LandingState::TOUCHDOWN_HOLD,
              "touchdown candidate satisfied confirmation duration");
          } else if (final_descent_output->phase == FinalDescentPhase::kDescending) {
            transition_to(
              LandingState::FINAL_DESCENT,
              "touchdown candidate cleared; resume final descent");
          } else if (
            final_descent_output->phase == FinalDescentPhase::kRecoveryRequested)
          {
            transition_to(
              LandingState::RECOVER_CLIMB,
              "touchdown candidate became unsafe; recover climb");
          }
        } else if (state_ == LandingState::RECOVER_CLIMB &&
          descent_output.has_value() &&
          descent_output->phase == RelativeDescentPhase::kPaused &&
          descent_output->height_reference_m >= descent_recovery_height_m_)
        {
          transition_to(
            LandingState::WAIT_LANDING_WINDOW,
            "recovery height reached; wait for a new landing window");
        }
        break;
      }

    case LandingState::RECOVER_TO_GNSS:
      {
        if (!gnss_guidance_->ready(now.seconds())) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS is unavailable during visual recovery");
          break;
        }

        const auto estimate = gnss_guidance_->estimate(now.seconds());
        if (!estimate.has_value()) {
          transition_to(
            LandingState::WAIT_DECK_GNSS,
            "deck GNSS estimate unavailable during visual recovery");
          break;
        }

        const Eigen::Vector2d current_target = target_valid_ ?
          Eigen::Vector2d{target_x_, target_y_} :
          Eigen::Vector2d{local_position_.x, local_position_.y};
        const auto limited_target = gnss_guidance_->limit_target_xy(
          current_target, estimate->position_ned.head<2>(), dt);
        if (!limited_target.has_value()) {
          transition_to(LandingState::ABORT, "invalid GNSS recovery target");
          break;
        }
        set_target(
          limited_target->x(),
          limited_target->y(),
          -rendezvous_altitude_m_,
          current_yaw_);

        const double horizontal_distance = std::hypot(
          local_position_.x - estimate->position_ned.x(),
          local_position_.y - estimate->position_ned.y());
        const double vertical_error =
          std::abs(local_position_.z + rendezvous_altitude_m_);
        transition_to(
          horizontal_distance <= rendezvous_radius_m_ &&
          vertical_error <= search_z_threshold_ ?
          LandingState::ACQUIRE_ARUCO : LandingState::RENDEZVOUS_GNSS,
          "GNSS recovery target is valid; resume coarse guidance");
        break;
      }

    case LandingState::GOTO_ARUCO_AREA:
      {
        const double dx = local_position_.x - search_x_;
        const double dy = local_position_.y - search_y_;
        const double horizontal_distance = std::hypot(dx, dy);
        const double vertical_error = std::abs(local_position_.z + search_alt_);

        if (horizontal_distance <= search_xy_threshold_ &&
          vertical_error <= search_z_threshold_)
        {
          transition_to(
            LandingState::WAIT_ARUCO,
            "legacy fixed search point reached");
        }
        break;
      }

    case LandingState::WAIT_ARUCO:
      if (marker_is_fresh(now) && stable_visible_count_ >= stable_detect_count_) {
        last_marker_seen_time_ = now;
        have_last_marker_seen_time_ = true;
        transition_to(
          LandingState::CENTER_ABOVE_MARKER,
          "legacy ArUco visibility became stable");
      }
      break;

    case LandingState::CENTER_ABOVE_MARKER:
      if (marker_is_fresh(now)) {
        last_marker_seen_time_ = now;
        have_last_marker_seen_time_ = true;

        double error_north = 0.0;
        double error_east = 0.0;
        if (compute_local_marker_error(error_north, error_east)) {
          set_target(
            local_position_.x +
            std::clamp(error_north, -max_xy_step_, max_xy_step_),
            local_position_.y +
            std::clamp(error_east, -max_xy_step_, max_xy_step_),
            local_position_.z,
            current_yaw_);

          if (std::hypot(error_north, error_east) < center_xy_threshold_) {
            transition_to(
              LandingState::DESCEND_WITH_TRACKING,
              "legacy horizontal centering threshold satisfied");
          }
        }
      } else {
        const auto marker_lost_elapsed_s =
          have_last_marker_seen_time_ ?
          elapsed_seconds_same_clock(now, last_marker_seen_time_) : std::nullopt;
        if (
          have_last_marker_seen_time_ &&
          (!marker_lost_elapsed_s.has_value() ||
          *marker_lost_elapsed_s > marker_lost_timeout_))
        {
          transition_to(
            LandingState::WAIT_ARUCO,
            "legacy ArUco lost during centering");
        }
      }
      break;

    case LandingState::DESCEND_WITH_TRACKING:
      if (local_position_.z >= -final_alt_) {
        transition_to(
          LandingState::FINAL_LAND,
          "legacy final altitude reached");
        break;
      }

      if (marker_is_fresh(now)) {
        last_marker_seen_time_ = now;
        have_last_marker_seen_time_ = true;

        double error_north = 0.0;
        double error_east = 0.0;
        if (compute_local_marker_error(error_north, error_east)) {
          const double next_z = std::min(
            target_z_ + max_descent_rate_ * dt,
            0.0);
          set_target(
            local_position_.x +
            std::clamp(error_north, -max_xy_step_, max_xy_step_),
            local_position_.y +
            std::clamp(error_east, -max_xy_step_, max_xy_step_),
            next_z,
            current_yaw_);
        }
      } else {
        const auto marker_lost_elapsed_s =
          have_last_marker_seen_time_ ?
          elapsed_seconds_same_clock(now, last_marker_seen_time_) : std::nullopt;
        if (
          have_last_marker_seen_time_ &&
          (!marker_lost_elapsed_s.has_value() ||
          *marker_lost_elapsed_s > marker_lost_timeout_))
        {
          transition_to(
            LandingState::ABORT,
            "legacy ArUco lost during descent");
        }
      }
      break;

    case LandingState::FINAL_LAND:
      if (enable_auto_land_ && !final_land_command_sent_) {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        final_land_command_sent_ = true;
      }
      transition_to(
        LandingState::DONE,
        "legacy final land action completed");
      break;

    case LandingState::DONE:
    case LandingState::ABORT:
      break;
  }
}

void Px4ArucoLandingNode::transition_to(
  LandingState new_state,
  const char * reason)
{
  if (state_ == new_state) {
    return;
  }

  const LandingState previous_state = state_;
  RCLCPP_INFO(
    get_logger(),
    "Landing state: %s -> %s; reason: %s",
    state_name(previous_state),
    state_name(new_state),
    reason);
  state_ = new_state;

  const auto is_visual_tracking_state = [](LandingState state) {
      return state == LandingState::TRACK_TARGET ||
             state == LandingState::WAIT_LANDING_WINDOW ||
             state == LandingState::DESCEND ||
             state == LandingState::TEST_HEIGHT_HOLD ||
             state == LandingState::FINAL_DESCENT ||
             state == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
             state == LandingState::TOUCHDOWN_HOLD ||
             state == LandingState::RECOVER_CLIMB;
    };
  const auto is_final_descent_state = [](LandingState state) {
      return state == LandingState::FINAL_DESCENT ||
             state == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
             state == LandingState::TOUCHDOWN_HOLD;
    };
  const bool preserve_visual_tracking_history =
    is_visual_tracking_state(previous_state) && is_visual_tracking_state(new_state);
  if (!preserve_visual_tracking_history) {
    clear_velocity_feedforward();
    tracking_controller_->reset();
    if (rule_based_fallback_controller_) {
      rule_based_fallback_controller_->reset();
    }
    if (relative_mpc_controller_) {
      relative_mpc_controller_->reset();
    }
    last_relative_mpc_control_xy_.setZero();
    relative_mpc_debug_valid_ = false;
    relative_descent_controller_->reset();
    relative_descent_debug_valid_ = false;
  }
  if (is_final_descent_state(previous_state) && !is_final_descent_state(new_state)) {
    final_descent_controller_->reset();
    final_descent_debug_valid_ = false;
    touchdown_hold_controller_->reset();
    touchdown_hold_debug_valid_ = false;
  }
  const bool terminal_safe_reset =
    new_state == LandingState::RECOVER_CLIMB ||
    new_state == LandingState::RECOVER_TO_GNSS ||
    new_state == LandingState::ABORT ||
    new_state == LandingState::DONE;
  if (terminal_safe_reset) {
    terminal_normal_stabilizer_->reset();
    terminal_compliance_controller_->reset();
    terminal_attitude_safety_monitor_->reset();
    terminal_rehearsal_elapsed_s_ = 0.0;
    terminal_stabilization_applied_ = false;
    terminal_combined_acceleration_valid_ = false;
    terminal_base_acceleration_ff_xy_.setZero();
    terminal_combined_acceleration_ff_xy_.setZero();
    clear_velocity_feedforward();
  }

  switch (state_) {
    case LandingState::OFFBOARD_PRE_STREAM:
      prestream_setpoint_count_ = 0;
      set_target(
        takeoff_start_x_,
        takeoff_start_y_,
        local_position_.z,
        initial_yaw_);
      break;

    case LandingState::ARM_AND_TAKEOFF:
      set_target(
        takeoff_start_x_,
        takeoff_start_y_,
        -takeoff_alt_,
        initial_yaw_);
      break;

    case LandingState::WAIT_DECK_GNSS:
      stable_visible_count_ = 0;
      have_aruco_visible_since_ = false;
      have_search_pattern_start_time_ = false;
      have_marker_pose_ned_ = false;
      have_last_aruco_sample_stamp_ = false;
      have_estimator_measurement_receipt_time_ = false;
      vertical_state_measurement_valid_ = false;
      raw_relative_height_valid_ = false;
      have_estimated_deck_attitude_ = false;
      have_shadow_deck_attitude_ = false;
      have_previous_deck_normal_ = false;
      previous_deck_normal_marker_id_ = -1;
      marker_normal_valid_mask_ = 0U;
      visual_guidance_->reset();
      target_state_estimator_->reset();
      fixed_lag_innovation_reconstruction_->reset();
      deck_motion_estimator_->reset();
      deck_motion_shadow_status_ = "NOT_INITIALIZED";
      vertical_state_estimator_->reset();
      touchdown_detector_->reset();
      touchdown_result_valid_ = false;
      final_descent_controller_->reset();
      final_descent_debug_valid_ = false;
      touchdown_hold_controller_->reset();
      touchdown_hold_debug_valid_ = false;
      deck_attitude_estimator_->reset();
      deck_plane_shadow_attitude_estimator_->reset();
      landing_window_->reset();
      landing_window_result_valid_ = false;
      set_target(
        local_position_.x,
        local_position_.y,
        -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::RENDEZVOUS_GNSS:
      set_target(
        target_valid_ ? target_x_ : local_position_.x,
        target_valid_ ? target_y_ : local_position_.y,
        -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::ACQUIRE_ARUCO:
      search_pattern_start_time_ = get_clock()->now();
      have_search_pattern_start_time_ = true;
      stable_visible_count_ = 0;
      have_aruco_visible_since_ = false;
      have_marker_pose_ned_ = false;
      have_last_aruco_sample_stamp_ = false;
      have_estimator_measurement_receipt_time_ = false;
      vertical_state_measurement_valid_ = false;
      raw_relative_height_valid_ = false;
      have_estimated_deck_attitude_ = false;
      have_shadow_deck_attitude_ = false;
      have_previous_deck_normal_ = false;
      previous_deck_normal_marker_id_ = -1;
      marker_normal_valid_mask_ = 0U;
      visual_guidance_->reset();
      target_state_estimator_->reset();
      fixed_lag_innovation_reconstruction_->reset();
      deck_motion_estimator_->reset();
      deck_motion_shadow_status_ = "NOT_INITIALIZED";
      vertical_state_estimator_->reset();
      touchdown_detector_->reset();
      touchdown_result_valid_ = false;
      final_descent_controller_->reset();
      final_descent_debug_valid_ = false;
      touchdown_hold_controller_->reset();
      touchdown_hold_debug_valid_ = false;
      deck_attitude_estimator_->reset();
      deck_plane_shadow_attitude_estimator_->reset();
      landing_window_->reset();
      landing_window_result_valid_ = false;
      set_target(
        target_valid_ ? target_x_ : local_position_.x,
        target_valid_ ? target_y_ : local_position_.y,
        -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::VISUAL_HANDOVER:
      handover_progress_s_ = 0.0;
      set_target(
        target_valid_ ? target_x_ : local_position_.x,
        target_valid_ ? target_y_ : local_position_.y,
        -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::TRACK_TARGET:
      landing_window_->reset();
      landing_window_result_valid_ = false;
      descent_reentry_locked_ = false;
      set_target(
        target_valid_ ? target_x_ : local_position_.x,
        target_valid_ ? target_y_ : local_position_.y,
        -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::WAIT_LANDING_WINDOW:
      landing_window_->reset();
      if (previous_state == LandingState::RECOVER_CLIMB) {
        descent_reentry_locked_ = true;
        RCLCPP_WARN(
          get_logger(),
          "Relative descent re-entry is locked after recovery; a new visual handover is required");
      } else {
        relative_descent_controller_->reset();
        relative_descent_debug_valid_ = false;
      }
      landing_window_result_valid_ = false;
      set_target(
        target_valid_ ? target_x_ : local_position_.x,
        target_valid_ ? target_y_ : local_position_.y,
        previous_state == LandingState::RECOVER_CLIMB && target_valid_ ?
        target_z_ : -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::DESCEND:
    case LandingState::TEST_HEIGHT_HOLD:
      break;

    case LandingState::FINAL_DESCENT:
      if (previous_state != LandingState::TOUCHDOWN_CANDIDATE_HOLD) {
        final_descent_controller_->reset();
        final_descent_debug_valid_ = false;
      }
      touchdown_hold_controller_->reset();
      touchdown_hold_debug_valid_ = false;
      break;

    case LandingState::TOUCHDOWN_CANDIDATE_HOLD:
      break;

    case LandingState::TOUCHDOWN_HOLD:
      if (!(terminal_contact_stabilization_enabled_ &&
        !terminal_contact_stabilization_shadow_only_ &&
        previous_state == LandingState::TOUCHDOWN_CANDIDATE_HOLD))
      {
        touchdown_hold_controller_->reset();
        touchdown_hold_debug_valid_ = false;
      }
      clear_velocity_feedforward();
      break;

    case LandingState::RECOVER_CLIMB:
      break;

    case LandingState::RECOVER_TO_GNSS:
      stable_visible_count_ = 0;
      have_aruco_visible_since_ = false;
      have_marker_pose_ned_ = false;
      have_last_aruco_sample_stamp_ = false;
      have_estimator_measurement_receipt_time_ = false;
      vertical_state_measurement_valid_ = false;
      raw_relative_height_valid_ = false;
      have_estimated_deck_attitude_ = false;
      have_shadow_deck_attitude_ = false;
      have_previous_deck_normal_ = false;
      previous_deck_normal_marker_id_ = -1;
      marker_normal_valid_mask_ = 0U;
      visual_guidance_->reset();
      target_state_estimator_->reset();
      fixed_lag_innovation_reconstruction_->reset();
      deck_motion_estimator_->reset();
      deck_motion_shadow_status_ = "NOT_INITIALIZED";
      vertical_state_estimator_->reset();
      deck_attitude_estimator_->reset();
      deck_plane_shadow_attitude_estimator_->reset();
      landing_window_->reset();
      landing_window_result_valid_ = false;
      set_target(
        target_valid_ ? target_x_ : local_position_.x,
        target_valid_ ? target_y_ : local_position_.y,
        -rendezvous_altitude_m_,
        current_yaw_);
      break;

    case LandingState::GOTO_ARUCO_AREA:
      set_target(search_x_, search_y_, -search_alt_, initial_yaw_);
      break;

    case LandingState::WAIT_ARUCO:
      stable_visible_count_ = 0;
      set_target(search_x_, search_y_, -search_alt_, current_yaw_);
      break;

    case LandingState::CENTER_ABOVE_MARKER:
    case LandingState::DESCEND_WITH_TRACKING:
      last_marker_seen_time_ = get_clock()->now();
      have_last_marker_seen_time_ = true;
      break;

    case LandingState::FINAL_LAND:
      final_land_command_sent_ = false;
      set_target(
        local_position_.x,
        local_position_.y,
        local_position_.z,
        current_yaw_);
      break;

    case LandingState::ABORT:
      have_estimator_measurement_receipt_time_ = false;
      vertical_state_measurement_valid_ = false;
      raw_relative_height_valid_ = false;
      have_estimated_deck_attitude_ = false;
      have_shadow_deck_attitude_ = false;
      have_previous_deck_normal_ = false;
      previous_deck_normal_marker_id_ = -1;
      marker_normal_valid_mask_ = 0U;
      target_state_estimator_->reset();
      fixed_lag_innovation_reconstruction_->reset();
      deck_motion_estimator_->reset();
      deck_motion_shadow_status_ = "NOT_INITIALIZED";
      vertical_state_estimator_->reset();
      deck_attitude_estimator_->reset();
      deck_plane_shadow_attitude_estimator_->reset();
      landing_window_->reset();
      landing_window_result_valid_ = false;
      set_target(
        local_position_.x,
        local_position_.y,
        -abort_hover_alt_,
        current_yaw_);
      break;

    case LandingState::INIT:
    case LandingState::WAIT_FOR_PX4:
    case LandingState::DONE:
      break;
  }
}

bool Px4ArucoLandingNode::px4_data_ready() const
{
  return have_vehicle_status_ &&
         have_local_position_ &&
         have_vehicle_odometry_ &&
         local_position_.xy_valid &&
         local_position_.z_valid &&
         std::isfinite(local_position_.x) &&
         std::isfinite(local_position_.y) &&
         std::isfinite(local_position_.z) &&
         vehicle_odometry_.pose_frame ==
         px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED &&
         quaternion_is_valid(vehicle_odometry_.q.data());
}

bool Px4ArucoLandingNode::marker_is_fresh(const rclcpp::Time & now) const
{
  if (!aruco_visible_ || !have_aruco_pose_) {
    return false;
  }

  const auto pose_age_s = elapsed_seconds_same_clock(now, last_aruco_pose_time_);
  const auto visible_age_s = elapsed_seconds_same_clock(now, last_aruco_visible_time_);
  return pose_age_s.has_value() && visible_age_s.has_value() &&
         *pose_age_s >= 0.0 && *pose_age_s <= aruco_pose_timeout_ &&
         *visible_age_s >= 0.0 && *visible_age_s <= aruco_pose_timeout_ &&
         std::isfinite(aruco_pose_.pose.position.x) &&
         std::isfinite(aruco_pose_.pose.position.y);
}

bool Px4ArucoLandingNode::marker_is_stably_visible(const rclcpp::Time & now) const
{
  if (!marker_is_fresh(now) || !have_aruco_visible_since_) {
    return false;
  }

  const auto visible_duration_s = elapsed_seconds_same_clock(now, aruco_visible_since_);
  return visible_duration_s.has_value() &&
         *visible_duration_s >= aruco_acquire_duration_s_;
}

bool Px4ArucoLandingNode::should_retry_command(const rclcpp::Time & now) const
{
  if (!have_last_command_time_) {
    return true;
  }

  const auto elapsed_s = elapsed_seconds_same_clock(now, last_command_time_);
  return !elapsed_s.has_value() || *elapsed_s >= command_retry_interval_;
}

std::optional<Px4RosTimeMapping> Px4ArucoLandingNode::update_px4_to_ros_time_offset(
  const px4_msgs::msg::VehicleOdometry & odometry,
  const rclcpp::Time & receipt_time)
{
  const uint64_t sample_timestamp_us =
    odometry.timestamp_sample > 0U ? odometry.timestamp_sample : odometry.timestamp;
  const uint64_t sync_timestamp_us =
    odometry.timestamp > 0U ? odometry.timestamp : sample_timestamp_us;
  const auto mapping = px4_ros_time_mapper_->update(
    sample_timestamp_us, sync_timestamp_us, receipt_time.seconds());
  if (mapping.has_value() && mapping->history_reset_required) {
    // mapper 检测到 ROS/PX4 回退或大 offset 跳变时，旧历史属于不同时间映射域。
    vehicle_pose_history_->reset();
  }
  return mapping;
}

bool Px4ArucoLandingNode::compute_marker_pose_ned(
  double image_sample_time_s,
  Pose3d & marker_pose_ned) const
{
  if (!have_aruco_pose_ || !std::isfinite(image_sample_time_s)) {
    return false;
  }

  const auto local_body_pose = vehicle_pose_history_->lookup(image_sample_time_s);
  if (!local_body_pose.has_value()) {
    return false;
  }

  const Pose3d camera_marker_pose{
    Eigen::Vector3d{
      aruco_pose_.pose.position.x,
      aruco_pose_.pose.position.y,
      aruco_pose_.pose.position.z},
    Eigen::Quaterniond{
      aruco_pose_.pose.orientation.w,
      aruco_pose_.pose.orientation.x,
      aruco_pose_.pose.orientation.y,
      aruco_pose_.pose.orientation.z}};

  const auto transformed = transform_marker_to_local_ned(
    *local_body_pose,
    PoseReferenceFrame::kLocalNed,
    body_camera_pose_,
    camera_marker_pose);
  if (!transformed.has_value()) {
    return false;
  }
  marker_pose_ned = *transformed;
  return true;
}

bool Px4ArucoLandingNode::compute_relative_deck_pose_ned(
  double image_sample_time_s,
  Pose3d & relative_deck_pose_ned,
  Eigen::Vector3d & uav_velocity_ned_mps) const
{
  if (!have_aruco_pose_ || !std::isfinite(image_sample_time_s)) {
    return false;
  }

  const auto local_body_state = vehicle_pose_history_->lookup_state(image_sample_time_s);
  if (!local_body_state.has_value() || !local_body_state->velocity_valid) {
    return false;
  }

  const Pose3d camera_marker_pose{
    Eigen::Vector3d{
      aruco_pose_.pose.position.x,
      aruco_pose_.pose.position.y,
      aruco_pose_.pose.position.z},
    Eigen::Quaterniond{
      aruco_pose_.pose.orientation.w,
      aruco_pose_.pose.orientation.x,
      aruco_pose_.pose.orientation.y,
      aruco_pose_.pose.orientation.z}};
  const auto transformed = transform_marker_to_uav_centered_ned(
    local_body_state->pose.rotation, body_camera_pose_, camera_marker_pose);
  if (!transformed.has_value()) {
    return false;
  }
  relative_deck_pose_ned = *transformed;
  uav_velocity_ned_mps = local_body_state->velocity_ned_mps;
  return true;
}

bool Px4ArucoLandingNode::compute_local_marker_error(
  double & error_north,
  double & error_east) const
{
  if (!have_aruco_pose_ || !quaternion_is_valid(vehicle_odometry_.q.data())) {
    return false;
  }

  const double body_forward =
    camera_y_to_body_x_sign_ * aruco_pose_.pose.position.y;
  const double body_right =
    camera_x_to_body_y_sign_ * aruco_pose_.pose.position.x;
  const double cos_yaw = std::cos(current_yaw_);
  const double sin_yaw = std::sin(current_yaw_);

  error_north = cos_yaw * body_forward - sin_yaw * body_right;
  error_east = sin_yaw * body_forward + cos_yaw * body_right;
  return std::isfinite(error_north) && std::isfinite(error_east);
}

void Px4ArucoLandingNode::update_estimated_deck_attitude(
  const Eigen::Quaterniond & marker_to_ned_rotation,
  const rclcpp::Time & sample_time)
{
  const auto estimate = deck_attitude_estimator_->update(marker_to_ned_rotation);
  const auto shadow_estimate =
    deck_plane_shadow_attitude_estimator_->update(marker_to_ned_rotation);
  if (!estimate.has_value() || !shadow_estimate.has_value()) {
    have_estimated_deck_attitude_ = false;
    have_shadow_deck_attitude_ = false;
    deck_normal_rate_valid_ = false;
    marker_switch_normal_jump_valid_ = false;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejected Marker attitude because its upward normal is invalid or flipped");
    return;
  }

  deck_normal_rate_valid_ = false;
  // Marker 切换是低频离散事件，而视觉回调可能快于 20 Hz 诊断发布。
  // 不在普通同-ID 样本上清除此标志；由发布函数在成功发布后消费，避免
  // 合法跳变证据在两个控制周期之间丢失。
  const int32_t current_marker_id =
    have_aruco_id_ && aruco_id_ >= 0 && aruco_id_ < 4 ? aruco_id_ : -1;
  if (have_previous_deck_normal_) {
    const double normal_dot = std::clamp(
      previous_deck_normal_ned_.dot(shadow_estimate->upward_normal_ned), -1.0, 1.0);
    const double normal_jump_deg = std::acos(normal_dot) / kDegreesToRadians;
    const auto dt_s =
      elapsed_seconds_same_clock(sample_time, previous_deck_normal_time_);
    if (std::isfinite(normal_jump_deg) && dt_s.has_value() && *dt_s > 0.0) {
      deck_normal_rate_degps_ = normal_jump_deg / *dt_s;
      deck_normal_rate_valid_ = std::isfinite(deck_normal_rate_degps_);
    }
    if (current_marker_id >= 0 && previous_deck_normal_marker_id_ >= 0 &&
      current_marker_id != previous_deck_normal_marker_id_)
    {
      marker_switch_normal_jump_deg_ = normal_jump_deg;
      marker_switch_normal_jump_valid_ = std::isfinite(marker_switch_normal_jump_deg_);
    }
  }

  if (current_marker_id >= 0) {
    marker_normal_ned_by_id_[static_cast<std::size_t>(current_marker_id)] =
      shadow_estimate->upward_normal_ned;
    marker_normal_valid_mask_ |= (1U << static_cast<std::uint32_t>(current_marker_id));
  }

  previous_deck_normal_ned_ = shadow_estimate->upward_normal_ned;
  previous_deck_normal_time_ = sample_time;
  previous_deck_normal_marker_id_ = current_marker_id;
  have_previous_deck_normal_ = true;
  estimated_deck_attitude_ = *estimate;
  shadow_deck_attitude_ = *shadow_estimate;
  last_estimated_deck_attitude_time_ = sample_time;
  have_estimated_deck_attitude_ = true;
  have_shadow_deck_attitude_ = true;
}

void Px4ArucoLandingNode::update_deck_plane_geometry_shadow(const rclcpp::Time & now)
{
  deck_plane_geometry_result_ = DeckPlaneGeometryResult{};
  if (!deck_plane_geometry_enabled_) {
    deck_plane_geometry_status_ = "DISABLED";
    return;
  }
  if (!deck_plane_geometry_shadow_only_) {
    deck_plane_geometry_status_ = "INVALID: shadow_only safety gate is false";
    return;
  }
  if (!have_deck_plane_geometry_sample_ || !have_shadow_deck_attitude_) {
    deck_plane_geometry_status_ = "INVALID: synchronized visual pose or deck normal unavailable";
    return;
  }

  const auto sample_age_s =
    elapsed_seconds_same_clock(now, last_deck_plane_geometry_sample_time_);
  if (!sample_age_s.has_value() || *sample_age_s < 0.0 ||
    *sample_age_s > estimator_output_timeout_s_)
  {
    deck_plane_geometry_status_ = "INVALID: synchronized visual geometry sample is stale";
    return;
  }

  DeckPlaneGeometryInput input;
  input.uav_reference_position_ned_m = deck_plane_geometry_sample_body_pose_.translation;
  input.body_frd_to_ned = deck_plane_geometry_sample_body_pose_.rotation;
  input.upward_normal_ned = shadow_deck_attitude_.upward_normal_ned;
  input.deck_reference_position_ned_m = deck_plane_geometry_sample_deck_position_ned_m_;

  double applied_marker_plane_offset_m = 0.0;
  if (deck_plane_geometry_apply_marker_plane_offset_) {
    if (deck_plane_geometry_sample_marker_id_ < 0 ||
      deck_plane_geometry_sample_marker_id_ >= 4)
    {
      deck_plane_geometry_status_ =
        "INVALID: sampled active Marker ID required for collision-plane offset correction";
      return;
    }
    applied_marker_plane_offset_m = deck_plane_geometry_marker_plane_offsets_m_[
      static_cast<std::size_t>(deck_plane_geometry_sample_marker_id_)];
    input.deck_reference_position_ned_m -=
      applied_marker_plane_offset_m * input.upward_normal_ned;
  }

  for (std::size_t index = 0; index < input.contact_points_body_frd_m.size(); ++index) {
    input.contact_points_body_frd_m[index] = Eigen::Vector3d{
      deck_plane_geometry_contact_points_body_frd_m_[3 * index],
      deck_plane_geometry_contact_points_body_frd_m_[3 * index + 1],
      deck_plane_geometry_contact_points_body_frd_m_[3 * index + 2]};
  }

  if (local_position_.v_xy_valid && local_position_.v_z_valid &&
    std::isfinite(local_position_.vx) && std::isfinite(local_position_.vy) &&
    std::isfinite(local_position_.vz))
  {
    input.uav_linear_velocity_ned_mps = Eigen::Vector3d{
      local_position_.vx, local_position_.vy, local_position_.vz};
  }

  const auto deck_estimate = target_state_estimator_->estimate();
  if (deck_estimate.has_value() && deck_estimate->velocity_ned.allFinite()) {
    input.deck_linear_velocity_ned_mps = deck_estimate->velocity_ned;
  }

  const Eigen::Vector3d uav_angular_velocity_body_frd{
    vehicle_odometry_.angular_velocity[0],
    vehicle_odometry_.angular_velocity[1],
    vehicle_odometry_.angular_velocity[2]};
  if (uav_angular_velocity_body_frd.allFinite()) {
    input.uav_angular_velocity_body_frd_radps = uav_angular_velocity_body_frd;
  }
  // deck-geometry shadow 不在线估计甲板角速度，也不以零值冒充；端点动态速度因此显式无效。

  deck_plane_geometry_result_ = DeckPlaneGeometry::compute(
    input,
    {deck_plane_geometry_minimum_normal_norm_,
      deck_plane_geometry_minimum_upward_component_});
  if (!deck_plane_geometry_result_.valid) {
    deck_plane_geometry_status_ =
      "INVALID: " + deck_plane_geometry_result_.failure_reason;
    return;
  }

  std::ostringstream status;
  status << "OK_SHADOW marker_id=" << deck_plane_geometry_sample_marker_id_
         << " marker_plane_offset_m=" << applied_marker_plane_offset_m
         << " velocity=" << deck_plane_geometry_result_.output.velocity_status;
  deck_plane_geometry_status_ = status.str();
}

void Px4ArucoLandingNode::update_landing_window(
  const rclcpp::Time & now,
  bool visual_valid,
  double visual_age_s,
  const std::optional<TargetStateEstimate> & estimate,
  const std::optional<Eigen::Vector2d> & predicted_position_xy,
  const std::optional<Eigen::Vector2d> & uav_velocity_xy)
{
  LandingWindowInput input;
  input.visual_fresh = visual_valid;
  input.visual_age_s = visual_age_s;
  input.prediction_valid =
    predicted_position_xy.has_value() && predicted_position_xy->allFinite();
  input.now_s = now.seconds();

  const bool estimate_valid =
    estimate.has_value() &&
    estimate->position_ned.allFinite() &&
    estimate->velocity_ned.allFinite() &&
    estimate->covariance.allFinite() &&
    std::isfinite(estimate->sample_time_s);
  input.estimate_valid = estimate_valid;

  if (estimate_valid) {
    input.horizontal_error_m =
      (estimate->position_ned.head<2>() -
      Eigen::Vector2d{local_position_.x, local_position_.y}).norm();
    input.relative_height_m = estimate->position_ned.z() - local_position_.z;
    if (uav_velocity_xy.has_value() && uav_velocity_xy->allFinite()) {
      input.horizontal_relative_speed_mps =
        (estimate->velocity_ned.head<2>() - *uav_velocity_xy).norm();
    } else {
      input.horizontal_relative_speed_mps = std::numeric_limits<double>::infinity();
    }
  } else {
    input.horizontal_error_m = std::numeric_limits<double>::infinity();
    input.horizontal_relative_speed_mps = std::numeric_limits<double>::infinity();
    input.relative_height_m = std::numeric_limits<double>::quiet_NaN();
  }

  const auto attitude_age_s = have_estimated_deck_attitude_ ?
    elapsed_seconds_same_clock(now, last_estimated_deck_attitude_time_) : std::nullopt;
  const bool attitude_fresh =
    attitude_age_s.has_value() && *attitude_age_s >= 0.0 &&
    *attitude_age_s <= landing_window_max_visual_age_s_;
  if (attitude_fresh) {
    input.deck_roll_rad = estimated_deck_attitude_.roll_rad;
    input.deck_pitch_rad = estimated_deck_attitude_.pitch_rad;
  } else {
    input.deck_roll_rad = std::numeric_limits<double>::quiet_NaN();
    input.deck_pitch_rad = std::numeric_limits<double>::quiet_NaN();
  }

  landing_window_result_ = landing_window_->update(input);
  landing_window_result_valid_ = true;
}

std::optional<RelativeDescentOutput> Px4ArucoLandingNode::update_relative_descent(
  const std::optional<TargetStateEstimate> & estimate,
  const std::optional<Eigen::Vector3d> & predicted_position_ned,
  bool visual_valid,
  VisualLossState visual_loss_state,
  double dt)
{
  const bool estimate_valid =
    estimate.has_value() &&
    estimate->position_ned.allFinite() &&
    estimate->velocity_ned.allFinite();
  const bool prediction_valid =
    predicted_position_ned.has_value() && predicted_position_ned->allFinite();

  RelativeDescentInput input;
  input.vertical_reference_valid =
    estimate_valid && prediction_valid && std::isfinite(local_position_.z);
  if (estimate_valid && std::isfinite(local_position_.z)) {
    input.current_relative_height_m = estimate->position_ned.z() - local_position_.z;
  } else {
    input.current_relative_height_m = std::numeric_limits<double>::quiet_NaN();
  }
  input.window_open =
    landing_window_result_valid_ && landing_window_result_.window_open;

  const std::uint32_t hard_failure_mask =
    landing_window_reason_mask(LandingWindowRejectReason::kEstimateInvalid) |
    landing_window_reason_mask(LandingWindowRejectReason::kPredictionInvalid) |
    landing_window_reason_mask(LandingWindowRejectReason::kRelativeHeight) |
    landing_window_reason_mask(LandingWindowRejectReason::kInvalidTime);
  const bool hard_window_failure =
    !landing_window_result_valid_ ||
    (landing_window_result_.reject_reasons & hard_failure_mask) != 0U;
  const bool sustained_visual_loss =
    !visual_valid && visual_loss_state == VisualLossState::kShortLoss;
  input.severe_failure =
    state_ == LandingState::RECOVER_CLIMB ||
    sustained_visual_loss || hard_window_failure;
  input.dt_s = dt;

  const auto output = relative_descent_controller_->update(input);
  if (!output.has_value()) {
    relative_descent_debug_valid_ = false;
    return std::nullopt;
  }

  relative_height_m_ = input.current_relative_height_m;
  relative_height_reference_m_ = output->height_reference_m;
  relative_descent_phase_ = output->phase;
  relative_descent_debug_valid_ = true;
  return output;
}

std::optional<FinalDescentOutput> Px4ArucoLandingNode::update_final_descent(
  const std::optional<TargetStateEstimate> & estimate,
  bool visual_valid,
  double dt)
{
  const bool estimate_valid =
    estimate.has_value() &&
    estimate->position_ned.allFinite() &&
    estimate->velocity_ned.allFinite() &&
    std::isfinite(local_position_.z);

  FinalDescentInput input;
  input.current_relative_height_m = estimate_valid ?
    estimate->position_ned.z() - local_position_.z :
    std::numeric_limits<double>::quiet_NaN();
  input.current_reference_height_m = final_descent_controller_->initialized() ?
    final_descent_output_.relative_height_reference_m :
    relative_height_reference_m_;
  input.final_descent_authorized = final_descent_enabled_;
  input.vertical_reference_valid = estimate_valid && visual_valid;
  input.landing_window_open =
    landing_window_result_valid_ && landing_window_result_.window_open;
  const std::uint32_t relative_height_reject_mask =
    landing_window_reason_mask(LandingWindowRejectReason::kRelativeHeight);
  const bool terminal_window_conditions_safe =
    landing_window_result_valid_ &&
    (landing_window_result_.reject_reasons & ~relative_height_reject_mask) == 0U;
  input.terminal_descent_allowed =
    terminal_window_conditions_safe &&
    input.current_reference_height_m <= final_descent_terminal_entry_height_m_ &&
    input.current_relative_height_m <= final_descent_contact_slowdown_height_m_;
  input.touchdown_status = touchdown_result_valid_ ?
    touchdown_result_.status : TouchdownStatus::kInsufficientEvidence;
  input.dt_s = dt;

  const auto output = final_descent_controller_->update(input);
  if (!output.has_value()) {
    final_descent_debug_valid_ = false;
    return std::nullopt;
  }

  final_descent_output_ = *output;
  final_descent_debug_valid_ = true;
  relative_height_m_ = input.current_relative_height_m;
  relative_height_reference_m_ = output->relative_height_reference_m;
  return output;
}

std::optional<VerticalStateEstimate> Px4ArucoLandingNode::predicted_vertical_state(
  const rclcpp::Time & now,
  bool include_additional_prediction_horizon) const
{
  if (!vertical_state_estimator_enabled_ || !vertical_state_measurement_valid_) {
    return std::nullopt;
  }

  const double observation_age_s =
    now.seconds() - last_vertical_state_measurement_receipt_time_s_;
  if (!std::isfinite(observation_age_s) || observation_age_s < 0.0 ||
    observation_age_s > estimator_output_timeout_s_)
  {
    return std::nullopt;
  }

  const auto estimate = vertical_state_estimator_->estimate();
  if (!estimate.has_value()) {
    return std::nullopt;
  }

  const double state_age_s = now.seconds() - estimate->sample_time_s;
  if (!std::isfinite(state_age_s) || state_age_s < 0.0) {
    return std::nullopt;
  }
  const double additional_prediction_horizon_s =
    include_additional_prediction_horizon ? vertical_prediction_horizon_s_ : 0.0;
  const double prediction_horizon_s = std::clamp(
    state_age_s + additional_prediction_horizon_s, 0.0, 0.50);

  VerticalStateEstimate predicted = *estimate;
  predicted.deck_z_ned_m +=
    predicted.deck_vertical_velocity_ned_mps * prediction_horizon_s;
  predicted.sample_time_s = now.seconds();
  if (!std::isfinite(predicted.deck_z_ned_m) ||
    !std::isfinite(predicted.deck_vertical_velocity_ned_mps))
  {
    return std::nullopt;
  }
  return predicted;
}

std::optional<TouchdownHoldOutput> Px4ArucoLandingNode::update_touchdown_hold(
  const rclcpp::Time & now,
  double dt)
{
  TouchdownHoldInput input;
  input.dt_s = dt;
  input.uav_z_ned_m = std::isfinite(local_position_.z) ?
    static_cast<double>(local_position_.z) :
    std::numeric_limits<double>::quiet_NaN();
  if (terminal_contact_stabilization_enabled_ &&
    !terminal_contact_stabilization_shadow_only_ &&
    (state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
    state_ == LandingState::TOUCHDOWN_HOLD))
  {
    input.relative_height_target_m = terminal_contact_preload_relative_height_m_;
  }

  // 接触前保留额外预测时域；触地保持只补偿观测年龄，避免甲板 z 前视造成压板。
  const auto vertical_state = predicted_vertical_state(now, false);
  input.deck_state_valid = vertical_state.has_value();
  if (vertical_state.has_value()) {
    input.deck_z_ned_m = vertical_state->deck_z_ned_m;
    input.deck_vertical_velocity_ned_mps =
      vertical_state->deck_vertical_velocity_ned_mps;
  } else {
    input.deck_z_ned_m = std::numeric_limits<double>::quiet_NaN();
    input.deck_vertical_velocity_ned_mps =
      std::numeric_limits<double>::quiet_NaN();
  }

  const auto output = touchdown_hold_controller_->update(input);
  if (!output.has_value()) {
    return std::nullopt;
  }

  touchdown_hold_output_ = *output;
  touchdown_hold_debug_valid_ = true;
  relative_height_reference_m_ = output->relative_height_reference_m;
  return output;
}

void Px4ArucoLandingNode::update_touchdown_detection(const rclcpp::Time & now)
{
  if (!touchdown_detector_enabled_) {
    touchdown_detector_->reset();
    touchdown_result_valid_ = false;
    return;
  }

  TouchdownDetectorInput input;
  input.sample_time_s = now.seconds();
  input.state_allows_touchdown_detection =
    state_ == LandingState::TEST_HEIGHT_HOLD ||
    state_ == LandingState::FINAL_DESCENT ||
    state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
    state_ == LandingState::TOUCHDOWN_HOLD;
  input.px4_land_status_valid = have_vehicle_land_detected_;
  input.px4_land_status_age_s = have_vehicle_land_detected_ ?
    now.seconds() - last_vehicle_land_detected_receipt_time_s_ :
    std::numeric_limits<double>::infinity();
  input.freefall = vehicle_land_detected_.freefall;
  input.ground_contact = vehicle_land_detected_.ground_contact;
  input.maybe_landed = vehicle_land_detected_.maybe_landed;
  input.landed = vehicle_land_detected_.landed;
  input.at_rest = vehicle_land_detected_.at_rest;
  input.has_low_throttle = vehicle_land_detected_.has_low_throttle;
  input.vertical_movement = vehicle_land_detected_.vertical_movement;
  input.horizontal_movement = vehicle_land_detected_.horizontal_movement;
  input.rotational_movement = vehicle_land_detected_.rotational_movement;
  input.close_to_ground =
    vehicle_land_detected_.close_to_ground_or_skipped_check;

  const double visual_age_s = have_estimator_measurement_receipt_time_ ?
    now.seconds() - last_estimator_measurement_receipt_time_s_ :
    std::numeric_limits<double>::infinity();
  const auto deck_estimate = target_state_estimator_->estimate();
  input.visual_height_valid =
    deck_estimate.has_value() &&
    deck_estimate->position_ned.allFinite() &&
    have_estimator_measurement_receipt_time_ &&
    std::isfinite(local_position_.z);
  input.visual_height_age_s = visual_age_s;
  input.relative_height_m = input.visual_height_valid ?
    deck_estimate->position_ned.z() - local_position_.z :
    std::numeric_limits<double>::quiet_NaN();
  input.terminal_descent_active =
    final_descent_controller_->initialized() &&
    (state_ == LandingState::FINAL_DESCENT ||
    state_ == LandingState::TOUCHDOWN_CANDIDATE_HOLD ||
    state_ == LandingState::TOUCHDOWN_HOLD) &&
    final_descent_output_.relative_height_reference_m <=
    final_descent_contact_slowdown_height_m_;
  input.terminal_command_complete =
    input.terminal_descent_active &&
    final_descent_output_.relative_height_reference_m <=
    final_descent_minimum_command_height_m_ + 1.0e-6;
  input.relative_height_reference_m = final_descent_controller_->initialized() ?
    final_descent_output_.relative_height_reference_m :
    std::numeric_limits<double>::quiet_NaN();
  // 仅 active、非 shadow 的 terminal contact stabilization 可将在线视觉甲板平面几何用于提前冻结下降；
  // 默认、shadow、rehearsal 和 legacy 场景保持原触地语义。该结果来自上一控制周期，
  // 仍受本周期 visual_fresh 与运动兼容门约束，不读取 Ground Truth。
  input.terminal_contact_geometry_valid =
    terminal_contact_stabilization_enabled_ &&
    !terminal_contact_stabilization_shadow_only_ &&
    deck_plane_geometry_result_.valid &&
    std::isfinite(deck_plane_geometry_result_.output.minimum_contact_gap_m);
  input.minimum_skid_clearance_m = input.terminal_contact_geometry_valid ?
    deck_plane_geometry_result_.output.minimum_contact_gap_m :
    std::numeric_limits<double>::quiet_NaN();
  input.relative_horizontal_speed_valid =
    deck_estimate.has_value() &&
    deck_estimate->velocity_ned.allFinite() &&
    std::isfinite(local_position_.vx) &&
    std::isfinite(local_position_.vy);
  input.relative_horizontal_speed_mps = input.relative_horizontal_speed_valid ?
    std::hypot(
    deck_estimate->velocity_ned.x() - local_position_.vx,
    deck_estimate->velocity_ned.y() - local_position_.vy) :
    std::numeric_limits<double>::quiet_NaN();
  input.uav_vertical_velocity_mps =
    local_position_.v_z_valid && std::isfinite(local_position_.vz) ?
    static_cast<double>(local_position_.vz) :
    std::numeric_limits<double>::quiet_NaN();

  input.relative_vertical_speed_valid = false;
  input.relative_vertical_velocity_mps =
    std::numeric_limits<double>::quiet_NaN();
  const auto vertical_estimate = predicted_vertical_state(now);
  if (vertical_estimate.has_value() &&
    std::isfinite(input.uav_vertical_velocity_mps))
  {
    input.relative_vertical_speed_valid = true;
    input.relative_vertical_velocity_mps =
      vertical_estimate->deck_vertical_velocity_ned_mps -
      input.uav_vertical_velocity_mps;
  }

  touchdown_result_ = touchdown_detector_->update(input);
  touchdown_result_valid_ = true;
}

TerminalStabilizationPhase Px4ArucoLandingNode::terminal_stabilization_phase() const
{
  const bool explicit_rehearsal =
    terminal_contact_stabilization_rehearsal_enabled_ &&
    state_ == LandingState::TEST_HEIGHT_HOLD;
  const bool shadow_rehearsal =
    terminal_contact_stabilization_enabled_ &&
    terminal_contact_stabilization_shadow_only_ &&
    (state_ == LandingState::TRACK_TARGET ||
    state_ == LandingState::WAIT_LANDING_WINDOW ||
    state_ == LandingState::DESCEND ||
    state_ == LandingState::TEST_HEIGHT_HOLD);
  if (explicit_rehearsal || shadow_rehearsal) {
    return TerminalStabilizationPhase::kRehearsal;
  }
  switch (state_) {
    case LandingState::FINAL_DESCENT:
      return TerminalStabilizationPhase::kFinalDescent;
    case LandingState::TOUCHDOWN_CANDIDATE_HOLD:
      return TerminalStabilizationPhase::kTouchdownCandidateHold;
    case LandingState::TOUCHDOWN_HOLD:
      return TerminalStabilizationPhase::kTouchdownHold;
    case LandingState::RECOVER_CLIMB:
    case LandingState::RECOVER_TO_GNSS:
    case LandingState::ABORT:
      return TerminalStabilizationPhase::kRecovery;
    default:
      return TerminalStabilizationPhase::kInactive;
  }
}

bool Px4ArucoLandingNode::update_terminal_contact_stabilization(
  const rclcpp::Time & now,
  double dt,
  const std::optional<TargetStateEstimate> & estimate,
  const std::optional<Eigen::Vector2d> & uav_velocity_xy,
  Eigen::Vector2d & horizontal_target_xy)
{
  terminal_stabilization_debug_valid_ = true;
  terminal_base_acceleration_ff_xy_ = horizontal_acceleration_feedforward_valid_ ?
    Eigen::Vector2d{
    horizontal_acceleration_feedforward_north_mps2_,
    horizontal_acceleration_feedforward_east_mps2_} : Eigen::Vector2d::Zero();
  terminal_combined_acceleration_ff_xy_ = terminal_base_acceleration_ff_xy_;
  terminal_combined_acceleration_valid_ = horizontal_acceleration_feedforward_valid_;

  const TerminalStabilizationPhase phase = terminal_stabilization_phase();
  const bool shadow_rehearsal =
    terminal_contact_stabilization_shadow_only_ &&
    phase == TerminalStabilizationPhase::kRehearsal;
  if (phase == TerminalStabilizationPhase::kRehearsal && !shadow_rehearsal) {
    terminal_rehearsal_elapsed_s_ += dt;
  } else if (phase != TerminalStabilizationPhase::kRehearsal) {
    terminal_rehearsal_elapsed_s_ = 0.0;
  }
  const bool rehearsal_authorized =
    shadow_rehearsal ||
    (terminal_contact_stabilization_rehearsal_enabled_ &&
    terminal_rehearsal_elapsed_s_ <= terminal_contact_rehearsal_max_duration_s_);

  const bool geometry_proximity_candidate =
    phase == TerminalStabilizationPhase::kTouchdownCandidateHold &&
    touchdown_result_valid_ &&
    (touchdown_result_.evidence_mask &
    touchdown_evidence_mask(TouchdownEvidence::kTerminalGeometryProximity)) != 0U;
  const bool normal_phase_authorized =
    TerminalDeckNormalStabilizer::phase_height_authorized(
      phase, relative_height_m_, final_descent_terminal_entry_height_m_,
      geometry_proximity_candidate);
  TerminalDeckNormalInput normal_input;
  normal_input.now_s = now.seconds();
  normal_input.dt_s = dt;
  normal_input.phase = normal_phase_authorized ?
    phase : TerminalStabilizationPhase::kInactive;
  normal_input.production_enabled = terminal_contact_stabilization_enabled_;
  normal_input.rehearsal_enabled = rehearsal_authorized;
  const auto normal_age_s = have_deck_plane_geometry_sample_ ?
    elapsed_seconds_same_clock(now, last_deck_plane_geometry_sample_time_) : std::nullopt;
  normal_input.normal_age_s = normal_age_s.has_value() ?
    *normal_age_s : std::numeric_limits<double>::infinity();
  normal_input.normal_valid =
    have_shadow_deck_attitude_ && have_deck_plane_geometry_sample_ &&
    std::isfinite(normal_input.normal_age_s) && normal_input.normal_age_s >= 0.0;
  normal_input.marker_switched = marker_switch_normal_jump_valid_;
  normal_input.marker_switch_jump_rad =
    marker_switch_normal_jump_deg_ * kDegreesToRadians;
  if (terminal_contact_stabilization_scenario_ == "tilt_roll_pos_2deg") {
    normal_input.alignment_axis = TerminalAlignmentAxis::kRollOnly;
  } else if (terminal_contact_stabilization_scenario_ == "tilt_pitch_pos_2deg") {
    normal_input.alignment_axis = TerminalAlignmentAxis::kPitchOnly;
  }
  normal_input.latch_last_valid_normal =
    phase == TerminalStabilizationPhase::kTouchdownHold &&
    terminal_contact_stabilization_enabled_ &&
    !terminal_contact_stabilization_shadow_only_;
  normal_input.upward_normal_ned = normal_input.normal_valid ?
    shadow_deck_attitude_.upward_normal_ned : Eigen::Vector3d{0.0, 0.0, -1.0};
  normal_input.yaw_ned_rad = current_yaw_;
  terminal_normal_output_ = terminal_normal_stabilizer_->update(normal_input);
  if (terminal_normal_output_.fallback_active) {
    ++terminal_fallback_count_;
  }

  const bool compute_terminal_output =
    terminal_contact_stabilization_enabled_ && normal_phase_authorized &&
    (phase != TerminalStabilizationPhase::kRehearsal || rehearsal_authorized);
  const bool apply_output =
    compute_terminal_output && !terminal_contact_stabilization_shadow_only_;
  if (compute_terminal_output) {
    terminal_combined_acceleration_ff_xy_ =
      terminal_base_acceleration_ff_xy_ +
      terminal_normal_output_.acceleration_bias_ned_mps2;
    const double combined_norm = terminal_combined_acceleration_ff_xy_.norm();
    if (combined_norm > terminal_contact_total_acceleration_limit_mps2_) {
      terminal_combined_acceleration_ff_xy_ *=
        terminal_contact_total_acceleration_limit_mps2_ / combined_norm;
    }
    terminal_combined_acceleration_valid_ = true;
    if (apply_output) {
      set_horizontal_acceleration_feedforward(
        terminal_combined_acceleration_ff_xy_.x(),
        terminal_combined_acceleration_ff_xy_.y());
      terminal_stabilization_applied_ = true;
    }
  }

  const bool vertical_preload_authorized =
    apply_output &&
    (phase == TerminalStabilizationPhase::kTouchdownCandidateHold ||
    phase == TerminalStabilizationPhase::kTouchdownHold);
  const double vertical_preload_target_mps2 = vertical_preload_authorized ?
    terminal_contact_preload_acceleration_mps2_ : 0.0;
  const double vertical_preload_max_step_mps2 =
    terminal_contact_preload_acceleration_slew_mps3_ * dt;
  terminal_vertical_preload_acceleration_mps2_ += std::clamp(
    vertical_preload_target_mps2 - terminal_vertical_preload_acceleration_mps2_,
    -vertical_preload_max_step_mps2,
    vertical_preload_max_step_mps2);
  if (terminal_vertical_preload_acceleration_mps2_ > 1.0e-9) {
    set_vertical_acceleration_feedforward(
      terminal_vertical_preload_acceleration_mps2_);
  }

  TerminalContactComplianceInput compliance_input;
  compliance_input.dt_s = dt;
  compliance_input.phase = phase;
  compliance_input.enabled =
    apply_output && terminal_contact_compliance_enabled_ &&
    phase == TerminalStabilizationPhase::kTouchdownHold;
  compliance_input.nominal_target_xy_m = horizontal_target_xy;
  compliance_input.uav_position_xy_m =
    Eigen::Vector2d{local_position_.x, local_position_.y};
  compliance_input.uav_velocity_xy_mps =
    uav_velocity_xy.value_or(Eigen::Vector2d::Zero());
  compliance_input.deck_state_valid =
    estimate.has_value() && estimate->position_ned.allFinite() &&
    estimate->velocity_ned.allFinite() && uav_velocity_xy.has_value();
  if (compliance_input.deck_state_valid) {
    compliance_input.deck_position_xy_m = estimate->position_ned.head<2>();
    compliance_input.deck_velocity_xy_mps = estimate->velocity_ned.head<2>();
  }
  terminal_compliance_output_ = terminal_compliance_controller_->update(compliance_input);
  if (terminal_compliance_output_.active && terminal_compliance_output_.valid) {
    horizontal_target_xy = terminal_compliance_output_.compliant_target_xy_m;
  }

  TerminalAttitudeSafetyInput safety_input;
  safety_input.dt_s = dt;
  safety_input.phase = phase;
  safety_input.enabled =
    apply_output && terminal_contact_attitude_safety_enabled_;
  safety_input.attitude_valid =
    have_vehicle_odometry_ && quaternion_is_valid(vehicle_odometry_.q.data());
  if (safety_input.attitude_valid) {
    const Eigen::Vector2d actual_roll_pitch =
      quaternion_to_roll_pitch(vehicle_odometry_.q.data());
    safety_input.roll_rad = actual_roll_pitch.x();
    safety_input.pitch_rad = actual_roll_pitch.y();
    safety_input.angular_velocity_body_radps = Eigen::Vector3d{
      vehicle_odometry_.angular_velocity[0],
      vehicle_odometry_.angular_velocity[1],
      vehicle_odometry_.angular_velocity[2]};
  }
  terminal_attitude_safety_output_ =
    terminal_attitude_safety_monitor_->update(safety_input);
  if (terminal_attitude_safety_output_.recovery_requested) {
    ++terminal_divergence_protection_count_;
    terminal_normal_stabilizer_->reset();
    terminal_compliance_controller_->reset();
    terminal_attitude_safety_monitor_->reset();
    horizontal_acceleration_feedforward_valid_ = false;
    horizontal_acceleration_feedforward_north_mps2_ = 0.0;
    horizontal_acceleration_feedforward_east_mps2_ = 0.0;
    vertical_acceleration_feedforward_valid_ = false;
    vertical_acceleration_feedforward_down_mps2_ = 0.0;
    terminal_vertical_preload_acceleration_mps2_ = 0.0;
    terminal_stabilization_applied_ = false;
    return false;
  }
  return true;
}

void Px4ArucoLandingNode::set_target(double x, double y, double z, double yaw)
{
  target_x_ = x;
  target_y_ = y;
  target_z_ = z;
  target_yaw_ = yaw;
  target_valid_ =
    std::isfinite(target_x_) &&
    std::isfinite(target_y_) &&
    std::isfinite(target_z_) &&
    std::isfinite(target_yaw_);
}

void Px4ArucoLandingNode::set_velocity_feedforward(
  double north_mps,
  double east_mps)
{
  velocity_feedforward_north_mps_ = north_mps;
  velocity_feedforward_east_mps_ = east_mps;
  velocity_feedforward_valid_ =
    std::isfinite(velocity_feedforward_north_mps_) &&
    std::isfinite(velocity_feedforward_east_mps_);
}

void Px4ArucoLandingNode::set_horizontal_acceleration_feedforward(
  double north_mps2,
  double east_mps2)
{
  horizontal_acceleration_feedforward_north_mps2_ = north_mps2;
  horizontal_acceleration_feedforward_east_mps2_ = east_mps2;
  horizontal_acceleration_feedforward_valid_ =
    std::isfinite(horizontal_acceleration_feedforward_north_mps2_) &&
    std::isfinite(horizontal_acceleration_feedforward_east_mps2_);
}

void Px4ArucoLandingNode::set_vertical_acceleration_feedforward(double down_mps2)
{
  vertical_acceleration_feedforward_down_mps2_ = down_mps2;
  vertical_acceleration_feedforward_valid_ =
    std::isfinite(vertical_acceleration_feedforward_down_mps2_);
}

void Px4ArucoLandingNode::set_vertical_velocity_feedforward(double down_mps)
{
  vertical_velocity_feedforward_down_mps_ = down_mps;
  vertical_velocity_feedforward_valid_ =
    std::isfinite(vertical_velocity_feedforward_down_mps_);
}

void Px4ArucoLandingNode::set_adaptive_tracking_debug(
  const std::optional<double> & effective_gain,
  const std::optional<Eigen::Vector2d> & estimated_deck_acceleration_xy)
{
  effective_relative_velocity_gain_valid_ =
    effective_gain.has_value() && std::isfinite(*effective_gain);
  if (effective_relative_velocity_gain_valid_) {
    effective_relative_velocity_gain_ = *effective_gain;
  }

  estimated_deck_acceleration_valid_ =
    estimated_deck_acceleration_xy.has_value() &&
    estimated_deck_acceleration_xy->allFinite();
  if (estimated_deck_acceleration_valid_) {
    estimated_deck_acceleration_xy_ = *estimated_deck_acceleration_xy;
  }
}

void Px4ArucoLandingNode::clear_velocity_feedforward()
{
  velocity_feedforward_north_mps_ = 0.0;
  velocity_feedforward_east_mps_ = 0.0;
  velocity_feedforward_valid_ = false;
  horizontal_acceleration_feedforward_north_mps2_ = 0.0;
  horizontal_acceleration_feedforward_east_mps2_ = 0.0;
  horizontal_acceleration_feedforward_valid_ = false;
  vertical_acceleration_feedforward_down_mps2_ = 0.0;
  vertical_acceleration_feedforward_valid_ = false;
  vertical_velocity_feedforward_down_mps_ = 0.0;
  vertical_velocity_feedforward_valid_ = false;
  effective_relative_velocity_gain_ = 0.0;
  effective_relative_velocity_gain_valid_ = false;
  estimated_deck_acceleration_xy_.setZero();
  estimated_deck_acceleration_valid_ = false;
}

void Px4ArucoLandingNode::publish_offboard_control_mode()
{
  px4_msgs::msg::OffboardControlMode msg{};
  msg.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
  msg.position = true;
  msg.velocity = false;
  msg.acceleration = false;
  msg.attitude = false;
  msg.body_rate = false;
  msg.thrust_and_torque = false;
  msg.direct_actuator = false;
  offboard_control_mode_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_trajectory_setpoint()
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  px4_msgs::msg::TrajectorySetpoint msg{};
  msg.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
  msg.position = target_valid_ ?
    std::array<float, 3>{
    horizontal_position_setpoint_enabled_ ? static_cast<float>(target_x_) : nan,
    horizontal_position_setpoint_enabled_ ? static_cast<float>(target_y_) : nan,
    static_cast<float>(target_z_)} :
  std::array<float, 3>{nan, nan, nan};
  msg.velocity = target_valid_ ?
    std::array<float, 3>{
    horizontal_velocity_setpoint_enabled_ && velocity_feedforward_valid_ ?
    static_cast<float>(velocity_feedforward_north_mps_) : nan,
    horizontal_velocity_setpoint_enabled_ && velocity_feedforward_valid_ ?
    static_cast<float>(velocity_feedforward_east_mps_) : nan,
    vertical_velocity_feedforward_valid_ ?
    static_cast<float>(vertical_velocity_feedforward_down_mps_) : nan} :
  std::array<float, 3>{nan, nan, nan};
  msg.acceleration = target_valid_ ?
    std::array<float, 3>{
    horizontal_acceleration_feedforward_valid_ ?
    static_cast<float>(horizontal_acceleration_feedforward_north_mps2_) : nan,
    horizontal_acceleration_feedforward_valid_ ?
    static_cast<float>(horizontal_acceleration_feedforward_east_mps2_) : nan,
    vertical_acceleration_feedforward_valid_ ?
    static_cast<float>(vertical_acceleration_feedforward_down_mps2_) : nan} :
  std::array<float, 3>{nan, nan, nan};
  msg.jerk = {nan, nan, nan};
  msg.yaw = target_valid_ ? static_cast<float>(target_yaw_) : nan;
  msg.yawspeed = nan;
  trajectory_setpoint_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_vehicle_command(
  uint32_t command,
  float param1,
  float param2,
  float param3,
  float param4,
  double param5,
  double param6,
  float param7)
{
  px4_msgs::msg::VehicleCommand msg{};
  msg.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
  msg.param1 = param1;
  msg.param2 = param2;
  msg.param3 = param3;
  msg.param4 = param4;
  msg.param5 = param5;
  msg.param6 = param6;
  msg.param7 = param7;
  msg.command = command;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.confirmation = 0;
  msg.from_external = true;
  vehicle_command_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_landing_state()
{
  std_msgs::msg::String msg;
  msg.data = state_name(state_);
  landing_state_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_target_pose()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = get_clock()->now();
  msg.header.frame_id = target_pose_frame_id_;
  msg.pose.position.x = target_valid_ ? target_x_ : nan;
  msg.pose.position.y = target_valid_ ? target_y_ : nan;
  msg.pose.position.z = target_valid_ ? target_z_ : nan;

  if (target_valid_) {
    msg.pose.orientation.z = std::sin(target_yaw_ * 0.5);
    msg.pose.orientation.w = std::cos(target_yaw_ * 0.5);
  } else {
    msg.pose.orientation.w = 1.0;
  }

  target_pose_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_deck_gnss_pose(const rclcpp::Time & now)
{
  const auto estimate = gnss_guidance_->estimate(now.seconds());
  if (!estimate.has_value()) {
    return;
  }

  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = target_pose_frame_id_;
  msg.pose.position.x = estimate->position_ned.x();
  msg.pose.position.y = estimate->position_ned.y();
  msg.pose.position.z = estimate->position_ned.z();
  msg.pose.orientation.w = 1.0;
  deck_gnss_pose_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_marker_pose(const rclcpp::Time & now)
{
  if (!have_marker_pose_ned_ ||
    !visual_guidance_->visual_position(now.seconds()).has_value())
  {
    return;
  }

  geometry_msgs::msg::PoseStamped msg = marker_pose_ned_;
  msg.header.stamp = now;
  marker_pose_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_active_marker_id()
{
  if (!have_aruco_id_) {
    return;
  }

  std_msgs::msg::Int32 msg;
  msg.data = aruco_id_;
  active_marker_id_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_estimated_deck_odometry(const rclcpp::Time & now)
{
  if (!have_estimator_measurement_receipt_time_) {
    return;
  }

  const double observation_age_s =
    now.seconds() - last_estimator_measurement_receipt_time_s_;
  if (!std::isfinite(observation_age_s) ||
    observation_age_s < 0.0 ||
    observation_age_s > estimator_output_timeout_s_)
  {
    return;
  }

  const auto estimate = target_state_estimator_->estimate();
  if (!estimate.has_value()) {
    return;
  }

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = now;
  msg.header.frame_id = target_pose_frame_id_;
  msg.child_frame_id = estimated_deck_child_frame_id_;
  msg.pose.pose.position.x = estimate->position_ned.x();
  msg.pose.pose.position.y = estimate->position_ned.y();
  msg.pose.pose.position.z = estimate->position_ned.z();
  msg.pose.pose.orientation.w = 1.0;
  msg.twist.twist.linear.x = estimate->velocity_ned.x();
  msg.twist.twist.linear.y = estimate->velocity_ned.y();
  msg.twist.twist.linear.z = estimate->velocity_ned.z();

  msg.pose.covariance.fill(0.0);
  msg.twist.covariance.fill(0.0);
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      msg.pose.covariance[row * 6 + column] =
        estimate->covariance(row, column);
      msg.twist.covariance[row * 6 + column] =
        estimate->covariance(row + 3, column + 3);
    }
  }

  constexpr double kUnestimatedVariance = 1.0e6;
  msg.pose.covariance[21] = kUnestimatedVariance;
  msg.pose.covariance[28] = kUnestimatedVariance;
  msg.pose.covariance[35] = kUnestimatedVariance;
  msg.twist.covariance[21] = kUnestimatedVariance;
  msg.twist.covariance[28] = kUnestimatedVariance;
  msg.twist.covariance[35] = kUnestimatedVariance;
  estimated_deck_odometry_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_predicted_deck_pose(const rclcpp::Time & now)
{
  if (!have_estimator_measurement_receipt_time_) {
    return;
  }

  const double valid_measurement_age_s =
    now.seconds() - last_estimator_measurement_receipt_time_s_;
  const double estimator_state_age_s =
    now.seconds() - last_estimator_state_receipt_time_s_;
  if (!std::isfinite(valid_measurement_age_s) ||
    !std::isfinite(estimator_state_age_s) ||
    valid_measurement_age_s < 0.0 ||
    estimator_state_age_s < 0.0 ||
    valid_measurement_age_s > estimator_output_timeout_s_)
  {
    return;
  }

  const auto estimate = target_state_estimator_->estimate();
  if (!estimate.has_value()) {
    return;
  }
  const auto prediction = motion_predictor_->predict(*estimate, estimator_state_age_s);
  if (!prediction.has_value()) {
    return;
  }

  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = target_pose_frame_id_;
  msg.pose.position.x = prediction->position_ned.x();
  msg.pose.position.y = prediction->position_ned.y();
  msg.pose.position.z = prediction->position_ned.z();
  msg.pose.orientation.w = 1.0;
  predicted_deck_pose_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_tracking_velocity_setpoint(
  const rclcpp::Time & now)
{
  if (!velocity_feedforward_valid_ && !vertical_velocity_feedforward_valid_) {
    return;
  }

  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = target_pose_frame_id_;
  msg.twist.linear.x = velocity_feedforward_valid_ ?
    velocity_feedforward_north_mps_ : 0.0;
  msg.twist.linear.y = velocity_feedforward_valid_ ?
    velocity_feedforward_east_mps_ : 0.0;
  msg.twist.linear.z = vertical_velocity_feedforward_valid_ ?
    vertical_velocity_feedforward_down_mps_ : 0.0;
  tracking_velocity_setpoint_pub_->publish(msg);
}

void Px4ArucoLandingNode::reset_fixed_lag_innovation_mpc_shadow_solver()
{
  last_fixed_lag_innovation_shadow_control_xy_.setZero();
  if (fixed_lag_innovation_shadow_mpc_controller_) {
    fixed_lag_innovation_shadow_mpc_controller_->reset();
  }
}

void Px4ArucoLandingNode::update_fixed_lag_innovation_mpc_shadow(
  const rclcpp::Time & now,
  bool terminal_phase,
  TrackingControlMode tracking_mode,
  const RelativeMpcInput & production_input)
{
  if (!fixed_lag_innovation_mpc_shadow_enabled_ &&
    !fixed_lag_innovation_mpc_control_authority_enabled_)
  {
    return;
  }

  const double query_time_s = now.seconds();
  Eigen::Vector2d production_relative_velocity_xy = Eigen::Vector2d::Zero();
  if (production_input.relative_state.tail<2>().allFinite()) {
    production_relative_velocity_xy = production_input.relative_state.tail<2>();
  }
  const Eigen::Vector2d shadow_previous_control_xy =
    fixed_lag_innovation_mpc_control_authority_enabled_ ?
    production_input.previous_control_xy :
    (last_fixed_lag_innovation_shadow_control_xy_.allFinite() ?
    last_fixed_lag_innovation_shadow_control_xy_ : Eigen::Vector2d::Zero());

  FixedLagInnovationFallbackReason fallback_reason =
    FixedLagInnovationFallbackReason::kNoEstimatorEvent;
  bool command_contract_valid = false;
  if (terminal_phase) {
    fixed_lag_innovation_shadow_query_ = FixedLagInnovationQueryResult{};
    fixed_lag_innovation_shadow_query_.fallback_reason =
      FixedLagInnovationFallbackReason::kTerminalPhase;
    fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy =
      production_relative_velocity_xy;
    fixed_lag_innovation_shadow_mpc_result_ = RelativeMpcResult{};
    fixed_lag_innovation_shadow_mpc_result_.status =
      RelativeMpcStatus::kTerminalPhaseDisengaged;
    fixed_lag_innovation_shadow_mpc_result_.solver_status =
      relative_mpc_status_name(fixed_lag_innovation_shadow_mpc_result_.status);
    fixed_lag_innovation_shadow_mpc_result_.fallback_reason =
      "terminal_rule_based_tracking";
    fixed_lag_innovation_shadow_mpc_result_.fallback_required = false;
    fallback_reason = FixedLagInnovationFallbackReason::kTerminalPhase;
    reset_fixed_lag_innovation_mpc_shadow_solver();
  } else {
    fixed_lag_innovation_shadow_query_ = fixed_lag_innovation_reconstruction_->query(
      query_time_s, production_input.relative_state.tail<2>());
    fallback_reason = fixed_lag_innovation_shadow_query_.fallback_reason;

    RelativeMpcInput shadow_input = production_input;
    shadow_input.relative_state.tail<2>() =
      fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy;
    shadow_input.previous_control_xy = shadow_previous_control_xy;
    if (fallback_reason == FixedLagInnovationFallbackReason::kProductionInputInvalid ||
      (fixed_lag_innovation_mpc_control_authority_enabled_ &&
      !fixed_lag_innovation_shadow_query_.valid))
    {
      fixed_lag_innovation_shadow_mpc_result_ = RelativeMpcResult{};
      fixed_lag_innovation_shadow_mpc_result_.status = RelativeMpcStatus::kInvalidInput;
      fixed_lag_innovation_shadow_mpc_result_.solver_status =
        relative_mpc_status_name(fixed_lag_innovation_shadow_mpc_result_.status);
      fixed_lag_innovation_shadow_mpc_result_.fallback_reason =
        fallback_reason == FixedLagInnovationFallbackReason::kProductionInputInvalid ?
        "production_input_invalid" : "reconstruction_unavailable";
      reset_fixed_lag_innovation_mpc_shadow_solver();
    } else {
      fixed_lag_innovation_shadow_mpc_result_ =
        fixed_lag_innovation_shadow_mpc_controller_ ?
        fixed_lag_innovation_shadow_mpc_controller_->solve(shadow_input) : RelativeMpcResult{};

      const bool shadow_result_finite =
        std::isfinite(fixed_lag_innovation_shadow_mpc_result_.solve_time_ms) &&
        fixed_lag_innovation_shadow_mpc_result_.first_control_xy.allFinite();
      if (fixed_lag_innovation_shadow_mpc_result_.success && shadow_result_finite) {
        const Eigen::Vector2d delta_control =
          fixed_lag_innovation_shadow_mpc_result_.first_control_xy - shadow_previous_control_xy;
        constexpr double kContractTolerance = 1.0e-9;
        command_contract_valid =
          fixed_lag_innovation_shadow_mpc_result_.first_control_xy.cwiseAbs().maxCoeff() <=
          relative_mpc_maximum_acceleration_mps2_ + kContractTolerance &&
          delta_control.cwiseAbs().maxCoeff() <=
          relative_mpc_maximum_acceleration_increment_mps2_ + kContractTolerance;
      }

      if (!fixed_lag_innovation_shadow_mpc_result_.success) {
        fallback_reason = FixedLagInnovationFallbackReason::kShadowSolveFailed;
        reset_fixed_lag_innovation_mpc_shadow_solver();
      } else if (!shadow_result_finite) {
        fallback_reason = FixedLagInnovationFallbackReason::kShadowResultNonfinite;
        reset_fixed_lag_innovation_mpc_shadow_solver();
      } else if (!command_contract_valid) {
        fallback_reason = FixedLagInnovationFallbackReason::kShadowCommandContractViolation;
        reset_fixed_lag_innovation_mpc_shadow_solver();
      } else if (!fixed_lag_innovation_mpc_control_authority_enabled_) {
        last_fixed_lag_innovation_shadow_control_xy_ =
          fixed_lag_innovation_shadow_mpc_result_.first_control_xy;
      }
    }
  }

  if (!fixed_lag_innovation_mpc_shadow_enabled_) {
    return;
  }

  const auto finite_or_zero = [](double value) {
      return std::isfinite(value) ? value : 0.0;
    };
  const Eigen::Vector2d production_first_control_xy =
    relative_mpc_result_.first_control_xy.allFinite() ?
    relative_mpc_result_.first_control_xy : Eigen::Vector2d::Zero();
  const Eigen::Vector2d shadow_first_control_xy =
    fixed_lag_innovation_shadow_mpc_result_.first_control_xy.allFinite() ?
    fixed_lag_innovation_shadow_mpc_result_.first_control_xy : Eigen::Vector2d::Zero();

  std_msgs::msg::Float64MultiArray replay_msg;
  replay_msg.data = {
    static_cast<double>(fixed_lag_innovation_shadow_control_sequence_++),
    finite_or_zero(query_time_s),
    fixed_lag_innovation_shadow_query_.valid ? 1.0 : 0.0,
    static_cast<double>(static_cast<int>(fallback_reason)),
    fixed_lag_innovation_shadow_query_.latest_age_valid ? 1.0 : 0.0,
    fixed_lag_innovation_shadow_query_.latest_age_valid ?
    finite_or_zero(fixed_lag_innovation_shadow_query_.latest_age_s) : 0.0,
    finite_or_zero(fixed_lag_innovation_shadow_query_.recent_sum_xy.x()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.recent_sum_xy.y()),
    static_cast<double>(fixed_lag_innovation_shadow_query_.recent_count),
    finite_or_zero(fixed_lag_innovation_shadow_query_.old_sum_xy.x()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.old_sum_xy.y()),
    static_cast<double>(fixed_lag_innovation_shadow_query_.old_count),
    finite_or_zero(fixed_lag_innovation_shadow_query_.reconstruction_xy.x()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.reconstruction_xy.y()),
    finite_or_zero(production_relative_velocity_xy.x()),
    finite_or_zero(production_relative_velocity_xy.y()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy.x()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy.y()),
    finite_or_zero(shadow_previous_control_xy.x()),
    finite_or_zero(shadow_previous_control_xy.y()),
    static_cast<double>(static_cast<int>(fixed_lag_innovation_shadow_mpc_result_.status)),
    fixed_lag_innovation_shadow_mpc_result_.success ? 1.0 : 0.0,
    finite_or_zero(shadow_first_control_xy.x()),
    finite_or_zero(shadow_first_control_xy.y()),
    finite_or_zero(fixed_lag_innovation_shadow_mpc_result_.solve_time_ms),
    command_contract_valid ? 1.0 : 0.0,
    finite_or_zero(production_first_control_xy.x()),
    finite_or_zero(production_first_control_xy.y()),
    relative_mpc_result_.success ? 1.0 : 0.0,
    terminal_phase ? 1.0 : 0.0,
    static_cast<double>(static_cast<int>(tracking_mode))};
  fixed_lag_innovation_shadow_control_replay_pub_->publish(replay_msg);

  std_msgs::msg::String status_msg;
  status_msg.data = fixed_lag_innovation_shadow_mpc_result_.solver_status;
  status_msg.data += ":fallback_reason=" +
    std::to_string(static_cast<int>(fallback_reason));
  fixed_lag_innovation_shadow_status_pub_->publish(status_msg);
}

void Px4ArucoLandingNode::publish_fixed_lag_innovation_mpc_control_authority(
  const rclcpp::Time & now,
  bool terminal_phase,
  TrackingControlMode tracking_mode,
  const RelativeMpcInput & production_input,
  const RelativeMpcResult & production_result,
  bool candidate_contract_valid,
  bool candidate_active,
  const Eigen::Vector2d & selected_control_xy)
{
  if (!fixed_lag_innovation_mpc_control_authority_enabled_) {
    return;
  }

  const auto finite_or_zero = [](double value) {
      return std::isfinite(value) ? value : 0.0;
    };
  Eigen::Vector2d production_relative_velocity_xy = Eigen::Vector2d::Zero();
  if (production_input.relative_state.tail<2>().allFinite()) {
    production_relative_velocity_xy = production_input.relative_state.tail<2>();
  }
  const Eigen::Vector2d production_control_xy =
    production_result.first_control_xy.allFinite() ?
    production_result.first_control_xy : Eigen::Vector2d::Zero();
  const Eigen::Vector2d candidate_control_xy =
    fixed_lag_innovation_shadow_mpc_result_.first_control_xy.allFinite() ?
    fixed_lag_innovation_shadow_mpc_result_.first_control_xy : Eigen::Vector2d::Zero();
  const Eigen::Vector2d previous_actual_control_xy =
    production_input.previous_control_xy.allFinite() ?
    production_input.previous_control_xy : Eigen::Vector2d::Zero();

  std_msgs::msg::Float64MultiArray replay_msg;
  replay_msg.data = {
    static_cast<double>(fixed_lag_innovation_control_authority_sequence_++),
    finite_or_zero(now.seconds()),
    1.0,
    fixed_lag_innovation_shadow_query_.valid ? 1.0 : 0.0,
    static_cast<double>(static_cast<int>(fixed_lag_innovation_shadow_query_.fallback_reason)),
    finite_or_zero(production_relative_velocity_xy.x()),
    finite_or_zero(production_relative_velocity_xy.y()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.reconstruction_xy.x()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.reconstruction_xy.y()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy.x()),
    finite_or_zero(fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy.y()),
    finite_or_zero(previous_actual_control_xy.x()),
    finite_or_zero(previous_actual_control_xy.y()),
    production_result.success ? 1.0 : 0.0,
    finite_or_zero(production_control_xy.x()),
    finite_or_zero(production_control_xy.y()),
    fixed_lag_innovation_shadow_mpc_result_.success ? 1.0 : 0.0,
    static_cast<double>(static_cast<int>(fixed_lag_innovation_shadow_mpc_result_.status)),
    finite_or_zero(candidate_control_xy.x()),
    finite_or_zero(candidate_control_xy.y()),
    finite_or_zero(fixed_lag_innovation_shadow_mpc_result_.solve_time_ms),
    candidate_contract_valid ? 1.0 : 0.0,
    candidate_active ? 1.0 : 0.0,
    finite_or_zero(selected_control_xy.x()),
    finite_or_zero(selected_control_xy.y()),
    terminal_phase ? 1.0 : 0.0,
    static_cast<double>(static_cast<int>(tracking_mode))};
  fixed_lag_innovation_control_authority_replay_pub_->publish(replay_msg);

  std_msgs::msg::String status_msg;
  if (candidate_active) {
    status_msg.data = "ACTIVE_CANDIDATE";
  } else if (terminal_phase) {
    status_msg.data = "FALLBACK_TERMINAL_PHASE";
  } else if (!fixed_lag_innovation_shadow_query_.valid) {
    status_msg.data = "FALLBACK_RECONSTRUCTION:" +
      std::to_string(static_cast<int>(fixed_lag_innovation_shadow_query_.fallback_reason));
  } else if (!production_result.success || !production_result.first_control_xy.allFinite()) {
    status_msg.data = "FALLBACK_PRODUCTION_MPC_FAILED";
  } else if (!fixed_lag_innovation_shadow_mpc_result_.success ||
    !fixed_lag_innovation_shadow_mpc_result_.first_control_xy.allFinite())
  {
    status_msg.data = "FALLBACK_CANDIDATE_MPC_FAILED";
  } else if (!candidate_contract_valid) {
    status_msg.data = "FALLBACK_CANDIDATE_COMMAND_CONTRACT";
  } else {
    status_msg.data = "FALLBACK_PRODUCTION_MPC";
  }
  fixed_lag_innovation_control_authority_status_pub_->publish(status_msg);
}

void Px4ArucoLandingNode::publish_relative_mpc_debug(const rclcpp::Time & now)
{
  if (!relative_mpc_debug_valid_) {
    return;
  }

  std_msgs::msg::String status_msg;
  status_msg.data = relative_mpc_result_.solver_status;
  if (relative_mpc_result_.fallback_required &&
    !relative_mpc_result_.fallback_reason.empty())
  {
    status_msg.data += ":" + relative_mpc_result_.fallback_reason;
  }
  relative_mpc_status_pub_->publish(status_msg);

  if (relative_mpc_result_.status == RelativeMpcStatus::kTerminalPhaseDisengaged) {
    std_msgs::msg::UInt32 fallback_count_msg;
    fallback_count_msg.data = relative_mpc_fallback_count_;
    relative_mpc_fallback_count_pub_->publish(fallback_count_msg);
    return;
  }

  std_msgs::msg::Float64 solve_time_msg;
  solve_time_msg.data = relative_mpc_result_.solve_time_ms;
  relative_mpc_solve_time_pub_->publish(solve_time_msg);

  std_msgs::msg::Int32 iteration_msg;
  iteration_msg.data = relative_mpc_result_.iteration_count;
  relative_mpc_iteration_count_pub_->publish(iteration_msg);

  std_msgs::msg::Float64 objective_msg;
  objective_msg.data = relative_mpc_result_.objective;
  relative_mpc_objective_pub_->publish(objective_msg);

  std_msgs::msg::UInt32 fallback_count_msg;
  fallback_count_msg.data = relative_mpc_fallback_count_;
  relative_mpc_fallback_count_pub_->publish(fallback_count_msg);

  geometry_msgs::msg::Vector3Stamped control_msg;
  control_msg.header.stamp = now;
  control_msg.header.frame_id = target_pose_frame_id_;
  control_msg.vector.x = relative_mpc_result_.first_control_xy.x();
  control_msg.vector.y = relative_mpc_result_.first_control_xy.y();
  control_msg.vector.z = 0.0;
  relative_mpc_first_control_pub_->publish(control_msg);

  std_msgs::msg::UInt32 active_constraints_msg;
  active_constraints_msg.data = static_cast<std::uint32_t>(std::min<std::size_t>(
      relative_mpc_result_.active_constraints,
      std::numeric_limits<std::uint32_t>::max()));
  relative_mpc_active_constraints_pub_->publish(active_constraints_msg);

  nav_msgs::msg::Odometry state_msg;
  state_msg.header.stamp = now;
  state_msg.header.frame_id = target_pose_frame_id_ + "_relative";
  state_msg.child_frame_id = "relative_mpc_state";
  state_msg.pose.pose.position.x = relative_mpc_result_.current_relative_state.x();
  state_msg.pose.pose.position.y = relative_mpc_result_.current_relative_state.y();
  state_msg.pose.pose.orientation.w = 1.0;
  state_msg.twist.twist.linear.x = relative_mpc_result_.current_relative_state.z();
  state_msg.twist.twist.linear.y = relative_mpc_result_.current_relative_state.w();
  relative_mpc_state_pub_->publish(state_msg);

  nav_msgs::msg::Path path_msg;
  path_msg.header.stamp = now;
  path_msg.header.frame_id = state_msg.header.frame_id;
  path_msg.poses.reserve(relative_mpc_result_.predicted_states.size());
  for (std::size_t step = 0; step < relative_mpc_result_.predicted_states.size(); ++step) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = path_msg.header.frame_id;
    pose.header.stamp = now + rclcpp::Duration::from_seconds(
      relative_mpc_sample_period_s_ * static_cast<double>(step));
    pose.pose.position.x = relative_mpc_result_.predicted_states[step].x();
    pose.pose.position.y = relative_mpc_result_.predicted_states[step].y();
    pose.pose.orientation.w = 1.0;
    path_msg.poses.push_back(pose);
  }
  relative_mpc_predicted_path_pub_->publish(path_msg);
}

void Px4ArucoLandingNode::publish_effective_relative_velocity_gain()
{
  if (!effective_relative_velocity_gain_valid_) {
    return;
  }

  std_msgs::msg::Float64 msg;
  msg.data = effective_relative_velocity_gain_;
  effective_relative_velocity_gain_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_estimated_deck_acceleration(
  const rclcpp::Time & now)
{
  if (!estimated_deck_acceleration_valid_) {
    return;
  }

  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = target_pose_frame_id_;
  msg.twist.linear.x = estimated_deck_acceleration_xy_.x();
  msg.twist.linear.y = estimated_deck_acceleration_xy_.y();
  msg.twist.linear.z = 0.0;
  estimated_deck_acceleration_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_estimated_deck_attitude()
{
  if (!have_estimated_deck_attitude_) {
    return;
  }

  geometry_msgs::msg::Vector3Stamped msg;
  msg.header.stamp = last_estimated_deck_attitude_time_;
  msg.header.frame_id = target_pose_frame_id_;
  msg.vector.x = estimated_deck_attitude_.roll_rad;
  msg.vector.y = estimated_deck_attitude_.pitch_rad;
  msg.vector.z = estimated_deck_attitude_.tilt_rad;
  estimated_deck_attitude_pub_->publish(msg);
}

void Px4ArucoLandingNode::update_predictive_landing_window_shadow(
  const std::optional<DeckMotionPrediction> & prediction,
  const rclcpp::Time & now)
{
  PredictiveLandingWindowInput input;
  input.reactive_window_open =
    landing_window_result_valid_ && landing_window_result_.window_open;
  input.prediction_valid = prediction.has_value();
  input.prediction_age_s = prediction.has_value() ?
    prediction->observation_age_s : std::numeric_limits<double>::infinity();
  input.angular_motion_tail_alarm = false;
  if (prediction.has_value()) {
    input.prediction_points = prediction->points;
  }

  predictive_landing_window_prediction_age_s_ = prediction.has_value() ?
    prediction->observation_age_s : -1.0;
  predictive_landing_window_evaluation_time_s_ = now.seconds();
  predictive_landing_window_result_ = predictive_landing_window_->evaluate(input);
  predictive_landing_window_result_valid_ = true;
}

void Px4ArucoLandingNode::update_prediction_informed_reference_shadow(
  const std::optional<DeckMotionPrediction> & prediction,
  const rclcpp::Time & now)
{
  PredictionInformedReferenceInput input;
  if (have_local_position_ && std::isfinite(local_position_.x) && std::isfinite(local_position_.y)) {
    input.uav_position_xy_ned = Eigen::Vector2d{local_position_.x, local_position_.y};
  } else {
    input.uav_position_xy_ned = Eigen::Vector2d::Constant(
      std::numeric_limits<double>::quiet_NaN());
  }
  input.prediction = prediction;
  prediction_informed_reference_evaluation_time_s_ = now.seconds();
  prediction_informed_reference_result_ = prediction_informed_reference_->evaluate(input);
  prediction_informed_reference_result_valid_ = true;
}

void Px4ArucoLandingNode::publish_prediction_informed_reference_debug(
  const rclcpp::Time & now)
{
  if (!prediction_informed_reference_result_valid_) {
    return;
  }

  std_msgs::msg::String status_msg;
  status_msg.data = prediction_informed_reference_result_.valid ?
    "VALID" :
    "REJECT:" + std::to_string(prediction_informed_reference_result_.reject_reasons);
  prediction_informed_reference_status_pub_->publish(status_msg);

  if (prediction_informed_reference_result_.valid) {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now;
    pose_msg.header.frame_id = target_pose_frame_id_;
    pose_msg.pose.position.x = prediction_informed_reference_result_.reference_xy_ned.x();
    pose_msg.pose.position.y = prediction_informed_reference_result_.reference_xy_ned.y();
    pose_msg.pose.position.z = target_valid_ ? target_z_ : local_position_.z;
    pose_msg.pose.orientation.w = 1.0;
    prediction_informed_reference_candidate_pose_pub_->publish(pose_msg);
  }

  const bool b0_target_valid =
    target_valid_ && std::isfinite(target_x_) && std::isfinite(target_y_);
  const bool candidate_valid = prediction_informed_reference_result_.valid;
  const double candidate_x = candidate_valid ?
    prediction_informed_reference_result_.reference_xy_ned.x() : 0.0;
  const double candidate_y = candidate_valid ?
    prediction_informed_reference_result_.reference_xy_ned.y() : 0.0;
  const double b0_x = b0_target_valid ? target_x_ : 0.0;
  const double b0_y = b0_target_valid ? target_y_ : 0.0;
  const double target_delta_m = candidate_valid && b0_target_valid ?
    std::hypot(candidate_x - b0_x, candidate_y - b0_y) : 0.0;
  const double relative_future_x = candidate_valid ?
    prediction_informed_reference_result_.relative_future_deck_xy_ned.x() : 0.0;
  const double relative_future_y = candidate_valid ?
    prediction_informed_reference_result_.relative_future_deck_xy_ned.y() : 0.0;
  const bool uav_origin_valid =
    have_local_position_ && std::isfinite(local_position_.x) && std::isfinite(local_position_.y);
  const double uav_origin_x = uav_origin_valid ? local_position_.x : 0.0;
  const double uav_origin_y = uav_origin_valid ? local_position_.y : 0.0;
  const double prediction_age_s =
    std::isfinite(prediction_informed_reference_result_.prediction_age_s) ?
    prediction_informed_reference_result_.prediction_age_s : -1.0;

  std_msgs::msg::Float64MultiArray decision_msg;
  decision_msg.data = {
    static_cast<double>(prediction_informed_reference_decision_sequence_++),
    prediction_informed_reference_evaluation_time_s_,
    candidate_valid ? 1.0 : 0.0,
    static_cast<double>(prediction_informed_reference_result_.reject_reasons),
    prediction_age_s,
    prediction_informed_reference_result_.selected_relative_time_s,
    candidate_x,
    candidate_y,
    b0_target_valid ? 1.0 : 0.0,
    b0_x,
    b0_y,
    target_delta_m,
    state_ == LandingState::WAIT_LANDING_WINDOW ? 1.0 : 0.0,
    relative_future_x,
    relative_future_y,
    uav_origin_valid ? 1.0 : 0.0,
    uav_origin_x,
    uav_origin_y};
  prediction_informed_reference_decision_pub_->publish(decision_msg);
}

void Px4ArucoLandingNode::publish_predictive_landing_window_debug()
{
  if (!predictive_landing_window_result_valid_) {
    return;
  }

  std_msgs::msg::Bool bool_msg;
  bool_msg.data = predictive_landing_window_result_.window_open;
  predictive_window_open_pub_->publish(bool_msg);

  std_msgs::msg::UInt32 reasons_msg;
  reasons_msg.data = predictive_landing_window_result_.reject_reasons;
  predictive_window_reject_reasons_pub_->publish(reasons_msg);

  std_msgs::msg::Float64 scalar_msg;
  scalar_msg.data = predictive_landing_window_result_.earliest_unsafe_time_valid ?
    predictive_landing_window_result_.earliest_unsafe_time_s : -1.0;
  predictive_window_earliest_unsafe_time_pub_->publish(scalar_msg);
  scalar_msg.data = predictive_landing_window_result_.safe_duration_s;
  predictive_window_safe_duration_pub_->publish(scalar_msg);
  scalar_msg.data = predictive_landing_window_result_.evaluated_horizon_s;
  predictive_window_evaluated_horizon_pub_->publish(scalar_msg);
  scalar_msg.data = predictive_landing_window_prediction_age_s_;
  predictive_window_prediction_age_pub_->publish(scalar_msg);
  scalar_msg.data = predictive_landing_window_result_.max_future_tilt_rad / kDegreesToRadians;
  predictive_window_max_tilt_pub_->publish(scalar_msg);
  scalar_msg.data = predictive_landing_window_result_.max_abs_future_vertical_velocity_mps;
  predictive_window_max_vertical_pub_->publish(scalar_msg);
  scalar_msg.data =
    predictive_landing_window_result_.max_future_angular_speed_radps / kDegreesToRadians;
  predictive_window_max_angular_pub_->publish(scalar_msg);

  const bool reactive_window_open =
    landing_window_result_valid_ && landing_window_result_.window_open;
  bool_msg.data =
    reactive_window_open != predictive_landing_window_result_.window_open;
  predictive_window_disagreement_pub_->publish(bool_msg);

  std_msgs::msg::Float64MultiArray decision_msg;
  decision_msg.data = {
    static_cast<double>(predictive_landing_window_decision_sequence_++),
    predictive_landing_window_evaluation_time_s_,
    predictive_landing_window_prediction_age_s_,
    reactive_window_open ? 1.0 : 0.0,
    predictive_landing_window_result_.window_open ? 1.0 : 0.0,
    static_cast<double>(predictive_landing_window_result_.reject_reasons),
    predictive_landing_window_result_.safe_duration_s,
    predictive_landing_window_result_.evaluated_horizon_s,
    predictive_landing_window_result_.earliest_unsafe_time_valid ?
    predictive_landing_window_result_.earliest_unsafe_time_s : -1.0,
    predictive_landing_window_result_.max_future_tilt_rad / kDegreesToRadians,
    predictive_landing_window_result_.max_abs_future_vertical_velocity_mps,
    predictive_landing_window_result_.max_future_angular_speed_radps / kDegreesToRadians};
  predictive_window_decision_pub_->publish(decision_msg);
}

void Px4ArucoLandingNode::publish_deck_motion_shadow(const rclcpp::Time & now)
{
  std_msgs::msg::String status_msg;
  std_msgs::msg::Float64 trusted_horizon_msg;
  if (!deck_motion_shadow_enabled_) {
    update_predictive_landing_window_shadow(std::nullopt, now);
    update_prediction_informed_reference_shadow(std::nullopt, now);
    status_msg.data = "DISABLED";
    trusted_horizon_msg.data = 0.0;
    deck_motion_shadow_status_pub_->publish(status_msg);
    deck_motion_shadow_trusted_horizon_pub_->publish(trusted_horizon_msg);
    return;
  }

  const auto estimate = deck_motion_estimator_->estimate();
  const auto prediction = deck_motion_estimator_->predict(now.seconds());
  update_predictive_landing_window_shadow(prediction, now);
  update_prediction_informed_reference_shadow(prediction, now);
  if (!estimate.has_value() || !prediction.has_value()) {
    status_msg.data = estimate.has_value() ? "STALE" : deck_motion_shadow_status_;
    trusted_horizon_msg.data = 0.0;
    deck_motion_shadow_status_pub_->publish(status_msg);
    deck_motion_shadow_trusted_horizon_pub_->publish(trusted_horizon_msg);
    return;
  }

  status_msg.data = deck_motion_shadow_status_ +
    (prediction->trusted_horizon_s > 0.0 ? ":TRUSTED" : ":LOW_CONFIDENCE");
  trusted_horizon_msg.data = prediction->trusted_horizon_s;
  deck_motion_shadow_status_pub_->publish(status_msg);
  deck_motion_shadow_trusted_horizon_pub_->publish(trusted_horizon_msg);

  nav_msgs::msg::Odometry state_msg;
  const rclcpp::Time sample_time{
    static_cast<int64_t>(estimate->sample_time_s * 1.0e9), now.get_clock_type()};
  state_msg.header.stamp = sample_time;
  state_msg.header.frame_id = "uav_centered_ned";
  state_msg.child_frame_id = "deck_landing_up";
  state_msg.pose.pose.position.x = estimate->position_ned_m.x();
  state_msg.pose.pose.position.y = estimate->position_ned_m.y();
  state_msg.pose.pose.position.z = estimate->position_ned_m.z();
  state_msg.pose.pose.orientation.w = estimate->orientation_deck_to_ned.w();
  state_msg.pose.pose.orientation.x = estimate->orientation_deck_to_ned.x();
  state_msg.pose.pose.orientation.y = estimate->orientation_deck_to_ned.y();
  state_msg.pose.pose.orientation.z = estimate->orientation_deck_to_ned.z();
  state_msg.twist.twist.linear.x = estimate->velocity_ned_mps.x();
  state_msg.twist.twist.linear.y = estimate->velocity_ned_mps.y();
  state_msg.twist.twist.linear.z = estimate->velocity_ned_mps.z();
  state_msg.twist.twist.angular.x = estimate->angular_velocity_ned_radps.x();
  state_msg.twist.twist.angular.y = estimate->angular_velocity_ned_radps.y();
  state_msg.twist.twist.angular.z = estimate->angular_velocity_ned_radps.z();
  state_msg.pose.covariance.fill(0.0);
  state_msg.twist.covariance.fill(0.0);
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      state_msg.pose.covariance[row * 6 + column] =
        estimate->translation_covariance(row, column);
      state_msg.pose.covariance[(row + 3) * 6 + column + 3] =
        estimate->rotation_covariance(row, column);
      state_msg.twist.covariance[row * 6 + column] =
        estimate->translation_covariance(row + 3, column + 3);
      state_msg.twist.covariance[(row + 3) * 6 + column + 3] =
        estimate->rotation_covariance(row + 3, column + 3);
    }
  }
  deck_motion_shadow_state_pub_->publish(state_msg);

  trajectory_msgs::msg::MultiDOFJointTrajectory trajectory_msg;
  trajectory_msg.header.stamp = now;
  trajectory_msg.header.frame_id = "uav_origin_ned";
  trajectory_msg.joint_names = {"deck_landing_up"};
  trajectory_msg.points.reserve(prediction->points.size());
  for (const auto & point : prediction->points) {
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint trajectory_point;
    geometry_msgs::msg::Transform transform;
    transform.translation.x = point.position_ned_m.x();
    transform.translation.y = point.position_ned_m.y();
    transform.translation.z = point.position_ned_m.z();
    transform.rotation.w = point.orientation_deck_to_ned.w();
    transform.rotation.x = point.orientation_deck_to_ned.x();
    transform.rotation.y = point.orientation_deck_to_ned.y();
    transform.rotation.z = point.orientation_deck_to_ned.z();
    trajectory_point.transforms.push_back(transform);

    geometry_msgs::msg::Twist twist;
    twist.linear.x = point.velocity_ned_mps.x();
    twist.linear.y = point.velocity_ned_mps.y();
    twist.linear.z = point.velocity_ned_mps.z();
    twist.angular.x = point.angular_velocity_ned_radps.x();
    twist.angular.y = point.angular_velocity_ned_radps.y();
    twist.angular.z = point.angular_velocity_ned_radps.z();
    trajectory_point.velocities.push_back(twist);

    geometry_msgs::msg::Twist acceleration;
    acceleration.linear.x = point.acceleration_ned_mps2.x();
    acceleration.linear.y = point.acceleration_ned_mps2.y();
    acceleration.linear.z = point.acceleration_ned_mps2.z();
    acceleration.angular.x = point.angular_acceleration_ned_radps2.x();
    acceleration.angular.y = point.angular_acceleration_ned_radps2.y();
    acceleration.angular.z = point.angular_acceleration_ned_radps2.z();
    trajectory_point.accelerations.push_back(acceleration);
    trajectory_point.time_from_start =
      rclcpp::Duration::from_seconds(point.relative_time_s);
    trajectory_msg.points.push_back(std::move(trajectory_point));
  }
  // 与 update_input 共用单线程 executor 下的严格 event sequence；rosbag 跨 topic 写入时间
  // 只用于存储，不再承担 callback tie-break 语义。
  std_msgs::msg::Float64MultiArray trajectory_origin_msg;
  trajectory_origin_msg.data = {
    static_cast<double>(deck_motion_shadow_replay_event_sequence_++),
    now.seconds(), estimate->sample_time_s};
  deck_motion_shadow_trajectory_origin_pub_->publish(trajectory_origin_msg);
  deck_motion_shadow_trajectory_pub_->publish(trajectory_msg);
}

void Px4ArucoLandingNode::publish_deck_plane_geometry_shadow(const rclcpp::Time & now)
{
  std_msgs::msg::String status_msg;
  status_msg.data = deck_plane_geometry_status_;
  deck_plane_status_pub_->publish(status_msg);

  if (!deck_plane_geometry_result_.valid) {
    return;
  }
  const auto & output = deck_plane_geometry_result_.output;

  geometry_msgs::msg::Vector3Stamped normal_msg;
  normal_msg.header.stamp = now;
  normal_msg.header.frame_id = target_pose_frame_id_;
  normal_msg.vector.x = output.upward_normal_ned.x();
  normal_msg.vector.y = output.upward_normal_ned.y();
  normal_msg.vector.z = output.upward_normal_ned.z();
  deck_plane_upward_normal_pub_->publish(normal_msg);

  std_msgs::msg::Float64 scalar_msg;
  scalar_msg.data = output.body_normal_gap_m;
  deck_plane_body_clearance_pub_->publish(scalar_msg);

  std_msgs::msg::Float64MultiArray skid_clearance_msg;
  skid_clearance_msg.data.assign(
    output.contact_gaps_m.begin(), output.contact_gaps_m.end());
  deck_plane_skid_clearances_pub_->publish(skid_clearance_msg);

  scalar_msg.data = output.minimum_contact_gap_m;
  deck_plane_minimum_skid_clearance_pub_->publish(scalar_msg);
  scalar_msg.data = output.maximum_contact_gap_m;
  deck_plane_maximum_skid_clearance_pub_->publish(scalar_msg);
  scalar_msg.data = output.contact_gap_spread_m;
  deck_plane_clearance_spread_pub_->publish(scalar_msg);

  std_msgs::msg::Int32 contact_index_msg;
  contact_index_msg.data = static_cast<int32_t>(output.first_contact_index);
  deck_plane_first_contact_point_index_pub_->publish(contact_index_msg);

  if (output.body_normal_relative_velocity_mps.has_value()) {
    scalar_msg.data = *output.body_normal_relative_velocity_mps;
    deck_plane_normal_relative_velocity_pub_->publish(scalar_msg);
  }

  bool all_contact_velocities_valid = true;
  std_msgs::msg::Float64MultiArray contact_velocity_msg;
  contact_velocity_msg.data.reserve(output.contact_normal_relative_velocity_mps.size());
  for (const auto & velocity : output.contact_normal_relative_velocity_mps) {
    if (!velocity.has_value()) {
      all_contact_velocities_valid = false;
      break;
    }
    contact_velocity_msg.data.push_back(*velocity);
  }
  if (all_contact_velocities_valid) {
    deck_plane_skid_normal_relative_velocities_pub_->publish(contact_velocity_msg);
  }

  geometry_msgs::msg::Vector3Stamped vector_msg;
  vector_msg.header.stamp = now;
  vector_msg.header.frame_id = target_pose_frame_id_;
  vector_msg.vector.x = output.tangential_position_error_ned_m.x();
  vector_msg.vector.y = output.tangential_position_error_ned_m.y();
  vector_msg.vector.z = output.tangential_position_error_ned_m.z();
  deck_plane_tangential_position_error_pub_->publish(vector_msg);

  if (output.tangential_relative_velocity_ned_mps.has_value()) {
    vector_msg.vector.x = output.tangential_relative_velocity_ned_mps->x();
    vector_msg.vector.y = output.tangential_relative_velocity_ned_mps->y();
    vector_msg.vector.z = output.tangential_relative_velocity_ned_mps->z();
    deck_plane_tangential_relative_velocity_pub_->publish(vector_msg);
  }
}

void Px4ArucoLandingNode::publish_deck_normal_calibration_debug()
{
  if (deck_normal_rate_valid_) {
    std_msgs::msg::Float64 rate_msg;
    rate_msg.data = deck_normal_rate_degps_;
    deck_normal_rate_pub_->publish(rate_msg);
  }
  if (marker_switch_normal_jump_valid_) {
    std_msgs::msg::Float64 jump_msg;
    jump_msg.data = marker_switch_normal_jump_deg_;
    marker_switch_normal_jump_pub_->publish(jump_msg);
    marker_switch_normal_jump_valid_ = false;
  }

  std_msgs::msg::Float64MultiArray normals_msg;
  normals_msg.data.reserve(12);
  for (const auto & normal : marker_normal_ned_by_id_) {
    normals_msg.data.push_back(normal.x());
    normals_msg.data.push_back(normal.y());
    normals_msg.data.push_back(normal.z());
  }
  marker_normals_by_id_pub_->publish(normals_msg);

  std_msgs::msg::UInt32 valid_mask_msg;
  valid_mask_msg.data = marker_normal_valid_mask_;
  marker_normal_valid_mask_pub_->publish(valid_mask_msg);
}

void Px4ArucoLandingNode::publish_terminal_stabilization_debug(
  const rclcpp::Time & now)
{
  std_msgs::msg::Bool enabled_msg;
  enabled_msg.data = terminal_stabilization_applied_;
  terminal_stabilization_enabled_pub_->publish(enabled_msg);

  std_msgs::msg::String mode_msg;
  mode_msg.data = terminal_stabilization_debug_valid_ ?
    terminal_normal_output_.mode : "DISABLED";
  terminal_stabilization_mode_pub_->publish(mode_msg);

  std_msgs::msg::String reason_msg;
  reason_msg.data = terminal_stabilization_debug_valid_ ?
    terminal_normal_output_.reason : "outside_visual_control_path";
  terminal_stabilization_reason_pub_->publish(reason_msg);

  std_msgs::msg::String divergence_msg;
  divergence_msg.data = terminal_attitude_safety_output_.reason;
  terminal_divergence_status_pub_->publish(divergence_msg);

  if (!terminal_stabilization_debug_valid_) {
    return;
  }

  geometry_msgs::msg::Vector3Stamped vector_msg;
  vector_msg.header.stamp = now;
  vector_msg.header.frame_id = target_pose_frame_id_;
  if (terminal_normal_output_.valid || terminal_normal_output_.enabled) {
    vector_msg.vector.x = terminal_normal_output_.desired_upward_normal_ned.x();
    vector_msg.vector.y = terminal_normal_output_.desired_upward_normal_ned.y();
    vector_msg.vector.z = terminal_normal_output_.desired_upward_normal_ned.z();
    terminal_desired_normal_pub_->publish(vector_msg);

    vector_msg.vector.x = terminal_normal_output_.desired_roll_pitch_rad.x();
    vector_msg.vector.y = terminal_normal_output_.desired_roll_pitch_rad.y();
    vector_msg.vector.z = 0.0;
    terminal_desired_roll_pitch_pub_->publish(vector_msg);

    vector_msg.vector.x = terminal_normal_output_.acceleration_bias_ned_mps2.x();
    vector_msg.vector.y = terminal_normal_output_.acceleration_bias_ned_mps2.y();
    vector_msg.vector.z = 0.0;
    terminal_acceleration_bias_pub_->publish(vector_msg);
  }

  if (terminal_combined_acceleration_valid_) {
    vector_msg.vector.x = terminal_combined_acceleration_ff_xy_.x();
    vector_msg.vector.y = terminal_combined_acceleration_ff_xy_.y();
    vector_msg.vector.z = 0.0;
    terminal_combined_acceleration_ff_pub_->publish(vector_msg);
  }

  if (have_vehicle_odometry_ && quaternion_is_valid(vehicle_odometry_.q.data())) {
    const Eigen::Vector2d actual = quaternion_to_roll_pitch(vehicle_odometry_.q.data());
    vector_msg.vector.x = actual.x();
    vector_msg.vector.y = actual.y();
    vector_msg.vector.z = 0.0;
    terminal_actual_roll_pitch_pub_->publish(vector_msg);

    if (terminal_normal_output_.valid || terminal_normal_output_.enabled) {
      vector_msg.vector.x = terminal_normal_output_.desired_roll_pitch_rad.x() - actual.x();
      vector_msg.vector.y = terminal_normal_output_.desired_roll_pitch_rad.y() - actual.y();
      vector_msg.vector.z = 0.0;
      terminal_attitude_error_pub_->publish(vector_msg);
    }
  }

  if (terminal_compliance_output_.active && terminal_compliance_output_.valid) {
    vector_msg.vector.x = terminal_compliance_output_.contact_anchor_xy_m.x();
    vector_msg.vector.y = terminal_compliance_output_.contact_anchor_xy_m.y();
    vector_msg.vector.z = 0.0;
    terminal_contact_anchor_pub_->publish(vector_msg);

    vector_msg.vector.x = terminal_compliance_output_.compliant_target_xy_m.x();
    vector_msg.vector.y = terminal_compliance_output_.compliant_target_xy_m.y();
    vector_msg.vector.z = 0.0;
    terminal_compliant_target_pub_->publish(vector_msg);
  }
}

void Px4ArucoLandingNode::publish_landing_window_debug()
{
  if (!landing_window_result_valid_) {
    return;
  }

  std_msgs::msg::Bool open_msg;
  open_msg.data = landing_window_result_.window_open;
  landing_window_open_pub_->publish(open_msg);

  std_msgs::msg::UInt32 reasons_msg;
  reasons_msg.data = landing_window_result_.reject_reasons;
  landing_window_reject_reasons_pub_->publish(reasons_msg);

  std_msgs::msg::Float64 duration_msg;
  duration_msg.data = landing_window_result_.satisfied_duration_s;
  landing_window_satisfied_duration_pub_->publish(duration_msg);
}

void Px4ArucoLandingNode::publish_relative_descent_debug()
{
  if (!relative_descent_debug_valid_ && !final_descent_debug_valid_) {
    return;
  }

  std_msgs::msg::Float64 height_msg;
  height_msg.data = relative_height_m_;
  relative_height_pub_->publish(height_msg);

  std_msgs::msg::Float64 reference_msg;
  reference_msg.data = relative_height_reference_m_;
  relative_height_reference_pub_->publish(reference_msg);

  if (relative_descent_debug_valid_) {
    std_msgs::msg::String phase_msg;
    phase_msg.data = relative_descent_phase_name(relative_descent_phase_);
    descent_phase_pub_->publish(phase_msg);
  }
}

void Px4ArucoLandingNode::publish_vertical_state(const rclcpp::Time & now)
{
  if (!vertical_state_estimator_enabled_ || !vertical_state_measurement_valid_) {
    return;
  }

  const double observation_age_s =
    now.seconds() - last_vertical_state_measurement_receipt_time_s_;
  if (!std::isfinite(observation_age_s) || observation_age_s < 0.0 ||
    observation_age_s > estimator_output_timeout_s_)
  {
    return;
  }

  const auto estimate = vertical_state_estimator_->estimate();
  if (!estimate.has_value()) {
    return;
  }

  const double state_age_s = now.seconds() - estimate->sample_time_s;
  if (!std::isfinite(state_age_s) || state_age_s < 0.0) {
    return;
  }
  const double prediction_horizon_s = std::clamp(
    state_age_s + vertical_prediction_horizon_s_, 0.0, 0.50);
  const double predicted_z_ned_m =
    estimate->deck_z_ned_m +
    estimate->deck_vertical_velocity_ned_mps * prediction_horizon_s;
  if (!std::isfinite(predicted_z_ned_m)) {
    return;
  }

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = now;
  msg.header.frame_id = target_pose_frame_id_;
  msg.child_frame_id = "vertical_estimated_deck";
  msg.pose.pose.position.z = predicted_z_ned_m;
  msg.pose.pose.orientation.w = 1.0;
  msg.twist.twist.linear.z = estimate->deck_vertical_velocity_ned_mps;
  msg.pose.covariance.fill(0.0);
  msg.twist.covariance.fill(0.0);
  constexpr double kUnestimatedVariance = 1.0e6;
  msg.pose.covariance[0] = kUnestimatedVariance;
  msg.pose.covariance[7] = kUnestimatedVariance;
  msg.pose.covariance[14] = estimate->covariance(0, 0);
  msg.pose.covariance[21] = kUnestimatedVariance;
  msg.pose.covariance[28] = kUnestimatedVariance;
  msg.pose.covariance[35] = kUnestimatedVariance;
  msg.twist.covariance[0] = kUnestimatedVariance;
  msg.twist.covariance[7] = kUnestimatedVariance;
  msg.twist.covariance[14] = estimate->covariance(1, 1);
  msg.twist.covariance[21] = kUnestimatedVariance;
  msg.twist.covariance[28] = kUnestimatedVariance;
  msg.twist.covariance[35] = kUnestimatedVariance;
  vertical_state_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_raw_relative_height(const rclcpp::Time & now)
{
  const double observation_age_s =
    now.seconds() - last_vertical_state_measurement_receipt_time_s_;
  if (!raw_relative_height_valid_ || !std::isfinite(observation_age_s) ||
    observation_age_s < 0.0 || observation_age_s > estimator_output_timeout_s_)
  {
    return;
  }

  std_msgs::msg::Float64 msg;
  msg.data = raw_relative_height_m_;
  raw_relative_height_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_relative_vertical_velocity(
  const rclcpp::Time & now)
{
  if (!local_position_.v_z_valid || !std::isfinite(local_position_.vz)) {
    return;
  }

  const auto estimate = predicted_vertical_state(now);
  if (!estimate.has_value()) {
    return;
  }
  const double relative_vertical_velocity_mps =
    estimate->deck_vertical_velocity_ned_mps - local_position_.vz;
  if (!std::isfinite(relative_vertical_velocity_mps)) {
    return;
  }

  std_msgs::msg::Float64 msg;
  msg.data = relative_vertical_velocity_mps;
  relative_vertical_velocity_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_uav_vertical_velocity()
{
  if (!local_position_.v_z_valid || !std::isfinite(local_position_.vz)) {
    return;
  }

  std_msgs::msg::Float64 msg;
  msg.data = local_position_.vz;
  uav_vertical_velocity_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_touchdown_hold_debug()
{
  if (!touchdown_hold_debug_valid_) {
    return;
  }

  std_msgs::msg::Float64 reference_msg;
  reference_msg.data = touchdown_hold_output_.relative_height_reference_m;
  touchdown_hold_relative_height_reference_pub_->publish(reference_msg);

  std_msgs::msg::Float64 target_msg;
  target_msg.data = touchdown_hold_output_.vertical_target_z_ned_m;
  touchdown_hold_vertical_target_pub_->publish(target_msg);

  std_msgs::msg::String mode_msg;
  mode_msg.data = touchdown_hold_mode_name(touchdown_hold_output_.mode);
  touchdown_hold_mode_pub_->publish(mode_msg);

  std_msgs::msg::String reason_msg;
  reason_msg.data = touchdown_hold_reason_name(touchdown_hold_output_.reason);
  touchdown_hold_reason_pub_->publish(reason_msg);
}

void Px4ArucoLandingNode::publish_final_descent_debug()
{
  if (!final_descent_debug_valid_) {
    return;
  }

  std_msgs::msg::String msg;
  msg.data = final_descent_phase_name(final_descent_output_.phase);
  final_descent_phase_pub_->publish(msg);
}

void Px4ArucoLandingNode::publish_touchdown_debug()
{
  if (!touchdown_result_valid_) {
    return;
  }

  std_msgs::msg::String status_msg;
  status_msg.data = touchdown_status_name(touchdown_result_.status);
  touchdown_status_pub_->publish(status_msg);

  std_msgs::msg::UInt32 evidence_msg;
  evidence_msg.data = touchdown_result_.evidence_mask;
  touchdown_evidence_pub_->publish(evidence_msg);

  std_msgs::msg::Float64 duration_msg;
  duration_msg.data = touchdown_result_.candidate_duration_s;
  touchdown_candidate_duration_pub_->publish(duration_msg);

  std_msgs::msg::Bool confirmed_msg;
  confirmed_msg.data = touchdown_result_.confirmed_latched;
  touchdown_confirmed_pub_->publish(confirmed_msg);
}

void Px4ArucoLandingNode::publish_guidance_source()
{
  std_msgs::msg::String msg;
  switch (state_) {
    case LandingState::WAIT_DECK_GNSS:
      msg.data = "GNSS_WAIT";
      break;
    case LandingState::RENDEZVOUS_GNSS:
      msg.data = "GNSS_RENDEZVOUS";
      break;
    case LandingState::ACQUIRE_ARUCO:
      msg.data = "GNSS_SEARCH";
      break;
    case LandingState::VISUAL_HANDOVER:
      msg.data = "BLENDING";
      break;
    case LandingState::TRACK_TARGET:
      switch (tracking_controller_->mode()) {
        case TrackingControlMode::kRawVisualPosition:
          msg.data = "VISION_RAW";
          break;
        case TrackingControlMode::kEstimatedPosition:
          msg.data = "VISION_ESTIMATED";
          break;
        case TrackingControlMode::kEstimatedPositionVelocityFeedforward:
          msg.data = "VISION_ESTIMATED_FF";
          break;
        case TrackingControlMode::kPredictedPositionVelocityFeedforward:
          msg.data = "VISION_PREDICTED_FF";
          break;
        case TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward:
          msg.data = "VISION_PREDICTION_INFORMED_REFERENCE_FF";
          break;
        case TrackingControlMode::kRelativeMpc:
          msg.data = relative_mpc_result_.success ?
            "VISION_RELATIVE_MPC" : "VISION_RELATIVE_MPC_RULE_BASED_FALLBACK";
          break;
        case TrackingControlMode::kRelativeMpcAccelerationOnlyXy:
          msg.data = relative_mpc_result_.success ?
            "VISION_RELATIVE_MPC_ACCELERATION_ONLY_XY" :
            "VISION_RELATIVE_MPC_ACCELERATION_ONLY_XY_RULE_BASED_FALLBACK";
          break;
        case TrackingControlMode::kPredictionInformedReferenceMpc:
          msg.data = relative_mpc_result_.success ?
            "VISION_PREDICTION_INFORMED_REFERENCE_MPC" :
            "VISION_PREDICTION_INFORMED_REFERENCE_MPC_RULE_BASED_FALLBACK";
          break;
        case TrackingControlMode::kGnssVisualRelativeVelocity:
          msg.data = "VISION_GNSS_VISUAL_RELATIVE_VELOCITY";
          break;
      }
      break;
    case LandingState::WAIT_LANDING_WINDOW:
      if (descent_reentry_locked_) {
        msg.data = "LANDING_WINDOW_REAUTH_REQUIRED";
      } else {
        msg.data = landing_window_result_valid_ && landing_window_result_.window_open ?
          "LANDING_WINDOW_OPEN" : "LANDING_WINDOW_WAIT";
      }
      break;
    case LandingState::DESCEND:
      msg.data = "RELATIVE_DESCENT";
      break;
    case LandingState::TEST_HEIGHT_HOLD:
      msg.data = "TEST_HEIGHT_HOLD";
      break;
    case LandingState::FINAL_DESCENT:
      msg.data = "FINAL_DESCENT";
      break;
    case LandingState::TOUCHDOWN_CANDIDATE_HOLD:
      msg.data = "TOUCHDOWN_CANDIDATE_HOLD";
      break;
    case LandingState::TOUCHDOWN_HOLD:
      msg.data = "TOUCHDOWN_HOLD";
      break;
    case LandingState::RECOVER_CLIMB:
      msg.data = "RECOVER_CLIMB";
      break;
    case LandingState::RECOVER_TO_GNSS:
      msg.data = "GNSS_RECOVERY";
      break;
    case LandingState::CENTER_ABOVE_MARKER:
    case LandingState::DESCEND_WITH_TRACKING:
      msg.data = "LEGACY_VISION";
      break;
    default:
      msg.data = "NONE";
      break;
  }
  guidance_source_pub_->publish(msg);
}

const char * Px4ArucoLandingNode::state_name(LandingState state)
{
  switch (state) {
    case LandingState::INIT:
      return "INIT";
    case LandingState::WAIT_FOR_PX4:
      return "WAIT_FOR_PX4";
    case LandingState::OFFBOARD_PRE_STREAM:
      return "OFFBOARD_PRE_STREAM";
    case LandingState::ARM_AND_TAKEOFF:
      return "ARM_AND_TAKEOFF";
    case LandingState::WAIT_DECK_GNSS:
      return "WAIT_DECK_GNSS";
    case LandingState::RENDEZVOUS_GNSS:
      return "RENDEZVOUS_GNSS";
    case LandingState::ACQUIRE_ARUCO:
      return "ACQUIRE_ARUCO";
    case LandingState::VISUAL_HANDOVER:
      return "VISUAL_HANDOVER";
    case LandingState::TRACK_TARGET:
      return "TRACK_TARGET";
    case LandingState::WAIT_LANDING_WINDOW:
      return "WAIT_LANDING_WINDOW";
    case LandingState::DESCEND:
      return "DESCEND";
    case LandingState::TEST_HEIGHT_HOLD:
      return "TEST_HEIGHT_HOLD";
    case LandingState::FINAL_DESCENT:
      return "FINAL_DESCENT";
    case LandingState::TOUCHDOWN_CANDIDATE_HOLD:
      return "TOUCHDOWN_CANDIDATE_HOLD";
    case LandingState::TOUCHDOWN_HOLD:
      return "TOUCHDOWN_HOLD";
    case LandingState::RECOVER_CLIMB:
      return "RECOVER_CLIMB";
    case LandingState::RECOVER_TO_GNSS:
      return "RECOVER_TO_GNSS";
    case LandingState::GOTO_ARUCO_AREA:
      return "GOTO_ARUCO_AREA";
    case LandingState::WAIT_ARUCO:
      return "WAIT_ARUCO";
    case LandingState::CENTER_ABOVE_MARKER:
      return "CENTER_ABOVE_MARKER";
    case LandingState::DESCEND_WITH_TRACKING:
      return "DESCEND_WITH_TRACKING";
    case LandingState::FINAL_LAND:
      return "FINAL_LAND";
    case LandingState::DONE:
      return "DONE";
    case LandingState::ABORT:
      return "ABORT";
  }
  return "UNKNOWN";
}

const char * Px4ArucoLandingNode::relative_descent_phase_name(
  RelativeDescentPhase phase)
{
  switch (phase) {
    case RelativeDescentPhase::kWaitingWindow:
      return "WAITING_WINDOW";
    case RelativeDescentPhase::kDescending:
      return "DESCENDING";
    case RelativeDescentPhase::kPaused:
      return "PAUSED";
    case RelativeDescentPhase::kRecovering:
      return "RECOVERING";
    case RelativeDescentPhase::kTestHeightHold:
      return "TEST_HEIGHT_HOLD";
  }
  return "UNKNOWN";
}

const char * Px4ArucoLandingNode::final_descent_phase_name(FinalDescentPhase phase)
{
  switch (phase) {
    case FinalDescentPhase::kWaitingAuthorization:
      return "WAITING_AUTHORIZATION";
    case FinalDescentPhase::kDescending:
      return "DESCENDING";
    case FinalDescentPhase::kCandidateHold:
      return "CANDIDATE_HOLD";
    case FinalDescentPhase::kTouchdownHold:
      return "TOUCHDOWN_HOLD";
    case FinalDescentPhase::kPaused:
      return "PAUSED";
    case FinalDescentPhase::kRecoveryRequested:
      return "RECOVERY_REQUESTED";
  }
  return "UNKNOWN";
}

const char * Px4ArucoLandingNode::touchdown_status_name(TouchdownStatus status)
{
  switch (status) {
    case TouchdownStatus::kInsufficientEvidence:
      return "INSUFFICIENT_EVIDENCE";
    case TouchdownStatus::kAirborne:
      return "AIRBORNE";
    case TouchdownStatus::kCandidate:
      return "CANDIDATE";
    case TouchdownStatus::kConfirmed:
      return "CONFIRMED";
    case TouchdownStatus::kRejectedUnsafe:
      return "REJECTED_UNSAFE";
  }
  return "UNKNOWN";
}

const char * Px4ArucoLandingNode::touchdown_hold_mode_name(TouchdownHoldMode mode)
{
  switch (mode) {
    case TouchdownHoldMode::kRelativeDeckHold:
      return "RELATIVE_DECK_HOLD";
    case TouchdownHoldMode::kStationaryDeckHold:
      return "STATIONARY_DECK_HOLD";
    case TouchdownHoldMode::kHoldLastTarget:
      return "HOLD_LAST_TARGET";
  }
  return "UNKNOWN";
}

const char * Px4ArucoLandingNode::touchdown_hold_reason_name(
  TouchdownHoldReason reason)
{
  switch (reason) {
    case TouchdownHoldReason::kTrackingDeck:
      return "TRACKING_DECK";
    case TouchdownHoldReason::kDeckMotionBelowThreshold:
      return "DECK_MOTION_BELOW_THRESHOLD";
    case TouchdownHoldReason::kDeckStateInvalid:
      return "DECK_STATE_INVALID";
  }
  return "UNKNOWN";
}

double Px4ArucoLandingNode::quaternion_to_yaw(const float q[4])
{
  const double norm = std::sqrt(
    static_cast<double>(q[0]) * q[0] +
    static_cast<double>(q[1]) * q[1] +
    static_cast<double>(q[2]) * q[2] +
    static_cast<double>(q[3]) * q[3]);
  const double w = q[0] / norm;
  const double x = q[1] / norm;
  const double y = q[2] / norm;
  const double z = q[3] / norm;
  return std::atan2(
    2.0 * (w * z + x * y),
    1.0 - 2.0 * (y * y + z * z));
}

Eigen::Vector2d Px4ArucoLandingNode::quaternion_to_roll_pitch(const float q[4])
{
  const double norm = std::sqrt(
    static_cast<double>(q[0]) * q[0] +
    static_cast<double>(q[1]) * q[1] +
    static_cast<double>(q[2]) * q[2] +
    static_cast<double>(q[3]) * q[3]);
  const double w = q[0] / norm;
  const double x = q[1] / norm;
  const double y = q[2] / norm;
  const double z = q[3] / norm;
  const double roll = std::atan2(
    2.0 * (w * x + y * z),
    1.0 - 2.0 * (x * x + y * y));
  const double pitch = std::asin(std::clamp(
    2.0 * (w * y - z * x), -1.0, 1.0));
  return {roll, pitch};
}

bool Px4ArucoLandingNode::quaternion_is_valid(const float q[4])
{
  if (!std::isfinite(q[0]) ||
    !std::isfinite(q[1]) ||
    !std::isfinite(q[2]) ||
    !std::isfinite(q[3]))
  {
    return false;
  }

  const double norm_squared =
    static_cast<double>(q[0]) * q[0] +
    static_cast<double>(q[1]) * q[1] +
    static_cast<double>(q[2]) * q[2] +
    static_cast<double>(q[3]) * q[3];
  return norm_squared > kMinimumQuaternionNorm * kMinimumQuaternionNorm;
}

}  // namespace aruco_precision_landing_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(
      std::make_shared<aruco_precision_landing_cpp::Px4ArucoLandingNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(
      rclcpp::get_logger("px4_aruco_landing_node"),
      "Failed to start PX4 ArUco landing controller: %s",
      exception.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
