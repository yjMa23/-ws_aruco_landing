import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("aruco_precision_landing_cpp")
    default_config = os.path.join(
        package_share, "config", "px4_aruco_landing.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the PX4 ArUco landing parameter file.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the ROS simulation clock.",
            ),
            DeclareLaunchArgument(
                "tracking_mode",
                default_value="PREDICTED_POSITION_VELOCITY_FF",
                description="Moving-target tracking control mode.",
            ),
            DeclareLaunchArgument(
                "fixed_lag_innovation_mpc_shadow_enabled",
                default_value="false",
                description="Enable the default-off fixed-lag innovation MPC production shadow diagnostics.",
            ),
            DeclareLaunchArgument(
                "fixed_lag_innovation_mpc_control_authority_enabled",
                default_value="false",
                description="Enable fixed-lag innovation Relative-MPC control authority at safe altitude only.",
            ),
            DeclareLaunchArgument(
                "control_rate_hz",
                default_value="20.0",
                description="High-level landing controller update rate.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_sample_period_s",
                default_value="0.05",
                description="Relative MPC discretization period; must equal 1/control_rate_hz in MPC modes.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_horizon_steps",
                default_value="20",
                description="Relative MPC prediction horizon in discrete steps.",
            ),
            DeclareLaunchArgument(
                "prediction_informed_reference_shadow_only",
                default_value="true",
                description="Keep prediction-informed reference diagnostic-only unless the explicit B1 mode is selected.",
            ),
            DeclareLaunchArgument(
                "rendezvous_altitude_m",
                default_value="5.0",
                description="GNSS rendezvous and safe-altitude visual tracking height.",
            ),
            DeclareLaunchArgument(
                "prediction_horizon_s",
                default_value="0.10",
                description="Additional constant-velocity prediction horizon in seconds.",
            ),
            DeclareLaunchArgument(
                "prediction_informed_reference_lookahead_s",
                default_value="0.45",
                description="Prediction-informed horizontal reference lookahead; must not exceed the frozen 0.55 s trusted horizon.",
            ),
            DeclareLaunchArgument(
                "velocity_feedforward_gain",
                default_value="1.0",
                description="Deck velocity feedforward gain.",
            ),
            DeclareLaunchArgument(
                "relative_velocity_gain",
                default_value="0.25",
                description="Relative velocity damping gain.",
            ),
            DeclareLaunchArgument(
                "gnss_visual_position_gain",
                default_value="0.95",
                description="Outer position-error gain for GNSS_VISUAL_RELATIVE_VELOCITY tracking.",
            ),
            DeclareLaunchArgument(
                "gnss_capture_damping_enabled",
                default_value="false",
                description="Enable GNSS-assisted capture damping for PREDICTION_INFORMED_REFERENCE_MPC.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_maximum_acceleration_increment_mps2",
                default_value="0.25",
                description="Maximum per-cycle change of Relative MPC horizontal acceleration command.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_acceleration_feedforward_scale",
                default_value="1.0",
                description="Scale applied only when sending Relative MPC horizontal acceleration feedforward to PX4.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_deck_acceleration_disturbance_scale",
                default_value="1.0",
                description="Scale estimated deck acceleration before it enters the Relative MPC disturbance model.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_use_deck_acceleration_disturbance",
                default_value="true",
                description="Use estimated deck acceleration as the Relative MPC disturbance input.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_position_state_weight_scale",
                default_value="1.0",
                description="Scale Relative MPC stage and terminal position state weights only.",
            ),
            DeclareLaunchArgument(
                "relative_mpc_velocity_state_weight_scale",
                default_value="1.0",
                description="Scale Relative MPC stage and terminal relative-velocity state weights only.",
            ),
            DeclareLaunchArgument(
                "adaptive_relative_velocity_gain_enabled",
                default_value="true",
                description="Enable acceleration-aware relative velocity gain scheduling.",
            ),
            DeclareLaunchArgument(
                "adaptive_gain_min",
                default_value="0.25",
                description="Minimum scheduled relative velocity gain.",
            ),
            DeclareLaunchArgument(
                "adaptive_gain_max",
                default_value="1.2",
                description="Maximum scheduled relative velocity gain.",
            ),
            DeclareLaunchArgument(
                "adaptive_acceleration_low_threshold_mps2",
                default_value="0.05",
                description="Acceleration threshold below which minimum gain is used.",
            ),
            DeclareLaunchArgument(
                "adaptive_acceleration_high_threshold_mps2",
                default_value="0.35",
                description="Acceleration threshold above which maximum gain is used.",
            ),
            DeclareLaunchArgument(
                "adaptive_max_acceleration_mps2",
                default_value="1.50",
                description="Maximum acceleration magnitude accepted by the scheduler.",
            ),
            DeclareLaunchArgument(
                "adaptive_acceleration_filter_gain",
                default_value="0.20",
                description="First-order acceleration filter gain.",
            ),
            DeclareLaunchArgument(
                "vertical_velocity_feedforward_enabled",
                default_value="true",
                description="Enable deck vertical-velocity feedforward during relative descent.",
            ),
            DeclareLaunchArgument(
                "vertical_velocity_feedforward_gain",
                default_value="1.0",
                description="Gain applied to estimated deck NED vertical velocity.",
            ),
            DeclareLaunchArgument(
                "vertical_velocity_feedforward_max_mps",
                default_value="0.60",
                description="Absolute vertical velocity feedforward limit.",
            ),
            DeclareLaunchArgument(
                "touchdown_detector_enabled",
                default_value="true",
                description="Enable parallel touchdown evidence evaluation.",
            ),
            DeclareLaunchArgument(
                "touchdown_px4_status_timeout_s",
                default_value="0.20",
                description="Maximum accepted PX4 land-detector age.",
            ),
            DeclareLaunchArgument(
                "touchdown_visual_timeout_s",
                default_value="0.20",
                description="Maximum accepted visual-height age.",
            ),
            DeclareLaunchArgument(
                "touchdown_low_height_enter_m",
                default_value="0.18",
                description="Relative-height threshold for entering low-height evidence.",
            ),
            DeclareLaunchArgument(
                "touchdown_low_height_exit_m",
                default_value="0.28",
                description="Relative-height threshold for leaving low-height evidence.",
            ),
            DeclareLaunchArgument(
                "touchdown_max_relative_vertical_speed_mps",
                default_value="0.12",
                description="Maximum relative vertical speed accepted as low motion.",
            ),
            DeclareLaunchArgument(
                "touchdown_max_uav_vertical_speed_mps",
                default_value="0.15",
                description="Maximum UAV vertical speed accepted as low motion.",
            ),
            DeclareLaunchArgument(
                "touchdown_max_relative_horizontal_speed_mps",
                default_value="0.15",
                description=(
                    "Maximum UAV-to-deck horizontal relative speed accepted when "
                    "PX4 reports horizontal movement."
                ),
            ),
            DeclareLaunchArgument(
                "touchdown_candidate_required_duration_s",
                default_value="0.50",
                description="Continuous candidate duration required for confirmation.",
            ),
            DeclareLaunchArgument(
                "final_descent_enabled",
                default_value="false",
                description="Explicitly enable final descent below the relative descent test height.",
            ),
            DeclareLaunchArgument(
                "final_descent_entry_height_m",
                default_value="0.50",
                description="Relative height at which final descent is allowed to start.",
            ),
            DeclareLaunchArgument(
                "final_descent_approach_rate_mps",
                default_value="0.12",
                description="final descent approach rate above the near-contact slowdown height.",
            ),
            DeclareLaunchArgument(
                "final_descent_contact_rate_mps",
                default_value="0.03",
                description="final descent low-speed descent rate in the near-contact segment.",
            ),
            DeclareLaunchArgument(
                "final_descent_contact_slowdown_height_m",
                default_value="0.25",
                description="Relative height at which final descent switches to the contact rate.",
            ),
            DeclareLaunchArgument(
                "final_descent_terminal_entry_height_m",
                default_value="0.20",
                description="Reference height where the safe terminal touchdown segment begins.",
            ),
            DeclareLaunchArgument(
                "final_descent_minimum_command_height_m",
                default_value="0.05",
                description="Minimum relative-height command used to achieve physical deck contact.",
            ),
            DeclareLaunchArgument(
                "final_descent_max_reference_tracking_error_m",
                default_value="0.20",
                description="Maximum relative-height tracking error before final descent pauses.",
            ),
            DeclareLaunchArgument(
                "relative_descent_enabled",
                default_value="false",
                description="Explicitly enable relative-height descent to the test height.",
            ),
            DeclareLaunchArgument(
                "descent_minimum_test_height_m",
                default_value="0.50",
                description="Minimum relative-height reference allowed before final descent.",
            ),
            DeclareLaunchArgument(
                "descent_fast_rate_mps",
                default_value="0.50",
                description="relative descent rate above the fast-height threshold.",
            ),
            DeclareLaunchArgument(
                "descent_medium_rate_mps",
                default_value="0.30",
                description="relative descent rate in the middle-height segment.",
            ),
            DeclareLaunchArgument(
                "descent_slow_rate_mps",
                default_value="0.12",
                description="relative descent rate immediately above the final descent entry height.",
            ),
            DeclareLaunchArgument(
                "landing_window_minimum_relative_height_m",
                default_value="0.20",
                description="Minimum valid estimated relative height for landing-window evaluation.",
            ),
            DeclareLaunchArgument(
                "terminal_contact_stabilization_enabled",
                default_value="false",
                description="Explicitly enable terminal contact stabilization.",
            ),
            DeclareLaunchArgument(
                "terminal_contact_stabilization_shadow_only",
                default_value="true",
                description="Compute terminal contact stabilization diagnostics without applying terminal output.",
            ),
            DeclareLaunchArgument(
                "terminal_contact_stabilization_rehearsal_enabled",
                default_value="false",
                description="Enable bounded SITL-only active rehearsal at TEST_HEIGHT_HOLD.",
            ),
            DeclareLaunchArgument(
                "terminal_contact_stabilization_scenario",
                default_value="none",
                description="Safety-whitelist scenario name; never used as a normal measurement.",
            ),
            DeclareLaunchArgument(
                "vehicle_status_topic",
                default_value="/fmu/out/vehicle_status_v4",
                description="PX4 VehicleStatus output topic.",
            ),
            DeclareLaunchArgument(
                "vehicle_local_position_topic",
                default_value="/fmu/out/vehicle_local_position_v1",
                description="PX4 VehicleLocalPosition output topic.",
            ),
            DeclareLaunchArgument(
                "vehicle_land_detected_topic",
                default_value="/fmu/out/vehicle_land_detected",
                description="PX4 VehicleLandDetected output topic.",
            ),
            DeclareLaunchArgument(
                "deck_gps_fix_topic",
                default_value="/deck/gps/fix",
                description="Deck GNSS NavSatFix topic.",
            ),
            DeclareLaunchArgument(
                "deck_gps_velocity_topic",
                default_value="/deck/gps/velocity",
                description="Deck GNSS ENU velocity topic.",
            ),
            Node(
                package="aruco_precision_landing_cpp",
                executable="px4_aruco_landing_node",
                name="px4_aruco_landing_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("config_file"),
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "tracking.mode": ParameterValue(
                            LaunchConfiguration("tracking_mode"), value_type=str
                        ),
                        "fixed_lag_innovation_mpc_shadow.enabled": ParameterValue(
                            LaunchConfiguration("fixed_lag_innovation_mpc_shadow_enabled"),
                            value_type=bool,
                        ),
                        "fixed_lag_innovation_mpc_control_authority.enabled": ParameterValue(
                            LaunchConfiguration(
                                "fixed_lag_innovation_mpc_control_authority_enabled"
                            ),
                            value_type=bool,
                        ),
                        "control_rate_hz": ParameterValue(
                            LaunchConfiguration("control_rate_hz"), value_type=float
                        ),
                        "relative_mpc.sample_period_s": ParameterValue(
                            LaunchConfiguration("relative_mpc_sample_period_s"), value_type=float
                        ),
                        "relative_mpc.horizon_steps": ParameterValue(
                            LaunchConfiguration("relative_mpc_horizon_steps"), value_type=int
                        ),
                        "prediction_informed_reference.shadow_only": ParameterValue(
                            LaunchConfiguration("prediction_informed_reference_shadow_only"),
                            value_type=bool,
                        ),
                        "rendezvous_altitude_m": ParameterValue(
                            LaunchConfiguration("rendezvous_altitude_m"), value_type=float
                        ),
                        "motion_predictor.additional_prediction_horizon_s": ParameterValue(
                            LaunchConfiguration("prediction_horizon_s"), value_type=float
                        ),
                        "prediction_informed_reference.lookahead_s": ParameterValue(
                            LaunchConfiguration("prediction_informed_reference_lookahead_s"),
                            value_type=float,
                        ),
                        "tracking.velocity_feedforward_gain": ParameterValue(
                            LaunchConfiguration("velocity_feedforward_gain"),
                            value_type=float,
                        ),
                        "tracking.relative_velocity_gain": ParameterValue(
                            LaunchConfiguration("relative_velocity_gain"), value_type=float
                        ),
                        "tracking.gnss_visual_position_gain": ParameterValue(
                            LaunchConfiguration("gnss_visual_position_gain"), value_type=float
                        ),
                        "tracking.gnss_capture_damping.enabled": ParameterValue(
                            LaunchConfiguration("gnss_capture_damping_enabled"), value_type=bool
                        ),
                        "relative_mpc.maximum_acceleration_increment_mps2": ParameterValue(
                            LaunchConfiguration("relative_mpc_maximum_acceleration_increment_mps2"),
                            value_type=float,
                        ),
                        "relative_mpc.acceleration_feedforward_scale": ParameterValue(
                            LaunchConfiguration("relative_mpc_acceleration_feedforward_scale"),
                            value_type=float,
                        ),
                        "relative_mpc.deck_acceleration_disturbance_scale": ParameterValue(
                            LaunchConfiguration("relative_mpc_deck_acceleration_disturbance_scale"),
                            value_type=float,
                        ),
                        "relative_mpc.use_deck_acceleration_disturbance": ParameterValue(
                            LaunchConfiguration("relative_mpc_use_deck_acceleration_disturbance"),
                            value_type=bool,
                        ),
                        "relative_mpc.position_state_weight_scale": ParameterValue(
                            LaunchConfiguration("relative_mpc_position_state_weight_scale"),
                            value_type=float,
                        ),
                        "relative_mpc.velocity_state_weight_scale": ParameterValue(
                            LaunchConfiguration("relative_mpc_velocity_state_weight_scale"),
                            value_type=float,
                        ),
                        "tracking.adaptive_relative_velocity_gain.enabled": ParameterValue(
                            LaunchConfiguration("adaptive_relative_velocity_gain_enabled"),
                            value_type=bool,
                        ),
                        "tracking.adaptive_relative_velocity_gain.min_gain": ParameterValue(
                            LaunchConfiguration("adaptive_gain_min"), value_type=float
                        ),
                        "tracking.adaptive_relative_velocity_gain.max_gain": ParameterValue(
                            LaunchConfiguration("adaptive_gain_max"), value_type=float
                        ),
                        "tracking.adaptive_relative_velocity_gain.acceleration_low_threshold_mps2": ParameterValue(
                            LaunchConfiguration(
                                "adaptive_acceleration_low_threshold_mps2"
                            ),
                            value_type=float,
                        ),
                        "tracking.adaptive_relative_velocity_gain.acceleration_high_threshold_mps2": ParameterValue(
                            LaunchConfiguration(
                                "adaptive_acceleration_high_threshold_mps2"
                            ),
                            value_type=float,
                        ),
                        "tracking.adaptive_relative_velocity_gain.max_acceleration_mps2": ParameterValue(
                            LaunchConfiguration("adaptive_max_acceleration_mps2"),
                            value_type=float,
                        ),
                        "tracking.adaptive_relative_velocity_gain.acceleration_filter_gain": ParameterValue(
                            LaunchConfiguration("adaptive_acceleration_filter_gain"),
                            value_type=float,
                        ),
                        "vertical_velocity_feedforward.enabled": ParameterValue(
                            LaunchConfiguration("vertical_velocity_feedforward_enabled"),
                            value_type=bool,
                        ),
                        "vertical_velocity_feedforward.deck_velocity_gain": ParameterValue(
                            LaunchConfiguration("vertical_velocity_feedforward_gain"),
                            value_type=float,
                        ),
                        "vertical_velocity_feedforward.max_abs_mps": ParameterValue(
                            LaunchConfiguration("vertical_velocity_feedforward_max_mps"),
                            value_type=float,
                        ),
                        "touchdown_detector.enabled": ParameterValue(
                            LaunchConfiguration("touchdown_detector_enabled"),
                            value_type=bool,
                        ),
                        "touchdown_detector.px4_status_timeout_s": ParameterValue(
                            LaunchConfiguration("touchdown_px4_status_timeout_s"),
                            value_type=float,
                        ),
                        "touchdown_detector.visual_timeout_s": ParameterValue(
                            LaunchConfiguration("touchdown_visual_timeout_s"),
                            value_type=float,
                        ),
                        "touchdown_detector.low_height_enter_m": ParameterValue(
                            LaunchConfiguration("touchdown_low_height_enter_m"),
                            value_type=float,
                        ),
                        "touchdown_detector.low_height_exit_m": ParameterValue(
                            LaunchConfiguration("touchdown_low_height_exit_m"),
                            value_type=float,
                        ),
                        "touchdown_detector.max_relative_vertical_speed_mps": ParameterValue(
                            LaunchConfiguration(
                                "touchdown_max_relative_vertical_speed_mps"
                            ),
                            value_type=float,
                        ),
                        "touchdown_detector.max_uav_vertical_speed_mps": ParameterValue(
                            LaunchConfiguration("touchdown_max_uav_vertical_speed_mps"),
                            value_type=float,
                        ),
                        "touchdown_detector.max_relative_horizontal_speed_mps": ParameterValue(
                            LaunchConfiguration(
                                "touchdown_max_relative_horizontal_speed_mps"
                            ),
                            value_type=float,
                        ),
                        "touchdown_detector.candidate_required_duration_s": ParameterValue(
                            LaunchConfiguration(
                                "touchdown_candidate_required_duration_s"
                            ),
                            value_type=float,
                        ),
                        "final_descent.enabled": ParameterValue(
                            LaunchConfiguration("final_descent_enabled"),
                            value_type=bool,
                        ),
                        "final_descent.entry_height_m": ParameterValue(
                            LaunchConfiguration("final_descent_entry_height_m"),
                            value_type=float,
                        ),
                        "final_descent.approach_rate_mps": ParameterValue(
                            LaunchConfiguration("final_descent_approach_rate_mps"),
                            value_type=float,
                        ),
                        "final_descent.contact_rate_mps": ParameterValue(
                            LaunchConfiguration("final_descent_contact_rate_mps"),
                            value_type=float,
                        ),
                        "final_descent.contact_slowdown_height_m": ParameterValue(
                            LaunchConfiguration(
                                "final_descent_contact_slowdown_height_m"
                            ),
                            value_type=float,
                        ),
                        "final_descent.terminal_descent_entry_height_m": ParameterValue(
                            LaunchConfiguration(
                                "final_descent_terminal_entry_height_m"
                            ),
                            value_type=float,
                        ),
                        "final_descent.minimum_command_height_m": ParameterValue(
                            LaunchConfiguration(
                                "final_descent_minimum_command_height_m"
                            ),
                            value_type=float,
                        ),
                        "final_descent.max_reference_tracking_error_m": ParameterValue(
                            LaunchConfiguration(
                                "final_descent_max_reference_tracking_error_m"
                            ),
                            value_type=float,
                        ),
                        "descent.enabled": ParameterValue(
                            LaunchConfiguration("relative_descent_enabled"),
                            value_type=bool,
                        ),
                        "descent.minimum_test_height_m": ParameterValue(
                            LaunchConfiguration("descent_minimum_test_height_m"),
                            value_type=float,
                        ),
                        "descent.fast_rate_mps": ParameterValue(
                            LaunchConfiguration("descent_fast_rate_mps"),
                            value_type=float,
                        ),
                        "descent.medium_rate_mps": ParameterValue(
                            LaunchConfiguration("descent_medium_rate_mps"),
                            value_type=float,
                        ),
                        "descent.slow_rate_mps": ParameterValue(
                            LaunchConfiguration("descent_slow_rate_mps"),
                            value_type=float,
                        ),
                        "landing_window.minimum_relative_height_m": ParameterValue(
                            LaunchConfiguration(
                                "landing_window_minimum_relative_height_m"
                            ),
                            value_type=float,
                        ),
                        "terminal_contact_stabilization.enabled": ParameterValue(
                            LaunchConfiguration(
                                "terminal_contact_stabilization_enabled"
                            ),
                            value_type=bool,
                        ),
                        "terminal_contact_stabilization.shadow_only": ParameterValue(
                            LaunchConfiguration(
                                "terminal_contact_stabilization_shadow_only"
                            ),
                            value_type=bool,
                        ),
                        "terminal_contact_stabilization.rehearsal_enabled": ParameterValue(
                            LaunchConfiguration(
                                "terminal_contact_stabilization_rehearsal_enabled"
                            ),
                            value_type=bool,
                        ),
                        "terminal_contact_stabilization.scenario": ParameterValue(
                            LaunchConfiguration(
                                "terminal_contact_stabilization_scenario"
                            ),
                            value_type=str,
                        ),
                    },
                ],
                remappings=[
                    (
                        "/fmu/out/vehicle_status",
                        LaunchConfiguration("vehicle_status_topic"),
                    ),
                    (
                        "/fmu/out/vehicle_local_position",
                        LaunchConfiguration("vehicle_local_position_topic"),
                    ),
                    (
                        "/fmu/out/vehicle_land_detected",
                        LaunchConfiguration("vehicle_land_detected_topic"),
                    ),
                    (
                        "/deck/gps/fix",
                        LaunchConfiguration("deck_gps_fix_topic"),
                    ),
                    (
                        "/deck/gps/velocity",
                        LaunchConfiguration("deck_gps_velocity_topic"),
                    ),
                ],
            ),
        ]
    )
