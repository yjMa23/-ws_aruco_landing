#!/usr/bin/env python3
"""不启动仿真的 6-DoF deck-motion shadow 接口、评测与安全隔离测试。"""

from __future__ import annotations

import math
import json
import subprocess
import sys
from types import SimpleNamespace
import unittest
from pathlib import Path

import yaml

WORKSPACE_DIR = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WORKSPACE_DIR / "scripts"))

from evaluate_deck_motion_shadow import (  # noqa: E402
    PlanarDiagnosticFrame,
    Q_BODY_DECK,
    Q_NED_ENU,
    RigidState,
    derivative_truth,
    interpolate_truth,
    normal_and_yaw,
    normalize_quaternion,
    pair_planar_diagnostics,
    planar_reprojection_rmse_valid,
    planar_source_route_valid,
    prediction_truth,
    quaternion_multiply,
    raw_normal_jumps_deg,
    relative_truth,
    state_errors,
    summary,
)
from evaluate_horizontal_tracking import (  # noqa: E402
    GeodeticPosition,
    local_enu_to_wgs84,
    world_enu_to_local_ned,
)
from analyze_planar_board_orientation import (  # noqa: E402
    GeometryFrame,
    aggregate_results,
    pearson_correlation,
    tilt_bin_label,
)
from analyze_future_twist_causality import (  # noqa: E402
    ErrorDecomposition,
    FrameDiagnostic,
    aggregate_by_scenario,
    aggregate_frames,
    counterfactual_predictions,
    decompose_error,
    distribution_summary,
    metric_summary,
    nearest_state_sample_time,
    time_semantics,
)
from analyze_estimator_confidence import (  # noqa: E402
    inject_covariance_queries,
    parse_covariance_output,
    pearson as confidence_pearson,
    quintile_assignments,
    spearman,
    tail_capture_metrics,
    trace_uncertainty,
    validate_covariance_block,
)
from analyze_estimator_confidence_regimes import (  # noqa: E402
    age_quintile_groups,
    group_statistics,
    inject_regime_queries,
    parse_regime_output,
    per_axis_statistics,
    serialize_result,
    source_x_age_statistics,
    tail_channel_supported,
)
from run_deck_motion_shadow_experiments import start_command  # noqa: E402
from replay_deck_motion_estimator import (  # noqa: E402
    ArucoRecord,
    EstimatorInputRecord,
    OdomTimingRecord,
    ReplayPrediction,
    TrajectoryOrigin,
    TrajectoryOriginOrderRecord,
    accepted_sample_schedule,
    bag_to_ros_time,
    build_estimator_event_order,
    clamp_aruco_event_time,
    compare_replay,
    compare_timing_provenance,
    latest_landing_state,
    match_accepted_aruco,
    match_trajectory_order_provenance,
    parse_estimator_input_provenance,
    parse_replay_output,
    parse_trajectory_origin_order_provenance,
)


class DeckMotionShadowTests(unittest.TestCase):
    def test_matrix_runner_camera_debug_passthrough(self) -> None:
        command = start_command(
            WORKSPACE_DIR,
            "combined",
            1,
            Path("bag"),
            "marine",
            "PREDICTION_INFORMED_REFERENCE_MPC",
            fixed_lag_innovation_mpc_control_authority_enabled=True,
            record_camera_debug=True,
        )
        self.assertIn("--record-camera-debug", command)
        self.assertEqual(command.count("--record-camera-debug"), 1)
        self.assertIn("--enable-fixed-lag-innovation-mpc-control-authority", command)

    def test_ground_truth_frame_contract_preserves_gazebo_deck_axes(self) -> None:
        deck_to_ned = normalize_quaternion(
            quaternion_multiply(Q_NED_ENU, Q_BODY_DECK)
        )
        normal, yaw = normal_and_yaw(deck_to_ned)
        self.assertAlmostEqual(normal[0], 0.0)
        self.assertAlmostEqual(normal[1], 0.0)
        self.assertAlmostEqual(normal[2], -1.0)
        self.assertAlmostEqual(yaw, math.pi / 2.0)

    def test_ground_truth_position_uses_px4_local_origin(self) -> None:
        world_origin = GeodeticPosition(47.397971057728974, 8.546163739800146, 0.0)
        px4_origin = local_enu_to_wgs84((-4.0, 0.0, 0.2), world_origin)
        position_ned = world_enu_to_local_ned((0.0, 0.0, 2.0), world_origin, px4_origin)
        self.assertAlmostEqual(position_ned[0], 0.0, places=5)
        self.assertAlmostEqual(position_ned[1], 4.0, places=5)
        self.assertAlmostEqual(position_ned[2], -1.8, places=5)

    def test_truth_interpolation_excludes_missing_future_target(self) -> None:
        samples = [
            RigidState(t, (t, 0.0, 2.0), (0.0, 1.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0))
            for t in (1.0, 2.0)
        ]
        midpoint = interpolate_truth(samples, 1.5)
        self.assertIsNotNone(midpoint)
        self.assertAlmostEqual(midpoint.position[0], 1.5)
        self.assertIsNone(interpolate_truth(samples, 2.01))

    def test_relative_truth_subtracts_only_uav_translation(self) -> None:
        deck = RigidState(
            1.0, (4.0, -2.0, 3.0), (1.0, 0.0, 0.0, 0.0),
            (1.2, 0.4, -0.1), (0.1, 0.2, 0.3),
        )
        uav = RigidState(
            1.0, (1.0, -3.0, -2.0), (1.0, 0.0, 0.0, 0.0),
            (0.2, -0.1, 0.3), (0.0, 0.0, 0.0),
        )
        relative = relative_truth(deck, uav)
        self.assertEqual(relative.position, (3.0, 1.0, 5.0))
        self.assertEqual(relative.linear_velocity, deck.linear_velocity)
        self.assertEqual(relative.orientation, deck.orientation)
        self.assertEqual(relative.angular_velocity, deck.angular_velocity)

        future = RigidState(
            1.5, (5.0, -1.0, 2.5), deck.orientation,
            (1.4, 0.2, -0.2), deck.angular_velocity,
        )
        predicted = prediction_truth(future, uav)
        self.assertEqual(predicted.position, (4.0, 2.0, 4.5))
        self.assertEqual(predicted.linear_velocity, future.linear_velocity)

    def test_derivative_truth_keeps_linear_and_angular_channels_separate(self) -> None:
        samples = [
            RigidState(
                time_s,
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0, 0.0),
                (2.0 * time_s, 0.0, 0.0),
                (0.0, 3.0 * time_s, 0.0),
            )
            for time_s in (0.98, 1.02)
        ]
        derivatives = derivative_truth(samples, 1.0)
        self.assertIsNotNone(derivatives)
        self.assertAlmostEqual(derivatives[0][0], 2.0)
        self.assertAlmostEqual(derivatives[1][1], 3.0)

    def test_future_twist_time_semantics_uses_publish_time_for_target(self) -> None:
        semantics = time_semantics(10.00, 10.08, 0.50)
        self.assertAlmostEqual(semantics["observation_age_s"], 0.08)
        self.assertAlmostEqual(semantics["requested_horizon_s"], 0.50)
        self.assertAlmostEqual(semantics["actual_target_time_s"], 10.58)
        self.assertAlmostEqual(semantics["state_sample_to_target_horizon_s"], 0.58)

    def test_future_twist_state_pairing_allows_cross_topic_receipt_order(self) -> None:
        states = [(1.000, 10.00), (1.050, 10.04)]
        self.assertAlmostEqual(nearest_state_sample_time(states, 1.001), 10.00)
        self.assertAlmostEqual(nearest_state_sample_time(states, 1.049), 10.04)
        self.assertIsNone(nearest_state_sample_time(states, 1.030, tolerance_s=0.005))

    def test_future_twist_linear_error_decomposition_closes(self) -> None:
        decomposition = decompose_error(
            (1.2, -0.4, 0.3),
            (0.4, 0.2, -0.1),
            (1.0, -0.5, 0.2),
            (0.2, 0.1, 0.0),
            (1.15, -0.43, 0.21),
            (1.4, -0.3, 0.25),
            0.50,
        )
        self.assertLess(math.sqrt(sum(value * value for value in decomposition.closure)), 1.0e-12)

    def test_future_twist_angular_error_decomposition_closes(self) -> None:
        decomposition = decompose_error(
            (0.10, -0.05, 0.02),
            (0.04, 0.02, -0.01),
            (0.08, -0.04, 0.01),
            (0.02, 0.01, 0.00),
            (0.09, -0.03, 0.01),
            (0.12, -0.04, 0.015),
            0.50,
        )
        self.assertLess(math.sqrt(sum(value * value for value in decomposition.closure)), 1.0e-12)

    def test_future_twist_ca_and_cv_counterfactuals_use_only_origin_estimate(self) -> None:
        ca, cv = counterfactual_predictions((1.0, 2.0, 3.0), (0.4, -0.2, 0.6), 0.50)
        self.assertEqual(cv, (1.0, 2.0, 3.0))
        self.assertEqual(ca, (1.2, 1.9, 3.3))

    def test_future_twist_scenario_aggregate_keeps_scenarios_separate(self) -> None:
        zero = (0.0, 0.0, 0.0)
        decomposition = ErrorDecomposition(zero, zero, zero, zero, zero)

        def frame(episode: str, scenario: str, horizontal_error: float) -> FrameDiagnostic:
            linear = ErrorDecomposition(
                (horizontal_error, 0.0, 0.0), zero, zero,
                (horizontal_error, 0.0, 0.0), zero,
            )
            return FrameDiagnostic(
                episode=episode,
                scenario=scenario,
                observation_age_s=0.02,
                target_time_s=1.5,
                actual_horizon_s=0.5,
                state_sample_to_target_horizon_s=0.52,
                linear=linear,
                angular=decomposition,
                ca_linear_error=(horizontal_error, 0.0, 0.0),
                cv_linear_error=(horizontal_error, 0.0, 0.0),
                ca_angular_error=zero,
                cv_angular_error=zero,
            )

        grouped = aggregate_by_scenario(
            [frame("static_s1", "static", 0.1), frame("rollpitch_s1", "rollpitch", 0.2)]
        )
        self.assertEqual(set(grouped), {"static", "rollpitch"})
        self.assertEqual(grouped["static"]["frame_count"], 1)
        self.assertAlmostEqual(
            grouped["rollpitch"]["linear"]["horizontal"]["components"]["final_future_error"]["p95"],
            0.2,
        )

    def test_confidence_trace_uncertainty_and_invalid_covariance(self) -> None:
        covariance = (1.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
        self.assertAlmostEqual(trace_uncertainty(covariance), math.sqrt(14.0))
        normalized, reason, handled = validate_covariance_block(
            (-1.0e-13, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
        )
        self.assertIsNone(reason)
        self.assertTrue(handled)
        self.assertEqual(normalized[0], 0.0)
        invalid, reason, _ = validate_covariance_block(
            (-1.0e-5, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
        )
        self.assertIsNone(invalid)
        self.assertEqual(reason, "negative_diagonal")
        invalid, reason, _ = validate_covariance_block(
            (1.0, 0.1, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
        )
        self.assertIsNone(invalid)
        self.assertEqual(reason, "nonsymmetric")

    def test_confidence_correlations_include_tie_aware_spearman(self) -> None:
        self.assertAlmostEqual(confidence_pearson([1.0, 2.0, 3.0], [2.0, 4.0, 6.0]), 1.0)
        self.assertAlmostEqual(
            spearman([1.0, 2.0, 2.0, 3.0], [1.0, 2.0, 4.0, 3.0]),
            0.6324555320336759,
        )
        self.assertIsNone(spearman([1.0, 1.0, 1.0], [1.0, 2.0, 3.0]))

    def test_confidence_quintiles_are_equal_count_and_uncertainty_only(self) -> None:
        samples = [SimpleNamespace(uncertainty=float(value)) for value in range(10)]
        assignments, thresholds = quintile_assignments(samples, "uncertainty")
        self.assertEqual(assignments, [1, 1, 2, 2, 3, 3, 4, 4, 5, 5])
        self.assertEqual([item["sample_count"] for item in thresholds], [2, 2, 2, 2, 2])
        self.assertEqual(thresholds[0]["max"], 1.0)
        self.assertEqual(thresholds[-1]["min"], 8.0)

    def test_confidence_tail_capture_uses_fixed_p90_p95_and_q5(self) -> None:
        samples = [
            SimpleNamespace(uncertainty=float(value), error=float(value))
            for value in range(10)
        ]
        metrics = tail_capture_metrics(samples, "uncertainty", ("error",))["error"]
        self.assertAlmostEqual(metrics["p90"]["threshold"], 8.1)
        self.assertAlmostEqual(metrics["p95"]["threshold"], 8.55)
        self.assertAlmostEqual(metrics["p90"]["q5_capture"], 1.0)
        self.assertAlmostEqual(metrics["p95"]["capture_lift"], 5.0)

    def test_confidence_replay_query_protocol_and_parser(self) -> None:
        replay_input = "CONFIG 1\nPREDICT 7 12.5\nINPUT 12.4 1 0 0 1 1 0 0 0 0 0 0\n"
        augmented = inject_covariance_queries(replay_input)
        self.assertIn("PREDICT 7 12.5\nCOVARIANCE 7\n", augmented)
        self.assertEqual(augmented.count("PREDICT 7 12.5"), 1)
        values = [12.4] + [float(value) for value in range(1, 19)]
        records = parse_covariance_output(
            "C\t7\t1\t" + "\t".join(str(value) for value in values) + "\nC\t8\t0\n"
        )
        self.assertTrue(records[7].valid)
        self.assertEqual(records[7].sample_time_s, 12.4)
        self.assertEqual(records[7].translation, tuple(float(value) for value in range(1, 10)))
        self.assertEqual(records[7].rotation, tuple(float(value) for value in range(10, 19)))
        self.assertFalse(records[8].valid)

    def test_confidence_regime_query_protocol_and_source_classification(self) -> None:
        replay_input = "CONFIG 1\nPREDICT 7 12.5\nPREDICT 8 12.6\n"
        augmented = inject_regime_queries(replay_input)
        self.assertIn("PREDICT 7 12.5\nREGIME 7\n", augmented)
        self.assertIn("PREDICT 8 12.6\nREGIME 8\n", augmented)
        self.assertEqual(augmented.count("PREDICT 7 12.5"), 1)
        records = parse_regime_output(
            "G\t7\t1\t12.4\t0\tKALMAN\n"
            "G\t8\t1\t12.5\t1\tQUADRATIC_FIT\n"
            "G\t9\t0\n"
        )
        self.assertFalse(records[7].translation_fit_valid)
        self.assertEqual(records[7].covariance_source, "KALMAN")
        self.assertTrue(records[8].translation_fit_valid)
        self.assertEqual(records[8].covariance_source, "QUADRATIC_FIT")
        self.assertFalse(records[9].valid)
        with self.assertRaises(RuntimeError):
            parse_regime_output("G\t10\t1\t12.6\t1\tKALMAN\n")

    def test_confidence_regime_age_bins_and_source_x_age_pairing(self) -> None:
        samples = [
            SimpleNamespace(
                observation_age_s=float(index),
                translation_covariance_source="KALMAN" if index < 5 else "QUADRATIC_FIT",
                translation_uncertainty_mps2=float(index + 1),
                acceleration_error_mps2=float(index + 1),
            )
            for index in range(10)
        ]
        groups, thresholds = age_quintile_groups(samples)
        self.assertEqual([len(groups[f"A{index}"]) for index in range(1, 6)], [2, 2, 2, 2, 2])
        self.assertEqual(thresholds[0]["min_s"], 0.0)
        self.assertEqual(thresholds[-1]["max_s"], 9.0)
        cross = source_x_age_statistics(
            samples, "translation_uncertainty_mps2", ("acceleration_error_mps2",)
        )
        self.assertEqual(cross["KALMAN"]["A1"]["sample_count"], 2)
        self.assertEqual(cross["KALMAN"]["A3"]["sample_count"], 1)
        self.assertEqual(cross["QUADRATIC_FIT"]["A3"]["sample_count"], 1)
        self.assertEqual(cross["QUADRATIC_FIT"]["A5"]["sample_count"], 2)

    def test_confidence_regime_per_axis_pairing_and_rotation_tail_are_separate(self) -> None:
        samples = []
        for scenario_index, scenario in enumerate(("static", "rollpitch", "combined", "rigid_body_motion")):
            for index in range(50):
                value = float(index + 1 + scenario_index)
                samples.append(
                    SimpleNamespace(
                        scenario=scenario,
                        translation_std_x_mps2=value,
                        acceleration_error_x_mps2_abs=value,
                        rotation_uncertainty_radps2=value,
                        future_yaw_error_deg=value,
                    )
                )
        axis = per_axis_statistics(
            samples, (("x", "translation_std_x_mps2", "acceleration_error_x_mps2_abs"),)
        )
        self.assertTrue(axis["x"]["stable_secondary"])
        pooled = group_statistics(samples, "rotation_uncertainty_radps2", ("future_yaw_error_deg",))
        per_scenario = {
            scenario: group_statistics(
                [sample for sample in samples if sample.scenario == scenario],
                "rotation_uncertainty_radps2",
                ("future_yaw_error_deg",),
            )
            for scenario in ("static", "rollpitch", "combined", "rigid_body_motion")
        }
        tail = tail_channel_supported(pooled, per_scenario, "future_yaw_error_deg")
        self.assertTrue(tail["supported"])
        self.assertEqual(tail["dynamic_scenarios_meeting_tail_gate"], 3)

    def test_confidence_regime_empty_group_and_json_are_deterministic(self) -> None:
        empty = group_statistics([], "uncertainty", ("error",))
        self.assertEqual(empty["sample_count"], 0)
        self.assertIsNone(empty["correlations"]["error"]["pearson"])
        self.assertIsNone(empty["tail_capture"]["error"]["p90"]["threshold"])
        first = serialize_result({"z": 1, "a": {"y": 2, "x": 3}})
        second = serialize_result({"a": {"x": 3, "y": 2}, "z": 1})
        self.assertEqual(first, second)
        self.assertLess(first.index('"a"'), first.index('"z"'))

    def test_estimator_replay_accepted_schedule_keeps_only_state_stamp_changes(self) -> None:
        self.assertEqual(
            accepted_sample_schedule([0, 10, 10, 20, 20, 35]),
            [10, 20, 35],
        )

    def test_estimator_replay_matches_accepted_stamp_to_causal_aruco(self) -> None:
        records = [
            ArucoRecord(1.0, 100, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 0.0)),
            ArucoRecord(1.1, 200, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 0.0)),
        ]
        matched = match_accepted_aruco([100, 200], records)
        self.assertEqual([record.sample_stamp_ns for record in matched], [100, 200])
        with self.assertRaises(RuntimeError):
            match_accepted_aruco([150], records)

    def test_estimator_replay_clamps_aruco_before_first_reflecting_control_tick(self) -> None:
        zero = (0.0, 0.0, 0.0)
        identity = (1.0, 0.0, 0.0, 0.0)
        trajectories = [
            TrajectoryOrigin(0, 10.0, 1.0, 0.9, zero, identity, zero, zero, zero, zero),
            TrajectoryOrigin(1, 10.05, 1.05, 1.0, zero, identity, zero, zero, zero, zero),
        ]
        self.assertLess(clamp_aruco_event_time(10.06, 1, trajectories), 10.05)
        self.assertGreater(clamp_aruco_event_time(9.99, 1, trajectories), 10.0)
        with self.assertRaises(ValueError):
            clamp_aruco_event_time(10.0, 2, trajectories)

    def test_estimator_replay_bag_to_ros_mapping_uses_robust_epoch_offset(self) -> None:
        anchors = [(100.001, 10.0), (101.003, 11.0), (102.002, 12.0)]
        # Offsets are 90.001, 90.003, 90.002 s; median is exactly 90.002 s.
        self.assertAlmostEqual(bag_to_ros_time(101.502, anchors), 11.5)

    def test_estimator_replay_parses_origin_and_rejects_missing_prediction(self) -> None:
        values = [
            1.0,
            1.0, 2.0, 3.0,
            1.0, 0.0, 0.0, 0.0,
            4.0, 5.0, 6.0,
            7.0, 8.0, 9.0,
            10.0, 11.0, 12.0,
            13.0, 14.0, 15.0,
        ]
        line = "P\t4\t1\t" + "\t".join(str(value) for value in values) + "\nP\t5\t0\n"
        predictions, updates, timings = parse_replay_output(line)
        self.assertEqual(updates, [])
        self.assertEqual(timings, {})
        self.assertTrue(predictions[4].valid)
        self.assertEqual(predictions[4].relative_position, (1.0, 2.0, 3.0))
        self.assertEqual(predictions[4].linear_velocity, (4.0, 5.0, 6.0))
        self.assertEqual(predictions[4].angular_acceleration, (13.0, 14.0, 15.0))
        self.assertFalse(predictions[5].valid)

    def test_timing_replay_parses_checkpoint_state_and_reports_initial_gap(self) -> None:
        _, _, timings = parse_replay_output(
            "T\t0\t1\t11.001\t10.001\t0\t10.0\t10.99\t990000\t1\t1\n"
        )
        self.assertEqual(timings[0]["pre_last_sync_timestamp_us"], 990000)
        self.assertTrue(timings[0]["pre_have_last_observation"])

        legacy = [
            OdomTimingRecord(
                bag_time_s=100.0,
                callback_receipt_time_s=11.0,
                sample_timestamp_us=1_000_000,
                sync_timestamp_us=1_000_000,
                mapped_sample_time_s=11.001,
                filtered_offset_s=10.001,
                history_inserted=True,
            )
        ]
        legacy_metrics = compare_timing_provenance(
            legacy,
            {
                0: {
                    "valid": True,
                    "mapped_sample_time_s": 11.0,
                    "filtered_offset_s": 10.0,
                    "history_reset_required": False,
                }
            },
        )
        self.assertFalse(legacy_metrics["pass"])
        self.assertEqual(
            legacy_metrics["first_divergence"]["root_cause_classification"],
            "missing_initial_mapper_state_provenance",
        )

    def test_checkpointed_timing_replay_fails_closed_on_sequence_gap(self) -> None:
        records = [
            OdomTimingRecord(
                100.0, 11.0, 1_000_000, 1_000_000, 11.0, 10.0, True,
                sequence=4, history_reset_required=False,
                pre_filtered_offset_s=9.999, pre_last_receipt_time_s=10.99,
                pre_last_sync_timestamp_us=990_000,
                pre_have_filtered_offset=True, pre_have_last_observation=True,
            ),
            OdomTimingRecord(
                100.1, 11.01, 1_010_000, 1_010_000, 11.01, 10.0, True,
                sequence=6, history_reset_required=False,
                pre_filtered_offset_s=10.0, pre_last_receipt_time_s=11.0,
                pre_last_sync_timestamp_us=1_000_000,
                pre_have_filtered_offset=True, pre_have_last_observation=True,
            ),
        ]
        replay = {
            0: {
                "valid": True,
                "mapped_sample_time_s": 11.0,
                "filtered_offset_s": 10.0,
                "history_reset_required": False,
                "pre_filtered_offset_s": 9.999,
                "pre_last_receipt_time_s": 10.99,
                "pre_last_sync_timestamp_us": 990_000,
                "pre_have_filtered_offset": True,
                "pre_have_last_observation": True,
            },
            1: {
                "valid": True,
                "mapped_sample_time_s": 11.01,
                "filtered_offset_s": 10.0,
                "history_reset_required": False,
                "pre_filtered_offset_s": 10.0,
                "pre_last_receipt_time_s": 11.0,
                "pre_last_sync_timestamp_us": 1_000_000,
                "pre_have_filtered_offset": True,
                "pre_have_last_observation": True,
            },
        }
        metrics = compare_timing_provenance(records, replay)
        self.assertEqual(metrics["production_sequence_gap_indices"], [1])
        self.assertFalse(metrics["pass"])

    def test_estimator_replay_uses_production_sequence_over_bag_write_order(self) -> None:
        zero = (0.0, 0.0, 0.0)
        identity = (1.0, 0.0, 0.0, 0.0)
        trajectories = [
            TrajectoryOrigin(0, 10.002, 38.060, 37.984, zero, identity, zero, zero, zero, zero)
        ]
        inputs = [
            EstimatorInputRecord(
                bag_time_s=10.001,
                callback_receipt_time_s=38.060,
                sample_time_s=38.020,
                relative_position=zero,
                orientation_wxyz=identity,
                uav_velocity_ned_mps=zero,
                marker_id=23,
                sequence=101,
            )
        ]
        provenance = {
            0: TrajectoryOriginOrderRecord(10.003, 100, 38.060, 37.984)
        }
        events, audit = build_estimator_event_order(
            inputs, trajectories, provenance, require_provenance=True
        )
        self.assertEqual([event["event_type"] for event in events], ["PREDICT", "INPUT"])
        self.assertEqual([event["sequence"] for event in events], [100, 101])
        self.assertEqual(audit["bag_order_disagreement_count"], 2)
        self.assertIsNotNone(audit["first_order_divergence"])
        self.assertTrue(audit["pass"])

    def test_estimator_replay_event_sequence_fails_closed_on_duplicate_and_gap(self) -> None:
        zero = (0.0, 0.0, 0.0)
        identity = (1.0, 0.0, 0.0, 0.0)
        trajectories = [
            TrajectoryOrigin(0, 10.0, 1.0, 0.9, zero, identity, zero, zero, zero, zero)
        ]
        duplicate = [
            EstimatorInputRecord(10.1, 1.1, 1.0, zero, identity, zero, 1, sequence=5)
        ]
        with self.assertRaisesRegex(RuntimeError, "duplicate estimator event sequence"):
            build_estimator_event_order(
                duplicate,
                trajectories,
                {0: TrajectoryOriginOrderRecord(10.0, 5, 1.0, 0.9)},
                require_provenance=True,
            )
        with self.assertRaisesRegex(RuntimeError, "estimator event sequence gap"):
            build_estimator_event_order(
                [EstimatorInputRecord(10.1, 1.1, 1.0, zero, identity, zero, 1, sequence=7)],
                trajectories,
                {0: TrajectoryOriginOrderRecord(10.0, 5, 1.0, 0.9)},
                require_provenance=True,
            )

    def test_estimator_replay_event_sequence_fails_closed_on_missing_provenance(self) -> None:
        zero = (0.0, 0.0, 0.0)
        identity = (1.0, 0.0, 0.0, 0.0)
        trajectories = [
            TrajectoryOrigin(0, 10.0, 1.0, 0.9, zero, identity, zero, zero, zero, zero)
        ]
        with self.assertRaisesRegex(RuntimeError, "missing trajectory origin ordering provenance"):
            build_estimator_event_order([], trajectories, {}, require_provenance=True)
        with self.assertRaisesRegex(RuntimeError, "missing production sequence"):
            build_estimator_event_order(
                [EstimatorInputRecord(10.1, 1.1, 1.0, zero, identity, zero, 1)],
                trajectories,
                {0: TrajectoryOriginOrderRecord(10.0, 5, 1.0, 0.9)},
                require_provenance=True,
            )

    def test_estimator_replay_parses_new_provenance_and_rejects_non_integral_sequence(self) -> None:
        update = parse_estimator_input_provenance(
            [100.0, 38.060, 38.020, 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, 4.0, 5.0, 6.0, 23.0],
            bag_time_s=10.0,
        )
        self.assertEqual(update.sequence, 100)
        self.assertEqual(update.marker_id, 23)
        origin = parse_trajectory_origin_order_provenance(
            [101.0, 38.060, 37.984], bag_time_s=10.1
        )
        self.assertEqual(origin.sequence, 101)
        with self.assertRaisesRegex(RuntimeError, "non-integral sequence"):
            parse_estimator_input_provenance(
                [100.5, 38.060, 38.020, 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, 4.0, 5.0, 6.0, 23.0],
                bag_time_s=10.0,
            )
        with self.assertRaisesRegex(RuntimeError, "non-integral sequence"):
            parse_trajectory_origin_order_provenance([101.25, 38.060, 37.984], 10.1)

    def test_estimator_replay_trajectory_provenance_matching_fails_closed(self) -> None:
        zero = (0.0, 0.0, 0.0)
        identity = (1.0, 0.0, 0.0, 0.0)
        trajectories = [
            TrajectoryOrigin(0, 10.0, 1.0, 0.9, zero, identity, zero, zero, zero, zero)
        ]
        matched = match_trajectory_order_provenance(
            trajectories,
            [TrajectoryOriginOrderRecord(10.01, 10, 1.0, 0.9)],
            require_provenance=True,
        )
        self.assertEqual(matched[0].sequence, 10)

        repeated_anchor = [
            TrajectoryOrigin(0, 10.000, 1.0, 0.9, zero, identity, zero, zero, zero, zero),
            TrajectoryOrigin(1, 10.050, 1.0, 0.9, zero, identity, zero, zero, zero, zero),
        ]
        repeated_matched = match_trajectory_order_provenance(
            repeated_anchor,
            [
                TrajectoryOriginOrderRecord(10.001, 10, 1.0, 0.9),
                TrajectoryOriginOrderRecord(10.051, 11, 1.0, 0.9),
            ],
            require_provenance=True,
        )
        self.assertEqual(repeated_matched[0].sequence, 10)
        self.assertEqual(repeated_matched[1].sequence, 11)

        with self.assertRaisesRegex(RuntimeError, "cannot uniquely match trajectory provenance"):
            match_trajectory_order_provenance(
                trajectories,
                [TrajectoryOriginOrderRecord(10.01, 10, 1.1, 0.9)],
                require_provenance=True,
            )
        with self.assertRaisesRegex(RuntimeError, "cannot uniquely match trajectory provenance"):
            match_trajectory_order_provenance(
                repeated_anchor,
                [TrajectoryOriginOrderRecord(10.025, 10, 1.0, 0.9)],
                require_provenance=True,
            )

    def test_estimator_replay_equivalence_fails_closed_on_origin_mismatch(self) -> None:
        zero = (0.0, 0.0, 0.0)
        identity = (1.0, 0.0, 0.0, 0.0)
        production = [
            TrajectoryOrigin(0, 10.0, 1.0, 0.9, zero, identity, zero, zero, zero, zero)
        ]
        replay = {
            0: ReplayPrediction(
                0, True, 0.9, zero, identity, (0.01, 0.0, 0.0), zero, zero, zero
            )
        }
        metrics, frames = compare_replay(production, replay)
        self.assertEqual(len(frames), 1)
        self.assertFalse(metrics["strict_equivalence_pass"])
        self.assertAlmostEqual(metrics["linear_velocity_vector_error_mps"]["max"], 0.01)
        exact = {
            0: ReplayPrediction(0, True, 0.9, zero, identity, zero, zero, zero, zero)
        }
        exact_metrics, _ = compare_replay(production, exact)
        self.assertTrue(exact_metrics["strict_equivalence_pass"])
        self.assertIsNone(latest_landing_state([], 1.0))
        self.assertEqual(
            latest_landing_state([(1.0, "ACQUIRE_ARUCO"), (2.0, "TRACK_TARGET")], 1.5),
            "ACQUIRE_ARUCO",
        )

    def test_future_twist_empty_and_nonfinite_metrics_are_strict_json(self) -> None:
        metrics = {
            "metric": metric_summary([math.nan, math.inf]),
            "distribution": distribution_summary([]),
            "aggregate": aggregate_frames([]),
        }
        encoded = json.dumps(metrics, allow_nan=False)
        decoded = json.loads(encoded)
        self.assertEqual(decoded["metric"]["count"], 0)
        self.assertIsNone(decoded["metric"]["p95"])
        self.assertEqual(decoded["distribution"]["count"], 0)
        self.assertEqual(decoded["aggregate"]["frame_count"], 0)

    def test_empty_metric_summary_is_strict_json(self) -> None:
        encoded = json.dumps(summary([]), allow_nan=False)
        self.assertEqual(json.loads(encoded), {"count": 0, "rmse": None, "p95": None, "max": None})

    def test_planar_orientation_analyzer_uses_frozen_tilt_bins(self) -> None:
        self.assertEqual(tilt_bin_label(0.0), "0-0.5 deg")
        self.assertEqual(tilt_bin_label(0.4999), "0-0.5 deg")
        self.assertEqual(tilt_bin_label(0.5), "0.5-1 deg")
        self.assertEqual(tilt_bin_label(1.0), "1-2 deg")
        self.assertEqual(tilt_bin_label(2.0), "2-3 deg")
        self.assertEqual(tilt_bin_label(3.0), ">3 deg")
        self.assertIsNone(tilt_bin_label(-0.1))

    def test_planar_orientation_analyzer_reports_rollpitch_only_bins(self) -> None:
        metric_keys = (
            "raw_gt_attitude_normal_rmse_deg",
            "raw_gt_attitude_normal_p95_deg",
            "marker_pose_ned_normal_rmse_deg",
            "marker_pose_ned_normal_p95_deg",
            "shadow_normal_rmse_deg",
            "shadow_normal_p95_deg",
        )

        def episode(name: str, value: float) -> dict[str, object]:
            return {
                "episode": name,
                "normal_error_decomposition": {key: value for key in metric_keys},
            }

        frames = [
            GeometryFrame(
                episode="static_s1", scenario="static", true_tilt_deg=0.0,
                estimated_tilt_deg=1.0, raw_gt_attitude_normal_error_deg=2.0,
                marker_pose_ned_normal_error_deg=2.1, camera_to_board_distance_m=5.5,
                board_center_x_normalized=0.0, board_center_y_normalized=0.0,
                board_center_radius_normalized=0.0, marker_count=4,
                reprojection_rmse_px=0.6,
            ),
            GeometryFrame(
                episode="rollpitch_s1", scenario="rollpitch", true_tilt_deg=0.25,
                estimated_tilt_deg=1.0, raw_gt_attitude_normal_error_deg=1.8,
                marker_pose_ned_normal_error_deg=1.9, camera_to_board_distance_m=5.5,
                board_center_x_normalized=0.0, board_center_y_normalized=0.0,
                board_center_radius_normalized=0.0, marker_count=4,
                reprojection_rmse_px=0.5,
            ),
            GeometryFrame(
                episode="rollpitch_s1", scenario="rollpitch", true_tilt_deg=4.0,
                estimated_tilt_deg=4.2, raw_gt_attitude_normal_error_deg=0.7,
                marker_pose_ned_normal_error_deg=0.8, camera_to_board_distance_m=5.5,
                board_center_x_normalized=0.0, board_center_y_normalized=0.0,
                board_center_radius_normalized=0.0, marker_count=4,
                reprojection_rmse_px=0.3,
            ),
        ]
        aggregate = aggregate_results(
            [episode("static_s1", 2.0), episode("rollpitch_s1", 1.0)], frames
        )
        rollpitch_bins = aggregate["rollpitch_only_tilt_bins_raw_gt_attitude"]
        self.assertEqual(rollpitch_bins["0-0.5 deg"]["count"], 1)
        self.assertEqual(rollpitch_bins[">3 deg"]["count"], 1)
        self.assertAlmostEqual(rollpitch_bins["0-0.5 deg"]["rmse"], 1.8)
        self.assertAlmostEqual(rollpitch_bins[">3 deg"]["rmse"], 0.7)

    def test_planar_orientation_analyzer_pearson_correlation(self) -> None:
        self.assertAlmostEqual(pearson_correlation([0.0, 1.0, 2.0], [3.0, 2.0, 1.0]), -1.0)
        self.assertIsNone(pearson_correlation([1.0], [2.0]))
        self.assertIsNone(pearson_correlation([1.0, 1.0], [2.0, 3.0]))

    def test_planar_diagnostic_frames_pair_by_publish_order_and_time(self) -> None:
        frames, unpaired = pair_planar_diagnostics(
            [(1.000, "PLANAR_BOARD_MULTI")],
            [(1.001, 3)],
            [(1.002, 0.4)],
            [(1.003, True)],
        )
        self.assertEqual(unpaired, 0)
        self.assertEqual(
            frames,
            [PlanarDiagnosticFrame(1.000, "PLANAR_BOARD_MULTI", 3, 0.4, True)],
        )

        frames, unpaired = pair_planar_diagnostics(
            [(2.000, "PLANAR_BOARD_MULTI")],
            [(1.900, 0), (2.001, 4)],
            [(1.901, math.nan), (2.002, 0.3)],
            [(1.902, False), (2.003, True)],
        )
        self.assertEqual(unpaired, 0)
        self.assertEqual(frames[0].marker_count, 4)

        frames, unpaired = pair_planar_diagnostics(
            [(1.0, "NONE")], [(1.0, 0)], [(1.0, math.nan)], [(1.02, False)]
        )
        self.assertEqual(frames, [])
        self.assertGreater(unpaired, 0)

    def test_planar_source_routing_and_reprojection_contract(self) -> None:
        valid_frames = (
            PlanarDiagnosticFrame(0.0, "PLANAR_BOARD_MULTI", 2, 0.5, True),
            PlanarDiagnosticFrame(0.0, "FAR_SINGLE", 1, math.nan, True),
            PlanarDiagnosticFrame(0.0, "NEAR_SINGLE", 0, math.nan, True),
            PlanarDiagnosticFrame(0.0, "NONE", 0, math.nan, False),
        )
        self.assertTrue(all(planar_source_route_valid(frame) for frame in valid_frames))
        self.assertTrue(
            all(planar_reprojection_rmse_valid(frame) for frame in valid_frames)
        )
        self.assertFalse(planar_source_route_valid(
            PlanarDiagnosticFrame(0.0, "NONE", 2, math.nan, False)
        ))
        self.assertFalse(planar_reprojection_rmse_valid(
            PlanarDiagnosticFrame(0.0, "PLANAR_BOARD_MULTI", 4, 5.01, True)
        ))
        self.assertFalse(planar_reprojection_rmse_valid(
            PlanarDiagnosticFrame(0.0, "FAR_SINGLE", 1, 0.1, True)
        ))

    def test_raw_normal_flip_ignores_quaternion_sign_but_detects_real_flip(self) -> None:
        identity = (1.0, 0.0, 0.0, 0.0)
        antipode = (-1.0, 0.0, 0.0, 0.0)
        flipped = (0.0, 1.0, 0.0, 0.0)
        jumps = raw_normal_jumps_deg((identity, antipode, flipped))
        self.assertAlmostEqual(jumps[0], 0.0)
        self.assertAlmostEqual(jumps[1], 180.0)

    def test_yaw_error_wraps_across_pi(self) -> None:
        def yaw_orientation(degrees: float) -> tuple[float, ...]:
            angle = math.radians(degrees)
            yaw = (math.cos(angle / 2.0), 0.0, 0.0, math.sin(angle / 2.0))
            return normalize_quaternion(quaternion_multiply(yaw, (0.0, 1.0, 0.0, 0.0)))

        estimate = RigidState(0.0, (0.0, 0.0, 0.0), yaw_orientation(179.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        truth = RigidState(0.0, (0.0, 0.0, 0.0), yaw_orientation(-179.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        self.assertAlmostEqual(state_errors(estimate, truth)["yaw_deg"], 2.0)

    def test_yaml_freezes_shadow_horizons_and_standard_topics(self) -> None:
        config = yaml.safe_load(
            (WORKSPACE_DIR / "src" / "aruco_precision_landing_cpp" / "config" / "px4_aruco_landing.yaml").read_text(encoding="utf-8")
        )["px4_aruco_landing_node"]["ros__parameters"]
        self.assertTrue(config["deck_motion_shadow.enabled"])
        self.assertEqual(config["deck_motion_shadow.prediction_sample_period_s"], 0.05)
        self.assertEqual(config["deck_motion_shadow.trusted_prediction_horizon_s"], 0.50)
        self.assertEqual(config["deck_motion_shadow.maximum_prediction_horizon_s"], 1.00)
        self.assertEqual(config["deck_motion_shadow.kinematic_fit_window_s"], 0.30)
        source = (WORKSPACE_DIR / "src" / "aruco_precision_landing_cpp" / "src" / "px4_aruco_landing_node.cpp").read_text(encoding="utf-8")
        for suffix in ("state", "trajectory", "status", "trusted_horizon_s"):
            self.assertIn(f'/landing/deck_motion_shadow/{suffix}', source)
        self.assertIn(
            '/landing/deck_motion_shadow/replay_provenance/odometry_timing', source
        )
        self.assertIn(
            '/landing/deck_motion_shadow/replay_provenance/update_input', source
        )
        bag_source = (WORKSPACE_DIR / "scripts" / "start_sitl.sh").read_text(encoding="utf-8")
        self.assertIn("/landing/deck_motion_shadow/replay_provenance/odometry_timing", bag_source)
        self.assertIn("/landing/deck_motion_shadow/replay_provenance/update_input", bag_source)

    def test_recording_shutdown_drains_controller_before_truth_and_detector_before_rosbag(self) -> None:
        source = (WORKSPACE_DIR / "scripts" / "start_sitl.sh").read_text(encoding="utf-8")
        self.assertIn('controller_pid=""', source)
        self.assertIn('detector_pid=""', source)
        self.assertIn('recorder_pid=""', source)
        self.assertIn(
            'controller_pid="${child_pids[${#child_pids[@]}-1]}"', source
        )
        self.assertIn(
            'detector_pid="${child_pids[${#child_pids[@]}-1]}"', source
        )
        self.assertIn(
            'recorder_pid="${child_pids[${#child_pids[@]}-1]}"', source
        )
        cleanup_start = source.index("cleanup() {")
        cleanup_end = source.index("trap cleanup EXIT", cleanup_start)
        cleanup = source[cleanup_start:cleanup_end]
        controller_stop = cleanup.index('signal_process_group "$controller_pid" INT')
        upstream_stop = cleanup.index(
            'signal_groups INT "$detector_pid" "$recorder_pid" "$controller_pid"'
        )
        detector_stop = cleanup.index('signal_process_group "$detector_pid" INT')
        recorder_stop = cleanup.index('signal_process_group "$recorder_pid" INT')
        self.assertLess(controller_stop, upstream_stop)
        self.assertLess(upstream_stop, detector_stop)
        self.assertLess(detector_stop, recorder_stop)
        self.assertIn(
            'groups_alive "$detector_pid" "$recorder_pid" "$controller_pid"',
            cleanup[upstream_stop:detector_stop],
        )

    def test_planar_diagnostic_bundle_publishes_visibility_contiguously(self) -> None:
        source = (
            WORKSPACE_DIR / "src" / "aruco_detector" / "src" / "aruco_detector_node.cpp"
        ).read_text(encoding="utf-8")
        helper_start = source.index("void publishPoseDiagnostics(")
        helper_end = source.index("void drawSelectionDiagnostics(", helper_start)
        helper = source[helper_start:helper_end]
        source_publish = helper.index("pose_source_pub_->publish(source_msg);")
        count_publish = helper.index("board_marker_count_pub_->publish(count_msg);")
        rmse_publish = helper.index("board_reprojection_rmse_pub_->publish(rmse_msg);")
        visible_publish = helper.index("visible_pub_->publish(visible_msg);")
        self.assertLess(source_publish, count_publish)
        self.assertLess(count_publish, rmse_publish)
        self.assertLess(rmse_publish, visible_publish)
        self.assertNotIn("void publishVisible(", source)

    def test_shadow_uses_uav_centered_ned_without_absolute_position(self) -> None:
        source = (WORKSPACE_DIR / "src" / "aruco_precision_landing_cpp" / "src" / "px4_aruco_landing_node.cpp").read_text(encoding="utf-8")
        callback_start = source.index("void Px4ArucoLandingNode::aruco_pose_callback")
        callback_end = source.index("void Px4ArucoLandingNode::aruco_visible_callback", callback_start)
        callback = source[callback_start:callback_end]
        self.assertIn("relative_deck_pose_ned", callback)
        self.assertIn("deck_motion_estimator_->update(", callback)
        self.assertIn("relative_deck_pose_ned, uav_velocity_ned_mps", callback)
        self.assertNotIn(
            "deck_motion_estimator_->update(marker_pose_ned",
            callback,
        )
        publish_start = source.index("void Px4ArucoLandingNode::publish_deck_motion_shadow")
        publish_end = source.index("void Px4ArucoLandingNode::publish_deck_plane_geometry", publish_start)
        publish_source = source[publish_start:publish_end]
        self.assertIn('state_msg.header.frame_id = "uav_centered_ned"', publish_source)
        self.assertIn('trajectory_msg.header.frame_id = "uav_origin_ned"', publish_source)

    def test_shadow_is_published_after_setpoint_and_only_explicit_b1_reads_prediction(self) -> None:
        source = (WORKSPACE_DIR / "src" / "aruco_precision_landing_cpp" / "src" / "px4_aruco_landing_node.cpp").read_text(encoding="utf-8")
        timer_start = source.index("void Px4ArucoLandingNode::control_timer_callback")
        timer_end = source.index("void Px4ArucoLandingNode::run_state_machine", timer_start)
        timer = source[timer_start:timer_end]
        self.assertLess(timer.index("publish_trajectory_setpoint();"), timer.index("publish_deck_motion_shadow(now);"))
        state_machine_end = source.index("void Px4ArucoLandingNode::transition_to", timer_end)
        state_machine = source[timer_end:state_machine_end]
        self.assertEqual(state_machine.count("deck_motion_estimator_->predict(now.seconds())"), 1)
        b1_guard = state_machine.index(
            "TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward"
        )
        b1_prediction = state_machine.index("deck_motion_estimator_->predict(now.seconds())")
        self.assertLess(b1_guard, b1_prediction)
        self.assertNotIn("publish_deck_motion_shadow", state_machine)
        self.assertNotIn("/simulation/deck/ground_truth", state_machine)
        window_start = source.index("void Px4ArucoLandingNode::update_landing_window")
        window_end = source.index("std::optional<RelativeDescentOutput>", window_start)
        self.assertNotIn("deck_motion", source[window_start:window_end])

    def test_rigid_body_motion_is_safe_altitude_only(self) -> None:
        script = WORKSPACE_DIR / "scripts" / "start_sitl.sh"
        base = [
            str(script), "--scenario", "rigid_body_motion", "--dry-run",
            "--rendezvous-altitude", "7.0",
        ]
        accepted = subprocess.run(base, text=True, capture_output=True, check=False)
        self.assertEqual(accepted.returncode, 0, accepted.stderr)
        self.assertIn("rendezvous_altitude_m=7.0", accepted.stdout)
        diagnostic = subprocess.run(
            [str(script), "--scenario", "rigid_body_motion", "--dry-run",
             "--rendezvous-altitude", "5.0"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(diagnostic.returncode, 0, diagnostic.stderr)
        self.assertIn("rendezvous_altitude_m=5.0", diagnostic.stdout)
        for unsafe in (
            ["--enable-relative-descent"],
            ["--enable-relative-descent", "--enable-final-descent"],
            ["--enable-terminal-contact-stabilization"],
        ):
            rejected = subprocess.run([*base, *unsafe], text=True, capture_output=True, check=False)
            self.assertNotEqual(rejected.returncode, 0)

        b1 = subprocess.run(
            [*base, "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_FF"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(b1.returncode, 0, b1.stderr)
        self.assertIn("tracking_mode=PREDICTION_INFORMED_REFERENCE_FF", b1.stdout)
        b1_descent = subprocess.run(
            [*base, "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_FF", "--enable-relative-descent"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(b1_descent.returncode, 0)

        b1_mpc = subprocess.run(
            [*base, "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_MPC"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(b1_mpc.returncode, 0, b1_mpc.stderr)
        self.assertIn("tracking_mode=PREDICTION_INFORMED_REFERENCE_MPC", b1_mpc.stdout)
        self.assertIn("prediction_informed_reference_shadow_only=false", b1_mpc.stdout)
        b1_mpc_descent = subprocess.run(
            [*base, "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_MPC", "--enable-relative-descent"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(b1_mpc_descent.returncode, 0)

        accel_only_mpc = subprocess.run(
            [*base, "--tracking-mode", "RELATIVE_MPC_ACCELERATION_ONLY_XY"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(accel_only_mpc.returncode, 0, accel_only_mpc.stderr)
        self.assertIn("tracking_mode=RELATIVE_MPC_ACCELERATION_ONLY_XY", accel_only_mpc.stdout)
        accel_only_mpc_descent = subprocess.run(
            [*base, "--tracking-mode", "RELATIVE_MPC_ACCELERATION_ONLY_XY", "--enable-relative-descent"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(accel_only_mpc_descent.returncode, 0)

        gnss_visual_velocity = subprocess.run(
            [*base, "--tracking-mode", "GNSS_VISUAL_RELATIVE_VELOCITY"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(gnss_visual_velocity.returncode, 0, gnss_visual_velocity.stderr)
        self.assertIn("tracking_mode=GNSS_VISUAL_RELATIVE_VELOCITY", gnss_visual_velocity.stdout)
        gnss_visual_velocity_descent = subprocess.run(
            [*base, "--tracking-mode", "GNSS_VISUAL_RELATIVE_VELOCITY", "--enable-relative-descent"],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(gnss_visual_velocity_descent.returncode, 0)

    def test_formal_runner_freezes_twelve_seeded_episodes(self) -> None:
        runner = WORKSPACE_DIR / "scripts" / "run_deck_motion_shadow_experiments.py"
        completed = subprocess.run(
            [str(runner), "--output", "/tmp/deck-motion-shadow-dry", "--dry-run"],
            cwd=WORKSPACE_DIR,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        legacy_output = json.loads(completed.stdout)
        self.assertEqual(set(legacy_output), {"git_commit", "git_dirty", "episodes"})
        self.assertTrue(legacy_output["git_commit"])
        self.assertIsInstance(legacy_output["git_dirty"], bool)
        episodes = legacy_output["episodes"]
        self.assertEqual(len(episodes), 12)
        self.assertTrue(
            all(
                ["--rendezvous-altitude", "7.0"]
                == episode["command"][
                    episode["command"].index("--rendezvous-altitude"):
                    episode["command"].index("--rendezvous-altitude") + 2
                ]
                for episode in episodes
            )
        )
        self.assertEqual(
            {(episode["scenario"], episode["seed"]) for episode in episodes},
            {
                (scenario, seed)
                for scenario in ("static", "rollpitch", "combined", "rigid_body_motion")
                for seed in (1, 2, 3)
            },
        )

        marine = subprocess.run(
            [
                str(runner),
                "--environment",
                "marine",
                "--output",
                "/tmp/deck-motion-shadow-marine-dry",
                "--dry-run",
            ],
            cwd=WORKSPACE_DIR,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(marine.returncode, 0, marine.stderr)
        marine_output = json.loads(marine.stdout)
        self.assertEqual(marine_output["evaluation_mode"], "planar_board")
        runner_source = runner.read_text(encoding="utf-8")
        self.assertIn("evaluate_dynamic_landing_window_truth_gate", runner_source)
        self.assertIn("dynamic_landing_window_truth_gate_passed", runner_source)
        self.assertIn("all_dynamic_false_open_truth_gates_passed", runner_source)
        marine_episodes = marine_output["episodes"]
        self.assertEqual(len(marine_episodes), 12)
        self.assertTrue(
            all(
                episode["command"][episode["command"].index("--environment") + 1]
                == "marine"
                for episode in marine_episodes
            )
        )
        for episode in marine_episodes:
            for unsafe_flag in (
                "--enable-relative-descent",
                "--enable-final-descent",
                "--enable-terminal-contact-stabilization",
            ):
                self.assertNotIn(unsafe_flag, episode["command"])

        smoke = subprocess.run(
            [
                str(runner),
                "--environment", "marine",
                "--scenarios", "static", "combined",
                "--seeds", "1",
                "--output", "/tmp/deck-motion-shadow-provenance-smoke-dry",
                "--dry-run",
            ],
            cwd=WORKSPACE_DIR,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(smoke.returncode, 0, smoke.stderr)
        smoke_episodes = json.loads(smoke.stdout)["episodes"]
        self.assertEqual(
            [(episode["scenario"], episode["seed"]) for episode in smoke_episodes],
            [("static", 1), ("combined", 1)],
        )

    def test_ground_truth_topic_exists_only_in_simulation_or_offline_evaluators(self) -> None:
        forbidden = "/simulation/deck/" + "ground_truth"
        forbidden_uav = "/simulation/uav/" + "ground_truth_pose"
        production = list((WORKSPACE_DIR / "src" / "aruco_precision_landing_cpp" / "src").glob("*.cpp"))
        production += list((WORKSPACE_DIR / "src" / "aruco_detector" / "src").glob("*.cpp"))
        for path in production:
            source = path.read_text(encoding="utf-8")
            self.assertNotIn(forbidden, source)
            self.assertNotIn(forbidden_uav, source)

        simulator_source = (
            WORKSPACE_DIR / "src" / "moving_deck_sim" / "src" /
            "moving_deck_controller.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("/simulation/uav/ground_truth_pose", simulator_source)
        self.assertIn("pose.name() == uav_model_name_", simulator_source)


if __name__ == "__main__":
    unittest.main()
