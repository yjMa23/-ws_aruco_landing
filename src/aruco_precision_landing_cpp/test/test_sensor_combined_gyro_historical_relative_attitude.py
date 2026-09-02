#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
import evaluate_sensor_combined_gyro_historical_relative_attitude as subject  # noqa: E402


def gyro_interval(start: float, end: float, omega=(0.0, 0.0, 0.0), calibration: int = 1):
    return subject.MappedGyroInterval(
        start,
        end,
        int(round(end * 1e6)) + 100,
        omega,
        end - start,
        calibration,
    )


def dummy_frame(time_s: float, rotation: np.ndarray | None = None) -> joint.CornerFrame:
    rotation = np.eye(3) if rotation is None else rotation
    return joint.CornerFrame(
        time_s,
        np.eye(3),
        np.zeros((5, 1)),
        np.array([1.0, 2.0, 3.0]),
        rotation,
        np.zeros((8, 3)),
        np.arange(16, dtype=np.float64).reshape(8, 2),
        np.array([4.0, 5.0, 6.0]),
        joint.so3_exp((0.1, -0.2, 0.3)),
    )


class SensorCombinedGyroHistoricalRelativeAttitudeTest(unittest.TestCase):
    def test_runtime_generation_has_no_ground_truth_dependency(self) -> None:
        text = inspect.getsource(subject.runtime_families)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("GroundTruth", text)

    def test_zero_rate_preserves_attitude(self) -> None:
        endpoint = joint.so3_exp((0.2, -0.1, 0.3))
        result, reason = subject.integrate_gyro_history_backward(
            [gyro_interval(0.0, 1.0)], 0.0, 1.0, endpoint
        )
        self.assertIsNone(reason)
        np.testing.assert_allclose(result, endpoint, atol=1e-12)

    def test_single_constant_axis_matches_analytic_backward_solution(self) -> None:
        omega = np.array([0.0, 0.0, 0.4])
        endpoint = joint.so3_exp((0.1, 0.2, -0.05))
        result, reason = subject.integrate_gyro_history_backward(
            [gyro_interval(0.0, 1.0, tuple(omega))], 0.0, 1.0, endpoint
        )
        self.assertIsNone(reason)
        expected = endpoint @ joint.so3_exp(-omega)
        np.testing.assert_allclose(result, expected, atol=1e-12)

    def test_partial_interval_integration(self) -> None:
        omega = np.array([0.3, 0.0, 0.0])
        result, reason = subject.integrate_gyro_history_backward(
            [gyro_interval(0.0, 1.0, tuple(omega))], 0.25, 0.75, np.eye(3)
        )
        self.assertIsNone(reason)
        np.testing.assert_allclose(result, joint.so3_exp(-omega * 0.5), atol=1e-12)

    def test_multiple_contiguous_intervals(self) -> None:
        omega1 = np.array([0.2, 0.0, 0.0])
        omega2 = np.array([0.0, 0.3, 0.0])
        intervals = [
            gyro_interval(0.0, 0.5, tuple(omega1)),
            gyro_interval(0.5, 1.0, tuple(omega2)),
        ]
        result, reason = subject.integrate_gyro_history_backward(intervals, 0.0, 1.0, np.eye(3))
        self.assertIsNone(reason)
        expected = joint.so3_exp(-omega2 * 0.5) @ joint.so3_exp(-omega1 * 0.5)
        np.testing.assert_allclose(result, expected, atol=1e-12)

    def test_noncommuting_intervals_use_right_multiplication(self) -> None:
        endpoint = joint.so3_exp((0.4, -0.2, 0.1))
        omega1 = np.array([0.6, 0.0, 0.0])
        omega2 = np.array([0.0, 0.5, 0.0])
        intervals = [
            gyro_interval(0.0, 0.5, tuple(omega1)),
            gyro_interval(0.5, 1.0, tuple(omega2)),
        ]
        result, reason = subject.integrate_gyro_history_backward(intervals, 0.0, 1.0, endpoint)
        self.assertIsNone(reason)
        expected = endpoint @ joint.so3_exp(-omega2 * 0.5) @ joint.so3_exp(-omega1 * 0.5)
        wrong = joint.so3_exp(-omega1 * 0.5) @ joint.so3_exp(-omega2 * 0.5) @ endpoint
        np.testing.assert_allclose(result, expected, atol=1e-12)
        self.assertGreater(np.linalg.norm(result - wrong), 1e-3)

    def test_support_gap_fails_closed(self) -> None:
        intervals = [gyro_interval(0.0, 0.4), gyro_interval(0.6, 1.0)]
        result, reason = subject.integrate_gyro_history_backward(intervals, 0.0, 1.0, np.eye(3))
        self.assertIsNone(result)
        self.assertEqual(reason, "support_gap")

    def test_calibration_change_fails_closed(self) -> None:
        intervals = [gyro_interval(0.0, 0.5, calibration=1), gyro_interval(0.5, 1.0, calibration=2)]
        result, reason = subject.integrate_gyro_history_backward(intervals, 0.0, 1.0, np.eye(3))
        self.assertIsNone(result)
        self.assertEqual(reason, "calibration_change")

    def test_conflicting_duplicate_interval_fails(self) -> None:
        with self.assertRaises(ValueError):
            subject.deduplicate_gyro_intervals(
                [gyro_interval(0.0, 1.0, (0.0, 0.0, 0.0)), gyro_interval(0.0, 1.0, (1.0, 0.0, 0.0))]
            )

    def test_g1_current_anchor_is_production(self) -> None:
        p0 = subject.RuntimeWindow(
            1.0,
            (dummy_frame(0.5), dummy_frame(1.0, joint.so3_exp((0.2, 0.1, -0.1)))),
        )
        rebuilt, reason = subject.build_g1_window(
            p0,
            [gyro_interval(0.0, 1.0)],
            np.eye(3),
        )
        self.assertIsNone(reason)
        np.testing.assert_allclose(rebuilt.frames[-1].rotation_ned_camera, p0.frames[-1].rotation_ned_camera, atol=1e-12)

    def test_g1_preserves_nonattitude_channels_and_relative_seed(self) -> None:
        p0 = subject.RuntimeWindow(1.0, (dummy_frame(0.5), dummy_frame(1.0)))
        rebuilt, reason = subject.build_g1_window(p0, [gyro_interval(0.0, 1.0)], np.eye(3))
        self.assertIsNone(reason)
        for original, changed in zip(p0.frames, rebuilt.frames):
            np.testing.assert_array_equal(original.camera_position_ned, changed.camera_position_ned)
            np.testing.assert_array_equal(original.image_points_px, changed.image_points_px)
            original_position, original_rotation = subject.camera_relative_init(original)
            changed_position, changed_rotation = subject.camera_relative_init(changed)
            np.testing.assert_allclose(original_position, changed_position, atol=1e-12)
            np.testing.assert_allclose(original_rotation, changed_rotation, atol=1e-12)

    def test_source_gate_exact_boundaries(self) -> None:
        gates = subject.source_gates(
            subject.SOURCE_COVERAGE_GATE,
            0,
            1.0,
            1.0,
            0,
            0,
            0,
            0,
            0,
            subject.ANCHOR_MISMATCH_GATE_RAD,
            0,
            subject.SOURCE_RMSE_RATIO_GATE,
            0.1,
            0.1,
            subject.SOURCE_RMSE_RATIO_GATE,
        )
        self.assertTrue(all(gates.values()), gates)

    def test_source_gate_rejects_p95_worsening(self) -> None:
        gates = subject.source_gates(1.0, 0, 1.0, 1.0, 0, 0, 0, 0, 0, 0.0, 0, 0.5, 0.11, 0.10, 0.5)
        self.assertFalse(gates["pooled_p95"])

    def test_source_gate_rejects_pooled_ratio(self) -> None:
        gates = subject.source_gates(1.0, 0, 1.0, 1.0, 0, 0, 0, 0, 0, 0.0, 0, 0.751, 0.05, 0.10, 0.5)
        self.assertFalse(gates["pooled_rmse_ratio"])

    def test_source_gate_rejects_oldest_ratio(self) -> None:
        gates = subject.source_gates(1.0, 0, 1.0, 1.0, 0, 0, 0, 0, 0, 0.0, 0, 0.5, 0.05, 0.10, 0.751)
        self.assertFalse(gates["oldest_rmse_ratio"])

    def test_classification(self) -> None:
        self.assertEqual(subject.classify(False, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False), subject.SOURCE_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True), subject.SUPPORTED)

    def test_runtime_support_gap_is_provenance_failure(self) -> None:
        families = {
            "eligible_runtime_window_count": 10,
            "g1_origin_coverage": 0.0,
            "support_gap_rejected_origin_count": 10,
            "calibration_change_rejected_origin_count": 0,
            "other_rejected_origin_count": 0,
            "sensor_combined_provenance": {
                "raw_sensor_combined_count": 100,
                "mapped_gyro_interval_count": 100,
                "valid_timestamp_coverage": 1.0,
                "finite_gyro_coverage": 1.0,
                "gyro_clipping_count": 0,
                "invalid_integral_dt_count": 0,
                "mapped_sample_time_monotonicity_violation_count": 0,
            },
        }
        self.assertFalse(subject.runtime_provenance_pass(families))

    def test_evaluator_contains_no_ca_solver(self) -> None:
        text = inspect.getsource(subject.evaluate)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("score_branch", text)

    def test_candidate_does_not_use_vehicle_attitude_or_odometry_angular_rate(self) -> None:
        text = inspect.getsource(subject.build_g1_window) + inspect.getsource(subject.integrate_gyro_history_backward)
        self.assertNotIn("VehicleAttitude", text)
        self.assertNotIn("angular_velocity", text)

    def test_cli_has_no_heldout_or_rigid_reference(self) -> None:
        text = (SCRIPTS / "evaluate_sensor_combined_gyro_historical_relative_attitude.py").read_text(encoding="utf-8")
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
