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
import evaluate_sensor_combined_native_time_gyro_relative_attitude as subject  # noqa: E402


def gyro(start_us: float, end_us: float, omega=(0.0, 0.0, 0.0), calibration: int = 1):
    return subject.NativeGyroSample(
        start_us,
        end_us,
        tuple(float(value) for value in omega),
        int(round(end_us - start_us)),
        calibration,
    )


def frame(time_s: float, rotation: np.ndarray | None = None) -> joint.CornerFrame:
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


class SensorCombinedNativeTimeGyroRelativeAttitudeTest(unittest.TestCase):
    def test_native_query_mapping_uses_latest_prior_anchor(self) -> None:
        anchors = [subject.TimingAnchor(1000, 1.0), subject.TimingAnchor(5000, 2.0)]
        mapped = subject.map_ros_query_to_px4_timestamp(2.001, anchors)
        self.assertIsNotNone(mapped)
        self.assertAlmostEqual(mapped[0], 6000.0)
        self.assertEqual(mapped[1], 1)

    def test_future_anchor_is_not_used(self) -> None:
        anchors = [subject.TimingAnchor(1000, 1.0), subject.TimingAnchor(5000, 2.0)]
        mapped = subject.map_ros_query_to_px4_timestamp(1.5, anchors)
        self.assertEqual(mapped[1], 0)

    def test_exact_single_interval_integration(self) -> None:
        omega = np.array([0.0, 0.0, 1.0])
        samples = [gyro(0.0, 4000.0, omega)]
        endpoint = joint.so3_exp((0.2, -0.1, 0.05))
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 4000.0, endpoint)
        self.assertIsNone(reason)
        expected = endpoint @ joint.so3_exp(-omega * 0.004)
        np.testing.assert_allclose(result, expected, atol=1e-12)

    def test_partial_first_interval(self) -> None:
        omega = np.array([1.0, 0.0, 0.0])
        samples = [gyro(0.0, 4000.0, omega), gyro(4000.0, 8000.0, omega)]
        result, reason = subject.integrate_native_gyro_backward(samples, 2000.0, 8000.0, np.eye(3))
        self.assertIsNone(reason)
        np.testing.assert_allclose(result, joint.so3_exp(-omega * 0.006), atol=1e-12)

    def test_partial_last_interval(self) -> None:
        omega = np.array([0.0, 1.0, 0.0])
        samples = [gyro(0.0, 4000.0, omega), gyro(4000.0, 8000.0, omega)]
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 6000.0, np.eye(3))
        self.assertIsNone(reason)
        np.testing.assert_allclose(result, joint.so3_exp(-omega * 0.006), atol=1e-12)

    def test_noncommuting_intervals_use_reverse_right_multiplication(self) -> None:
        first = np.array([1.0, 0.0, 0.0])
        second = np.array([0.0, 1.0, 0.0])
        samples = [gyro(0.0, 4000.0, first), gyro(4000.0, 8000.0, second)]
        endpoint = joint.so3_exp((0.2, 0.1, -0.1))
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 8000.0, endpoint)
        self.assertIsNone(reason)
        expected = endpoint @ joint.so3_exp(-second * 0.004) @ joint.so3_exp(-first * 0.004)
        wrong = endpoint @ joint.so3_exp(-first * 0.004) @ joint.so3_exp(-second * 0.004)
        np.testing.assert_allclose(result, expected, atol=1e-12)
        self.assertGreater(np.linalg.norm(result - wrong), 1e-6)

    def test_zero_gyro_preserves_orientation(self) -> None:
        samples = [gyro(0.0, 4000.0), gyro(4000.0, 8000.0)]
        endpoint = joint.so3_exp((0.3, -0.2, 0.1))
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 8000.0, endpoint)
        self.assertIsNone(reason)
        np.testing.assert_allclose(result, endpoint, atol=1e-12)

    def test_true_native_gap_rejects_query(self) -> None:
        samples = [gyro(0.0, 4000.0), gyro(8000.0, 12000.0)]
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 12000.0, np.eye(3))
        self.assertIsNone(result)
        self.assertEqual(reason, "support_gap")

    def test_two_microsecond_gap_boundary_is_accepted(self) -> None:
        samples = [gyro(0.0, 4000.0), gyro(4002.0, 8002.0)]
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 8002.0, np.eye(3))
        self.assertIsNone(reason)
        self.assertIsNotNone(result)

    def test_calibration_transition_rejects_query(self) -> None:
        samples = [gyro(0.0, 4000.0, calibration=1), gyro(4000.0, 8000.0, calibration=2)]
        result, reason = subject.integrate_native_gyro_backward(samples, 0.0, 8000.0, np.eye(3))
        self.assertIsNone(result)
        self.assertEqual(reason, "calibration_change")

    def test_build_window_mapping_failure(self) -> None:
        item = subject.RuntimeWindow(1.0, (frame(0.5), frame(1.0)))
        rebuilt, reason, mapped = subject.build_g2_window(
            item,
            [subject.TimingAnchor(1000, 1.0)],
            [gyro(0.0, 4000.0)],
            np.eye(3),
        )
        self.assertIsNone(rebuilt)
        self.assertEqual(reason, "mapping_failure")
        self.assertEqual(mapped, 0)

    def test_build_window_preserves_current_anchor(self) -> None:
        current_rotation = joint.so3_exp((0.2, -0.1, 0.3))
        item = subject.RuntimeWindow(1.004, (frame(1.0), frame(1.004, current_rotation)))
        anchors = [subject.TimingAnchor(1000, 1.0)]
        samples = [gyro(1000.0, 5000.0)]
        rebuilt, reason, _mapped = subject.build_g2_window(item, anchors, samples, np.eye(3))
        self.assertIsNone(reason)
        np.testing.assert_allclose(rebuilt.frames[-1].rotation_ned_camera, current_rotation, atol=1e-12)

    def test_build_window_preserves_camera_position_pixels_and_relative_init(self) -> None:
        item = subject.RuntimeWindow(1.004, (frame(1.0), frame(1.004)))
        anchors = [subject.TimingAnchor(1000, 1.0)]
        samples = [gyro(1000.0, 5000.0, (0.1, 0.2, -0.1))]
        rebuilt, reason, _mapped = subject.build_g2_window(item, anchors, samples, np.eye(3))
        self.assertIsNone(reason)
        for original, changed in zip(item.frames, rebuilt.frames):
            np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
            original_position, original_rotation = subject.camera_relative_init(original)
            changed_position, changed_rotation = subject.camera_relative_init(changed)
            np.testing.assert_allclose(changed_position, original_position, atol=1e-12)
            np.testing.assert_allclose(changed_rotation, original_rotation, atol=1e-12)

    def test_source_runtime_coverage_boundary(self) -> None:
        gates = subject.source_gates(
            subject.SOURCE_COVERAGE_GATE,
            1.0,
            0,
            0.0,
            0,
            0.5,
            0.1,
            0.2,
            0.5,
        )
        self.assertTrue(gates["runtime_coverage"])

    def test_pooled_rmse_ratio_boundary(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, subject.SOURCE_RMSE_RATIO_GATE, 0.1, 0.2, 0.5)
        self.assertTrue(gates["pooled_rmse_ratio"])

    def test_pooled_p95_boundary(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, 0.5, 0.2, 0.2, 0.5)
        self.assertTrue(gates["pooled_p95"])

    def test_oldest_rmse_ratio_boundary(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, 0.5, 0.1, 0.2, subject.SOURCE_RMSE_RATIO_GATE)
        self.assertTrue(gates["oldest_rmse_ratio"])

    def test_provenance_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True), subject.PROVENANCE_MISMATCH)

    def test_source_fail_classification(self) -> None:
        self.assertEqual(subject.classify(True, False), subject.SOURCE_NOT_SUPPORTED)

    def test_source_pass_classification(self) -> None:
        self.assertEqual(subject.classify(True, True), subject.SUPPORTED)

    def test_runtime_family_generator_has_no_physical_gt_dependency(self) -> None:
        text = inspect.getsource(subject.runtime_families)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("GroundTruth", text)

    def test_evaluator_has_no_ca_calls(self) -> None:
        text = inspect.getsource(subject.evaluate)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("score_branch", text)
        self.assertNotIn("load_deck_truth", text)

    def test_cli_has_no_heldout_reference(self) -> None:
        text = (SCRIPTS / "evaluate_sensor_combined_native_time_gyro_relative_attitude.py").read_text(encoding="utf-8")
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
