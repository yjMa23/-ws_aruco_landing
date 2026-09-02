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
import evaluate_vehicle_angular_velocity_historical_relative_attitude as subject  # noqa: E402


def rate(time_us: float, omega=(0.0, 0.0, 0.0)) -> subject.AngularRateSample:
    return subject.AngularRateSample(float(time_us), tuple(float(value) for value in omega))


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


class VehicleAngularVelocityHistoricalRelativeAttitudeTest(unittest.TestCase):
    def test_single_sample_zoh_segment(self) -> None:
        segments, reason = subject.zoh_integration_segments([rate(1000, (0, 0, 1))], 2000, 6000)
        self.assertIsNone(reason)
        self.assertEqual(len(segments), 1)
        self.assertAlmostEqual(segments[0][0], 0.004)
        np.testing.assert_allclose(segments[0][1], [0.0, 0.0, 1.0])

    def test_partial_first_and_last_segments(self) -> None:
        samples = [rate(0, (1, 0, 0)), rate(4000, (0, 1, 0)), rate(8000, (0, 0, 1))]
        segments, reason = subject.zoh_integration_segments(samples, 2000, 10000)
        self.assertIsNone(reason)
        self.assertEqual([round(item[0], 6) for item in segments], [0.002, 0.004, 0.002])

    def test_missing_latest_prior_sample_rejects(self) -> None:
        segments, reason = subject.zoh_integration_segments([rate(4000)], 2000, 6000)
        self.assertIsNone(segments)
        self.assertEqual(reason, "support_gap")

    def test_gap_over_twenty_ms_rejects(self) -> None:
        samples = [rate(0), rate(21000)]
        segments, reason = subject.zoh_integration_segments(samples, 0, 22000)
        self.assertIsNone(segments)
        self.assertEqual(reason, "support_gap")

    def test_twenty_ms_gap_boundary_is_accepted(self) -> None:
        samples = [rate(0), rate(20000)]
        segments, reason = subject.zoh_integration_segments(samples, 0, 21000)
        self.assertIsNone(reason)
        self.assertIsNotNone(segments)

    def test_noncommuting_backward_order(self) -> None:
        first = np.array([1.0, 0.0, 0.0])
        second = np.array([0.0, 1.0, 0.0])
        samples = [rate(0, first), rate(4000, second), rate(8000, second)]
        endpoint = joint.so3_exp((0.2, 0.1, -0.1))
        result, reason = subject.integrate_rate_backward(samples, 0, 8000, endpoint)
        self.assertIsNone(reason)
        expected = endpoint @ joint.so3_exp(-second * 0.004) @ joint.so3_exp(-first * 0.004)
        wrong = endpoint @ joint.so3_exp(-first * 0.004) @ joint.so3_exp(-second * 0.004)
        np.testing.assert_allclose(result, expected, atol=1e-12)
        self.assertGreater(np.linalg.norm(result - wrong), 1e-6)

    def test_zero_rate_preserves_orientation(self) -> None:
        endpoint = joint.so3_exp((0.2, -0.3, 0.1))
        result, reason = subject.integrate_rate_backward([rate(0), rate(4000)], 0, 4000, endpoint)
        self.assertIsNone(reason)
        np.testing.assert_allclose(result, endpoint, atol=1e-12)

    def test_build_candidate_preserves_current_anchor(self) -> None:
        current = joint.so3_exp((0.2, -0.1, 0.3))
        item = subject.RuntimeWindow(1.004, (frame(1.0), frame(1.004, current)))
        anchors = [subject.TimingAnchor(1000, 1.0)]
        samples = [rate(1000), rate(5000)]
        rebuilt, reason, mapped = subject.build_candidate_window(item, anchors, samples, np.eye(3))
        self.assertIsNone(reason)
        self.assertEqual(mapped, 2)
        np.testing.assert_allclose(rebuilt.frames[-1].rotation_ned_camera, current, atol=1e-12)

    def test_build_candidate_preserves_nonattitude_inputs(self) -> None:
        item = subject.RuntimeWindow(1.004, (frame(1.0), frame(1.004)))
        anchors = [subject.TimingAnchor(1000, 1.0)]
        samples = [rate(1000, (0.1, 0.2, -0.1)), rate(5000)]
        rebuilt, reason, _mapped = subject.build_candidate_window(item, anchors, samples, np.eye(3))
        self.assertIsNone(reason)
        for original, changed in zip(item.frames, rebuilt.frames):
            np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
            original_position, original_rotation = subject.camera_relative_init(original)
            changed_position, changed_rotation = subject.camera_relative_init(changed)
            np.testing.assert_allclose(changed_position, original_position, atol=1e-12)
            np.testing.assert_allclose(changed_rotation, original_rotation, atol=1e-12)

    def test_runtime_coverage_boundary(self) -> None:
        gates = subject.source_gates(subject.SOURCE_COVERAGE_GATE, 1.0, 0, 0.0, 0, 0.5, 0.1, 0.2, 0.5)
        self.assertTrue(gates["runtime_coverage"])

    def test_query_mapping_requires_one(self) -> None:
        gates = subject.source_gates(1.0, 0.999, 0, 0.0, 0, 0.5, 0.1, 0.2, 0.5)
        self.assertFalse(gates["query_mapping_coverage"])
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, 0.5, 0.1, 0.2, 0.5)
        self.assertTrue(gates["query_mapping_coverage"])

    def test_rmse_ratio_boundary(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, subject.SOURCE_RMSE_RATIO_GATE, 0.1, 0.2, 0.5)
        self.assertTrue(gates["pooled_rmse_ratio"])

    def test_oldest_ratio_boundary(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, 0.5, 0.1, 0.2, subject.SOURCE_RMSE_RATIO_GATE)
        self.assertTrue(gates["oldest_rmse_ratio"])

    def test_p95_nonregression_boundary(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, 0.0, 0, 0.5, 0.2, 0.2, 0.5)
        self.assertTrue(gates["pooled_p95"])

    def test_anchor_gate_is_one_nanoradian(self) -> None:
        gates = subject.source_gates(1.0, 1.0, 0, subject.ANCHOR_MISMATCH_GATE_RAD, 0, 0.5, 0.1, 0.2, 0.5)
        self.assertTrue(gates["current_anchor"])

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True), subject.BASELINE_FAILED)
        self.assertEqual(subject.classify(True, False, True, True), subject.SOURCE_CONTRACT_FAILED)
        self.assertEqual(subject.classify(True, True, False, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, True, True, False), subject.SOURCE_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True, True, True), subject.SUPPORTED)

    def test_runtime_families_has_no_physical_gt_dependency(self) -> None:
        text = inspect.getsource(subject.runtime_families)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("GroundTruth", text)

    def test_evaluator_has_no_ca_solver_calls(self) -> None:
        text = inspect.getsource(subject.evaluate)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("score_branch", text)

    def test_cli_has_no_heldout_or_tuning_options(self) -> None:
        text = (SCRIPTS / "evaluate_vehicle_angular_velocity_historical_relative_attitude.py").read_text(encoding="utf-8")
        for forbidden in ("--held-out", "--time-offset", "--gain", "--bias", "--window", "--smoothing", "rigid_body_motion"):
            self.assertNotIn(forbidden, text)


if __name__ == "__main__":
    unittest.main()
