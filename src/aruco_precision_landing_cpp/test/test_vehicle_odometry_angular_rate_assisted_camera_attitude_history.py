#!/usr/bin/env python3
from __future__ import annotations

import inspect
import math
from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import evaluate_vehicle_odometry_angular_rate_assisted_camera_attitude_history as subject  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402


def rate_sample(time_s: float, value=(0.0, 0.0, 0.0), reset: int = 0):
    return subject.MappedAngularRateSample(time_s, int(round(time_s * 1.0e6)) + 1, value, reset)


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


class AngularRateAssistedCameraAttitudeHistoryTest(unittest.TestCase):
    def test_runtime_family_generator_has_no_ground_truth_dependency(self) -> None:
        source = inspect.getsource(subject.generate_runtime_families)
        self.assertNotIn("load_pose_oracles", source)
        self.assertNotIn("load_deck_truth", source)
        self.assertNotIn("GroundTruth", source)

    def test_body_frd_message_contract_is_explicit(self) -> None:
        source = inspect.getsource(subject.load_mapped_angular_rate_support)
        self.assertIn("VELOCITY_FRAME_BODY_FRD", source)
        self.assertIn("body-fixed FRD rad/s", source)

    def test_interpolation_exact_endpoint(self) -> None:
        samples = [rate_sample(0.0, (1.0, 2.0, 3.0)), rate_sample(1.0, (4.0, 5.0, 6.0))]
        value = subject.interpolate_body_rate(samples, 1.0)
        self.assertIsNotNone(value)
        np.testing.assert_allclose(value[0], [4.0, 5.0, 6.0])

    def test_interpolation_midpoint_linear(self) -> None:
        samples = [rate_sample(0.0, (0.0, 2.0, 4.0)), rate_sample(1.0, (2.0, 4.0, 6.0))]
        value = subject.interpolate_body_rate(samples, 0.5)
        self.assertIsNotNone(value)
        np.testing.assert_allclose(value[0], [1.0, 3.0, 5.0])

    def test_interpolation_outside_support_fails(self) -> None:
        samples = [rate_sample(0.0), rate_sample(1.0)]
        self.assertIsNone(subject.interpolate_body_rate(samples, -0.01))
        self.assertIsNone(subject.interpolate_body_rate(samples, 1.01))

    def test_zero_rate_preserves_orientation(self) -> None:
        samples = [rate_sample(0.0), rate_sample(0.5), rate_sample(1.0)]
        endpoint = joint.so3_exp((0.2, -0.1, 0.05))
        result = subject.integrate_body_attitude_backward(samples, 0.0, 1.0, endpoint)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result, endpoint, atol=1.0e-12)

    def test_constant_axis_rate_matches_analytic_backward_solution(self) -> None:
        omega = np.array([0.3, -0.2, 0.1])
        samples = [rate_sample(0.0, tuple(omega)), rate_sample(0.5, tuple(omega)), rate_sample(1.0, tuple(omega))]
        endpoint = joint.so3_exp((0.1, 0.2, -0.15))
        result = subject.integrate_body_attitude_backward(samples, 0.0, 1.0, endpoint)
        self.assertIsNotNone(result)
        expected = endpoint @ joint.so3_exp(-omega)
        np.testing.assert_allclose(result, expected, atol=1.0e-12)

    def test_noncommuting_history_uses_right_multiplication(self) -> None:
        samples = [
            rate_sample(0.0, (1.0, 0.0, 0.0)),
            rate_sample(0.5, (1.0, 1.0, 0.0)),
            rate_sample(1.0, (0.0, 1.0, 0.0)),
        ]
        endpoint = joint.so3_exp((0.3, -0.1, 0.2))
        result = subject.integrate_body_attitude_backward(samples, 0.0, 1.0, endpoint)
        self.assertIsNotNone(result)
        knots = subject.integration_knots(samples, 0.0, 1.0)
        expected = endpoint.copy()
        wrong = endpoint.copy()
        for lower, upper in reversed(list(zip(knots, knots[1:]))):
            mid = 0.5 * (lower + upper)
            omega = subject.interpolate_body_rate(samples, mid)[0]
            increment = joint.so3_exp(-omega * (upper - lower))
            expected = expected @ increment
            wrong = increment @ wrong
        np.testing.assert_allclose(result, expected, atol=1.0e-12)
        self.assertGreater(np.linalg.norm(result - wrong), 1.0e-4)

    def test_knots_include_endpoints_and_internal_times_once(self) -> None:
        samples = [rate_sample(0.0), rate_sample(0.25), rate_sample(0.25), rate_sample(0.5), rate_sample(1.0)]
        self.assertEqual(subject.integration_knots(samples, 0.0, 1.0), [0.0, 0.25, 0.5, 1.0])

    def test_reset_discontinuity_fails_closed(self) -> None:
        samples = [rate_sample(0.0, reset=0), rate_sample(0.5, reset=1), rate_sample(1.0, reset=1)]
        self.assertIsNone(subject.integrate_body_attitude_backward(samples, 0.0, 1.0, np.eye(3)))

    def test_duplicate_nonidentical_rate_rejected(self) -> None:
        with self.assertRaises(ValueError):
            subject.deduplicate_angular_rate_samples(
                [rate_sample(0.0, (0.0, 0.0, 0.0)), rate_sample(0.0, (1.0, 0.0, 0.0))]
            )

    def test_reconstructed_window_preserves_endpoint_and_nonattitude_channels(self) -> None:
        p0 = subject.RuntimeWindow(1.0, (dummy_frame(0.85), dummy_frame(1.0)))
        samples = [rate_sample(0.80), rate_sample(0.90), rate_sample(1.0)]
        rebuilt = subject.reconstruct_r0_window(p0, samples, (1.0, 0.0, 0.0, 0.0))
        self.assertIsNotNone(rebuilt)
        np.testing.assert_allclose(rebuilt.frames[-1].rotation_ned_camera, p0.frames[-1].rotation_ned_camera, atol=1.0e-12)
        for original, changed in zip(p0.frames, rebuilt.frames):
            np.testing.assert_allclose(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_allclose(changed.image_points_px, original.image_points_px)
            original_relative_position = original.rotation_ned_camera.T @ (
                original.init_position_ned - original.camera_position_ned
            )
            changed_relative_position = changed.rotation_ned_camera.T @ (
                changed.init_position_ned - changed.camera_position_ned
            )
            np.testing.assert_allclose(changed_relative_position, original_relative_position, atol=1.0e-12)

    def test_relative_rotation_geodesic_synthetic(self) -> None:
        angle = 0.2
        error = subject._rotation_geodesic(np.eye(3), joint.so3_exp((0.0, 0.0, angle)))
        self.assertAlmostEqual(error, angle, places=12)

    def test_source_gate_boundaries(self) -> None:
        gates = subject.source_gates(
            subject.SOURCE_COVERAGE_GATE,
            0,
            0,
            subject.ANCHOR_MISMATCH_GATE_RAD,
            subject.SOURCE_RMSE_RATIO_GATE,
            0.1,
            0.1,
            subject.SOURCE_RMSE_RATIO_GATE,
        )
        self.assertTrue(all(gates.values()))
        gates["coverage"] = subject.source_gates(
            subject.SOURCE_COVERAGE_GATE - 0.01,
            0,
            0,
            0.0,
            0.5,
            0.05,
            0.1,
            0.5,
        )["coverage"]
        self.assertFalse(gates["coverage"])

    def test_baseline_reproduction_boundary(self) -> None:
        self.assertTrue(subject.baseline_provenance_pass(subject.BASELINE_EXPECTED_RMSE_MPS))
        self.assertTrue(
            subject.baseline_provenance_pass(
                subject.BASELINE_EXPECTED_RMSE_MPS + subject.BASELINE_REPRODUCTION_TOLERANCE_MPS
            )
        )
        self.assertFalse(
            subject.baseline_provenance_pass(
                subject.BASELINE_EXPECTED_RMSE_MPS
                + subject.BASELINE_REPRODUCTION_TOLERANCE_MPS
                + 1.0e-5
            )
        )

    def test_classification_truth_table(self) -> None:
        self.assertEqual(subject.classify(False, True, True), subject.BASELINE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True), subject.SOURCE_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True, False), subject.SOURCE_SUPPORTED_CA_FAILED)
        self.assertEqual(subject.classify(True, True, True), subject.SUPPORTED)

    def test_source_failure_classification_prevents_ca_promotion(self) -> None:
        self.assertEqual(subject.classify(True, False, False), subject.SOURCE_NOT_SUPPORTED)

    def test_cli_has_no_heldout_or_rigid_reference(self) -> None:
        text = (SCRIPTS / "evaluate_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
