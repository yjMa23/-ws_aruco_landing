#!/usr/bin/env python3
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import evaluate_coherent_runtime_camera_relative_motion_source as subject  # noqa: E402


def sample(t: float, v=(0.0, 0.0, 0.0), w=(0.0, 0.0, 0.0), reset=7, release=0):
    return subject.MotionSample(t, int(round(t * 1e6)), release, tuple(v), tuple(w), reset, 100)


class CoherentRuntimeCameraRelativeMotionSourceTest(unittest.TestCase):
    def test_identity_motion_keeps_previous_body_pose_equal_to_current(self) -> None:
        samples = [sample(0.0), sample(0.01), sample(0.02), sample(0.03)]
        pose = subject.integrate_body_interval(samples, 0.0, 0.03, 100, np.array([1.0, 2.0, 3.0]), np.eye(3))
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose.position_ned, (1.0, 2.0, 3.0), atol=1e-12)
        np.testing.assert_allclose(pose.rotation_ned_body, np.eye(3), atol=1e-12)

    def test_constant_ned_translation_integrates_backward(self) -> None:
        samples = [sample(t, v=(1.0, -2.0, 0.5)) for t in (0.0, 0.01, 0.02, 0.03)]
        pose = subject.integrate_body_interval(samples, 0.0, 0.03, 100, np.zeros(3), np.eye(3))
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose.position_ned, (-0.03, 0.06, -0.015), atol=1e-12)

    def test_constant_body_yaw_rate_uses_backward_right_multiplication(self) -> None:
        samples = [sample(t, w=(0.0, 0.0, 1.0)) for t in (0.0, 0.01, 0.02, 0.03)]
        pose = subject.integrate_body_interval(samples, 0.0, 0.03, 100, np.zeros(3), np.eye(3))
        self.assertIsNotNone(pose)
        expected = subject.so3_exp((0.0, 0.0, -0.03))
        np.testing.assert_allclose(pose.rotation_ned_body, expected, atol=1e-12)

    def test_combined_rotation_moves_camera_lever_arm_coherently(self) -> None:
        samples = [sample(t, w=(0.0, 0.0, 1.0)) for t in (0.0, 0.01, 0.02)]
        previous = subject.integrate_body_interval(samples, 0.0, 0.02, 100, np.zeros(3), np.eye(3))
        self.assertIsNotNone(previous)
        prev_camera = subject.compose_camera_pose_from_body(previous, (1.0, 0.0, 0.0), np.eye(3))
        current = subject.BodyPose(np.zeros(3), np.eye(3))
        current_camera = subject.compose_camera_pose_from_body(current, (1.0, 0.0, 0.0), np.eye(3))
        self.assertGreater(float(np.linalg.norm(prev_camera[0] - current_camera[0])), 0.01)
        np.testing.assert_allclose(prev_camera[0], previous.rotation_ned_body @ np.array([1.0, 0.0, 0.0]), atol=1e-12)

    def test_reset_crossing_fails_closed(self) -> None:
        samples = [sample(0.0, reset=1), sample(0.01, reset=2), sample(0.02, reset=2)]
        self.assertIsNone(subject.integrate_body_interval(samples, 0.0, 0.02, 100, np.zeros(3), np.eye(3)))

    def test_support_gap_over_24_ms_fails_closed(self) -> None:
        samples = [sample(0.0), sample(0.03)]
        self.assertIsNone(subject.integrate_body_interval(samples, 0.0, 0.03, 100, np.zeros(3), np.eye(3)))

    def test_future_receipt_and_future_sample_time_are_excluded(self) -> None:
        samples = [sample(0.0, release=10), sample(0.01, release=200), sample(0.02, release=20), sample(0.04, release=20)]
        selected, diagnostics = subject.causal_motion_samples(samples, 0.03, 100)
        self.assertEqual([item.sample_time_s for item in selected], [0.0, 0.02])
        self.assertEqual(diagnostics["future_receipt_rejected_count"], 1)
        self.assertEqual(diagnostics["future_sample_time_rejected_count"], 1)

    def test_camera_composition_preserves_current_anchor(self) -> None:
        rotation = subject.so3_exp((0.1, -0.05, 0.02))
        body = subject.BodyPose(np.array([2.0, -1.0, 0.5]), rotation)
        position, camera_rotation = subject.compose_camera_pose_from_body(body, (0.2, -0.1, 0.05), np.eye(3))
        reconstructed_body_position = position - rotation @ np.array([0.2, -0.1, 0.05])
        np.testing.assert_allclose(reconstructed_body_position, body.position_ned, atol=1e-12)
        np.testing.assert_allclose(camera_rotation, body.rotation_ned_body, atol=1e-12)

    def test_camera_motion_gate_boundaries_pass(self) -> None:
        gates = subject.camera_motion_gates(
            coverage=0.99,
            future_receipt_usage=0,
            future_sample_usage=0,
            rmse_mps=0.08,
            p95_mps=0.14,
            ratio=0.70,
        )
        self.assertTrue(all(gates.values()))

    def test_design_failure_keeps_heldout_inaccessible(self) -> None:
        with mock.patch.object(subject, "evaluate_design", return_value={"passed": False}) as design:
            result = subject.evaluate(Path("design"), Path("reserved-heldout"))
        self.assertEqual(design.call_count, 1)
        self.assertEqual(result["conclusion"], subject.DESIGN_NOT_SUPPORTED)
        self.assertFalse(result["held_out_accessed_for_promotion"])
        self.assertTrue(result["held_out_access_blocked_by_stage"])


if __name__ == "__main__":
    unittest.main()
