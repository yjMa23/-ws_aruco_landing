#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as subject  # noqa: E402
import audit_causal_current_camera_linear_velocity_sources as audit  # noqa: E402
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant  # noqa: E402


class InstantaneousVisualDeckVelocityNativeGtLinearMotionOracleTest(unittest.TestCase):
    def sample(self, time_s: float, velocity: tuple[float, float, float]) -> audit.GtSample:
        return audit.GtSample(
            sample_time_s=time_s,
            position_ned_m=(0.0, 0.0, 0.0),
            orientation_ned_frd_wxyz=(1.0, 0.0, 0.0, 0.0),
            body_velocity_ned_mps=velocity,
            world_hyp_velocity_ned_mps=velocity,
            angular_velocity_body_frd_radps=(0.0, 0.0, 0.0),
        )

    def test_interpolates_native_gt_body_velocity_inside_strict_bracket(self) -> None:
        samples = [self.sample(0.99, (1.0, 2.0, 0.0)), self.sample(1.01, (3.0, 4.0, 0.0))]
        value = subject.interpolate_gt_body_velocity(samples, 1.00)
        self.assertIsNotNone(value)
        velocity, span = value
        np.testing.assert_allclose(velocity, (2.0, 3.0, 0.0), atol=1.0e-12)
        self.assertAlmostEqual(span, 0.02)

    def test_gt_bracket_over_25_ms_fails_closed(self) -> None:
        samples = [self.sample(0.98, (1.0, 0.0, 0.0)), self.sample(1.02, (1.0, 0.0, 0.0))]
        self.assertIsNone(subject.interpolate_gt_body_velocity(samples, 1.00))

    def test_exact_gt_sample_is_supported_without_extrapolation(self) -> None:
        samples = [self.sample(1.00, (1.0, -2.0, 0.5)), self.sample(1.01, (2.0, 0.0, 0.0))]
        value = subject.interpolate_gt_body_velocity(samples, 1.00)
        self.assertIsNotNone(value)
        velocity, span = value
        np.testing.assert_allclose(velocity, (1.0, -2.0, 0.5), atol=1.0e-12)
        self.assertEqual(span, 0.0)

    def test_gt_body_linear_substitution_keeps_runtime_lever_arm_term(self) -> None:
        motion = instant.MotionSample(
            sample_time_s=1.0,
            effective_release_ns=1,
            rotation_ned_body=np.eye(3),
            velocity_ned_mps=(9.0, 9.0, 9.0),
            angular_velocity_body_frd_radps=(0.0, 0.0, 2.0),
            pose_frame=1,
            velocity_frame=1,
            reset_counter=0,
            quality=100,
        )
        camera_velocity = subject.camera_velocity_with_gt_body_linear(
            motion,
            gt_body_velocity_ned_mps=(1.0, 2.0, 3.0),
            camera_translation_frd_m=(0.5, 0.0, 0.0),
        )
        np.testing.assert_allclose(camera_velocity, (1.0, 3.0, 3.0), atol=1.0e-12)

    def test_material_recovery_requires_ratio_and_absolute_decrease(self) -> None:
        self.assertTrue(subject.material_recovery_pass(0.07, 0.10))
        self.assertFalse(subject.material_recovery_pass(0.081, 0.10))
        self.assertFalse(subject.material_recovery_pass(0.015, 0.03))

    def test_absolute_quality_gate_boundaries_pass(self) -> None:
        score = {
            "horizontal_velocity_rmse_mps": 0.10,
            "horizontal_velocity_p95_mps": 0.20,
            "best_lag_s": 0.05,
            "evaluable_block_count": 5,
            "worst_block_rmse_mps": 0.12,
        }
        self.assertTrue(subject.absolute_quality_pass(score))

    def test_classification_precedence(self) -> None:
        self.assertEqual(
            subject.classify(False, True, True, True),
            subject.PROVENANCE_MISMATCH,
        )
        self.assertEqual(
            subject.classify(True, False, True, True),
            subject.SOURCE_INSUFFICIENT,
        )
        self.assertEqual(
            subject.classify(True, True, True, True),
            subject.HEADROOM_SUPPORTED,
        )
        self.assertEqual(
            subject.classify(True, True, False, True),
            subject.PARTIAL_HEADROOM,
        )
        self.assertEqual(
            subject.classify(True, True, False, False),
            subject.NOT_DOMINANT,
        )


if __name__ == "__main__":
    unittest.main()
