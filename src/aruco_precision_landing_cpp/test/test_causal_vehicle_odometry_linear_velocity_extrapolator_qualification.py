#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
from dataclasses import replace
import sys
import unittest
from unittest.mock import patch

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant  # noqa: E402
import qualify_causal_vehicle_odometry_linear_velocity_extrapolator as subject  # noqa: E402


def sample(t: float, release: int, vx: float, reset: int = 0) -> instant.MotionSample:
    return instant.MotionSample(
        t,
        release,
        np.eye(3),
        (vx, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        instant.POSE_FRAME_NED,
        instant.VELOCITY_FRAME_NED,
        reset,
        0,
    )


class CausalVehicleOdometryLinearVelocityExtrapolatorQualificationTest(unittest.TestCase):
    def test_invalid_angular_rate_cannot_define_camera_motion(self) -> None:
        invalid = replace(sample(0.02, 3, 1.0), angular_velocity_body_frd_radps=(float("nan"), 0.0, 0.0))
        self.assertEqual(subject.select_causal_history([invalid], 0.025, 4, 1), [])

    def test_short_history_and_release_time_are_independent_gates(self) -> None:
        samples = [sample(0.01 * index, index, 1.0) for index in range(5)]
        samples.append(sample(0.045, 100, 9.0))
        self.assertEqual(len(subject.select_causal_history(samples, 0.05, 10, 3)), 3)
        self.assertEqual(len(subject.select_causal_history(samples, 0.05, 10, 5)), 5)
        self.assertEqual(subject.select_causal_history(samples, 0.05, 10, 9), [])
        self.assertEqual(subject.select_causal_history(samples, 0.05, 10, 3)[-1].sample_time_s, 0.04)

    def test_history_rejects_future_and_reset_segment(self) -> None:
        samples = [
            sample(0.00, 1, 0.0, 0),
            sample(0.01, 2, 0.1, 0),
            sample(0.02, 3, 0.2, 1),
            sample(0.03, 4, 0.3, 1),
            sample(0.04, 10, 0.4, 1),
        ]
        history = subject.select_causal_history(samples, 0.035, 5, 2)
        self.assertEqual([item.sample_time_s for item in history], [0.02, 0.03])
        self.assertEqual({item.reset_counter for item in history}, {1})

    def test_constant_acceleration_extrapolation(self) -> None:
        history = [sample(0.00, 1, 1.0), sample(0.01, 2, 1.02), sample(0.02, 3, 1.04)]
        result = subject.extrapolate_body_velocity(history, 0.025)
        self.assertIsNotNone(result)
        assert result is not None
        np.testing.assert_allclose(result.velocity_ned_mps, [1.05, 0.0, 0.0], atol=1.0e-12)
        self.assertEqual(result.rank, 2)

    def test_stale_and_rank_invalid_rejected(self) -> None:
        history = [sample(0.00, 1, 1.0), sample(0.01, 2, 1.0), sample(0.02, 3, 1.0)]
        self.assertIsNone(subject.extrapolate_body_velocity(history, 0.05))
        duplicate = [sample(0.02, 1, 1.0), sample(0.02, 2, 1.0), sample(0.02, 3, 1.0)]
        self.assertIsNone(subject.extrapolate_body_velocity(duplicate, 0.02))
        with patch.object(subject.np.linalg, "cond", return_value=101.0):
            self.assertIsNone(subject.extrapolate_body_velocity(history, 0.025))

    def test_selection_rule(self) -> None:
        qualified = {"E3": True, "E5": True, "E9": False}
        rmse = {"E3": 0.0750004, "E5": 0.0750000, "E9": 0.06}
        self.assertEqual(subject.select_candidate(qualified, rmse), "E3")
        rmse["E5"] = 0.073
        self.assertEqual(subject.select_candidate(qualified, rmse), "E5")
        self.assertIsNone(subject.select_candidate({"E3": False}, {"E3": 0.01}))
        self.assertEqual(subject.select_candidate(
            {"E3": True, "E5": True, "E9": True},
            {"E3": 0.0750015, "E5": 0.0750008, "E9": 0.0750000},
        ), "E5")

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, None, False), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, "E5", True), subject.DESIGN_SUPPORTED)
        self.assertEqual(subject.classify(True, None, True), subject.PARTIAL_IMPROVEMENT)
        self.assertEqual(subject.classify(True, None, False), subject.NOT_SUPPORTED)


if __name__ == "__main__":
    unittest.main()
