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

import evaluate_pose_derived_physical_camera_linear_velocity_oracle as subject  # noqa: E402


def sample(t: float, xyz) -> subject.CameraPoseSample:
    return subject.CameraPoseSample(t, np.asarray(xyz, dtype=np.float64))


class PoseDerivedPhysicalCameraLinearVelocityOracleTest(unittest.TestCase):
    def test_constant_velocity_exact_recovery(self) -> None:
        query = 1.0
        times = [0.96, 0.98, 0.995, 1.02, 1.04]
        velocity = np.array([0.7, -0.3, 0.1])
        samples = [sample(t, np.array([1.0, 2.0, -0.5]) + velocity * (t - query)) for t in times]
        result = subject.fit_current_velocity_quadratic(samples, query)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result.velocity_ned_mps, velocity, atol=1e-11)

    def test_quadratic_trajectory_exact_current_derivative(self) -> None:
        query = 2.0
        times = [1.96, 1.98, 1.995, 2.02, 2.04]
        p0 = np.array([0.2, -0.7, 1.4])
        v0 = np.array([0.8, 0.25, -0.15])
        accel_half = np.array([0.3, -0.1, 0.2])
        samples = [
            sample(t, p0 + v0 * (t - query) + accel_half * (t - query) ** 2)
            for t in times
        ]
        result = subject.fit_current_velocity_quadratic(samples, query)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result.velocity_ned_mps, v0, atol=1e-11)

    def test_select_support_handles_unequal_spacing(self) -> None:
        values = [
            sample(0.90, (0, 0, 0)),
            sample(0.955, (0, 0, 0)),
            sample(0.981, (0, 0, 0)),
            sample(1.013, (0, 0, 0)),
            sample(1.047, (0, 0, 0)),
            sample(1.05, (0, 0, 0)),
            sample(1.09, (0, 0, 0)),
        ]
        selected = subject.select_five_pose_support(values, 1.0)
        self.assertIsNotNone(selected)
        self.assertEqual([item.time_s for item in selected], [0.955, 0.981, 1.013, 1.047, 1.05])

    def test_insufficient_two_sided_support_fails_closed(self) -> None:
        values = [sample(t, (0, 0, 0)) for t in (0.98, 1.01, 1.02, 1.03, 1.04)]
        self.assertIsNone(subject.select_five_pose_support(values, 1.0))

    def test_support_span_over_100ms_fails_closed(self) -> None:
        values = [sample(t, (0, 0, 0)) for t in (0.93, 0.96, 1.01, 1.04, 1.06)]
        self.assertIsNone(subject.select_five_pose_support(values, 1.0))

    def test_query_distance_over_60ms_fails_closed(self) -> None:
        values = [sample(t, (0, 0, 0)) for t in (0.935, 0.94, 1.01, 1.02, 1.03)]
        self.assertIsNone(subject.select_five_pose_support(values, 1.0))

    def test_nearest_bracketing_chord(self) -> None:
        values = [
            sample(0.98, (0.0, 0.0, 0.0)),
            sample(0.995, (0.015, 0.0, 0.0)),
            sample(1.015, (0.035, 0.0, 0.0)),
            sample(1.03, (0.05, 0.0, 0.0)),
        ]
        chord = subject.nearest_bracketing_chord(values, 1.0)
        self.assertIsNotNone(chord)
        np.testing.assert_allclose(chord.velocity_ned_mps, (1.0, 0.0, 0.0), atol=1e-12)
        self.assertAlmostEqual(chord.span_s, 0.02)

    def test_chord_over_25ms_fails_closed(self) -> None:
        values = [sample(0.98, (0, 0, 0)), sample(1.01, (0.03, 0, 0))]
        self.assertIsNone(subject.nearest_bracketing_chord(values, 1.0))

    def test_nonfinite_fit_fails_closed(self) -> None:
        values = [sample(t, (t, 0.0, 0.0)) for t in (0.96, 0.98, 0.995, 1.02, 1.04)]
        values[2] = sample(0.995, (float("nan"), 0.0, 0.0))
        self.assertIsNone(subject.fit_current_velocity_quadratic(values, 1.0))

    def test_gate_boundaries_pass(self) -> None:
        gates = subject.qualify_gates(
            oracle_coverage=0.99,
            finite_coverage=1.0,
            support_p95_s=0.09,
            support_max_s=0.10,
            residual_p95_m=0.005,
            residual_max_m=0.015,
            chord_rmse_mps=0.10,
            chord_p95_mps=0.20,
            chord_coverage=0.95,
            evaluable_blocks=5,
            worst_block_rmse_mps=0.12,
        )
        self.assertTrue(all(gates.values()))

    def test_evaluator_has_no_heldout_argument(self) -> None:
        self.assertFalse(hasattr(subject, "HELDOUT_SUPPORTED"))


if __name__ == "__main__":
    unittest.main()
