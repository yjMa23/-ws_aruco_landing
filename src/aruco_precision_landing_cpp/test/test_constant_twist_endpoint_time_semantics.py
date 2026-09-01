#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_constant_twist_endpoint_time_semantics as subject  # noqa: E402
from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose  # noqa: E402


class ConstantTwistEndpointTimeSemanticsTest(unittest.TestCase):
    def test_average_velocity_exact_for_constant_velocity(self) -> None:
        poses = [
            GroundTruthPose(t, (2.0 * t, -t, 0.5 * t), (1.0, 0.0, 0.0, 0.0))
            for t in (0.0, 0.1, 0.2, 0.3)
        ]
        value = subject.average_velocity_from_positions(poses, 0.3, 0.2)
        self.assertIsNotNone(value)
        self.assertAlmostEqual(value[0], 2.0)
        self.assertAlmostEqual(value[1], -1.0)
        self.assertAlmostEqual(value[2], 0.5)

    def test_average_velocity_equals_midpoint_under_constant_acceleration(self) -> None:
        def p(t: float) -> float:
            return 1.0 + 3.0 * t + 0.5 * 2.0 * t * t

        poses = [
            GroundTruthPose(t, (p(t), 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
            for t in (0.0, 0.1, 0.2, 0.3, 0.4)
        ]
        average = subject.average_velocity_from_positions(poses, 0.4, 0.2)
        midpoint_velocity = 3.0 + 2.0 * 0.3
        self.assertIsNotNone(average)
        self.assertAlmostEqual(average[0], midpoint_velocity, places=12)

    def test_quadratic_endpoint_fit_recovers_endpoint_velocity(self) -> None:
        origin = 1.0
        times = [0.8, 0.85, 0.9, 0.95, 1.0]
        velocity = (0.4, -0.2, 0.1)
        acceleration = (1.0, -0.5, 0.2)
        positions = []
        for time_s in times:
            tau = time_s - origin
            positions.append(
                tuple(
                    2.0 + velocity[index] * tau + 0.5 * acceleration[index] * tau * tau
                    for index in range(3)
                )
            )
        fitted = subject.fit_quadratic_endpoint_velocity(times, positions, origin)
        self.assertIsNotNone(fitted)
        for actual, expected in zip(fitted, velocity):
            self.assertAlmostEqual(actual, expected, places=12)

    def test_quadratic_fit_rejects_future_sample(self) -> None:
        self.assertIsNone(
            subject.fit_quadratic_endpoint_velocity(
                (0.8, 0.9, 1.1),
                ((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.2, 0.0, 0.0)),
                1.0,
            )
        )

    def test_quadratic_fit_minimum_span_fails_closed(self) -> None:
        self.assertIsNone(
            subject.fit_quadratic_endpoint_velocity(
                (0.96, 0.98, 1.0),
                ((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.2, 0.0, 0.0)),
                1.0,
            )
        )

    def test_midpoint_semantics_boundary_passes(self) -> None:
        midpoint = {
            "rmse_mps": subject.REFERENCE_RMSE_GATE_MPS,
            "p95_mps": subject.REFERENCE_P95_GATE_MPS,
        }
        average = {"rmse_mps": 0.03, "p95_mps": 0.05}
        passed, name = subject.midpoint_semantics_pass(0.04, midpoint, average)
        self.assertTrue(passed)
        self.assertEqual(name, "midpoint")

    def test_midpoint_semantics_improvement_ratio_is_enforced(self) -> None:
        midpoint = {"rmse_mps": 0.019, "p95_mps": 0.03}
        average = {"rmse_mps": 0.018, "p95_mps": 0.03}
        passed, _name = subject.midpoint_semantics_pass(0.03, midpoint, average)
        self.assertFalse(passed)

    def test_classification_boundaries(self) -> None:
        self.assertEqual(subject.classify_endpoint_semantics(False, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify_endpoint_semantics(True, False, True), subject.NOT_SUPPORTED)
        self.assertEqual(subject.classify_endpoint_semantics(True, True, False), subject.MIDPOINT_ONLY)
        self.assertEqual(subject.classify_endpoint_semantics(True, True, True), subject.SUPPORTED)

    def test_horizontal_error(self) -> None:
        self.assertAlmostEqual(subject.horizontal_error((1.0, 2.0, 9.0), (4.0, 6.0, -3.0)), 5.0)

    def test_cli_has_no_rigid_heldout_argument(self) -> None:
        text = (SCRIPTS / "diagnose_constant_twist_endpoint_time_semantics.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
