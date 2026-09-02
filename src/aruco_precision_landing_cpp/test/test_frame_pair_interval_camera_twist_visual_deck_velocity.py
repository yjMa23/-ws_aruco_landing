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

import evaluate_frame_pair_interval_camera_twist_visual_deck_velocity as subject  # noqa: E402


def motion(t, release=10, *, velocity=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0), rotation=None, reset=7):
    return subject.MotionSample(
        float(t),
        int(release),
        np.eye(3) if rotation is None else np.asarray(rotation, dtype=np.float64),
        tuple(float(v) for v in velocity),
        tuple(float(v) for v in angular),
        1,
        1,
        int(reset),
        100,
    )


def rot_z(angle: float) -> np.ndarray:
    return np.array(
        [
            [math.cos(angle), -math.sin(angle), 0.0],
            [math.sin(angle), math.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


class FramePairIntervalCameraTwistTest(unittest.TestCase):
    def test_constant_translation_average_is_exact(self) -> None:
        samples = [motion(t, velocity=(1.0, -2.0, 0.5)) for t in (0.97, 0.98, 0.99)]
        knots, diag = subject.build_interval_motion_knots(samples, 0.97, 1.0, 100)
        self.assertIsNotNone(knots)
        self.assertIsNone(diag["failure_reason"])
        avg = subject.average_camera_twist(knots, (0.0, 0.0, 0.0), np.eye(3))
        np.testing.assert_allclose(avg.camera_velocity_ned_mps, (1.0, -2.0, 0.5), atol=1e-12)

    def test_start_boundary_interpolates_released_bracket(self) -> None:
        samples = [
            motion(0.965, velocity=(0.0, 0.0, 0.0)),
            motion(0.975, velocity=(2.0, 0.0, 0.0)),
            motion(0.995, velocity=(2.0, 0.0, 0.0)),
        ]
        knots, _ = subject.build_interval_motion_knots(samples, 0.970, 1.0, 100)
        self.assertIsNotNone(knots)
        self.assertAlmostEqual(knots[0].sample_time_s, 0.970)
        self.assertAlmostEqual(knots[0].velocity_ned_mps[0], 1.0)

    def test_future_receipt_is_not_used_for_start_interpolation(self) -> None:
        samples = [motion(0.965, 10), motion(0.975, 120), motion(0.990, 20)]
        knots, diag = subject.build_interval_motion_knots(samples, 0.970, 1.0, 100)
        self.assertIsNone(knots)
        self.assertEqual(diag["future_receipt_rejected_count"], 1)
        self.assertEqual(diag["failure_reason"], "support_gap")

    def test_current_boundary_uses_latest_prior_hold(self) -> None:
        samples = [motion(0.970, velocity=(1.0, 0.0, 0.0)), motion(0.990, velocity=(3.0, 0.0, 0.0))]
        knots, diag = subject.build_interval_motion_knots(samples, 0.970, 1.0, 100)
        self.assertIsNotNone(knots)
        self.assertAlmostEqual(knots[-1].sample_time_s, 1.0)
        self.assertAlmostEqual(knots[-1].velocity_ned_mps[0], 3.0)
        self.assertAlmostEqual(diag["current_hold_age_s"], 0.01)

    def test_support_gap_over_24_ms_fails_closed(self) -> None:
        knots, diag = subject.build_interval_motion_knots(
            [motion(0.960), motion(0.990)], 0.970, 1.0, 100
        )
        self.assertIsNone(knots)
        self.assertEqual(diag["failure_reason"], "support_gap")

    def test_reset_crossing_fails_closed(self) -> None:
        knots, diag = subject.build_interval_motion_knots(
            [motion(0.965, reset=1), motion(0.975, reset=2), motion(0.995, reset=2)],
            0.970,
            1.0,
            100,
        )
        self.assertIsNone(knots)
        self.assertEqual(diag["failure_reason"], "reset_cross")

    def test_lever_arm_is_averaged_with_camera_twist(self) -> None:
        samples = [motion(t, velocity=(1.0, 2.0, 3.0), angular=(0.0, 0.0, 2.0)) for t in (0.97, 0.985)]
        knots, _ = subject.build_interval_motion_knots(samples, 0.970, 1.0, 100)
        self.assertIsNotNone(knots)
        avg = subject.average_camera_twist(knots, (0.5, 0.0, 0.0), np.eye(3))
        np.testing.assert_allclose(avg.camera_velocity_ned_mps, (1.0, 3.0, 3.0), atol=1e-12)
        np.testing.assert_allclose(avg.angular_velocity_ned_radps, (0.0, 0.0, 2.0), atol=1e-12)

    def test_angular_velocity_is_averaged_in_common_ned_frame(self) -> None:
        samples = [
            motion(0.970, angular=(1.0, 0.0, 0.0), rotation=np.eye(3)),
            motion(0.985, angular=(1.0, 0.0, 0.0), rotation=rot_z(math.pi / 2.0)),
        ]
        knots, _ = subject.build_interval_motion_knots(samples, 0.970, 1.0, 100)
        self.assertIsNotNone(knots)
        avg = subject.average_camera_twist(knots, (0.0, 0.0, 0.0), np.eye(3))
        self.assertGreater(avg.angular_velocity_ned_radps[0], 0.0)
        self.assertGreater(avg.angular_velocity_ned_radps[1], 0.0)

    def test_midpoint_measurement_and_current_release(self) -> None:
        measurement, release = subject.measurement_and_release_times(0.970, 1.0)
        self.assertAlmostEqual(measurement, 0.985)
        self.assertAlmostEqual(release, 1.0)

    def test_interval_average_camera_twist_recovers_static_deck(self) -> None:
        camera_velocity = np.array([0.6, -0.2, 0.1])
        camera_omega = np.array([0.04, -0.03, 0.2])
        points, origin = subject.synthetic_board_points()
        current = [subject.normalized_projection(item) for item in points]
        u = -camera_velocity
        previous = subject.synthetic_previous_normalized(
            points, origin, 0.03, u, np.zeros(3), camera_omega
        )
        system = subject.build_instantaneous_twist_system(
            points, origin, previous, current, 0.03, camera_omega
        )
        self.assertIsNotNone(system)
        solve = subject.solve_relative_deck_twist(*system)
        self.assertIsNotNone(solve)
        recovered = subject.recover_deck_velocity_ned(
            solve.relative_linear_velocity_camera_mps, np.eye(3), camera_velocity
        )
        np.testing.assert_allclose(recovered, np.zeros(3), atol=1e-10)

    def test_design_failure_keeps_heldout_inaccessible(self) -> None:
        with mock.patch.object(subject, "evaluate_design", return_value={"passed": False}) as design:
            result = subject.evaluate(Path("design"), Path("reserved-heldout"))
        self.assertEqual(design.call_count, 1)
        self.assertEqual(result["conclusion"], subject.DESIGN_NOT_SUPPORTED)
        self.assertFalse(result["held_out_accessed_for_promotion"])
        self.assertTrue(result["held_out_access_blocked_by_stage"])


if __name__ == "__main__":
    unittest.main()
