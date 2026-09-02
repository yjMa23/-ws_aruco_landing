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

import evaluate_instantaneous_camera_twist_visual_deck_velocity as subject  # noqa: E402


def make_motion(
    sample_time_s: float,
    receipt_ns: int,
    *,
    velocity=(0.0, 0.0, 0.0),
    angular=(0.0, 0.0, 0.0),
    rotation=None,
    pose_frame=1,
    velocity_frame=1,
):
    return subject.MotionSample(
        sample_time_s,
        receipt_ns,
        np.eye(3) if rotation is None else np.asarray(rotation, dtype=np.float64),
        tuple(velocity),
        tuple(angular),
        pose_frame,
        velocity_frame,
        7,
        100,
    )


def board_points() -> tuple[list[np.ndarray], np.ndarray]:
    origin = np.array([0.1, -0.05, 4.8], dtype=np.float64)
    offsets = [
        (-0.5, -0.35, 0.0),
        (0.45, -0.30, 0.0),
        (0.50, 0.40, 0.0),
        (-0.45, 0.35, 0.0),
        (-0.15, -0.42, 0.0),
        (0.18, -0.40, 0.0),
        (0.22, 0.38, 0.0),
        (-0.20, 0.41, 0.0),
    ]
    return [origin + np.asarray(item) for item in offsets], origin


def synthesize_previous_normalized(
    points: list[np.ndarray],
    origin: np.ndarray,
    dt: float,
    u_camera: np.ndarray,
    omega_deck_camera: np.ndarray,
    omega_camera: np.ndarray,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    current = [subject.normalized_projection(item) for item in points]
    previous = []
    for point, q_current in zip(points, current):
        lever = point - origin
        point_dot = (
            u_camera
            + np.cross(omega_deck_camera, lever)
            - np.cross(omega_camera, point)
        )
        q_dot = subject.projection_jacobian(point) @ point_dot
        previous.append(q_current - dt * q_dot)
    return current, previous


class InstantaneousCameraTwistVisualDeckVelocityTest(unittest.TestCase):
    def solve_case(
        self,
        *,
        deck_velocity_ned: np.ndarray,
        camera_velocity_ned: np.ndarray,
        camera_omega_camera: np.ndarray,
        rotation_ned_camera: np.ndarray | None = None,
        deck_omega_camera: np.ndarray | None = None,
    ) -> np.ndarray:
        rotation = np.eye(3) if rotation_ned_camera is None else rotation_ned_camera
        deck_omega = np.zeros(3) if deck_omega_camera is None else deck_omega_camera
        points, origin = board_points()
        u = rotation.T @ (deck_velocity_ned - camera_velocity_ned)
        current, previous = synthesize_previous_normalized(
            points, origin, 0.03, u, deck_omega, camera_omega_camera
        )
        system = subject.build_instantaneous_twist_system(
            points,
            origin,
            previous,
            current,
            0.03,
            camera_omega_camera,
        )
        self.assertIsNotNone(system)
        solve = subject.solve_relative_deck_twist(*system)
        self.assertIsNotNone(solve)
        return subject.recover_deck_velocity_ned(
            solve.relative_linear_velocity_camera_mps,
            rotation,
            camera_velocity_ned,
        )

    def test_stationary_camera_recovers_translating_deck(self) -> None:
        expected = np.array([0.7, -0.25, 0.1])
        actual = self.solve_case(
            deck_velocity_ned=expected,
            camera_velocity_ned=np.zeros(3),
            camera_omega_camera=np.zeros(3),
        )
        np.testing.assert_allclose(actual, expected, atol=1e-10)

    def test_translating_camera_stationary_deck_recovers_zero(self) -> None:
        actual = self.solve_case(
            deck_velocity_ned=np.zeros(3),
            camera_velocity_ned=np.array([0.8, -0.4, 0.2]),
            camera_omega_camera=np.zeros(3),
        )
        np.testing.assert_allclose(actual, np.zeros(3), atol=1e-10)

    def test_rotating_camera_stationary_deck_recovers_zero(self) -> None:
        actual = self.solve_case(
            deck_velocity_ned=np.zeros(3),
            camera_velocity_ned=np.zeros(3),
            camera_omega_camera=np.array([0.08, -0.05, 0.3]),
        )
        np.testing.assert_allclose(actual, np.zeros(3), atol=1e-10)

    def test_combined_camera_motion_stationary_deck_recovers_zero(self) -> None:
        angle = 0.35
        rotation = np.array(
            [
                [math.cos(angle), -math.sin(angle), 0.0],
                [math.sin(angle), math.cos(angle), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        actual = self.solve_case(
            deck_velocity_ned=np.zeros(3),
            camera_velocity_ned=np.array([0.6, 0.2, -0.1]),
            camera_omega_camera=np.array([0.04, 0.02, -0.25]),
            rotation_ned_camera=rotation,
        )
        np.testing.assert_allclose(actual, np.zeros(3), atol=1e-10)

    def test_camera_twist_includes_lever_arm_with_correct_sign(self) -> None:
        motion = make_motion(
            1.0,
            10,
            velocity=(1.0, 2.0, 3.0),
            angular=(0.0, 0.0, 2.0),
        )
        twist = subject.camera_twist_from_motion(motion, (0.5, 0.0, 0.0), np.eye(3))
        np.testing.assert_allclose(twist.camera_velocity_ned_mps, (1.0, 3.0, 3.0), atol=1e-12)
        np.testing.assert_allclose(twist.angular_velocity_camera_radps, (0.0, 0.0, 2.0), atol=1e-12)

    def test_latest_prior_motion_selection_is_causal(self) -> None:
        samples = [
            make_motion(0.970, 10),
            make_motion(0.985, 20),
            make_motion(0.999, 120),
            make_motion(1.010, 30),
        ]
        selected, diagnostics = subject.select_latest_causal_motion_sample(samples, 1.0, 100)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.sample_time_s, 0.985)
        self.assertEqual(diagnostics["future_receipt_rejected_count"], 1)
        self.assertEqual(diagnostics["future_sample_time_rejected_count"], 1)

    def test_motion_sample_older_than_24_ms_fails_closed(self) -> None:
        selected, _ = subject.select_latest_causal_motion_sample(
            [make_motion(0.970, 10)], 1.0, 100
        )
        self.assertIsNone(selected)

    def test_invalid_frame_or_nonfinite_motion_fails_closed(self) -> None:
        invalid_frame = make_motion(0.99, 10, pose_frame=2)
        invalid_value = make_motion(0.995, 20, velocity=(float("nan"), 0.0, 0.0))
        selected, _ = subject.select_latest_causal_motion_sample(
            [invalid_frame, invalid_value], 1.0, 100
        )
        self.assertIsNone(selected)

    def test_rank_deficient_system_fails_closed(self) -> None:
        points = [np.array([0.0, 0.0, 5.0])] * 8
        origin = np.array([0.0, 0.0, 5.0])
        current = [subject.normalized_projection(item) for item in points]
        system = subject.build_instantaneous_twist_system(
            points, origin, current, current, 0.03, np.zeros(3)
        )
        self.assertIsNotNone(system)
        self.assertIsNone(subject.solve_relative_deck_twist(*system))

    def test_design_failure_keeps_heldout_inaccessible(self) -> None:
        with mock.patch.object(subject, "evaluate_design", return_value={"passed": False}) as design:
            result = subject.evaluate(Path("design"), Path("reserved-heldout"))
        self.assertEqual(design.call_count, 1)
        self.assertEqual(result["conclusion"], subject.DESIGN_NOT_SUPPORTED)
        self.assertFalse(result["held_out_accessed_for_promotion"])
        self.assertTrue(result["held_out_access_blocked_by_stage"])


if __name__ == "__main__":
    unittest.main()
