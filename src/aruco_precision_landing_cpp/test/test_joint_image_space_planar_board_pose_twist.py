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

import evaluate_joint_image_space_planar_board_pose_twist as subject  # noqa: E402
from evaluate_deck_motion_shadow import RigidState  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration  # noqa: E402


def camera_matrix() -> np.ndarray:
    return np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])


def object_points() -> np.ndarray:
    first = subject.board_marker_object_corners(
        BoardCalibration(4, 0.5, (-0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    second = subject.board_marker_object_corners(
        BoardCalibration(5, 0.5, (0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    return np.concatenate([first, second], axis=0)


def synthetic_frame(
    time_s: float,
    origin_time_s: float,
    current_position: np.ndarray,
    current_rotation: np.ndarray,
    velocity: np.ndarray,
    angular_velocity: np.ndarray,
    camera_position: np.ndarray | None = None,
) -> subject.CornerFrame:
    camera_position = np.zeros(3) if camera_position is None else np.asarray(camera_position, dtype=float)
    placeholder = subject.CornerFrame(
        time_s,
        camera_matrix(),
        np.zeros((5, 1)),
        camera_position,
        np.eye(3),
        object_points(),
        np.zeros((8, 2)),
        current_position.copy(),
        current_rotation.copy(),
    )
    pixels, depths = subject.predict_board_corner_pixels(
        placeholder,
        current_position,
        current_rotation,
        velocity,
        angular_velocity,
        origin_time_s,
    )
    if np.any(depths <= 0.0):
        raise AssertionError("synthetic board must stay in front of camera")
    return subject.CornerFrame(
        time_s,
        camera_matrix(),
        np.zeros((5, 1)),
        camera_position,
        np.eye(3),
        object_points(),
        pixels,
        current_position.copy(),
        current_rotation.copy(),
    )


def synthetic_window(
    velocity: np.ndarray,
    angular_velocity: np.ndarray,
    camera_motion: bool = False,
) -> list[subject.CornerFrame]:
    origin = 0.20
    current_position = np.array([0.1, -0.2, 5.0])
    current_rotation = subject.so3_exp((math.pi, 0.0, 0.0))
    frames = []
    for time_s in (0.05, 0.10, 0.15, 0.20):
        camera_position = np.array([0.4 * time_s, -0.15 * time_s, 0.0]) if camera_motion else np.zeros(3)
        frames.append(
            synthetic_frame(
                time_s,
                origin,
                current_position,
                current_rotation,
                velocity,
                angular_velocity,
                camera_position,
            )
        )
    return frames


class JointImageSpacePoseTwistTest(unittest.TestCase):
    def test_so3_exp_zero_and_known_rotation(self) -> None:
        np.testing.assert_allclose(subject.so3_exp((0.0, 0.0, 0.0)), np.eye(3), atol=1.0e-12)
        rotation = subject.so3_exp((0.0, 0.0, math.pi / 2.0))
        np.testing.assert_allclose(rotation @ np.array([1.0, 0.0, 0.0]), (0.0, 1.0, 0.0), atol=1.0e-12)

    def test_known_projection_geometry(self) -> None:
        frame = synthetic_window(np.zeros(3), np.zeros(3))[0]
        pixels, depths = subject.predict_board_corner_pixels(
            frame,
            np.array([0.1, -0.2, 5.0]),
            subject.so3_exp((math.pi, 0.0, 0.0)),
            np.zeros(3),
            np.zeros(3),
            0.20,
        )
        self.assertTrue(np.all(depths > 0.0))
        np.testing.assert_allclose(pixels, frame.image_points_px, atol=1.0e-10)

    def test_stationary_deck_with_camera_motion_recovers_zero_velocity(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3), camera_motion=True)
        candidate = subject.solve_joint_pose_twist(frames)
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, (0.0, 0.0, 0.0), atol=2.0e-5)

    def test_constant_deck_translation_is_recovered(self) -> None:
        expected = np.array([0.24, -0.12, 0.03])
        candidate = subject.solve_joint_pose_twist(synthetic_window(expected, np.zeros(3)))
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, expected, atol=2.0e-5)

    def test_constant_deck_angular_rate_is_recovered(self) -> None:
        expected = np.array([0.03, -0.04, 0.18])
        candidate = subject.solve_joint_pose_twist(synthetic_window(np.zeros(3), expected))
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.angular_velocity_ned_radps, expected, atol=2.0e-5)

    def test_causal_window_excludes_future_frame(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3))
        future = synthetic_frame(
            0.25,
            0.20,
            np.array([0.1, -0.2, 5.0]),
            subject.so3_exp((math.pi, 0.0, 0.0)),
            np.zeros(3),
            np.zeros(3),
        )
        selected = subject.collect_causal_corner_window(frames + [future], 0.20, 0.20)
        self.assertEqual(selected[-1].sample_time_s, 0.20)
        self.assertNotIn(future, selected)

    def test_minimum_frame_span_and_corner_gates_fail_closed(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3))
        self.assertFalse(subject.window_has_minimum_evidence(frames[:2]))
        close = [frames[-1], frames[-1], frames[-1]]
        self.assertFalse(subject.window_has_minimum_evidence(close))
        reduced = [
            subject.CornerFrame(
                frame.sample_time_s,
                frame.camera_matrix,
                frame.distortion,
                frame.camera_position_ned,
                frame.rotation_ned_camera,
                frame.object_points_deck[:4],
                frame.image_points_px[:4],
                frame.init_position_ned,
                frame.init_rotation_ned_deck,
            )
            for frame in frames[:3]
        ]
        self.assertFalse(subject.window_has_minimum_evidence(reduced))

    def test_joint_residual_is_zero_for_exact_state(self) -> None:
        expected_v = np.array([0.2, -0.1, 0.0])
        expected_w = np.array([0.0, 0.02, 0.1])
        frames = synthetic_window(expected_v, expected_w)
        state = np.zeros(12)
        state[6:9] = expected_v
        state[9:12] = expected_w
        residual = subject.joint_reprojection_residual(
            state,
            frames,
            frames[-1].sample_time_s,
            frames[-1].init_position_ned,
            frames[-1].init_rotation_ned_deck,
        )
        self.assertLess(float(np.max(np.abs(residual))), 1.0e-9)

    def test_external_ground_truth_change_cannot_change_candidate(self) -> None:
        frames = synthetic_window(np.array([0.1, 0.05, 0.0]), np.zeros(3))
        first = subject.solve_joint_pose_twist(frames)
        unrelated_truth = [
            RigidState(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (50.0, -20.0, 0.0), (0.0, 0.0, 0.0))
        ]
        self.assertEqual(unrelated_truth[0].linear_velocity[0], 50.0)
        second = subject.solve_joint_pose_twist(frames)
        self.assertIsNotNone(first)
        self.assertIsNotNone(second)
        self.assertEqual(first.sample_time_s, second.sample_time_s)
        np.testing.assert_allclose(first.position_ned, second.position_ned, atol=1.0e-12)
        np.testing.assert_allclose(first.rotation_ned_deck, second.rotation_ned_deck, atol=1.0e-12)
        np.testing.assert_allclose(
            first.linear_velocity_ned_mps, second.linear_velocity_ned_mps, atol=1.0e-12
        )
        np.testing.assert_allclose(
            first.angular_velocity_ned_radps, second.angular_velocity_ned_radps, atol=1.0e-12
        )
        np.testing.assert_allclose(
            first.residual_pixel_errors, second.residual_pixel_errors, atol=1.0e-12
        )

    def test_nonpositive_depth_returns_invalid_residual(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3))
        state = np.zeros(12)
        state[2] = -10.0
        residual = subject.joint_reprojection_residual(
            state,
            frames,
            frames[-1].sample_time_s,
            frames[-1].init_position_ned,
            frames[-1].init_rotation_ned_deck,
        )
        self.assertTrue(np.all(residual == subject.INVALID_RESIDUAL_PX))

    def test_solver_failure_and_nonfinite_fail_closed(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3))
        with mock.patch.object(subject, "least_squares", side_effect=RuntimeError("failure")):
            self.assertIsNone(subject.solve_joint_pose_twist(frames))
        fake = mock.Mock(success=True, x=np.full(12, np.nan), nfev=1)
        with mock.patch.object(subject, "least_squares", return_value=fake):
            self.assertIsNone(subject.solve_joint_pose_twist(frames))

    def test_design_selection_uses_only_passing_design_scores(self) -> None:
        scores = {
            0.10: {"passed": True, "horizontal_velocity_rmse_mps": 0.09},
            0.15: {"passed": False, "horizontal_velocity_rmse_mps": 0.01},
            0.20: {"passed": True, "horizontal_velocity_rmse_mps": 0.08},
        }
        self.assertEqual(subject.select_design_window(scores), 0.20)

    def test_exact_gate_boundaries_pass(self) -> None:
        gates = subject.joint_source_quality_gates(
            subject.COVERAGE_GATE,
            0,
            subject.VELOCITY_RMSE_GATE_MPS,
            subject.VELOCITY_P95_GATE_MPS,
            subject.BEST_LAG_GATE_S,
            subject.REPROJECTION_P95_GATE_PX,
        )
        self.assertTrue(all(gates.values()))

    def test_design_failure_prevents_heldout_loader_invocation(self) -> None:
        design_source = {
            "episode": "design",
            "eligible_origin_count": 10,
            "candidates": {window: [] for window in subject.WINDOWS_S},
        }
        with mock.patch.object(subject, "generate_joint_source", return_value=design_source) as generator, mock.patch.object(
            subject, "load_deck_truth", return_value=[]
        ) as truth_loader:
            result = subject.evaluate(Path("design"), Path("heldout"))
        self.assertEqual(result["conclusion"], subject.NOT_SUPPORTED)
        self.assertFalse(result["held_out_accessed_for_promotion"])
        self.assertEqual(generator.call_count, 1)
        self.assertEqual(truth_loader.call_count, 1)


if __name__ == "__main__":
    unittest.main()
