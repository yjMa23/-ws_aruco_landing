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

import evaluate_constant_acceleration_joint_image_space_endpoint_velocity as subject  # noqa: E402
from evaluate_joint_image_space_planar_board_pose_twist import (  # noqa: E402
    CornerFrame,
    board_marker_object_corners,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration  # noqa: E402


def camera_matrix() -> np.ndarray:
    return np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])


def object_points() -> np.ndarray:
    a = board_marker_object_corners(
        BoardCalibration(4, 0.5, (-0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    b = board_marker_object_corners(
        BoardCalibration(5, 0.5, (0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    return np.concatenate([a, b], axis=0)


def synthetic_frame(
    time_s: float,
    origin_time_s: float,
    current_position: np.ndarray,
    current_rotation: np.ndarray,
    endpoint_velocity: np.ndarray,
    acceleration: np.ndarray,
    angular_velocity: np.ndarray,
    camera_position: np.ndarray | None = None,
) -> CornerFrame:
    camera_position = np.zeros(3) if camera_position is None else np.asarray(camera_position, dtype=float)
    placeholder = CornerFrame(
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
    pixels, depths = subject.predict_board_corner_pixels_ca(
        placeholder,
        current_position,
        current_rotation,
        endpoint_velocity,
        acceleration,
        angular_velocity,
        origin_time_s,
    )
    if np.any(depths <= 0.0):
        raise AssertionError("synthetic board must stay in front of camera")
    return CornerFrame(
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
    endpoint_velocity: np.ndarray,
    acceleration: np.ndarray,
    angular_velocity: np.ndarray,
    camera_motion: bool = False,
) -> list[CornerFrame]:
    origin = 0.20
    current_position = np.array([0.1, -0.2, 5.0])
    current_rotation = subject.so3_exp((math.pi, 0.0, 0.0))
    frames: list[CornerFrame] = []
    for time_s in (0.00, 0.05, 0.10, 0.15, 0.20):
        camera_position = (
            np.array([0.4 * time_s, -0.15 * time_s, 0.0])
            if camera_motion
            else np.zeros(3)
        )
        frames.append(
            synthetic_frame(
                time_s,
                origin,
                current_position,
                current_rotation,
                endpoint_velocity,
                acceleration,
                angular_velocity,
                camera_position,
            )
        )
    return frames


class ConstantAccelerationJointImageSpaceTest(unittest.TestCase):
    def test_exact_constant_acceleration_recovers_endpoint_velocity_and_acceleration(self) -> None:
        expected_v = np.array([0.28, -0.16, 0.04])
        expected_a = np.array([0.7, -0.35, 0.12])
        candidate = subject.solve_joint_pose_velocity_acceleration(
            synthetic_window(expected_v, expected_a, np.zeros(3))
        )
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, expected_v, atol=1.0e-4)
        np.testing.assert_allclose(candidate.linear_acceleration_ned_mps2, expected_a, atol=2.0e-3)

    def test_zero_acceleration_reduces_to_constant_velocity(self) -> None:
        expected_v = np.array([0.22, 0.07, -0.03])
        candidate = subject.solve_joint_pose_velocity_acceleration(
            synthetic_window(expected_v, np.zeros(3), np.zeros(3))
        )
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, expected_v, atol=1.0e-4)
        np.testing.assert_allclose(candidate.linear_acceleration_ned_mps2, np.zeros(3), atol=2.0e-3)

    def test_constant_angular_rate_recovered_with_ca_state(self) -> None:
        expected_w = np.array([0.02, -0.03, 0.16])
        candidate = subject.solve_joint_pose_velocity_acceleration(
            synthetic_window(np.zeros(3), np.zeros(3), expected_w)
        )
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.angular_velocity_ned_radps, expected_w, atol=1.0e-4)

    def test_endpoint_velocity_is_not_midpoint_velocity(self) -> None:
        expected_v = np.array([0.30, -0.12, 0.0])
        expected_a = np.array([1.0, 0.5, 0.0])
        candidate = subject.solve_joint_pose_velocity_acceleration(
            synthetic_window(expected_v, expected_a, np.zeros(3))
        )
        self.assertIsNotNone(candidate)
        estimate = np.asarray(candidate.linear_velocity_ned_mps)
        midpoint = expected_v - expected_a * 0.10
        self.assertLess(np.linalg.norm(estimate - expected_v), np.linalg.norm(estimate - midpoint))

    def test_stationary_deck_with_camera_motion_recovers_zero_motion(self) -> None:
        candidate = subject.solve_joint_pose_velocity_acceleration(
            synthetic_window(np.zeros(3), np.zeros(3), np.zeros(3), camera_motion=True)
        )
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, np.zeros(3), atol=1.0e-4)
        np.testing.assert_allclose(candidate.linear_acceleration_ned_mps2, np.zeros(3), atol=2.0e-3)

    def test_causal_window_excludes_future_frame(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3), np.zeros(3))
        future = synthetic_frame(
            0.25,
            0.20,
            np.array([0.1, -0.2, 5.0]),
            subject.so3_exp((math.pi, 0.0, 0.0)),
            np.zeros(3),
            np.zeros(3),
            np.zeros(3),
        )
        selected = subject.collect_causal_corner_window(frames + [future], 0.20, 0.20)
        self.assertEqual(selected[-1].sample_time_s, 0.20)
        self.assertNotIn(future, selected)

    def test_only_frozen_windows_are_exposed(self) -> None:
        self.assertEqual(subject.WINDOWS_S, (0.15, 0.20))

    def test_minimum_frame_span_and_corner_gates_fail_closed(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3), np.zeros(3))
        self.assertFalse(subject.window_has_minimum_evidence(frames[:3]))
        close = [frames[-1], frames[-1], frames[-1], frames[-1]]
        self.assertFalse(subject.window_has_minimum_evidence(close))
        reduced = [
            CornerFrame(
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
            for frame in frames[:4]
        ]
        self.assertFalse(subject.window_has_minimum_evidence(reduced))

    def test_exact_state_has_zero_reprojection_residual(self) -> None:
        expected_v = np.array([0.2, -0.1, 0.0])
        expected_a = np.array([0.5, 0.25, 0.0])
        expected_w = np.array([0.0, 0.02, 0.1])
        frames = synthetic_window(expected_v, expected_a, expected_w)
        state = np.zeros(15)
        state[6:9] = expected_v
        state[9:12] = expected_a
        state[12:15] = expected_w
        residual = subject.joint_ca_reprojection_residual(
            state,
            frames,
            frames[-1].sample_time_s,
            frames[-1].init_position_ned,
            frames[-1].init_rotation_ned_deck,
        )
        self.assertLess(float(np.max(np.abs(residual))), 1.0e-9)

    def test_nonpositive_depth_returns_invalid_residual(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3), np.zeros(3))
        state = np.zeros(15)
        state[2] = -10.0
        residual = subject.joint_ca_reprojection_residual(
            state,
            frames,
            frames[-1].sample_time_s,
            frames[-1].init_position_ned,
            frames[-1].init_rotation_ned_deck,
        )
        self.assertTrue(np.all(residual == subject.INVALID_RESIDUAL_PX))

    def test_solver_failure_and_nonfinite_fail_closed(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3), np.zeros(3))
        with mock.patch.object(subject, "least_squares", side_effect=RuntimeError("failure")):
            self.assertIsNone(subject.solve_joint_pose_velocity_acceleration(frames))
        fake = mock.Mock(success=True, x=np.full(15, np.nan), nfev=1)
        with mock.patch.object(subject, "least_squares", return_value=fake):
            self.assertIsNone(subject.solve_joint_pose_velocity_acceleration(frames))

    def test_solver_receives_exact_frozen_bounds(self) -> None:
        frames = synthetic_window(np.zeros(3), np.zeros(3), np.zeros(3))
        real_solver = subject.least_squares
        observed: dict[str, np.ndarray] = {}

        def wrapped(*args, **kwargs):
            lower, upper = kwargs["bounds"]
            observed["lower"] = np.asarray(lower).copy()
            observed["upper"] = np.asarray(upper).copy()
            return real_solver(*args, **kwargs)

        with mock.patch.object(subject, "least_squares", side_effect=wrapped):
            candidate = subject.solve_joint_pose_velocity_acceleration(frames)
        self.assertIsNotNone(candidate)
        np.testing.assert_array_equal(observed["lower"], subject.LOWER_BOUNDS)
        np.testing.assert_array_equal(observed["upper"], subject.UPPER_BOUNDS)
        self.assertEqual(observed["lower"].shape, (15,))

    def test_candidate_generation_has_no_ground_truth_dependency(self) -> None:
        frames = synthetic_window(
            np.array([0.1, 0.05, 0.0]), np.array([0.3, -0.2, 0.0]), np.zeros(3)
        )
        first = subject.solve_joint_pose_velocity_acceleration(frames)
        unrelated_truth = np.array([500.0, -300.0, 70.0])
        unrelated_truth *= -4.0
        second = subject.solve_joint_pose_velocity_acceleration(frames)
        self.assertIsNotNone(first)
        self.assertIsNotNone(second)
        np.testing.assert_allclose(first.linear_velocity_ned_mps, second.linear_velocity_ned_mps, atol=1.0e-12)
        np.testing.assert_allclose(first.linear_acceleration_ned_mps2, second.linear_acceleration_ned_mps2, atol=1.0e-12)

    def test_exact_gate_boundaries_pass(self) -> None:
        gates = subject.source_quality_gates(
            subject.COVERAGE_GATE,
            0,
            subject.VELOCITY_RMSE_GATE_MPS,
            subject.VELOCITY_P95_GATE_MPS,
            subject.BEST_LAG_GATE_S,
            subject.REPROJECTION_P95_GATE_PX,
        )
        self.assertTrue(all(gates.values()))

    def test_design_selection_uses_lowest_rmse_then_shorter_exact_tie(self) -> None:
        scores = {
            0.15: {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.08},
            0.20: {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.07},
        }
        self.assertEqual(subject.select_design_candidate(scores), 0.20)
        scores[0.15]["horizontal_endpoint_velocity_rmse_mps"] = 0.07
        self.assertEqual(subject.select_design_candidate(scores), 0.15)

    def test_design_failure_prevents_heldout_loader_invocation(self) -> None:
        design_source = {
            "episode": "design",
            "eligible_origin_count": 10,
            "candidates": {window: [] for window in subject.WINDOWS_S},
        }
        with mock.patch.object(subject, "generate_joint_ca_source", return_value=design_source) as generator, mock.patch.object(
            subject, "load_deck_truth", return_value=[]
        ) as truth_loader:
            result = subject.evaluate(Path("design"), Path("heldout"))
        self.assertEqual(result["conclusion"], subject.NOT_SUPPORTED)
        self.assertFalse(result["held_out_accessed_for_promotion"])
        self.assertEqual(generator.call_count, 1)
        self.assertEqual(truth_loader.call_count, 1)

    def test_heldout_scoring_receives_only_design_selected_window(self) -> None:
        dummy = subject.ConstantAccelerationCandidate(
            1.0,
            (0.0, 0.0, 5.0),
            np.eye(3),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (0.1,),
            1,
        )
        sources = [
            {"episode": "design", "eligible_origin_count": 1, "candidates": {0.15: [dummy], 0.20: [dummy]}},
            {"episode": "held", "eligible_origin_count": 1, "candidates": {0.15: [], 0.20: [dummy]}},
        ]
        design_015 = {"passed": False, "horizontal_endpoint_velocity_rmse_mps": 0.09}
        design_020 = {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.08}
        held = {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.08}
        with mock.patch.object(subject, "generate_joint_ca_source", side_effect=sources), mock.patch.object(
            subject, "load_deck_truth", return_value=[]
        ), mock.patch.object(
            subject, "score_joint_ca_source", side_effect=[design_015, design_020, held]
        ) as scorer:
            result = subject.evaluate(Path("design"), Path("held"))
        self.assertEqual(result["design"]["selected_window_s"], 0.20)
        self.assertEqual(result["held_out"]["selected_window_s"], 0.20)
        held_candidates = scorer.call_args_list[2].args[0]
        self.assertEqual(list(held_candidates), [dummy])

    def test_acceleration_diagnostics_do_not_affect_selection(self) -> None:
        scores = {
            0.15: {
                "passed": True,
                "horizontal_endpoint_velocity_rmse_mps": 0.08,
                "horizontal_acceleration_mps2": {"max": 999.0},
            },
            0.20: {
                "passed": True,
                "horizontal_endpoint_velocity_rmse_mps": 0.07,
                "horizontal_acceleration_mps2": {"max": 0.01},
            },
        }
        self.assertEqual(subject.select_design_candidate(scores), 0.20)


if __name__ == "__main__":
    unittest.main()
