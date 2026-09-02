#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import evaluate_tracked_board_optical_flow_deck_velocity as subject  # noqa: E402


def _normalized(point: np.ndarray) -> np.ndarray:
    return point[:2] / point[2]


def _synthetic(
    velocity: np.ndarray,
    angular_velocity: np.ndarray,
    previous_camera_position: np.ndarray | None = None,
    dt: float = 0.033,
):
    origin = np.array([0.1, -0.2, 5.0], dtype=float)
    offsets = [
        np.array([x, y, 0.0], dtype=float)
        for x, y in ((-1.0, -1.0), (-1.0, 1.0), (-0.4, -0.8), (-0.4, 0.8),
                     (0.4, -0.8), (0.4, 0.8), (1.0, -1.0), (1.0, 1.0))
    ]
    current_points = [origin + offset for offset in offsets]
    previous_camera_position = (
        np.zeros(3, dtype=float)
        if previous_camera_position is None
        else np.asarray(previous_camera_position, dtype=float)
    )
    previous_normalized = []
    for current, offset in zip(current_points, offsets):
        previous_world = current - dt * (
            np.asarray(velocity, dtype=float)
            + np.cross(np.asarray(angular_velocity, dtype=float), offset)
        )
        previous_camera = previous_world - previous_camera_position
        previous_normalized.append(_normalized(previous_camera))
    return current_points, origin, previous_camera_position, previous_normalized


class TrackedBoardOpticalFlowDeckVelocityTest(unittest.TestCase):
    def test_skew_sign(self) -> None:
        a = np.array([0.2, -0.4, 0.7])
        b = np.array([-0.3, 0.8, 0.5])
        np.testing.assert_allclose(subject.skew_matrix(a) @ b, np.cross(a, b), atol=1e-12)

    def test_projection_jacobian_matches_finite_difference(self) -> None:
        point = np.array([0.4, -0.3, 4.2], dtype=float)
        numeric = np.empty((2, 3))
        eps = 1e-7
        for axis in range(3):
            delta = np.zeros(3)
            delta[axis] = eps
            numeric[:, axis] = (
                subject.normalized_projection(point + delta)
                - subject.normalized_projection(point - delta)
            ) / (2.0 * eps)
        np.testing.assert_allclose(subject.projection_jacobian(point), numeric, atol=1e-8)

    def test_nonzero_board_plane_height_is_preserved(self) -> None:
        point = subject.lift_normalized_ray_to_board_plane(
            np.array([0.1, -0.2]), np.eye(3), np.array([0.0, 0.0, 5.0]), 0.002
        )
        self.assertIsNotNone(point)
        np.testing.assert_allclose(point, (0.5002, -1.0004, 5.002), atol=1e-12)

    def test_static_deck_with_camera_motion_recovers_zero(self) -> None:
        previous_camera = np.array([-0.04, 0.03, 0.0])
        current, origin, camera_position, previous_norm = _synthetic(
            np.zeros(3), np.zeros(3), previous_camera
        )
        solve = subject.estimate_twist_from_correspondences(
            current, origin, camera_position, np.eye(3), previous_norm, 0.033
        )
        self.assertIsNotNone(solve)
        np.testing.assert_allclose(solve.linear_velocity_ned_mps, np.zeros(3), atol=1e-10)
        np.testing.assert_allclose(solve.angular_velocity_ned_radps, np.zeros(3), atol=1e-10)

    def test_translation_and_rotation_are_recovered(self) -> None:
        expected_v = np.array([0.28, -0.16, 0.04])
        expected_w = np.array([0.03, -0.04, 0.12])
        current, origin, camera_position, previous_norm = _synthetic(expected_v, expected_w)
        solve = subject.estimate_twist_from_correspondences(
            current, origin, camera_position, np.eye(3), previous_norm, 0.033
        )
        self.assertIsNotNone(solve)
        np.testing.assert_allclose(solve.linear_velocity_ned_mps, expected_v, atol=5e-4)
        np.testing.assert_allclose(solve.angular_velocity_ned_radps, expected_w, atol=5e-4)
        self.assertEqual(solve.matrix_rank, 6)
        self.assertLess(solve.scaled_condition_number, subject.MAX_SCALED_CONDITION)

    def test_degenerate_geometry_fails_closed(self) -> None:
        current = [np.array([0.0, 0.0, 5.0])] * 8
        previous = [np.array([0.0, 0.0])] * 8
        solve = subject.estimate_twist_from_correspondences(
            current, np.array([0.0, 0.0, 5.0]), np.zeros(3), np.eye(3), previous, 0.033
        )
        self.assertIsNone(solve)

    def test_pair_timing_and_midpoint(self) -> None:
        self.assertTrue(subject.valid_pair_dt(0.020))
        self.assertTrue(subject.valid_pair_dt(0.050))
        self.assertFalse(subject.valid_pair_dt(0.0199))
        self.assertFalse(subject.valid_pair_dt(0.0501))
        midpoint, release = subject.measurement_times(1.0, 1.032)
        self.assertAlmostEqual(midpoint, 1.016)
        self.assertAlmostEqual(release, 1.032)

    def test_forward_backward_filter_is_fail_closed(self) -> None:
        seeds = [
            subject.TrackSeed(4 if index < 4 else 5, index % 4, (10.0 + index, 20.0))
            for index in range(8)
        ]
        forward = np.array([[11.0 + index, 20.0] for index in range(8)], dtype=float)
        backward = np.array([[10.0 + index, 20.0] for index in range(8)], dtype=float)
        status = np.ones(8, dtype=np.uint8)
        tracks = subject.filter_forward_backward_tracks(
            seeds, forward, status, backward, status, (100, 100)
        )
        self.assertTrue(subject.track_set_has_minimum_evidence(tracks))
        backward[0, 0] += 1.01
        tracks = subject.filter_forward_backward_tracks(
            seeds, forward, status, backward, status, (100, 100)
        )
        self.assertEqual(len(tracks), 7)
        self.assertFalse(subject.track_set_has_minimum_evidence(tracks))

    def test_two_marker_requirement(self) -> None:
        tracks = [subject.TrackObservation(4, i % 4, (10.0, 10.0), (11.0, 10.0), 0.0) for i in range(8)]
        self.assertFalse(subject.track_set_has_minimum_evidence(tracks))

    def test_exact_gate_boundaries_pass(self) -> None:
        gates = subject.source_quality_gates(
            coverage=subject.COVERAGE_GATE,
            finite_coverage=1.0,
            horizontal_rmse_mps=subject.VELOCITY_RMSE_GATE_MPS,
            horizontal_p95_mps=subject.VELOCITY_P95_GATE_MPS,
            best_lag_s=subject.BEST_ABS_LAG_GATE_S,
            pixel_p95_px=subject.PIXEL_P95_GATE_PX,
            evaluable_blocks=subject.CHRONOLOGICAL_BLOCK_COUNT,
            worst_block_rmse_mps=subject.WORST_BLOCK_RMSE_GATE_MPS,
            future_image_usage_count=0,
            future_odometry_usage_count=0,
        )
        self.assertTrue(all(gates.values()))

    def test_score_uses_probability_scale_for_percentile(self) -> None:
        candidate = subject.VelocityCandidate(
            1.0,
            1.016,
            (0.05, -0.02, 0.0),
            (0.0, 0.0, 0.0),
            8,
            2,
            6,
            10.0,
            (0.1,) * 8,
            (0.2,) * 8,
        )
        source = {
            "candidates": [candidate] * subject.CHRONOLOGICAL_BLOCK_COUNT,
            "candidate_coverage": 1.0,
            "future_image_usage_count": 0,
            "future_odometry_usage_count": 0,
        }
        truth = mock.Mock(linear_velocity=(0.0, 0.0, 0.0))
        probabilities: list[float] = []

        def checked_percentile(values, probability):
            self.assertGreaterEqual(probability, 0.0)
            self.assertLessEqual(probability, 1.0)
            probabilities.append(probability)
            return max(values)

        with mock.patch.object(subject, "interpolate_truth", return_value=truth), mock.patch.object(
            subject, "percentile", side_effect=checked_percentile
        ):
            score = subject.score_source(source, [])
        self.assertEqual(score["valid_origin_count"], subject.CHRONOLOGICAL_BLOCK_COUNT)
        self.assertTrue(probabilities)
        self.assertTrue(all(value == 0.95 for value in probabilities))

    def test_design_failure_prevents_heldout_access(self) -> None:
        fake_source = {"episode": "design", "eligible_origin_count": 10, "candidates": []}
        fake_score = {"passed": False, "gates": {"horizontal_velocity_rmse": False}}
        with mock.patch.object(
            subject, "evaluate_raw_input_contract", return_value={"conclusion": subject.RAW_INPUT_PASS}
        ), mock.patch.object(subject, "generate_candidate_source", return_value=fake_source) as generator, mock.patch.object(
            subject, "load_deck_truth", return_value=[]
        ), mock.patch.object(subject, "score_source", return_value=fake_score):
            result = subject.evaluate(Path("design"), Path("heldout"))
        self.assertEqual(result["conclusion"], subject.DESIGN_NOT_SUPPORTED)
        self.assertFalse(result["held_out_accessed_for_promotion"])
        self.assertEqual(generator.call_count, 1)


if __name__ == "__main__":
    unittest.main()
