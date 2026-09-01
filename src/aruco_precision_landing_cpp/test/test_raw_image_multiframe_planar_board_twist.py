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

import evaluate_raw_image_multiframe_planar_board_twist as subject  # noqa: E402
from evaluate_deck_motion_shadow import RigidState  # noqa: E402


class RawImageMultiframePlanarBoardTwistTest(unittest.TestCase):
    def test_board_marker_corner_geometry_order(self) -> None:
        calibration = subject.BoardCalibration(4, 0.50, (0.78, 0.78, 0.002), (0.0, 0.0, 0.0))
        corners = subject.board_marker_object_corners(calibration)
        expected = np.array(
            [
                [0.53, 1.03, 0.002],
                [1.03, 1.03, 0.002],
                [1.03, 0.53, 0.002],
                [0.53, 0.53, 0.002],
            ]
        )
        np.testing.assert_allclose(corners, expected, atol=1.0e-12)

    def test_plane_shift_is_restored_to_deck_origin(self) -> None:
        object_points = np.array(
            [[-1.0, 1.0, 0.002], [1.0, 1.0, 0.002], [1.0, -1.0, 0.002], [-1.0, -1.0, 0.002]],
            dtype=np.float64,
        )
        image_points = np.zeros((4, 2), dtype=np.float64)
        rvec = np.array([[math.pi], [0.0], [0.0]], dtype=np.float64)
        rotation, _ = subject.cv2.Rodrigues(rvec)
        physical_tvec = np.array([0.1, -0.2, 5.0], dtype=np.float64)
        solver_tvec = physical_tvec + rotation @ np.array([0.0, 0.0, 0.002])
        with mock.patch.object(subject, "reprojection_rmse", return_value=0.0), mock.patch.object(
            subject.cv2, "solvePnPRefineLM", side_effect=subject.cv2.error("refine disabled")
        ):
            pose = subject.select_planar_ippe_pose(
                object_points,
                image_points,
                [(rvec, solver_tvec)],
                np.eye(3),
                np.zeros((5, 1)),
                5.0,
                None,
                0.002,
                2,
            )
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose.tvec_camera_deck, physical_tvec, atol=1.0e-12)

    def test_illegal_depth_and_wrong_normal_are_rejected(self) -> None:
        object_points = np.array(
            [[-1.0, 1.0, 0.0], [1.0, 1.0, 0.0], [1.0, -1.0, 0.0], [-1.0, -1.0, 0.0]],
            dtype=np.float64,
        )
        image_points = np.zeros((4, 2), dtype=np.float64)
        wrong_normal = np.zeros((3, 1), dtype=np.float64)
        legal_rotation = np.array([[math.pi], [0.0], [0.0]], dtype=np.float64)
        with mock.patch.object(subject, "reprojection_rmse", return_value=0.0):
            pose = subject.select_planar_ippe_pose(
                object_points,
                image_points,
                [(wrong_normal, np.array([0.0, 0.0, 5.0])), (legal_rotation, np.array([0.0, 0.0, -5.0]))],
                np.eye(3),
                np.zeros((5, 1)),
                5.0,
                None,
                0.0,
                2,
            )
        self.assertIsNone(pose)

    def test_previous_pose_soft_score_is_causal(self) -> None:
        object_points = np.array(
            [[-1.0, 1.0, 0.0], [1.0, 1.0, 0.0], [1.0, -1.0, 0.0], [-1.0, -1.0, 0.0]],
            dtype=np.float64,
        )
        image_points = np.zeros((4, 2), dtype=np.float64)
        rvec = np.array([[math.pi], [0.0], [0.0]], dtype=np.float64)
        rotation, _ = subject.cv2.Rodrigues(rvec)
        previous = subject.BoardPose(rvec, np.array([1.0, 0.0, 5.0]), rotation, 1.0, 2)
        candidates = [(rvec, np.array([0.0, 0.0, 5.0])), (rvec, np.array([1.01, 0.0, 5.0]))]
        with mock.patch.object(subject, "reprojection_rmse", return_value=1.0), mock.patch.object(
            subject.cv2, "solvePnPRefineLM", side_effect=subject.cv2.error("refine disabled")
        ):
            pose = subject.select_planar_ippe_pose(
                object_points,
                image_points,
                candidates,
                np.eye(3),
                np.zeros((5, 1)),
                5.0,
                previous,
                0.0,
                2,
            )
        self.assertIsNotNone(pose)
        self.assertAlmostEqual(float(pose.tvec_camera_deck[0]), 1.01)

    def test_trailing_linear_velocity_recovers_constant_velocity_without_future(self) -> None:
        history = [
            subject.DeckPoseSample(t, (2.0 * t, -3.0 * t, 0.5 * t), 4, 0.2)
            for t in (0.90, 0.95, 1.00, 1.10)
        ]
        velocity = subject.fit_trailing_linear_velocity(history, 1.00, 0.20)
        self.assertIsNotNone(velocity)
        np.testing.assert_allclose(velocity, (2.0, -3.0, 0.5), atol=1.0e-12)

    def test_min_samples_and_span_fail_closed(self) -> None:
        two = [
            subject.DeckPoseSample(0.95, (0.0, 0.0, 0.0), 4, 0.2),
            subject.DeckPoseSample(1.00, (1.0, 0.0, 0.0), 4, 0.2),
        ]
        self.assertIsNone(subject.fit_trailing_linear_velocity(two, 1.00, 0.20))
        short_span = [
            subject.DeckPoseSample(t, (t, 0.0, 0.0), 4, 0.2) for t in (0.96, 0.98, 1.00)
        ]
        self.assertIsNone(subject.fit_trailing_linear_velocity(short_span, 1.00, 0.20))

    def test_transform_composition_known_case(self) -> None:
        odom = subject.OdomSample(1.0, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))
        result = subject.transform_deck_pose_to_local_ned(
            odom, (1.0, 0.0, 2.0), (0.0, 0.0, 0.14), (1.0, 0.0, 0.0, 0.0)
        )
        np.testing.assert_allclose(result, (2.0, 2.0, 5.14), atol=1.0e-12)

    def test_future_sample_never_enters_trailing_window(self) -> None:
        history = [
            subject.DeckPoseSample(0.90, (0.90, 0.0, 0.0), 4, 0.2),
            subject.DeckPoseSample(0.95, (0.95, 0.0, 0.0), 4, 0.2),
            subject.DeckPoseSample(1.00, (1.00, 0.0, 0.0), 4, 0.2),
            subject.DeckPoseSample(1.01, (1000.0, 0.0, 0.0), 4, 0.2),
        ]
        velocity = subject.fit_trailing_linear_velocity(history, 1.00, 0.20)
        self.assertIsNotNone(velocity)
        np.testing.assert_allclose(velocity, (1.0, 0.0, 0.0), atol=1.0e-12)

    def test_vehicle_interpolation_position_and_shortest_quaternion(self) -> None:
        samples = [
            subject.OdomSample(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            subject.OdomSample(2.0, (2.0, 4.0, 6.0), (-1.0, 0.0, 0.0, 0.0)),
        ]
        value = subject.interpolate_vehicle_odometry(samples, 1.0)
        self.assertIsNotNone(value)
        self.assertEqual(value.position_ned, (1.0, 2.0, 3.0))
        np.testing.assert_allclose(value.orientation_wxyz, (1.0, 0.0, 0.0, 0.0), atol=1.0e-12)
        self.assertAlmostEqual(np.linalg.norm(value.orientation_wxyz), 1.0)

    def test_fixed_lag_scorer_recovers_known_delay(self) -> None:
        truth = [
            RigidState(t, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (t, 2.0 * t, 0.0), (0.0, 0.0, 0.0))
            for t in np.arange(0.0, 2.01, 0.05)
        ]
        samples = [
            subject.VelocitySample(t, (t - 0.15, 2.0 * (t - 0.15), 0.0))
            for t in np.arange(0.30, 1.91, 0.05)
        ]
        score = subject.score_velocity_source(samples, truth, len(samples))
        self.assertAlmostEqual(score["best_lag_s"], 0.15)

    def test_design_selection_uses_design_scores_only(self) -> None:
        scores = {
            0.08: {"passed": True, "horizontal_velocity_rmse_mps": 0.09},
            0.12: {"passed": True, "horizontal_velocity_rmse_mps": 0.08},
            0.16: {"passed": False, "horizontal_velocity_rmse_mps": 0.01},
            0.20: {"passed": True, "horizontal_velocity_rmse_mps": 0.08},
        }
        self.assertEqual(subject.select_design_window(scores), 0.12)

    def test_frozen_source_quality_boundaries(self) -> None:
        gates = subject.source_quality_gates(
            subject.COVERAGE_GATE,
            subject.VELOCITY_RMSE_GATE_MPS,
            subject.VELOCITY_P95_GATE_MPS,
            subject.BEST_LAG_GATE_S,
        )
        self.assertTrue(all(gates.values()))
        failed = subject.source_quality_gates(
            subject.COVERAGE_GATE - 1.0e-3,
            subject.VELOCITY_RMSE_GATE_MPS + 1.0e-3,
            subject.VELOCITY_P95_GATE_MPS + 1.0e-3,
            subject.BEST_LAG_GATE_S + 0.05,
        )
        self.assertFalse(any(failed.values()))

    def test_held_out_classification_uses_frozen_pass_flag(self) -> None:
        self.assertEqual(subject.classify_held_out({"passed": True}), subject.SUPPORTED)
        self.assertEqual(subject.classify_held_out({"passed": False}), subject.NOT_SUPPORTED)

    def test_scoring_ground_truth_cannot_mutate_generated_candidates(self) -> None:
        samples = [subject.VelocitySample(1.0, (0.2, -0.1, 0.0))]
        original = list(samples)
        truth_a = [
            RigidState(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            RigidState(2.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        ]
        truth_b = [
            RigidState(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (5.0, -4.0, 0.0), (0.0, 0.0, 0.0)),
            RigidState(2.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (5.0, -4.0, 0.0), (0.0, 0.0, 0.0)),
        ]
        subject.score_velocity_source(samples, truth_a, 1)
        subject.score_velocity_source(samples, truth_b, 1)
        self.assertEqual(samples, original)


if __name__ == "__main__":
    unittest.main()
