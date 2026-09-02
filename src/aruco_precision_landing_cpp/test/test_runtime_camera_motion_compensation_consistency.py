#!/usr/bin/env python3
from __future__ import annotations

import inspect
import math
from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_runtime_camera_motion_compensation_consistency as subject  # noqa: E402
from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import OdomSample  # noqa: E402


IDENTITY_Q = (1.0, 0.0, 0.0, 0.0)


def rotation_z(angle: float) -> np.ndarray:
    c = math.cos(angle)
    s = math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def synthetic_trajectory(shift_s: float = 0.0) -> tuple[list[OdomSample], list[GroundTruthPose]]:
    odometry: list[OdomSample] = []
    truth: list[GroundTruthPose] = []
    for index in range(0, 141):
        time_s = index * 0.01
        truth_position = (0.5 * time_s * time_s, 0.2 * time_s * time_s, 0.0)
        truth.append(GroundTruthPose(time_s, truth_position, IDENTITY_Q))
        physical_time = time_s - shift_s
        recorded_position = (
            0.5 * physical_time * physical_time,
            0.2 * physical_time * physical_time,
            0.0,
        )
        odometry.append(OdomSample(time_s, recorded_position, IDENTITY_Q))
    return odometry, truth


class RuntimeCameraMotionConsistencyTest(unittest.TestCase):
    def test_rotation_geodesic_identity_is_zero(self) -> None:
        self.assertAlmostEqual(subject.rotation_geodesic_error_rad(np.eye(3), np.eye(3)), 0.0)

    def test_rotation_geodesic_known_quarter_turn(self) -> None:
        self.assertAlmostEqual(
            subject.rotation_geodesic_error_rad(np.eye(3), rotation_z(math.pi / 2.0)),
            math.pi / 2.0,
            places=12,
        )

    def test_body_to_camera_composition_applies_lever_arm(self) -> None:
        odom = OdomSample(1.0, (1.0, 2.0, 3.0), IDENTITY_Q)
        pose = subject.runtime_pose_matrices(odom, (0.5, -0.25, 0.1), IDENTITY_Q)
        np.testing.assert_allclose(pose.camera_position_ned, (1.5, 1.75, 3.1), atol=1.0e-12)
        np.testing.assert_allclose(pose.rotation_ned_camera, np.eye(3), atol=1.0e-12)

    def test_identical_pose_trajectories_have_zero_errors(self) -> None:
        odometry, truth = synthetic_trajectory(shift_s=0.0)
        image_times = [0.40, 0.60, 0.80, 1.00]
        score = subject.score_offset(image_times, odometry, truth, (0.0, 0.0, 0.0), IDENTITY_Q, 0.0)
        self.assertLess(score["body"]["absolute_position_error_m"]["max"], 1.0e-12)
        self.assertLess(
            score["camera"]["horizontal_motion_equivalent_velocity_error_mps"]["max"],
            1.0e-12,
        )

    def test_constant_absolute_translation_bias_cancels_from_relative_translation(self) -> None:
        horizontal, three_d = subject.relative_translation_error(
            np.array([2.0, 4.0, 1.0]),
            np.array([1.0, 3.0, 1.0]),
            np.array([12.0, -6.0, 5.0]),
            np.array([11.0, -7.0, 5.0]),
        )
        self.assertAlmostEqual(horizontal, 0.0)
        self.assertAlmostEqual(three_d, 0.0)

    def test_synthetic_fixed_timing_offset_is_selected(self) -> None:
        odometry, truth = synthetic_trajectory(shift_s=0.05)
        image_times = [0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00]
        scores = {
            offset: subject.score_offset(
                image_times, odometry, truth, (0.0, 0.0, 0.0), IDENTITY_Q, offset
            )
            for offset in subject.OFFSET_GRID_S
        }
        self.assertEqual(subject.select_offset(scores), 0.05)
        best = scores[0.05]["camera"]["horizontal_motion_equivalent_velocity_rmse_mps"]
        self.assertIsNotNone(best)
        self.assertLess(best, 1.0e-10)

    def test_tie_prefers_smaller_absolute_offset(self) -> None:
        def score(value: float) -> dict:
            return {"camera": {"horizontal_motion_equivalent_velocity_rmse_mps": value}}

        scores = {-0.05: score(1.0), 0.025: score(1.0), 0.10: score(2.0)}
        self.assertEqual(subject.select_offset(scores), 0.025)

    def test_equal_absolute_tie_prefers_negative_offset(self) -> None:
        def score(value: float) -> dict:
            return {"camera": {"horizontal_motion_equivalent_velocity_rmse_mps": value}}

        scores = {-0.05: score(1.0), 0.05: score(1.0)}
        self.assertEqual(subject.select_offset(scores), -0.05)

    def test_material_classification_exact_boundaries_pass(self) -> None:
        self.assertEqual(
            subject.classify_timing_result(0.025, 0.10 / 0.70, 0.10),
            subject.TIMING_OFFSET_MATERIAL,
        )

    def test_partial_classification_requires_material_improvement_but_fails_absolute_gate(self) -> None:
        self.assertEqual(
            subject.classify_timing_result(-0.05, 0.20, 0.12),
            subject.TIMING_OFFSET_PARTIAL,
        )

    def test_insufficient_improvement_is_not_dominant(self) -> None:
        self.assertEqual(
            subject.classify_timing_result(0.05, 0.20, 0.15),
            subject.TIMING_NOT_DOMINANT,
        )

    def test_motion_equivalent_velocity_uses_frozen_window(self) -> None:
        self.assertAlmostEqual(subject.motion_equivalent_horizontal_velocity_error(0.02), 0.10)

    def test_missing_shifted_support_reduces_coverage(self) -> None:
        odometry, truth = synthetic_trajectory(shift_s=0.0)
        image_times = [0.05, 0.25, 0.45]
        score = subject.score_offset(image_times, odometry, truth, (0.0, 0.0, 0.0), IDENTITY_Q, -0.10)
        self.assertLess(score["absolute_pose_coverage"], 1.0)
        self.assertLess(score["relative_motion_coverage"], 1.0)
        self.assertEqual(score["common_origin_count"], 3)

    def test_runtime_generation_has_no_ground_truth_argument(self) -> None:
        parameters = tuple(inspect.signature(subject.generate_runtime_samples).parameters)
        self.assertEqual(parameters, ("image_times_s", "odometry", "offset_s"))
        odometry, _truth = synthetic_trajectory(shift_s=0.0)
        first = subject.generate_runtime_samples([0.5], odometry, 0.0)[0.5]
        unrelated_truth = GroundTruthPose(0.5, (999.0, -999.0, 50.0), IDENTITY_Q)
        self.assertEqual(unrelated_truth.position_ned[0], 999.0)
        second = subject.generate_runtime_samples([0.5], odometry, 0.0)[0.5]
        self.assertEqual(first, second)

    def test_offset_grid_is_exactly_frozen(self) -> None:
        self.assertEqual(
            subject.OFFSET_GRID_S,
            (-0.100, -0.075, -0.050, -0.025, 0.000, 0.025, 0.050, 0.075, 0.100),
        )

    def test_evaluator_and_cli_have_no_heldout_input(self) -> None:
        self.assertEqual(tuple(inspect.signature(subject.evaluate).parameters), ("episode_root",))
        source = inspect.getsource(subject.main)
        self.assertNotIn("held-out", source)
        self.assertNotIn("held_out", source)


if __name__ == "__main__":
    unittest.main()
