#!/usr/bin/env python3
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_joint_visual_twist_error_source_oracle as subject  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import OdomSample  # noqa: E402


def camera_matrix() -> np.ndarray:
    return np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])


def object_points() -> np.ndarray:
    return np.array(
        [
            [-0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 0.0],
            [-0.5, 0.0, 0.0],
            [0.0, 0.5, 0.0],
            [0.5, 0.5, 0.0],
            [0.5, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        ],
        dtype=float,
    )


def base_frame() -> joint.CornerFrame:
    rotation = joint.so3_exp((math.pi, 0.0, 0.0))
    position = np.array([0.2, -0.1, 5.0])
    frame = joint.CornerFrame(
        1.0,
        camera_matrix(),
        np.zeros((5, 1)),
        np.zeros(3),
        np.eye(3),
        object_points(),
        np.zeros((8, 2)),
        position,
        rotation,
    )
    pixels, depths = joint.predict_board_corner_pixels(
        frame, position, rotation, np.zeros(3), np.zeros(3), 1.0
    )
    if np.any(depths <= 0.0):
        raise AssertionError("synthetic board must be visible")
    return joint.CornerFrame(
        frame.sample_time_s,
        frame.camera_matrix,
        frame.distortion,
        frame.camera_position_ned,
        frame.rotation_ned_camera,
        frame.object_points_deck,
        pixels,
        frame.init_position_ned,
        frame.init_rotation_ned_deck,
    )


class JointVisualTwistOracleTest(unittest.TestCase):
    def test_enu_position_to_ned(self) -> None:
        self.assertEqual(subject.enu_position_to_ned((1.0, 2.0, 3.0)), (2.0, 1.0, -3.0))

    def test_uav_identity_enu_flu_maps_to_expected_ned_frd(self) -> None:
        q = subject.gazebo_uav_orientation_to_ned_frd((1.0, 0.0, 0.0, 0.0))
        expected = subject.normalize_quaternion(
            subject.quaternion_multiply(subject.Q_NED_ENU, subject.Q_GAZEBO_UAV_FLU_TO_FRD)
        )
        np.testing.assert_allclose(q, expected, atol=1.0e-12)

    def test_pose_interpolation_position_and_shortest_quaternion(self) -> None:
        samples = [
            subject.GroundTruthPose(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            subject.GroundTruthPose(2.0, (2.0, 4.0, 6.0), (-1.0, 0.0, 0.0, 0.0)),
        ]
        value = subject.interpolate_ground_truth_pose(samples, 1.0)
        self.assertIsNotNone(value)
        self.assertEqual(value.position_ned, (1.0, 2.0, 3.0))
        np.testing.assert_allclose(value.orientation_wxyz, (1.0, 0.0, 0.0, 0.0), atol=1.0e-12)

    def test_ideal_corner_generation_matches_exact_projection(self) -> None:
        frame = base_frame()
        deck = subject.GroundTruthPose(
            1.0,
            tuple(frame.init_position_ned),
            (0.0, 1.0, 0.0, 0.0),
        )
        pixels = subject.ideal_corner_pixels(
            frame, deck, frame.camera_position_ned, frame.rotation_ned_camera
        )
        np.testing.assert_allclose(pixels, frame.image_points_px, atol=1.0e-9)

    def test_o1_replaces_camera_pose_but_preserves_real_pixels(self) -> None:
        frame = base_frame()
        new_position = np.array([1.0, 2.0, 3.0])
        new_rotation = joint.so3_exp((0.0, 0.0, 0.2))
        changed = subject.replace_camera_pose(frame, new_position, new_rotation)
        np.testing.assert_allclose(changed.image_points_px, frame.image_points_px)
        np.testing.assert_allclose(changed.camera_position_ned, new_position)
        np.testing.assert_allclose(changed.rotation_ned_camera, new_rotation)

    def test_o2_ideal_frame_keeps_requested_recorded_camera_pose(self) -> None:
        frame = base_frame()
        deck = subject.GroundTruthPose(1.0, tuple(frame.init_position_ned), (0.0, 1.0, 0.0, 0.0))
        physical_position = np.zeros(3)
        physical_rotation = np.eye(3)
        solver_position = np.array([0.3, -0.2, 0.1])
        solver_rotation = joint.so3_exp((0.01, -0.02, 0.03))
        ideal = subject.make_ideal_frame(
            frame,
            deck,
            physical_position,
            physical_rotation,
            solver_position,
            solver_rotation,
        )
        np.testing.assert_allclose(ideal.camera_position_ned, solver_position)
        np.testing.assert_allclose(ideal.rotation_ned_camera, solver_rotation)
        self.assertFalse(np.shares_memory(ideal.image_points_px, frame.image_points_px))

    def test_o3_synthetic_self_consistency_recovers_constant_velocity(self) -> None:
        times = (0.05, 0.10, 0.15, 0.20)
        velocity = np.array([0.2, -0.1, 0.0])
        current_position = np.array([0.1, -0.2, 5.0])
        current_rotation = joint.so3_exp((math.pi, 0.0, 0.0))
        frames = []
        for time_s in times:
            tau = time_s - 0.20
            deck_position = current_position + velocity * tau
            frame = joint.CornerFrame(
                time_s,
                camera_matrix(),
                np.zeros((5, 1)),
                np.zeros(3),
                np.eye(3),
                object_points(),
                np.zeros((8, 2)),
                deck_position,
                current_rotation,
            )
            pixels, _ = joint.predict_board_corner_pixels(
                frame,
                current_position,
                current_rotation,
                velocity,
                np.zeros(3),
                0.20,
            )
            frames.append(
                joint.CornerFrame(
                    time_s,
                    frame.camera_matrix,
                    frame.distortion,
                    frame.camera_position_ned,
                    frame.rotation_ned_camera,
                    frame.object_points_deck,
                    pixels,
                    deck_position,
                    current_rotation,
                )
            )
        candidate = joint.solve_joint_pose_twist(frames)
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, velocity, atol=2.0e-5)

    def test_quality_gate_boundaries(self) -> None:
        score = {
            "horizontal_velocity_rmse_mps": subject.QUALITY_RMSE_GATE_MPS,
            "horizontal_velocity_p95_mps": subject.QUALITY_P95_GATE_MPS,
            "best_lag_s": subject.QUALITY_BEST_LAG_GATE_S,
        }
        self.assertTrue(subject.quality_pass(score))

    def test_o3_sanity_gate_boundaries(self) -> None:
        score = {
            "coverage": 0.90,
            "nonfinite_candidate_count": 0,
            "horizontal_velocity_rmse_mps": subject.O3_RMSE_GATE_MPS,
            "horizontal_velocity_p95_mps": subject.O3_P95_GATE_MPS,
            "best_lag_s": subject.O3_BEST_LAG_GATE_S,
        }
        self.assertTrue(subject.o3_sanity_pass(score))

    def test_four_way_classification_truth_table(self) -> None:
        self.assertEqual(subject.classify_oracle(True, False), subject.UAV_DOMINANT)
        self.assertEqual(subject.classify_oracle(False, True), subject.IMAGE_DOMINANT)
        self.assertEqual(subject.classify_oracle(False, False), subject.MIXED)
        self.assertEqual(subject.classify_oracle(True, True), subject.INTERACTION)
        self.assertEqual(subject.classify_oracle(True, True, False), subject.MODEL_INCONSISTENT)

    def test_ground_truth_camera_pose_uses_saved_extrinsic(self) -> None:
        uav = subject.GroundTruthPose(1.0, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))
        position, rotation = subject.ground_truth_camera_pose(
            uav, (0.0, 0.0, 0.14), (1.0, 0.0, 0.0, 0.0)
        )
        np.testing.assert_allclose(position, (1.0, 2.0, 3.14), atol=1.0e-12)
        np.testing.assert_allclose(rotation, np.eye(3), atol=1.0e-12)

    def test_cli_source_has_no_rigid_heldout_argument(self) -> None:
        text = (SCRIPTS / "diagnose_joint_visual_twist_error_source_oracle.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
