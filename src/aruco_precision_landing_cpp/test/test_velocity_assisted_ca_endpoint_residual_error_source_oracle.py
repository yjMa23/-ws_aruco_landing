#!/usr/bin/env python3
from __future__ import annotations

import inspect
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

import diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle as subject  # noqa: E402
import evaluate_constant_acceleration_joint_image_space_endpoint_velocity as ca  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import (  # noqa: E402
    BoardCalibration,
    board_marker_object_corners,
)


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


def deck_rotation() -> np.ndarray:
    return joint.so3_exp((math.pi, 0.0, 0.0))


def base_frame(time_s: float = 1.0) -> joint.CornerFrame:
    position = np.array([0.2, -0.1, 5.0])
    rotation = deck_rotation()
    placeholder = joint.CornerFrame(
        time_s,
        camera_matrix(),
        np.zeros((5, 1)),
        np.zeros(3),
        np.eye(3),
        object_points(),
        np.zeros((8, 2)),
        position.copy(),
        rotation.copy(),
    )
    pixels, depths = ca.predict_board_corner_pixels_ca(
        placeholder,
        position,
        rotation,
        np.zeros(3),
        np.zeros(3),
        np.zeros(3),
        time_s,
    )
    if np.any(depths <= 0.0):
        raise AssertionError("synthetic board must be visible")
    return subject.clone_frame(placeholder, image_points_px=pixels)


def gt_deck_pose(time_s: float, position: np.ndarray | None = None) -> subject.GroundTruthPose:
    pos = np.array([0.2, -0.1, 5.0]) if position is None else np.asarray(position, dtype=float)
    return subject.GroundTruthPose(
        time_s,
        tuple(float(value) for value in pos),
        (0.0, 1.0, 0.0, 0.0),
    )


def gt_uav_pose(time_s: float) -> subject.GroundTruthPose:
    return subject.GroundTruthPose(time_s, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))


class VelocityAssistedCaEndpointOracleTest(unittest.TestCase):
    def test_b0_runtime_generator_has_no_ground_truth_loader_dependency(self) -> None:
        source = inspect.getsource(subject.generate_b0_runtime_windows)
        self.assertNotIn("load_pose_oracles", source)
        self.assertNotIn("load_deck_truth", source)
        self.assertNotIn("GroundTruth", source)

    def test_serial_and_parallel_window_solves_are_equivalent(self) -> None:
        frames = tuple(base_frame(time_s) for time_s in (0.00, 0.05, 0.10, 0.15))
        windows = [subject.RuntimeWindow(0.15, frames), subject.RuntimeWindow(0.15, frames)]
        serial, serial_failures = subject.solve_runtime_windows(windows, max_workers=1)
        parallel, parallel_failures = subject.solve_runtime_windows(windows, max_workers=2)
        self.assertEqual(serial_failures, parallel_failures)
        self.assertEqual(len(serial), len(parallel))
        for left, right in zip(serial, parallel):
            np.testing.assert_allclose(left.linear_velocity_ned_mps, right.linear_velocity_ned_mps, atol=1.0e-12)
            np.testing.assert_allclose(left.linear_acceleration_ned_mps2, right.linear_acceleration_ned_mps2, atol=1.0e-12)
            self.assertEqual(left.solver_nfev, right.solver_nfev)

    def test_baseline_reproduction_boundary(self) -> None:
        self.assertTrue(subject.baseline_provenance_pass(subject.BASELINE_EXPECTED_RMSE_MPS))
        self.assertTrue(
            subject.baseline_provenance_pass(
                subject.BASELINE_EXPECTED_RMSE_MPS + subject.BASELINE_REPRODUCTION_TOLERANCE_MPS
            )
        )
        self.assertFalse(
            subject.baseline_provenance_pass(
                subject.BASELINE_EXPECTED_RMSE_MPS
                + subject.BASELINE_REPRODUCTION_TOLERANCE_MPS
                + 1.0e-5
            )
        )

    def test_a1_replaces_only_camera_rotation_and_preserves_relative_seed(self) -> None:
        frame = base_frame()
        new_rotation = joint.so3_exp((0.02, -0.03, 0.05))
        old_relative_position = frame.rotation_ned_camera.T @ (
            frame.init_position_ned - frame.camera_position_ned
        )
        old_relative_rotation = frame.rotation_ned_camera.T @ frame.init_rotation_ned_deck
        changed = subject.make_attitude_oracle_frame(frame, new_rotation)
        np.testing.assert_allclose(changed.camera_position_ned, frame.camera_position_ned)
        np.testing.assert_allclose(changed.rotation_ned_camera, new_rotation)
        np.testing.assert_allclose(changed.image_points_px, frame.image_points_px)
        np.testing.assert_allclose(
            changed.rotation_ned_camera.T
            @ (changed.init_position_ned - changed.camera_position_ned),
            old_relative_position,
            atol=1.0e-12,
        )
        np.testing.assert_allclose(
            changed.rotation_ned_camera.T @ changed.init_rotation_ned_deck,
            old_relative_rotation,
            atol=1.0e-12,
        )

    def test_i1_replaces_only_corner_pixels(self) -> None:
        frame = base_frame()
        deck = gt_deck_pose(frame.sample_time_s)
        changed = subject.make_ideal_corner_frame(frame, deck, np.zeros(3), np.eye(3))
        np.testing.assert_allclose(changed.camera_position_ned, frame.camera_position_ned)
        np.testing.assert_allclose(changed.rotation_ned_camera, frame.rotation_ned_camera)
        np.testing.assert_allclose(changed.init_position_ned, frame.init_position_ned)
        np.testing.assert_allclose(changed.init_rotation_ned_deck, frame.init_rotation_ned_deck)
        np.testing.assert_allclose(changed.image_points_px, frame.image_points_px, atol=1.0e-9)
        self.assertIsNot(changed.image_points_px, frame.image_points_px)

    def test_p1_replaces_only_pose_initialization(self) -> None:
        frame = base_frame()
        deck = gt_deck_pose(frame.sample_time_s, np.array([0.4, 0.3, 4.8]))
        changed = subject.make_pose_initialization_oracle_frame(frame, deck)
        np.testing.assert_allclose(changed.camera_position_ned, frame.camera_position_ned)
        np.testing.assert_allclose(changed.rotation_ned_camera, frame.rotation_ned_camera)
        np.testing.assert_allclose(changed.image_points_px, frame.image_points_px)
        np.testing.assert_allclose(changed.init_position_ned, deck.position_ned)
        np.testing.assert_allclose(changed.init_rotation_ned_deck, deck_rotation(), atol=1.0e-12)

    def test_s0_exact_ca_geometry_recovers_endpoint_state(self) -> None:
        origin = 0.15
        current_position = np.array([0.1, -0.2, 5.0])
        velocity = np.array([0.28, -0.16, 0.0])
        acceleration = np.array([0.70, -0.35, 0.0])
        frames: list[joint.CornerFrame] = []
        deck_gt: list[subject.GroundTruthPose] = []
        uav_gt: list[subject.GroundTruthPose] = []
        for time_s in (0.00, 0.05, 0.10, 0.15):
            tau = time_s - origin
            position = current_position + velocity * tau + 0.5 * acceleration * tau * tau
            raw = base_frame(time_s)
            frames.append(raw)
            deck_gt.append(gt_deck_pose(time_s, position))
            uav_gt.append(gt_uav_pose(time_s))
        s0_frames = [
            subject.make_full_physical_oracle_frame(
                frame,
                deck_pose,
                np.zeros(3),
                np.eye(3),
            )
            for frame, deck_pose in zip(frames, deck_gt)
        ]
        candidate = ca.solve_joint_pose_velocity_acceleration(s0_frames)
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, velocity, atol=1.0e-4)
        np.testing.assert_allclose(candidate.linear_acceleration_ned_mps2, acceleration, atol=2.0e-3)

    def test_ideal_projection_rejects_nonpositive_depth(self) -> None:
        frame = base_frame()
        behind = gt_deck_pose(frame.sample_time_s, np.array([0.0, 0.0, -5.0]))
        with self.assertRaises(ValueError):
            subject.make_ideal_corner_frame(frame, behind, np.zeros(3), np.eye(3))

    def test_common_cohort_requires_complete_gt_support(self) -> None:
        frame = base_frame(1.0)
        runtime = [subject.RuntimeWindow(1.0, (frame,))]
        supported = subject.build_oracle_variants(
            runtime,
            [gt_deck_pose(1.0)],
            [gt_uav_pose(1.0)],
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        self.assertEqual(supported["common_origin_count"], 1)
        missing = subject.build_oracle_variants(
            runtime,
            [gt_deck_pose(2.0)],
            [gt_uav_pose(2.0)],
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        self.assertEqual(missing["common_origin_count"], 0)
        self.assertEqual(missing["oracle_support_missing_origin_count"], 1)

    def test_frozen_source_quality_gate_boundaries_pass(self) -> None:
        gates = ca.source_quality_gates(
            ca.COVERAGE_GATE,
            0,
            ca.VELOCITY_RMSE_GATE_MPS,
            ca.VELOCITY_P95_GATE_MPS,
            ca.BEST_LAG_GATE_S,
            ca.REPROJECTION_P95_GATE_PX,
        )
        self.assertTrue(all(gates.values()))

    def test_classification_truth_table(self) -> None:
        self.assertEqual(subject.classify_oracle(False, True, True, True, True), subject.BASELINE_MISMATCH)
        self.assertEqual(subject.classify_oracle(True, False, True, True, True), subject.MODEL_OR_SOLVER_LIMITED)
        self.assertEqual(subject.classify_oracle(True, True, True, False, False), subject.CAMERA_ATTITUDE_DOMINANT)
        self.assertEqual(subject.classify_oracle(True, True, False, True, False), subject.IMAGE_CORNER_DOMINANT)
        self.assertEqual(subject.classify_oracle(True, True, False, False, True), subject.PNP_INITIALIZATION_DOMINANT)
        self.assertEqual(
            subject.classify_oracle(True, True, True, True, False),
            subject.MULTIPLE_SINGLE_COMPONENT_RECOVERIES,
        )
        self.assertEqual(
            subject.classify_oracle(True, True, False, False, False),
            subject.MIXED_OR_INTERACTION_LIMITED,
        )

    def test_rmse_ratio_uses_common_baseline(self) -> None:
        self.assertAlmostEqual(subject.rmse_ratio(0.05, 0.20), 0.25)
        self.assertIsNone(subject.rmse_ratio(0.05, 0.0))
        self.assertIsNone(subject.rmse_ratio(None, 0.2))

    def test_baseline_mismatch_stops_before_oracle_loader(self) -> None:
        runtime = {
            "episode": "design",
            "eligible_origin_count": 1,
            "runtime_window_count": 0,
            "window_insufficient_count": 1,
            "camera_trajectory_unavailable_count": 0,
            "velocity_provenance": {},
            "windows": [],
        }
        with mock.patch.object(subject, "generate_b0_runtime_windows", return_value=runtime), mock.patch.object(
            subject, "solve_runtime_windows", return_value=([], 0)
        ), mock.patch.object(
            subject, "load_deck_truth", return_value=[]
        ), mock.patch.object(
            subject, "load_pose_oracles"
        ) as oracle_loader:
            result = subject.evaluate(Path("design"))
        self.assertEqual(result["conclusion"], subject.BASELINE_MISMATCH)
        oracle_loader.assert_not_called()

    def test_cli_has_no_heldout_or_forbidden_dataset_reference(self) -> None:
        text = (SCRIPTS / "diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
