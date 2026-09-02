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

import evaluate_vehicle_odometry_velocity_assisted_camera_motion as subject  # noqa: E402
from diagnose_vehicle_odometry_translational_motion_source_consistency import (  # noqa: E402
    MappedVelocitySample,
)
from evaluate_constant_acceleration_joint_image_space_endpoint_velocity import (  # noqa: E402
    predict_board_corner_pixels_ca,
)
from evaluate_joint_image_space_planar_board_pose_twist import (  # noqa: E402
    CornerFrame,
    board_marker_object_corners,
    so3_exp,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration  # noqa: E402


IDENTITY_Q = (1.0, 0.0, 0.0, 0.0)


def camera_matrix() -> np.ndarray:
    return np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])


def object_points() -> np.ndarray:
    first = board_marker_object_corners(
        BoardCalibration(4, 0.5, (-0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    second = board_marker_object_corners(
        BoardCalibration(5, 0.5, (0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    return np.concatenate([first, second], axis=0)


def velocity_sample(time_s: float, velocity: tuple[float, float, float]) -> MappedVelocitySample:
    return MappedVelocitySample(
        time_s,
        int(round(time_s * 1.0e6)) + 1,
        velocity,
        (0.01, 0.01, 0.01),
        0,
        100,
    )


def simple_frame(time_s: float, camera_position: tuple[float, float, float]) -> CornerFrame:
    rotation = np.eye(3)
    return CornerFrame(
        time_s,
        camera_matrix(),
        np.zeros((5, 1)),
        np.asarray(camera_position, dtype=float),
        rotation,
        object_points(),
        np.zeros((8, 2)),
        np.array([0.0, 0.0, 5.0]),
        so3_exp((math.pi, 0.0, 0.0)),
    )


def synthetic_assisted_ca_window() -> tuple[list[CornerFrame], list[MappedVelocitySample], np.ndarray, np.ndarray]:
    origin = 0.20
    deck_position = np.array([0.3, -0.2, 5.0])
    deck_rotation = so3_exp((math.pi, 0.0, 0.0))
    deck_velocity = np.array([0.25, -0.10, 0.02])
    deck_acceleration = np.array([0.40, 0.20, 0.05])
    deck_omega = np.array([0.0, 0.0, 0.0])
    camera_velocity = np.array([0.50, -0.10, 0.0])
    frames: list[CornerFrame] = []
    for time_s in (0.00, 0.05, 0.10, 0.15, 0.20):
        physical_camera = camera_velocity * time_s
        # Deliberately corrupt only historical production translation; endpoint stays exact.
        production_camera = physical_camera + np.array([0.15 * (origin - time_s), -0.05 * (origin - time_s), 0.0])
        placeholder = CornerFrame(
            time_s,
            camera_matrix(),
            np.zeros((5, 1)),
            physical_camera,
            np.eye(3),
            object_points(),
            np.zeros((8, 2)),
            deck_position.copy(),
            deck_rotation.copy(),
        )
        pixels, depths = predict_board_corner_pixels_ca(
            placeholder,
            deck_position,
            deck_rotation,
            deck_velocity,
            deck_acceleration,
            deck_omega,
            origin,
        )
        if np.any(depths <= 0.0):
            raise AssertionError("synthetic board must remain visible")
        # Production-frame PnP init preserves the physical camera-to-deck relative pose.
        tau = time_s - origin
        actual_deck_position = deck_position + deck_velocity * tau + 0.5 * deck_acceleration * tau * tau
        init_position = actual_deck_position + (production_camera - physical_camera)
        frames.append(
            CornerFrame(
                time_s,
                camera_matrix(),
                np.zeros((5, 1)),
                production_camera,
                np.eye(3),
                object_points(),
                pixels,
                init_position,
                deck_rotation.copy(),
            )
        )
    velocity_samples = [
        velocity_sample(time_s, tuple(camera_velocity))
        for time_s in (0.00, 0.05, 0.10, 0.15, 0.20)
    ]
    return frames, velocity_samples, deck_velocity, deck_acceleration


class VelocityAssistedCameraMotionTest(unittest.TestCase):
    def test_zero_interval_integration_is_zero(self) -> None:
        samples = [velocity_sample(0.0, (1.0, 0.0, 0.0)), velocity_sample(0.2, (1.0, 0.0, 0.0))]
        self.assertEqual(subject.integrate_velocity_interval(samples, 0.1, 0.1), (0.0, 0.0, 0.0))

    def test_constant_velocity_historical_reconstruction(self) -> None:
        current = simple_frame(0.2, (0.2, 0.0, 0.0))
        historical = simple_frame(0.0, (99.0, 0.0, 0.0))
        samples = [velocity_sample(0.0, (1.0, 0.0, 0.0)), velocity_sample(0.2, (1.0, 0.0, 0.0))]
        pose = subject.reconstruct_assisted_camera_pose(
            historical, current, samples, (0.0, 0.0, 0.0), np.eye(3)
        )
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose[0], (0.0, 0.0, 0.0), atol=1.0e-12)

    def test_linear_velocity_trapezoid_reconstructs_expected_displacement(self) -> None:
        samples = [velocity_sample(0.0, (0.0, 0.0, 0.0)), velocity_sample(0.2, (2.0, 0.0, 0.0))]
        displacement = subject.integrate_velocity_interval(samples, 0.0, 0.2)
        self.assertIsNotNone(displacement)
        np.testing.assert_allclose(displacement, (0.2, 0.0, 0.0), atol=1.0e-12)

    def test_future_velocity_sample_does_not_affect_causal_interval(self) -> None:
        samples = [
            velocity_sample(0.0, (1.0, 0.0, 0.0)),
            velocity_sample(0.2, (1.0, 0.0, 0.0)),
            velocity_sample(0.3, (100.0, 100.0, 0.0)),
        ]
        displacement = subject.integrate_velocity_interval(samples, 0.0, 0.2)
        self.assertIsNotNone(displacement)
        np.testing.assert_allclose(displacement, (0.2, 0.0, 0.0), atol=1.0e-12)

    def test_future_historical_frame_is_rejected(self) -> None:
        current = simple_frame(0.2, (0.2, 0.0, 0.0))
        future = simple_frame(0.25, (0.25, 0.0, 0.0))
        samples = [velocity_sample(0.0, (1.0, 0.0, 0.0)), velocity_sample(0.3, (1.0, 0.0, 0.0))]
        self.assertIsNone(
            subject.reconstruct_assisted_camera_pose(
                future, current, samples, (0.0, 0.0, 0.0), np.eye(3)
            )
        )

    def test_missing_velocity_bracketing_fails_closed(self) -> None:
        current = simple_frame(0.2, (0.2, 0.0, 0.0))
        historical = simple_frame(0.0, (0.0, 0.0, 0.0))
        samples = [velocity_sample(0.05, (1.0, 0.0, 0.0)), velocity_sample(0.2, (1.0, 0.0, 0.0))]
        self.assertIsNone(
            subject.reconstruct_assisted_camera_pose(
                historical, current, samples, (0.0, 0.0, 0.0), np.eye(3)
            )
        )

    def test_body_attitude_and_camera_rotation_are_preserved(self) -> None:
        current = simple_frame(0.2, (0.2, 0.0, 0.0))
        historical = simple_frame(0.0, (0.0, 0.0, 0.0))
        samples = [velocity_sample(0.0, (1.0, 0.0, 0.0)), velocity_sample(0.2, (1.0, 0.0, 0.0))]
        pose = subject.reconstruct_assisted_camera_pose(
            historical, current, samples, (0.1, 0.0, 0.0), np.eye(3)
        )
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose[1], historical.rotation_ned_camera, atol=1.0e-12)

    def test_camera_lever_arm_is_preserved_in_historical_reconstruction(self) -> None:
        current = simple_frame(0.2, (1.2, 0.0, 0.0))
        historical = simple_frame(0.0, (99.0, 0.0, 0.0))
        samples = [velocity_sample(0.0, (1.0, 0.0, 0.0)), velocity_sample(0.2, (1.0, 0.0, 0.0))]
        pose = subject.reconstruct_assisted_camera_pose(
            historical, current, samples, (0.2, 0.0, 0.0), np.eye(3)
        )
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose[0], (1.0, 0.0, 0.0), atol=1.0e-12)

    def test_current_endpoint_anchor_is_exact(self) -> None:
        current = simple_frame(0.2, (0.3, -0.2, 0.0))
        samples = [velocity_sample(0.0, (1.0, 0.0, 0.0)), velocity_sample(0.2, (1.0, 0.0, 0.0))]
        pose = subject.reconstruct_assisted_camera_pose(
            current, current, samples, (0.0, 0.0, 0.0), np.eye(3)
        )
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose[0], current.camera_position_ned, atol=1.0e-12)

    def test_replacing_camera_pose_preserves_relative_pnp_initialization(self) -> None:
        frame = simple_frame(0.1, (1.0, 2.0, 3.0))
        relative_before = frame.rotation_ned_camera.T @ (frame.init_position_ned - frame.camera_position_ned)
        replaced = subject.replace_camera_pose(frame, np.array([4.0, 5.0, 6.0]), np.eye(3))
        relative_after = replaced.rotation_ned_camera.T @ (
            replaced.init_position_ned - replaced.camera_position_ned
        )
        np.testing.assert_allclose(relative_after, relative_before, atol=1.0e-12)

    def test_build_assisted_window_recovers_exact_synthetic_camera_history(self) -> None:
        frames, velocity_samples, _deck_velocity, _deck_acceleration = synthetic_assisted_ca_window()
        assisted = subject.build_assisted_causal_window(
            frames, velocity_samples, (0.0, 0.0, 0.0), IDENTITY_Q
        )
        self.assertIsNotNone(assisted)
        for frame in assisted:
            np.testing.assert_allclose(
                frame.camera_position_ned,
                (0.5 * frame.sample_time_s, -0.1 * frame.sample_time_s, 0.0),
                atol=1.0e-12,
            )

    def test_assisted_ca_solver_recovers_exact_synthetic_endpoint_state(self) -> None:
        frames, velocity_samples, expected_v, expected_a = synthetic_assisted_ca_window()
        assisted = subject.build_assisted_causal_window(
            frames, velocity_samples, (0.0, 0.0, 0.0), IDENTITY_Q
        )
        self.assertIsNotNone(assisted)
        candidate = subject.solve_joint_pose_velocity_acceleration(assisted)
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.linear_velocity_ned_mps, expected_v, atol=2.0e-4)
        np.testing.assert_allclose(candidate.linear_acceleration_ned_mps2, expected_a, atol=3.0e-3)

    def test_motion_gate_exact_boundaries_pass(self) -> None:
        score = {
            "coverage": subject.MOTION_COVERAGE_GATE,
            "nonfinite_count": 0,
            "production_rmse_mps": subject.PRODUCTION_REFERENCE_RMSE_MPS,
            "assisted_rmse_mps": subject.MOTION_RMSE_GATE_MPS,
            "assisted_p95_mps": subject.MOTION_P95_GATE_MPS,
            "assisted_to_production_rmse_ratio": subject.MOTION_RATIO_GATE,
        }
        self.assertTrue(all(subject.motion_layer_gates(score, True).values()))

    def test_motion_scoring_exact_assisted_displacement_is_zero_error(self) -> None:
        truth = [
            subject.GroundTruthPose(0.0, (0.0, 0.0, 0.0), IDENTITY_Q),
            subject.GroundTruthPose(0.2, (0.2, 0.0, 0.0), IDENTITY_Q),
        ]
        previous_position, previous_rotation = subject.ground_truth_camera_pose(
            truth[0], (0.0, 0.0, 0.0), IDENTITY_Q
        )
        current_position, current_rotation = subject.ground_truth_camera_pose(
            truth[1], (0.0, 0.0, 0.0), IDENTITY_Q
        )
        gt_displacement = current_position - previous_position
        candidate = subject.MotionCandidate(
            0.2,
            tuple(gt_displacement + np.array([0.02, 0.0, 0.0])),
            tuple(gt_displacement),
            previous_rotation,
            current_rotation,
        )
        source = {
            "eligible_origin_count": 1,
            "candidate_count": 1,
            "unavailable_count": 0,
            "nonfinite_count": 0,
            "candidates": [candidate],
        }
        score = subject.score_motion_candidates(source, truth, (0.0, 0.0, 0.0), IDENTITY_Q)
        self.assertAlmostEqual(score["production_rmse_mps"], 0.10, places=12)
        self.assertAlmostEqual(score["assisted_rmse_mps"], 0.0, places=12)
        self.assertAlmostEqual(score["assisted_to_production_rmse_ratio"], 0.0, places=12)

    def test_ca_quality_exact_boundaries_pass(self) -> None:
        gates = subject.source_quality_gates(0.90, 0, 0.10, 0.20, 0.05, 2.0)
        self.assertTrue(all(gates.values()))

    def test_design_selection_uses_lowest_rmse_then_shorter_exact_tie(self) -> None:
        scores = {
            0.15: {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.08},
            0.20: {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.07},
        }
        self.assertEqual(subject.select_design_candidate(scores), 0.20)
        scores[0.15]["horizontal_endpoint_velocity_rmse_mps"] = 0.07
        self.assertEqual(subject.select_design_candidate(scores), 0.15)

    def test_frozen_ca_windows_are_inherited_exactly(self) -> None:
        self.assertEqual(subject.WINDOWS_S, (0.15, 0.20))

    def test_ca_candidate_generation_signature_has_no_ground_truth_argument(self) -> None:
        self.assertEqual(
            tuple(inspect.signature(subject.generate_assisted_ca_source).parameters),
            ("episode_root", "windows_s"),
        )

    def test_design_motion_failure_prevents_ca_and_heldout(self) -> None:
        design_source = {
            "eligible_origin_count": 1,
            "candidate_count": 0,
            "unavailable_count": 1,
            "nonfinite_count": 0,
            "candidates": [],
        }
        failed_score = {
            "coverage": 0.0,
            "nonfinite_count": 0,
            "production_rmse_mps": subject.PRODUCTION_REFERENCE_RMSE_MPS,
            "assisted_rmse_mps": None,
            "assisted_p95_mps": None,
            "assisted_to_production_rmse_ratio": None,
        }
        with mock.patch.object(subject, "generate_motion_candidates", return_value=design_source) as motion_gen, mock.patch.object(
            subject, "load_pose_oracles", return_value=([], [])
        ), mock.patch.object(
            subject, "load_static_config", return_value=([], 1.0, (0.0, 0.0, 0.0), IDENTITY_Q, "DICT_4X4_50")
        ), mock.patch.object(
            subject, "score_motion_candidates", return_value=failed_score
        ), mock.patch.object(subject, "generate_assisted_ca_source") as ca_gen:
            result = subject.evaluate(Path("design"), Path("held"))
        self.assertEqual(result["conclusion"], subject.DESIGN_MOTION_FAILED)
        self.assertFalse(result["held_out_accessed"])
        self.assertEqual(motion_gen.call_count, 1)
        ca_gen.assert_not_called()

    def test_design_ca_failure_prevents_heldout_loader(self) -> None:
        design_motion_source = {
            "eligible_origin_count": 1,
            "candidate_count": 1,
            "unavailable_count": 0,
            "nonfinite_count": 0,
            "candidates": [],
        }
        pass_score = {
            "coverage": 1.0,
            "nonfinite_count": 0,
            "production_rmse_mps": subject.PRODUCTION_REFERENCE_RMSE_MPS,
            "assisted_rmse_mps": 0.05,
            "assisted_p95_mps": 0.10,
            "assisted_to_production_rmse_ratio": 0.5,
        }
        ca_source = {
            "eligible_origin_count": 1,
            "candidates": {window: [] for window in subject.WINDOWS_S},
        }
        with mock.patch.object(subject, "generate_motion_candidates", return_value=design_motion_source) as motion_gen, mock.patch.object(
            subject, "load_pose_oracles", return_value=([], [])
        ), mock.patch.object(
            subject, "load_static_config", return_value=([], 1.0, (0.0, 0.0, 0.0), IDENTITY_Q, "DICT_4X4_50")
        ), mock.patch.object(
            subject, "score_motion_candidates", return_value=pass_score
        ), mock.patch.object(
            subject, "generate_assisted_ca_source", return_value=ca_source
        ), mock.patch.object(subject, "load_deck_truth", return_value=[]):
            result = subject.evaluate(Path("design"), Path("held"))
        self.assertEqual(result["conclusion"], subject.DESIGN_MOTION_CA_FAILED)
        self.assertFalse(result["held_out_accessed"])
        self.assertEqual(motion_gen.call_count, 1)

    def test_heldout_motion_failure_prevents_heldout_ca_scoring(self) -> None:
        motion_source = {
            "eligible_origin_count": 1,
            "candidate_count": 1,
            "unavailable_count": 0,
            "nonfinite_count": 0,
            "candidates": [],
        }
        design_motion_score = {
            "coverage": 1.0,
            "nonfinite_count": 0,
            "production_rmse_mps": subject.PRODUCTION_REFERENCE_RMSE_MPS,
            "assisted_rmse_mps": 0.05,
            "assisted_p95_mps": 0.10,
            "assisted_to_production_rmse_ratio": 0.5,
        }
        held_motion_score = {
            "coverage": 1.0,
            "nonfinite_count": 0,
            "production_rmse_mps": 0.12,
            "assisted_rmse_mps": 0.11,
            "assisted_p95_mps": 0.19,
            "assisted_to_production_rmse_ratio": 0.92,
        }
        ca_source = {"eligible_origin_count": 1, "candidates": {0.15: [], 0.20: []}}
        design_ca_scores = [
            {"passed": False, "horizontal_endpoint_velocity_rmse_mps": 0.11},
            {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.08},
        ]
        with mock.patch.object(
            subject, "generate_motion_candidates", side_effect=[motion_source, motion_source]
        ), mock.patch.object(subject, "load_pose_oracles", return_value=([], [])), mock.patch.object(
            subject, "load_static_config", return_value=([], 1.0, (0.0, 0.0, 0.0), IDENTITY_Q, "DICT_4X4_50")
        ), mock.patch.object(
            subject, "score_motion_candidates", side_effect=[design_motion_score, held_motion_score]
        ), mock.patch.object(
            subject, "generate_assisted_ca_source", return_value=ca_source
        ) as ca_gen, mock.patch.object(subject, "load_deck_truth", return_value=[]), mock.patch.object(
            subject, "score_joint_ca_source", side_effect=design_ca_scores
        ):
            result = subject.evaluate(Path("design"), Path("held"))
        self.assertEqual(result["conclusion"], subject.HELDOUT_MOTION_FAILED)
        self.assertTrue(result["held_out_accessed"])
        self.assertEqual(ca_gen.call_count, 1)

    def test_heldout_ca_uses_exact_design_selected_window(self) -> None:
        motion_source = {
            "eligible_origin_count": 1,
            "candidate_count": 1,
            "unavailable_count": 0,
            "nonfinite_count": 0,
            "candidates": [],
        }
        motion_score = {
            "coverage": 1.0,
            "nonfinite_count": 0,
            "production_rmse_mps": subject.PRODUCTION_REFERENCE_RMSE_MPS,
            "assisted_rmse_mps": 0.05,
            "assisted_p95_mps": 0.10,
            "assisted_to_production_rmse_ratio": 0.5,
        }
        design_ca_source = {"eligible_origin_count": 1, "candidates": {0.15: [], 0.20: []}}
        held_ca_source = {"eligible_origin_count": 1, "candidates": {0.20: []}}
        ca_scores = [
            {"passed": False, "horizontal_endpoint_velocity_rmse_mps": 0.11},
            {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.08},
            {"passed": True, "horizontal_endpoint_velocity_rmse_mps": 0.09},
        ]
        with mock.patch.object(
            subject, "generate_motion_candidates", side_effect=[motion_source, motion_source]
        ), mock.patch.object(subject, "load_pose_oracles", return_value=([], [])), mock.patch.object(
            subject, "load_static_config", return_value=([], 1.0, (0.0, 0.0, 0.0), IDENTITY_Q, "DICT_4X4_50")
        ), mock.patch.object(
            subject, "score_motion_candidates", side_effect=[motion_score, motion_score]
        ), mock.patch.object(
            subject, "generate_assisted_ca_source", side_effect=[design_ca_source, held_ca_source]
        ) as ca_gen, mock.patch.object(subject, "load_deck_truth", return_value=[]), mock.patch.object(
            subject, "score_joint_ca_source", side_effect=ca_scores
        ):
            result = subject.evaluate(Path("design"), Path("held"))
        self.assertEqual(result["design"]["selected_window_s"], 0.20)
        self.assertEqual(result["held_out"]["selected_window_s"], 0.20)
        self.assertEqual(ca_gen.call_args_list[1].args, (Path("held"), (0.20,)))

    def test_cli_exposes_no_tuning_flags(self) -> None:
        source = inspect.getsource(subject.main)
        for forbidden in ("motion-window", "window-s", "gain", "bias", "smooth", "offset"):
            self.assertNotIn(forbidden, source)


if __name__ == "__main__":
    unittest.main()
