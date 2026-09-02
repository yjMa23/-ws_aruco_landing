#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
import sys
import unittest
from unittest import mock

import cv2
import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import evaluate_causal_multiframe_board_orientation_estimator as subject  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402


def synthetic_window(noise_rad: float = 0.0, translation_z: float = 5.0):
    omega = np.array([0.12, -0.05, 0.04])
    times = [0.00, 0.05, 0.10, 0.15]
    current_time = times[-1]
    k = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
    d = np.zeros((5, 1))
    points = np.array([
        [-0.25, 0.18, 0.0], [-0.02, 0.18, 0.0], [-0.02, -0.18, 0.0], [-0.25, -0.18, 0.0],
        [0.02, 0.18, 0.0], [0.25, 0.18, 0.0], [0.25, -0.18, 0.0], [0.02, -0.18, 0.0],
    ])
    current_deck = joint.so3_exp((np.pi, 0.06, -0.03))
    translation = np.array([0.05, -0.02, translation_z])
    frames = []
    truth = []
    for index, time_s in enumerate(times):
        tau = time_s - current_time
        camera_rotation = joint.so3_exp((0.01 * tau, -0.015 * tau, 0.008 * tau))
        deck_rotation = joint.so3_exp(omega * tau) @ current_deck
        visual = camera_rotation.T @ deck_rotation
        truth.append(visual)
        rvec, _ = cv2.Rodrigues(visual)
        pixels, _ = cv2.projectPoints(points, rvec, translation.reshape(3, 1), k, d)
        init_visual = visual
        if noise_rad > 0.0 and index < len(times) - 1:
            axis = np.array([1.0, -0.4, 0.2])
            axis /= np.linalg.norm(axis)
            init_visual = visual @ joint.so3_exp(axis * noise_rad * (1.0 if index % 2 == 0 else -1.0))
        frames.append(joint.CornerFrame(
            time_s, k, d, np.zeros(3), camera_rotation, points, pixels.reshape(-1, 2),
            camera_rotation @ translation, camera_rotation @ init_visual,
        ))
    return frames, truth, omega


def summary(rmse: float, p95: float | None = None):
    value = rmse if p95 is None else p95
    return {"count": 1, "mean": rmse, "rmse": rmse, "p50": rmse, "p95": value, "max": value}


def branch_score(rmse: float, oldest: float, p95: float):
    return {
        "valid_origin_count": subject.FROZEN_B0_ORIGINS,
        "gt_missing_origin_count": 0,
        "pooled_relative_rotation_error_rad": summary(rmse, p95),
        "oldest_relative_rotation_error_rad": summary(oldest),
        "current_anchor_mismatch_rad": summary(0.0),
        "camera_position_mutation_count": 0,
        "raw_pixel_mutation_count": 0,
        "camera_relative_init_mutation_count": 0,
    }


class CausalMultiframeBoardOrientationEstimatorTest(unittest.TestCase):
    def test_constant_rate_recovery(self):
        frames, _truth, omega = synthetic_window()
        candidate = subject.solve_orientation_window(frames)
        self.assertIsNotNone(candidate)
        np.testing.assert_allclose(candidate.omega_ned_radps, omega, atol=2e-5)

    def test_endpoint_anchor_exact(self):
        frames, _truth, _omega = synthetic_window()
        candidate = subject.solve_orientation_window(frames)
        raw_endpoint = subject.camera_relative_init(frames[-1])[1]
        self.assertLessEqual(
            subject.parent.rotation_geodesic(candidate.visual_rotations[-1], raw_endpoint),
            subject.ENDPOINT_ANCHOR_TOLERANCE_RAD,
        )

    def test_historical_orientation_noise_reduced(self):
        frames, truth, _omega = synthetic_window(noise_rad=0.02)
        candidate = subject.solve_orientation_window(frames)
        raw_errors = []
        candidate_errors = []
        for frame, expected, predicted in zip(frames[:-1], truth[:-1], candidate.visual_rotations[:-1]):
            raw_errors.append(subject.parent.rotation_geodesic(subject.camera_relative_init(frame)[1], expected))
            candidate_errors.append(subject.parent.rotation_geodesic(predicted, expected))
        self.assertLess(np.mean(candidate_errors), 0.1 * np.mean(raw_errors))

    def test_raw_translation_preserved(self):
        frames, _truth, _omega = synthetic_window()
        candidate = subject.solve_orientation_window(frames)
        for frame, stored in zip(frames, candidate.raw_translations_camera_deck):
            np.testing.assert_array_equal(stored, subject.camera_relative_init(frame)[0])

    def test_optimizer_has_no_g2_dependency(self):
        text = inspect.getsource(subject.orientation_reprojection_residual) + inspect.getsource(subject.solve_orientation_window)
        self.assertNotIn("g2", text.lower())

    def test_negative_depth_fails_closed(self):
        frames, _truth, _omega = synthetic_window(translation_z=-1.0)
        self.assertIsNone(subject.solve_orientation_window(frames))

    def test_insufficient_evidence_fails_closed(self):
        frames, _truth, _omega = synthetic_window()
        self.assertIsNone(subject.solve_orientation_window(frames[:2]))

    def test_raw_predecessor_gate(self):
        passing = {
            "raw_historical_sample_count": subject.FROZEN_RAW_BOARD_SAMPLE_COUNT,
            "raw_historical_orientation_error_rad": summary(subject.FROZEN_RAW_BOARD_RMSE_RAD, subject.FROZEN_RAW_BOARD_P95_RAD),
        }
        self.assertTrue(subject.raw_board_predecessor_pass(passing))
        passing["raw_historical_orientation_error_rad"] = summary(subject.FROZEN_RAW_BOARD_RMSE_RAD + 2e-10, subject.FROZEN_RAW_BOARD_P95_RAD)
        self.assertFalse(subject.raw_board_predecessor_pass(passing))

    def test_board_material_gate(self):
        score = {
            "candidate_origin_count": subject.FROZEN_B0_ORIGINS,
            "gt_missing_origin_count": 0,
            "raw_translation_mutation_count": 0,
            "endpoint_visual_mismatch_rad": summary(0.0),
            "candidate_historical_orientation_error_rad": summary(
                subject.MATERIAL_RATIO_GATE * subject.FROZEN_RAW_BOARD_RMSE_RAD,
                subject.FROZEN_RAW_BOARD_P95_RAD,
            ),
        }
        self.assertTrue(subject.board_source_gate(score, subject.FROZEN_B0_ORIGINS))
        score["candidate_historical_orientation_error_rad"] = summary(subject.FROZEN_RAW_BOARD_RMSE_RAD, subject.FROZEN_RAW_BOARD_P95_RAD)
        self.assertFalse(subject.board_source_gate(score, subject.FROZEN_B0_ORIGINS))

    def test_vi0_material_gate(self):
        baseline = {
            "vi0_pooled_relative_rotation_error_rad": summary(subject.FROZEN_B0_POOLED_RMSE_RAD, 0.0076),
            "vi0_oldest_relative_rotation_error_rad": summary(subject.FROZEN_B0_OLDEST_RMSE_RAD),
        }
        passing = branch_score(
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_POOLED_RMSE_RAD,
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_OLDEST_RMSE_RAD,
            0.0076,
        )
        self.assertTrue(subject.vi0_recovery_gate(passing, baseline, subject.FROZEN_B0_ORIGINS))

    def test_stability_gate_boundary(self):
        self.assertTrue(subject.stability_gate(5, subject.WORST_BLOCK_RATIO_GATE))
        self.assertFalse(subject.stability_gate(5, subject.WORST_BLOCK_RATIO_GATE + 1e-4))
        self.assertFalse(subject.stability_gate(4, 0.5))

    def test_classification(self):
        self.assertEqual(subject.classify_design(False, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify_design(True, False), subject.DESIGN_NOT_SUPPORTED)
        self.assertEqual(subject.classify_design(True, True), subject.DESIGN_SUPPORTED)
        self.assertEqual(subject.classify_final(subject.DESIGN_SUPPORTED, True), subject.SUPPORTED_DOWNSTREAM)

    def test_design_failure_blocks_heldout(self):
        with mock.patch.object(subject, "evaluate_episode", return_value={"conclusion": subject.DESIGN_NOT_SUPPORTED}) as evaluator:
            result = subject.evaluate(Path("design"), Path("heldout"))
        self.assertFalse(result["held_out_accessed"])
        self.assertEqual(evaluator.call_count, 1)

    def test_heldout_uses_same_evaluator(self):
        design = {"conclusion": subject.DESIGN_SUPPORTED}
        heldout = {"conclusion": subject.DESIGN_SUPPORTED, "provenance_pass": True, "design_gate_pass": True}
        with mock.patch.object(subject, "evaluate_episode", side_effect=[design, heldout]) as evaluator:
            result = subject.evaluate(Path("design"), Path("heldout"))
        self.assertTrue(result["held_out_accessed"])
        self.assertEqual(result["conclusion"], subject.SUPPORTED_DOWNSTREAM)
        self.assertEqual(evaluator.call_count, 2)

    def test_runtime_source_contract_failure_fails_closed_before_gt(self):
        source = {"candidates": [], "candidate_origin_count": 0}
        with (
            mock.patch.object(subject, "generate_orientation_source", return_value=source),
            mock.patch.object(subject.vi0, "runtime_families", side_effect=RuntimeError("missing sensor_combined")),
            mock.patch.object(subject.parent, "load_pose_oracles") as gt_loader,
        ):
            result = subject.evaluate_episode(Path("heldout"), require_frozen_design_predecessor=False)
        self.assertFalse(result["provenance_pass"])
        self.assertFalse(result["design_gate_pass"])
        self.assertEqual(result["conclusion"], subject.PROVENANCE_MISMATCH)
        self.assertIn("missing sensor_combined", result["runtime_source_error"])
        gt_loader.assert_not_called()

    def test_heldout_provenance_failure_closes_promotion(self):
        design = {"conclusion": subject.DESIGN_SUPPORTED}
        heldout = {"conclusion": subject.PROVENANCE_MISMATCH, "provenance_pass": False, "design_gate_pass": False}
        with mock.patch.object(subject, "evaluate_episode", side_effect=[design, heldout]):
            result = subject.evaluate(Path("design"), Path("heldout"))
        self.assertTrue(result["held_out_accessed"])
        self.assertEqual(result["conclusion"], subject.HELDOUT_NOT_SUPPORTED)

    def test_no_downstream_ca_solver_dependency(self):
        self.assertNotIn("solve_runtime_windows", inspect.getsource(subject))


if __name__ == "__main__":
    unittest.main()
