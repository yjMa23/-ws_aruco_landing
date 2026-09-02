#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_joint_visual_twist_error_source_oracle as oracle  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as subject  # noqa: E402


def frame(time_s: float, camera_rotation: np.ndarray, visual_rotation: np.ndarray) -> joint.CornerFrame:
    camera_rotation = np.asarray(camera_rotation, dtype=np.float64).reshape(3, 3)
    visual_rotation = np.asarray(visual_rotation, dtype=np.float64).reshape(3, 3)
    return joint.CornerFrame(
        time_s,
        np.eye(3),
        np.zeros((5, 1)),
        np.array([1.0, 2.0, 3.0]),
        camera_rotation,
        np.zeros((8, 3)),
        np.arange(16, dtype=np.float64).reshape(8, 2),
        np.array([4.0, 5.0, 6.0]),
        camera_rotation @ visual_rotation,
    )


def synthetic_window(
    deck_omega: np.ndarray,
    camera_relative_vectors: list[np.ndarray],
) -> tuple[subject.RuntimeWindow, list[np.ndarray], list[np.ndarray], list[np.ndarray]]:
    times = [0.00, 0.05, 0.10, 0.15]
    current_time = times[-1]
    current_camera = joint.so3_exp((0.2, -0.1, 0.15))
    current_visual = joint.so3_exp((-0.1, 0.05, 0.2))
    frames = []
    visuals = []
    camera_relatives = []
    deck_relatives = []
    for index, time_s in enumerate(times):
        dt_s = current_time - time_s
        deck_relative = joint.so3_exp(np.asarray(deck_omega, dtype=np.float64) * dt_s)
        if index == len(times) - 1:
            camera_relative = np.eye(3)
        else:
            camera_relative = joint.so3_exp(camera_relative_vectors[index])
            camera_relatives.append(camera_relative)
            deck_relatives.append(deck_relative)
        visual = camera_relative @ current_visual @ deck_relative.T
        camera_rotation = current_camera @ joint.so3_exp((0.03 * dt_s, -0.02 * dt_s, 0.01 * dt_s))
        frames.append(frame(time_s, camera_rotation, visual))
        visuals.append(visual)
    frames[-1] = frame(current_time, current_camera, current_visual)
    visuals[-1] = current_visual
    return subject.RuntimeWindow(current_time, tuple(frames)), visuals, camera_relatives, deck_relatives


def summary(rmse: float, p95: float | None = None, maximum: float | None = None) -> dict[str, float]:
    return {
        "count": 1,
        "mean": rmse,
        "rmse": rmse,
        "p50": rmse,
        "p95": rmse if p95 is None else p95,
        "max": rmse if maximum is None else maximum,
    }


def branch_score(rmse: float, oldest: float, p95: float | None = None) -> dict[str, object]:
    return {
        "valid_origin_count": 977,
        "gt_missing_origin_count": 0,
        "pooled_relative_rotation_error_rad": summary(rmse, p95),
        "oldest_relative_rotation_error_rad": summary(oldest),
        "current_anchor_mismatch_rad": summary(0.0),
        "camera_position_mutation_count": 0,
        "raw_pixel_mutation_count": 0,
        "camera_relative_init_mutation_count": 0,
    }


def predecessor_score() -> dict[str, object]:
    return {
        "vi0_pooled_relative_rotation_error_rad": summary(subject.FROZEN_B0_POOLED_RMSE_RAD, 0.0075),
        "vi0_oldest_relative_rotation_error_rad": summary(subject.FROZEN_B0_OLDEST_RMSE_RAD),
        "p0_pooled_relative_rotation_error_rad": summary(subject.FROZEN_P0_POOLED_RMSE_RAD, 0.0039),
        "p0_oldest_relative_rotation_error_rad": summary(subject.FROZEN_P0_OLDEST_RMSE_RAD),
    }


class VisualInertialRelativeRotationOracleDecompositionTest(unittest.TestCase):
    def test_constant_rate_fit_exact(self) -> None:
        omega = np.array([0.15, -0.10, 0.20])
        dt = [0.15, 0.10, 0.05]
        observed = [joint.so3_exp(omega * value) for value in dt]
        recovered, residual = subject._fit_constant_deck_rate(dt, observed)
        self.assertIsNotNone(recovered)
        self.assertIsNotNone(residual)
        np.testing.assert_allclose(recovered, omega, atol=1e-8)
        self.assertLess(max(residual), 1e-8)

    def test_fitted_branch_exact_recovery(self) -> None:
        window, visuals, camera_relatives, _deck = synthetic_window(
            np.array([0.15, -0.10, 0.20]),
            [np.array([0.03, -0.02, 0.01]), np.array([-0.02, 0.04, 0.03]), np.array([0.01, 0.02, -0.03])],
        )
        built = subject.build_fitted_branch(window, visuals, camera_relatives)
        self.assertIsNotNone(built)
        for changed, expected in zip(built.window.frames[:-1], camera_relatives):
            actual = changed.rotation_ned_camera.T @ built.window.frames[-1].rotation_ned_camera
            np.testing.assert_allclose(actual, expected, atol=1e-8)

    def test_exact_branch_identity(self) -> None:
        window, visuals, camera_relatives, deck_relatives = synthetic_window(
            np.array([0.12, 0.04, -0.08]),
            [np.array([0.02, 0.01, 0.0]), np.array([0.01, -0.03, 0.02]), np.array([0.0, 0.02, 0.01])],
        )
        built = subject.build_exact_branch(window, visuals, deck_relatives)
        self.assertIsNotNone(built)
        for changed, expected in zip(built.frames[:-1], camera_relatives):
            actual = changed.rotation_ned_camera.T @ built.frames[-1].rotation_ned_camera
            np.testing.assert_allclose(actual, expected, atol=1e-12)

    def test_g0_style_exact_camera_factor_removes_inertial_perturbation(self) -> None:
        window, visuals, camera_relatives, _deck = synthetic_window(
            np.array([0.10, -0.03, 0.05]),
            [np.array([0.02, -0.01, 0.03]), np.array([0.01, 0.02, -0.02]), np.array([-0.01, 0.01, 0.02])],
        )
        perturbed = [rotation @ joint.so3_exp((0.02, -0.01, 0.015)) for rotation in camera_relatives]
        exact = subject.build_fitted_branch(window, visuals, camera_relatives)
        noisy = subject.build_fitted_branch(window, visuals, perturbed)
        self.assertIsNotNone(exact)
        self.assertIsNotNone(noisy)
        exact_error = sum(
            subject.rotation_geodesic(frame.rotation_ned_camera.T @ exact.window.frames[-1].rotation_ned_camera, expected)
            for frame, expected in zip(exact.window.frames[:-1], camera_relatives)
        )
        noisy_error = sum(
            subject.rotation_geodesic(frame.rotation_ned_camera.T @ noisy.window.frames[-1].rotation_ned_camera, expected)
            for frame, expected in zip(noisy.window.frames[:-1], camera_relatives)
        )
        self.assertLess(exact_error, noisy_error)

    def test_v0_style_ideal_visual_factor_removes_orientation_perturbation(self) -> None:
        window, visuals, camera_relatives, _deck = synthetic_window(
            np.array([0.08, 0.04, -0.03]),
            [np.array([0.03, 0.0, 0.01]), np.array([-0.01, 0.02, 0.02]), np.array([0.01, -0.02, 0.01])],
        )
        noisy_visuals = [rotation @ joint.so3_exp((0.03, -0.02, 0.01)) for rotation in visuals[:-1]] + [visuals[-1]]
        exact = subject.build_fitted_branch(window, visuals, camera_relatives)
        noisy = subject.build_fitted_branch(window, noisy_visuals, camera_relatives)
        self.assertIsNotNone(exact)
        self.assertIsNotNone(noisy)
        exact_error = sum(
            subject.rotation_geodesic(frame.rotation_ned_camera.T @ exact.window.frames[-1].rotation_ned_camera, expected)
            for frame, expected in zip(exact.window.frames[:-1], camera_relatives)
        )
        noisy_error = sum(
            subject.rotation_geodesic(frame.rotation_ned_camera.T @ noisy.window.frames[-1].rotation_ned_camera, expected)
            for frame, expected in zip(noisy.window.frames[:-1], camera_relatives)
        )
        self.assertLess(exact_error, noisy_error)

    def test_nonconstant_deck_motion_leaves_model_residual(self) -> None:
        dt = [0.15, 0.10, 0.05]
        observed = [
            joint.so3_exp((0.03, 0.0, 0.0)),
            joint.so3_exp((0.01, 0.02, 0.0)),
            joint.so3_exp((0.0, 0.0, 0.03)),
        ]
        _omega, residual = subject._fit_constant_deck_rate(dt, observed)
        self.assertIsNotNone(residual)
        self.assertGreater(max(residual), 1e-3)

    def test_current_anchor_and_nonattitude_inputs_preserved(self) -> None:
        window, visuals, camera_relatives, _deck = synthetic_window(
            np.zeros(3),
            [np.array([0.01, 0.0, 0.0]), np.array([0.0, 0.02, 0.0]), np.array([0.0, 0.0, 0.01])],
        )
        built = subject.build_fitted_branch(window, visuals, camera_relatives)
        self.assertIsNotNone(built)
        np.testing.assert_array_equal(built.window.frames[-1].rotation_ned_camera, window.frames[-1].rotation_ned_camera)
        for original, changed in zip(window.frames, built.window.frames):
            np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
            original_pos, original_rot = oracle.camera_relative_init(original)
            changed_pos, changed_rot = oracle.camera_relative_init(changed)
            np.testing.assert_allclose(changed_pos, original_pos, atol=1e-12)
            np.testing.assert_allclose(changed_rot, original_rot, atol=1e-12)

    def test_improper_rotation_fails_closed(self) -> None:
        window, visuals, camera_relatives, _deck = synthetic_window(
            np.zeros(3),
            [np.zeros(3), np.zeros(3), np.zeros(3)],
        )
        bad = list(visuals)
        bad[0] = np.diag([1.0, 1.0, -1.0])
        self.assertIsNone(subject.build_fitted_branch(window, bad, camera_relatives))

    def test_s0_sanity_gate_boundary(self) -> None:
        passing = branch_score(subject.S0_SANITY_GATE_RAD, subject.S0_SANITY_GATE_RAD)
        self.assertTrue(subject.s0_sanity_pass(passing, 977))
        failing = branch_score(subject.S0_SANITY_GATE_RAD * 1.01, subject.S0_SANITY_GATE_RAD)
        self.assertFalse(subject.s0_sanity_pass(failing, 977))

    def test_model_headroom_gate_boundary(self) -> None:
        p0 = predecessor_score()
        passing = branch_score(
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_P0_POOLED_RMSE_RAD,
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_P0_OLDEST_RMSE_RAD,
            0.0039,
        )
        self.assertTrue(subject.model_headroom_pass(passing, p0))
        failing = branch_score(subject.FROZEN_P0_POOLED_RMSE_RAD, subject.FROZEN_P0_OLDEST_RMSE_RAD, 0.0039)
        self.assertFalse(subject.model_headroom_pass(failing, p0))

    def test_material_recovery_gate_boundary(self) -> None:
        b0 = predecessor_score()
        passing = branch_score(
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_POOLED_RMSE_RAD,
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_OLDEST_RMSE_RAD,
            0.0075,
        )
        self.assertTrue(subject.material_recovery_pass(passing, b0))
        failing = branch_score(subject.FROZEN_B0_POOLED_RMSE_RAD, subject.FROZEN_B0_OLDEST_RMSE_RAD, 0.0075)
        self.assertFalse(subject.material_recovery_pass(failing, b0))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, False, False, False, False), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True, True), subject.GEOMETRY_INCONSISTENT)
        self.assertEqual(subject.classify(True, True, False, True, True), subject.MODEL_LIMITED)
        self.assertEqual(subject.classify(True, True, True, True, False), subject.G2_DOMINANT)
        self.assertEqual(subject.classify(True, True, True, False, True), subject.VISUAL_DOMINANT)
        self.assertEqual(subject.classify(True, True, True, True, True), subject.BOTH_MATERIAL)
        self.assertEqual(subject.classify(True, True, True, False, False), subject.DISTRIBUTED)

    def test_missing_gt_support_fails_closed(self) -> None:
        window, _visuals, _camera, _deck = synthetic_window(
            np.zeros(3),
            [np.zeros(3), np.zeros(3), np.zeros(3)],
        )
        factors = subject._gt_rotation_factors(window, [], [], (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        self.assertIsNone(factors)

    def test_runtime_failure_stops_before_ground_truth(self) -> None:
        families = {"p0_windows": [], "g2_windows": [], "vi0_windows": []}
        with (
            mock.patch.object(subject.vi0, "runtime_families", return_value=families),
            mock.patch.object(subject.vi0, "predecessor_provenance_pass", return_value=False),
            mock.patch.object(subject, "load_pose_oracles") as gt_loader,
        ):
            result = subject.evaluate(Path("design"))
        self.assertEqual(result["conclusion"], subject.PROVENANCE_MISMATCH)
        gt_loader.assert_not_called()

    def test_evaluator_has_no_downstream_ca_solver_dependency(self) -> None:
        text = inspect.getsource(subject)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("score_branch(", text)

    def test_cli_has_no_heldout_or_rigid_path(self) -> None:
        text = (SCRIPTS / "evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
