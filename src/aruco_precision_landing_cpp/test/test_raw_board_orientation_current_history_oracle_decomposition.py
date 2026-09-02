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
import evaluate_raw_board_orientation_current_history_oracle_decomposition as subject  # noqa: E402
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as parent  # noqa: E402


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


def synthetic_window() -> tuple[parent.RuntimeWindow, list[np.ndarray], list[np.ndarray], list[np.ndarray]]:
    times = [0.0, 0.05, 0.10, 0.15]
    current_time = times[-1]
    current_camera = joint.so3_exp((0.2, -0.1, 0.15))
    current_visual = joint.so3_exp((-0.1, 0.05, 0.2))
    deck_omega = np.array([0.1, -0.04, 0.08])
    camera_vectors = [
        np.array([0.03, -0.02, 0.01]),
        np.array([-0.02, 0.04, 0.03]),
        np.array([0.01, 0.02, -0.03]),
    ]
    frames = []
    ideal_visual = []
    camera_relatives = []
    for index, time_s in enumerate(times):
        dt_s = current_time - time_s
        deck_relative = joint.so3_exp(deck_omega * dt_s)
        camera_relative = np.eye(3) if index == len(times) - 1 else joint.so3_exp(camera_vectors[index])
        if index < len(times) - 1:
            camera_relatives.append(camera_relative)
        visual = camera_relative @ current_visual @ deck_relative.T
        camera_rotation = current_camera @ joint.so3_exp((0.02 * dt_s, -0.01 * dt_s, 0.015 * dt_s))
        frames.append(frame(time_s, camera_rotation, visual))
        ideal_visual.append(visual)
    frames[-1] = frame(current_time, current_camera, current_visual)
    ideal_visual[-1] = current_visual
    raw_visual = [rotation @ joint.so3_exp((0.02, -0.01, 0.01)) for rotation in ideal_visual]
    return parent.RuntimeWindow(current_time, tuple(frames)), raw_visual, ideal_visual, camera_relatives


def summary(rmse: float, p95: float | None = None) -> dict[str, float]:
    return {
        "count": 1,
        "mean": rmse,
        "rmse": rmse,
        "p50": rmse,
        "p95": rmse if p95 is None else p95,
        "max": rmse,
    }


def branch_score(rmse: float, oldest: float, p95: float | None = None) -> dict[str, object]:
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


def source_score() -> dict[str, object]:
    return {
        "vi0_pooled_relative_rotation_error_rad": summary(subject.FROZEN_B0_POOLED_RMSE_RAD, 0.0075),
        "vi0_oldest_relative_rotation_error_rad": summary(subject.FROZEN_B0_OLDEST_RMSE_RAD),
    }


class RawBoardOrientationCurrentHistoryOracleDecompositionTest(unittest.TestCase):
    def test_c0_changes_only_current_visual_factor(self) -> None:
        _window, raw, ideal, _camera = synthetic_window()
        mixed = subject._mixed_visual_rotations(raw, ideal, ideal_current=True, ideal_history=False)
        self.assertIsNotNone(mixed)
        for actual, expected in zip(mixed[:-1], raw[:-1]):
            np.testing.assert_array_equal(actual, expected)
        np.testing.assert_array_equal(mixed[-1], ideal[-1])

    def test_h0_changes_only_historical_visual_factors(self) -> None:
        _window, raw, ideal, _camera = synthetic_window()
        mixed = subject._mixed_visual_rotations(raw, ideal, ideal_current=False, ideal_history=True)
        self.assertIsNotNone(mixed)
        for actual, expected in zip(mixed[:-1], ideal[:-1]):
            np.testing.assert_array_equal(actual, expected)
        np.testing.assert_array_equal(mixed[-1], raw[-1])

    def test_a0_changes_both_and_matches_all_ideal_branch(self) -> None:
        window, raw, ideal, camera = synthetic_window()
        mixed = subject._mixed_visual_rotations(raw, ideal, ideal_current=True, ideal_history=True)
        self.assertIsNotNone(mixed)
        actual = parent.build_fitted_branch(window, mixed, camera)
        expected = parent.build_fitted_branch(window, ideal, camera)
        self.assertIsNotNone(actual)
        self.assertIsNotNone(expected)
        for actual_frame, expected_frame in zip(actual.window.frames, expected.window.frames):
            np.testing.assert_allclose(actual_frame.rotation_ned_camera, expected_frame.rotation_ned_camera, atol=1e-12)

    def test_current_production_camera_anchor_is_preserved(self) -> None:
        window, raw, ideal, camera = synthetic_window()
        mixed = subject._mixed_visual_rotations(raw, ideal, ideal_current=True, ideal_history=True)
        built = parent.build_fitted_branch(window, mixed, camera)
        self.assertIsNotNone(built)
        np.testing.assert_array_equal(built.window.frames[-1].rotation_ned_camera, window.frames[-1].rotation_ned_camera)

    def test_nonattitude_inputs_are_preserved(self) -> None:
        window, raw, ideal, camera = synthetic_window()
        mixed = subject._mixed_visual_rotations(raw, ideal, ideal_current=False, ideal_history=True)
        built = parent.build_fitted_branch(window, mixed, camera)
        self.assertIsNotNone(built)
        for original, changed in zip(window.frames, built.window.frames):
            np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
            original_pos, original_rot = oracle.camera_relative_init(original)
            changed_pos, changed_rot = oracle.camera_relative_init(changed)
            np.testing.assert_allclose(changed_pos, original_pos, atol=1e-12)
            np.testing.assert_allclose(changed_rot, original_rot, atol=1e-12)

    def test_improper_visual_factor_fails_closed(self) -> None:
        _window, raw, ideal, _camera = synthetic_window()
        bad = list(ideal)
        bad[0] = np.diag([1.0, 1.0, -1.0])
        self.assertIsNone(subject._mixed_visual_rotations(raw, bad, ideal_current=False, ideal_history=True))

    def test_length_mismatch_fails_closed(self) -> None:
        _window, raw, ideal, _camera = synthetic_window()
        self.assertIsNone(subject._mixed_visual_rotations(raw[:-1], ideal, ideal_current=True, ideal_history=True))

    def test_positive_control_exact_boundary(self) -> None:
        passing = branch_score(
            subject.FROZEN_A0_POOLED_RMSE_RAD,
            subject.FROZEN_A0_OLDEST_RMSE_RAD,
            0.006,
        )
        self.assertTrue(subject.positive_control_pass(passing, source_score()))
        failing = branch_score(
            subject.FROZEN_A0_POOLED_RMSE_RAD + 2.0 * subject.PREDECESSOR_TOLERANCE_RAD,
            subject.FROZEN_A0_OLDEST_RMSE_RAD,
            0.006,
        )
        self.assertFalse(subject.positive_control_pass(failing, source_score()))

    def test_c0_material_boundary(self) -> None:
        passing = branch_score(
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_POOLED_RMSE_RAD,
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_OLDEST_RMSE_RAD,
            0.0075,
        )
        self.assertTrue(subject.material_recovery_pass(passing, source_score()))

    def test_h0_material_boundary(self) -> None:
        failing = branch_score(
            subject.FROZEN_B0_POOLED_RMSE_RAD,
            subject.FROZEN_B0_OLDEST_RMSE_RAD,
            0.0075,
        )
        self.assertFalse(subject.material_recovery_pass(failing, source_score()))

    def test_classification_precedence_and_all_material_combinations(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, True, True, False), subject.CURRENT_DOMINANT)
        self.assertEqual(subject.classify(True, True, False, True), subject.HISTORY_DOMINANT)
        self.assertEqual(subject.classify(True, True, True, True), subject.BOTH_MATERIAL)
        self.assertEqual(subject.classify(True, True, False, False), subject.INTERACTION_LIMITED)

    def test_missing_gt_support_fails_closed(self) -> None:
        window, _raw, _ideal, _camera = synthetic_window()
        factors = parent._gt_rotation_factors(window, [], [], (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        self.assertIsNone(factors)

    def test_runtime_predecessor_failure_stops_before_ground_truth(self) -> None:
        families = {"p0_windows": [], "g2_windows": [], "vi0_windows": []}
        with (
            mock.patch.object(subject.vi0, "runtime_families", return_value=families),
            mock.patch.object(subject.vi0, "predecessor_provenance_pass", return_value=False),
            mock.patch.object(subject.parent, "load_pose_oracles") as gt_loader,
        ):
            result = subject.evaluate(Path("design"))
        self.assertEqual(result["conclusion"], subject.PROVENANCE_MISMATCH)
        gt_loader.assert_not_called()

    def test_evaluator_has_no_ca_solver_dependency(self) -> None:
        text = inspect.getsource(subject)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("solve_joint", text)

    def test_cli_has_no_heldout_or_rigid_path(self) -> None:
        text = (SCRIPTS / "evaluate_raw_board_orientation_current_history_oracle_decomposition.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
