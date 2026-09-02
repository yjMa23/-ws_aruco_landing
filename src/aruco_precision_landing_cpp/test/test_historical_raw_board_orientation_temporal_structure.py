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

import diagnose_historical_raw_board_orientation_temporal_structure as subject  # noqa: E402
import diagnose_joint_visual_twist_error_source_oracle as oracle  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as parent  # noqa: E402


def make_visuals(residual_vectors: list[np.ndarray]) -> tuple[list[np.ndarray], list[np.ndarray]]:
    ideals = [
        joint.so3_exp((0.05 + 0.01 * index, -0.03 + 0.005 * index, 0.02 - 0.004 * index))
        for index in range(len(residual_vectors))
    ]
    raw = [ideal @ joint.so3_exp(residual) for ideal, residual in zip(ideals, residual_vectors)]
    return raw, ideals


def make_frame(time_s: float, visual_rotation: np.ndarray) -> joint.CornerFrame:
    camera_rotation = joint.so3_exp((0.2, -0.1, 0.15))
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


def summary(rmse: float, p95: float | None = None) -> dict[str, float]:
    return {
        "count": 1,
        "mean": rmse,
        "rmse": rmse,
        "p50": rmse,
        "p95": rmse if p95 is None else p95,
        "max": rmse,
    }


def branch_score(rmse: float, oldest: float, p95: float = 0.006) -> dict[str, object]:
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
        "vi0_pooled_relative_rotation_error_rad": summary(subject.FROZEN_B0_POOLED_RMSE_RAD, 0.007573324201347708),
        "vi0_oldest_relative_rotation_error_rad": summary(subject.FROZEN_B0_OLDEST_RMSE_RAD),
    }


class HistoricalRawBoardOrientationTemporalStructureTest(unittest.TestCase):
    def test_identical_orientation_has_zero_residual(self) -> None:
        rotation = joint.so3_exp((0.1, -0.2, 0.05))
        residual = subject.orientation_residual(rotation, rotation)
        self.assertIsNotNone(residual)
        np.testing.assert_allclose(residual, np.zeros(3), atol=1e-12)

    def test_known_right_multiplicative_residual_is_recovered(self) -> None:
        ideal = joint.so3_exp((0.1, 0.02, -0.04))
        expected = np.array([0.01, -0.02, 0.015])
        raw = ideal @ joint.so3_exp(expected)
        actual = subject.orientation_residual(ideal, raw)
        self.assertIsNotNone(actual)
        np.testing.assert_allclose(actual, expected, atol=1e-10)

    def test_common_bias_oracle_removes_exact_constant_history_and_keeps_current_raw(self) -> None:
        bias = np.array([0.02, -0.01, 0.015])
        current_error = np.array([-0.01, 0.005, 0.004])
        raw, ideal = make_visuals([bias, bias, bias, current_error])
        corrected = subject.common_bias_corrected_visuals(raw, ideal)
        self.assertIsNotNone(corrected)
        for value, expected in zip(corrected[:-1], ideal[:-1]):
            np.testing.assert_allclose(value, expected, atol=1e-10)
        np.testing.assert_array_equal(corrected[-1], raw[-1])

    def test_linear_drift_oracle_removes_exact_linear_history_and_keeps_current_raw(self) -> None:
        times = [0.00, 0.05, 0.10, 0.15]
        ages = [0.15, 0.10, 0.05]
        intercept = np.array([0.005, -0.002, 0.004])
        slope = np.array([0.10, -0.04, 0.02])
        residuals = [intercept + slope * age for age in ages] + [np.array([0.01, 0.0, -0.005])]
        raw, ideal = make_visuals(residuals)
        corrected = subject.linear_drift_corrected_visuals(raw, ideal, times)
        self.assertIsNotNone(corrected)
        for value, expected in zip(corrected[:-1], ideal[:-1]):
            np.testing.assert_allclose(value, expected, atol=1e-10)
        np.testing.assert_array_equal(corrected[-1], raw[-1])

    def test_common_bias_does_not_exactly_remove_nonconstant_history(self) -> None:
        raw, ideal = make_visuals(
            [
                np.array([0.01, 0.0, 0.0]),
                np.array([0.02, 0.0, 0.0]),
                np.array([0.04, 0.0, 0.0]),
                np.zeros(3),
            ]
        )
        corrected = subject.common_bias_corrected_visuals(raw, ideal)
        self.assertIsNotNone(corrected)
        errors = [subject.orientation_residual(expected, value) for value, expected in zip(corrected[:-1], ideal[:-1])]
        self.assertGreater(max(float(np.linalg.norm(value)) for value in errors if value is not None), 1e-4)

    def test_linear_drift_fails_closed_without_distinct_history_times(self) -> None:
        raw, ideal = make_visuals([np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)])
        self.assertIsNone(subject.linear_drift_corrected_visuals(raw, ideal, [0.0, 0.0, 0.0, 0.1]))

    def test_improper_orientation_fails_closed(self) -> None:
        good = np.eye(3)
        bad = np.diag([1.0, 1.0, -1.0])
        self.assertIsNone(subject.orientation_residual(good, bad))

    def test_current_camera_anchor_and_nonattitude_inputs_remain_exact(self) -> None:
        times = [0.00, 0.05, 0.10, 0.15]
        raw, ideal = make_visuals(
            [np.array([0.01, 0.0, 0.0]), np.array([0.02, 0.0, 0.0]), np.array([0.03, 0.0, 0.0]), np.zeros(3)]
        )
        frames = tuple(make_frame(time_s, visual) for time_s, visual in zip(times, raw))
        window = parent.RuntimeWindow(times[-1], frames)
        corrected = subject.linear_drift_corrected_visuals(raw, ideal, times)
        self.assertIsNotNone(corrected)
        camera_relatives = [np.eye(3) for _ in frames[:-1]]
        built = parent.build_fitted_branch(window, corrected, camera_relatives)
        self.assertIsNotNone(built)
        np.testing.assert_array_equal(built.window.frames[-1].rotation_ned_camera, window.frames[-1].rotation_ned_camera)
        for original, changed in zip(window.frames, built.window.frames):
            np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
            original_pos, original_rot = oracle.camera_relative_init(original)
            changed_pos, changed_rot = oracle.camera_relative_init(changed)
            np.testing.assert_allclose(changed_pos, original_pos, atol=1e-12)
            np.testing.assert_allclose(changed_rot, original_rot, atol=1e-12)

    def test_common_differential_energy_for_constant_sequence_is_all_common(self) -> None:
        residual = np.array([0.01, -0.02, 0.005])
        summary_value = subject.residual_structure_summary(
            [(np.array([0.15, 0.10, 0.05]), np.vstack((residual, residual, residual)))]
        )
        self.assertAlmostEqual(float(summary_value["common_energy_fraction"]["mean"]), 1.0, places=12)
        self.assertAlmostEqual(float(summary_value["differential_energy_rad2"]["max"]), 0.0, places=12)

    def test_common_differential_energy_for_zero_mean_sequence_is_differential(self) -> None:
        residuals = np.array([[0.01, 0.0, 0.0], [-0.01, 0.0, 0.0]])
        summary_value = subject.residual_structure_summary([(np.array([0.10, 0.05]), residuals)])
        self.assertAlmostEqual(float(summary_value["common_energy_fraction"]["mean"]), 0.0, places=12)
        self.assertGreater(float(summary_value["differential_energy_rad2"]["mean"]), 0.0)

    def test_adjacent_increment_and_correlation_are_finite(self) -> None:
        residuals = np.array([[0.01, 0.02, 0.03], [0.02, 0.03, 0.04], [0.03, 0.04, 0.05]])
        value = subject.residual_structure_summary([(np.array([0.15, 0.10, 0.05]), residuals)])
        self.assertEqual(value["adjacent_pair_count"], 2)
        self.assertGreater(float(value["adjacent_increment_norm_rad"]["mean"]), 0.0)
        self.assertIsNotNone(value["adjacent_residual_cosine_similarity"]["mean"])

    def test_constant_component_correlation_returns_none_instead_of_nan(self) -> None:
        residuals = np.array([[0.01, 0.0, 0.0], [0.01, 0.0, 0.0], [0.01, 0.0, 0.0]])
        value = subject.residual_structure_summary([(np.array([0.15, 0.10, 0.05]), residuals)])
        self.assertIsNone(value["adjacent_component_lag1_pearson"]["x"])
        self.assertIsNone(value["adjacent_component_lag1_pearson"]["y"])

    def test_h0_positive_control_boundary(self) -> None:
        passing = branch_score(subject.FROZEN_H0_POOLED_RMSE_RAD, subject.FROZEN_H0_OLDEST_RMSE_RAD, 0.0046)
        self.assertTrue(subject.h0_positive_control_pass(passing, source_score()))
        failing = branch_score(
            subject.FROZEN_H0_POOLED_RMSE_RAD + 2.0 * subject.PREDECESSOR_TOLERANCE_RAD,
            subject.FROZEN_H0_OLDEST_RMSE_RAD,
            0.0046,
        )
        self.assertFalse(subject.h0_positive_control_pass(failing, source_score()))

    def test_ocb_material_boundary(self) -> None:
        passing = branch_score(
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_POOLED_RMSE_RAD,
            subject.MATERIAL_RATIO_GATE * subject.FROZEN_B0_OLDEST_RMSE_RAD,
            0.0075,
        )
        self.assertTrue(subject.material_recovery_pass(passing, source_score()))

    def test_old_material_boundary(self) -> None:
        failing = branch_score(subject.FROZEN_B0_POOLED_RMSE_RAD, subject.FROZEN_B0_OLDEST_RMSE_RAD, 0.0075)
        self.assertFalse(subject.material_recovery_pass(failing, source_score()))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, True, True, True), subject.COMMON_MODE_MATERIAL)
        self.assertEqual(subject.classify(True, True, True, False), subject.COMMON_MODE_MATERIAL)
        self.assertEqual(subject.classify(True, True, False, True), subject.LINEAR_DRIFT_MATERIAL)
        self.assertEqual(subject.classify(True, True, False, False), subject.FRAMEWISE_DIFFERENTIAL_DOMINANT)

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

    def test_evaluator_has_no_ca_solver_or_heldout_dependency(self) -> None:
        text = inspect.getsource(subject)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
