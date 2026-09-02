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

import diagnose_velocity_assisted_ca_attitude_anchor_history_oracle as subject  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402


def frame(time_s: float, rotation: np.ndarray) -> joint.CornerFrame:
    return joint.CornerFrame(
        time_s,
        np.eye(3),
        np.zeros((5, 1)),
        np.array([1.0, 2.0, 3.0]),
        rotation,
        np.zeros((8, 3)),
        np.arange(16, dtype=np.float64).reshape(8, 2),
        np.array([4.0, 5.0, 6.0]),
        joint.so3_exp((0.15, -0.05, 0.08)),
    )


def sample_window() -> tuple[subject.RuntimeWindow, tuple[np.ndarray, ...]]:
    production = (
        joint.so3_exp((0.11, -0.07, 0.03)),
        joint.so3_exp((0.18, 0.05, -0.09)),
        joint.so3_exp((0.25, -0.04, 0.13)),
    )
    truth = (
        joint.so3_exp((-0.03, 0.12, 0.08)),
        joint.so3_exp((0.09, 0.19, -0.04)),
        joint.so3_exp((0.14, 0.02, 0.21)),
    )
    item = subject.RuntimeWindow(1.0, tuple(frame(t, r) for t, r in zip((0.90, 0.95, 1.0), production)))
    return item, truth


class AttitudeAnchorHistoryOracleTest(unittest.TestCase):
    def test_b0_generator_has_no_gt_dependency(self) -> None:
        text = inspect.getsource(subject.generate_b0_runtime_windows)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("GroundTruth", text)

    def test_h1_preserves_current_production_anchor(self) -> None:
        item, truth = sample_window()
        h1 = subject.make_h1_history_relative_oracle_window(item, truth)
        np.testing.assert_allclose(h1.frames[-1].rotation_ned_camera, item.frames[-1].rotation_ned_camera, atol=1e-12)

    def test_h1_matches_gt_relative_history(self) -> None:
        item, truth = sample_window()
        h1 = subject.make_h1_history_relative_oracle_window(item, truth)
        for changed, gt in zip(h1.frames, truth):
            actual = changed.rotation_ned_camera.T @ h1.frames[-1].rotation_ned_camera
            expected = gt.T @ truth[-1]
            np.testing.assert_allclose(actual, expected, atol=1e-12)

    def test_c1_matches_gt_current_anchor(self) -> None:
        item, truth = sample_window()
        c1 = subject.make_c1_current_anchor_oracle_window(item, truth)
        np.testing.assert_allclose(c1.frames[-1].rotation_ned_camera, truth[-1], atol=1e-12)

    def test_c1_preserves_production_relative_history(self) -> None:
        item, truth = sample_window()
        c1 = subject.make_c1_current_anchor_oracle_window(item, truth)
        for original, changed in zip(item.frames, c1.frames):
            actual = changed.rotation_ned_camera.T @ c1.frames[-1].rotation_ned_camera
            expected = original.rotation_ned_camera.T @ item.frames[-1].rotation_ned_camera
            np.testing.assert_allclose(actual, expected, atol=1e-12)

    def test_a1_is_gt_attitude(self) -> None:
        item, truth = sample_window()
        a1 = subject.make_a1_full_attitude_oracle_window(item, truth)
        for changed, gt in zip(a1.frames, truth):
            np.testing.assert_allclose(changed.rotation_ned_camera, gt, atol=1e-12)

    def test_all_branches_preserve_nonattitude_channels_and_relative_seed(self) -> None:
        item, truth = sample_window()
        for changed_window in (
            subject.make_h1_history_relative_oracle_window(item, truth),
            subject.make_c1_current_anchor_oracle_window(item, truth),
            subject.make_a1_full_attitude_oracle_window(item, truth),
        ):
            for original, changed in zip(item.frames, changed_window.frames):
                np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
                np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
                original_position, original_rotation = subject.camera_relative_init(original)
                changed_position, changed_rotation = subject.camera_relative_init(changed)
                np.testing.assert_allclose(changed_position, original_position, atol=1e-12)
                np.testing.assert_allclose(changed_rotation, original_rotation, atol=1e-12)

    def test_rotation_geodesic_metric(self) -> None:
        angle = 0.23
        self.assertAlmostEqual(
            subject.rotation_geodesic_error(np.eye(3), joint.so3_exp((0.0, 0.0, angle))),
            angle,
            places=12,
        )

    def test_invariant_gate_passes_synthetic_exact_construction(self) -> None:
        item, truth = sample_window()
        variants = {
            "B0": [item],
            "H1": [subject.make_h1_history_relative_oracle_window(item, truth)],
            "C1": [subject.make_c1_current_anchor_oracle_window(item, truth)],
            "A1": [subject.make_a1_full_attitude_oracle_window(item, truth)],
            "gt_rotations_by_origin": [truth],
            "common_origin_count": 980,
            "gt_support_missing_origin_count": 0,
            "gt_support_missing_frame_count": 0,
        }
        score = subject.branch_invariant_score(variants)
        self.assertTrue(score["passed"], score)

    def test_invariant_tolerance_boundary(self) -> None:
        self.assertLessEqual(0.0, subject.ROTATION_INVARIANT_TOLERANCE_RAD)
        self.assertGreater(subject.ROTATION_INVARIANT_TOLERANCE_RAD, 0.0)

    def test_a1_reproduction_boundary(self) -> None:
        base = {
            "horizontal_endpoint_velocity_rmse_mps": subject.A1_EXPECTED_RMSE_MPS,
            "horizontal_endpoint_velocity_p95_mps": subject.A1_EXPECTED_P95_MPS,
            "passed": True,
        }
        self.assertTrue(subject.a1_reproduction_pass(base))
        edge = dict(base)
        edge["horizontal_endpoint_velocity_rmse_mps"] += subject.A1_REPRODUCTION_TOLERANCE_MPS
        self.assertTrue(subject.a1_reproduction_pass(edge))
        outside = dict(base)
        outside["horizontal_endpoint_velocity_rmse_mps"] += subject.A1_REPRODUCTION_TOLERANCE_MPS + 1e-5
        self.assertFalse(subject.a1_reproduction_pass(outside))

    def test_all_classification_outcomes(self) -> None:
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(False, True, True, True, True), subject.BASELINE_MISMATCH)
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(True, False, True, True, True), subject.CONSTRUCTION_MISMATCH)
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(True, True, False, True, True), subject.POSITIVE_CONTROL_MISMATCH)
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(True, True, True, True, False), subject.HISTORY_DOMINANT)
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(True, True, True, False, True), subject.CURRENT_ANCHOR_DOMINANT)
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(True, True, True, True, True), subject.BOTH_RECOVER)
        self.assertEqual(subject.classify_attitude_anchor_history_oracle(True, True, True, False, False), subject.INTERACTION_REQUIRED)

    def test_positive_control_mismatch_precedes_branch_result(self) -> None:
        self.assertEqual(
            subject.classify_attitude_anchor_history_oracle(True, True, False, True, False),
            subject.POSITIVE_CONTROL_MISMATCH,
        )

    def test_baseline_mismatch_stops_before_pose_oracle_loader(self) -> None:
        runtime = {
            "episode": "design",
            "eligible_origin_count": 1,
            "runtime_window_count": 0,
            "window_insufficient_count": 1,
            "camera_trajectory_unavailable_count": 0,
            "velocity_provenance": {},
            "windows": [],
        }
        score = {"horizontal_endpoint_velocity_rmse_mps": 99.0}
        with mock.patch.object(subject, "generate_b0_runtime_windows", return_value=runtime), mock.patch.object(
            subject, "solve_runtime_windows", return_value=([], 0)
        ), mock.patch.object(subject, "load_deck_truth", return_value=[]), mock.patch.object(
            subject, "score_branch", return_value=score
        ), mock.patch.object(subject, "load_pose_oracles") as loader:
            result = subject.evaluate(Path("design"), max_workers=1)
        self.assertEqual(result["conclusion"], subject.BASELINE_MISMATCH)
        loader.assert_not_called()

    def test_cli_has_no_heldout_or_rigid_dataset_reference(self) -> None:
        text = (SCRIPTS / "diagnose_velocity_assisted_ca_attitude_anchor_history_oracle.py").read_text(encoding="utf-8")
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
