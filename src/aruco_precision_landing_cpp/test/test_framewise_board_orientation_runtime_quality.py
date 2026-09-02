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

import diagnose_framewise_board_orientation_runtime_quality as subject  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402


def make_frame(
    time_s: float = 1.0,
    *,
    image_scale: float = 1.0,
    normal_tilt_rad: float = 0.0,
    corner_count: int = 8,
) -> joint.CornerFrame:
    camera_matrix = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
    distortion = np.zeros((5, 1))
    base_object = np.array(
        [
            [-0.2, 0.1, 0.0],
            [0.0, 0.1, 0.0],
            [0.0, -0.1, 0.0],
            [-0.2, -0.1, 0.0],
            [0.0, 0.1, 0.0],
            [0.2, 0.1, 0.0],
            [0.2, -0.1, 0.0],
            [0.0, -0.1, 0.0],
            [-0.1, 0.2, 0.0],
            [0.1, 0.2, 0.0],
            [0.1, 0.0, 0.0],
            [-0.1, 0.0, 0.0],
        ],
        dtype=np.float64,
    )
    object_points = base_object[:corner_count]
    rotation_camera_deck = joint.so3_exp((np.pi + normal_tilt_rad, 0.0, 0.0))
    translation_camera_deck = np.array([0.0, 0.0, 5.0])
    rvec, _ = cv2.Rodrigues(rotation_camera_deck)
    image_points, _ = cv2.projectPoints(
        object_points,
        rvec,
        translation_camera_deck.reshape(3, 1),
        camera_matrix,
        distortion,
    )
    image_points = image_points.reshape(-1, 2)
    if image_scale != 1.0:
        center = np.array([320.0, 240.0])
        image_points = center + image_scale * (image_points - center)
    rotation_ned_camera = np.eye(3)
    init_position = translation_camera_deck.copy()
    init_rotation = rotation_camera_deck.copy()
    return joint.CornerFrame(
        time_s,
        camera_matrix,
        distortion,
        np.zeros(3),
        rotation_ned_camera,
        object_points,
        image_points,
        init_position,
        init_rotation,
    )


def clone_frame(
    frame: joint.CornerFrame,
    *,
    init_position_ned: np.ndarray | None = None,
    init_rotation_ned_deck: np.ndarray | None = None,
    image_points_px: np.ndarray | None = None,
) -> joint.CornerFrame:
    return joint.CornerFrame(
        frame.sample_time_s,
        frame.camera_matrix,
        frame.distortion,
        frame.camera_position_ned,
        frame.rotation_ned_camera,
        frame.object_points_deck,
        frame.image_points_px if image_points_px is None else image_points_px,
        frame.init_position_ned if init_position_ned is None else init_position_ned,
        frame.init_rotation_ned_deck if init_rotation_ned_deck is None else init_rotation_ned_deck,
    )


def gate_score(
    *,
    coverage: float = 1.0,
    pooled_auc: float | None = 0.9,
    evaluable: int = 5,
    worst: float | None = 0.8,
) -> dict[str, object]:
    return {
        "coverage": coverage,
        "pooled_auc": pooled_auc,
        "evaluable_block_count": evaluable,
        "worst_block_auc": worst,
    }


class FramewiseBoardOrientationRuntimeQualityTest(unittest.TestCase):
    def test_duplicate_frame_deduplication(self) -> None:
        frame = make_frame()
        families = {"p0_windows": [type("W", (), {"frames": (frame, frame)})(), type("W", (), {"frames": (frame, frame)})()]}
        unique, duplicate_count, mismatch_count = subject.collect_unique_historical_frames(families)
        self.assertEqual(len(unique), 1)
        self.assertEqual(duplicate_count, 1)
        self.assertEqual(mismatch_count, 0)

    def test_duplicate_mismatch_is_detected(self) -> None:
        first = make_frame()
        second = make_frame(image_scale=1.01)
        families = {"p0_windows": [type("W", (), {"frames": (first, first)})(), type("W", (), {"frames": (second, second)})()]}
        _unique, _duplicate_count, mismatch_count = subject.collect_unique_historical_frames(families)
        self.assertEqual(mismatch_count, 1)

    def test_duplicate_relative_position_within_existing_tolerance_passes(self) -> None:
        first = make_frame()
        second = clone_frame(
            first,
            init_position_ned=first.init_position_ned
            + np.array([0.5 * subject.RELATIVE_INIT_POSITION_TOLERANCE_M, 0.0, 0.0]),
        )
        self.assertTrue(subject._frames_equal(first, second))

    def test_duplicate_relative_position_above_existing_tolerance_fails(self) -> None:
        first = make_frame()
        second = clone_frame(
            first,
            init_position_ned=first.init_position_ned
            + np.array([2.0 * subject.RELATIVE_INIT_POSITION_TOLERANCE_M, 0.0, 0.0]),
        )
        self.assertFalse(subject._frames_equal(first, second))

    def test_duplicate_relative_rotation_within_existing_tolerance_passes(self) -> None:
        first = make_frame()
        second = clone_frame(
            first,
            init_rotation_ned_deck=joint.so3_exp(
                (0.5 * subject.RELATIVE_INIT_ROTATION_TOLERANCE_RAD, 0.0, 0.0)
            )
            @ first.init_rotation_ned_deck,
        )
        self.assertTrue(subject._frames_equal(first, second))

    def test_duplicate_relative_rotation_above_existing_tolerance_fails(self) -> None:
        first = make_frame()
        second = clone_frame(
            first,
            init_rotation_ned_deck=joint.so3_exp(
                (2.0 * subject.RELATIVE_INIT_ROTATION_TOLERANCE_RAD, 0.0, 0.0)
            )
            @ first.init_rotation_ned_deck,
        )
        self.assertFalse(subject._frames_equal(first, second))

    def test_duplicate_raw_image_point_mismatch_still_fails(self) -> None:
        first = make_frame()
        second = clone_frame(first, image_points_px=first.image_points_px + np.array([1.0e-9, 0.0]))
        self.assertFalse(subject._frames_equal(first, second))

    def test_reprojection_feature_is_zero_for_exact_projection(self) -> None:
        value = subject._reprojection_feature(make_frame())
        self.assertIsNotNone(value)
        self.assertLess(float(value), 1e-9)

    def test_reprojection_feature_increases_after_pixel_perturbation(self) -> None:
        frame = make_frame()
        perturbed = joint.CornerFrame(
            frame.sample_time_s,
            frame.camera_matrix,
            frame.distortion,
            frame.camera_position_ned,
            frame.rotation_ned_camera,
            frame.object_points_deck,
            frame.image_points_px + np.array([1.0, 0.0]),
            frame.init_position_ned,
            frame.init_rotation_ned_deck,
        )
        self.assertGreater(float(subject._reprojection_feature(perturbed)), float(subject._reprojection_feature(frame)))

    def test_fronto_parallel_risk_direction(self) -> None:
        fronto = subject._fronto_parallel_feature(make_frame(normal_tilt_rad=0.0))
        tilted = subject._fronto_parallel_feature(make_frame(normal_tilt_rad=0.3))
        self.assertIsNotNone(fronto)
        self.assertIsNotNone(tilted)
        self.assertGreater(float(fronto), float(tilted))

    def test_ippe_ambiguity_gap_sign_and_availability(self) -> None:
        self.assertAlmostEqual(float(subject._ambiguity_risk_from_rmses([0.4, 0.6])), -0.2)
        self.assertGreater(
            float(subject._ambiguity_risk_from_rmses([0.4, 0.41])),
            float(subject._ambiguity_risk_from_rmses([0.4, 0.8])),
        )
        self.assertIsNone(subject._ambiguity_risk_from_rmses([0.4]))

    def test_inverse_corner_spread_risk_direction(self) -> None:
        narrow = subject._inverse_corner_spread_feature(make_frame(image_scale=0.5))
        wide = subject._inverse_corner_spread_feature(make_frame(image_scale=1.5))
        self.assertIsNotNone(narrow)
        self.assertIsNotNone(wide)
        self.assertGreater(float(narrow), float(wide))

    def test_marker_scarcity_and_invalid_corner_count(self) -> None:
        self.assertEqual(subject._marker_scarcity_feature(make_frame(corner_count=8)), -2.0)
        self.assertEqual(subject._marker_scarcity_feature(make_frame(corner_count=12)), -3.0)
        invalid = make_frame(corner_count=9)
        self.assertIsNone(subject._marker_scarcity_feature(invalid))

    def test_runtime_feature_generation_has_no_gt_dependency(self) -> None:
        text = inspect.getsource(subject.runtime_feature_row)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("_physical_visual_rotation", text)
        self.assertNotIn("_physical_orientation_error", text)

    def test_frozen_tail_label_threshold_is_exact(self) -> None:
        rows = [subject.RuntimeFeatureRow(float(index), {name: float(index) for name in subject.FEATURE_PRECEDENCE}) for index in range(3)]
        errors = [subject.FROZEN_ERROR_TAIL_RAD - 1e-12, subject.FROZEN_ERROR_TAIL_RAD, subject.FROZEN_ERROR_TAIL_RAD + 1e-12]
        labels = np.asarray(errors) >= subject.FROZEN_ERROR_TAIL_RAD
        self.assertEqual(labels.tolist(), [False, True, True])
        scored = subject.score_features(rows, errors)
        self.assertIn("reprojection_rmse_px", scored)

    def test_auc_perfect_ordering(self) -> None:
        self.assertAlmostEqual(float(subject.roc_auc([False, False, True, True], [0.0, 1.0, 2.0, 3.0])), 1.0)

    def test_auc_reversed_ordering(self) -> None:
        self.assertAlmostEqual(float(subject.roc_auc([False, False, True, True], [3.0, 2.0, 1.0, 0.0])), 0.0)

    def test_auc_ties(self) -> None:
        self.assertAlmostEqual(float(subject.roc_auc([False, True], [1.0, 1.0])), 0.5)

    def test_chronological_five_block_split_is_deterministic(self) -> None:
        first = subject.chronological_blocks(12)
        second = subject.chronological_blocks(12)
        self.assertEqual(len(first), 5)
        self.assertEqual([block.tolist() for block in first], [block.tolist() for block in second])
        self.assertEqual(sum(len(block) for block in first), 12)
        self.assertTrue(all(np.all(np.diff(block) == 1) for block in first if len(block) > 1))

    def test_discrimination_gate_coverage_boundary(self) -> None:
        self.assertTrue(subject.discrimination_gate(gate_score(coverage=subject.FEATURE_COVERAGE_GATE)))
        self.assertFalse(subject.discrimination_gate(gate_score(coverage=subject.FEATURE_COVERAGE_GATE - 1e-4)))

    def test_discrimination_gate_pooled_auc_boundary(self) -> None:
        self.assertTrue(subject.discrimination_gate(gate_score(pooled_auc=subject.POOLED_AUC_GATE)))
        self.assertFalse(subject.discrimination_gate(gate_score(pooled_auc=subject.POOLED_AUC_GATE - 1e-4)))

    def test_discrimination_gate_worst_block_boundary(self) -> None:
        self.assertTrue(subject.discrimination_gate(gate_score(worst=subject.WORST_BLOCK_AUC_GATE)))
        self.assertFalse(subject.discrimination_gate(gate_score(worst=subject.WORST_BLOCK_AUC_GATE - 1e-4)))
        self.assertFalse(subject.discrimination_gate(gate_score(evaluable=4)))

    def test_fixed_feature_precedence_selects_first_supported(self) -> None:
        scores = {name: gate_score(pooled_auc=0.5, worst=0.5) for name in subject.FEATURE_PRECEDENCE}
        scores["fronto_parallel_score"] = gate_score()
        scores["ippe_ambiguity_risk"] = gate_score()
        self.assertEqual(subject.select_supported_feature(scores), "fronto_parallel_score")

    def test_no_supported_feature_classification(self) -> None:
        self.assertEqual(subject.classify(True, None), subject.NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, "reprojection_rmse_px"), subject.SUPPORTED)
        self.assertEqual(subject.classify(False, "reprojection_rmse_px"), subject.PROVENANCE_MISMATCH)

    def test_runtime_failure_stops_before_gt(self) -> None:
        families = {
            "eligible_runtime_window_count": 0,
            "vi0_origin_count": 0,
            "p0_windows": [],
            "g2_windows": [],
            "vi0_windows": [],
        }
        with (
            mock.patch.object(subject.vi0, "runtime_families", return_value=families),
            mock.patch.object(subject.vi0, "predecessor_provenance_pass", return_value=False),
            mock.patch.object(subject.parent, "load_pose_oracles") as gt_loader,
        ):
            result = subject.evaluate(Path("design"))
        self.assertEqual(result["conclusion"], subject.PROVENANCE_MISMATCH)
        gt_loader.assert_not_called()

    def test_cli_has_no_heldout_or_ca_solver_dependency(self) -> None:
        text = inspect.getsource(subject)
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)
        self.assertNotIn("solve_runtime_windows", text)


if __name__ == "__main__":
    unittest.main()
