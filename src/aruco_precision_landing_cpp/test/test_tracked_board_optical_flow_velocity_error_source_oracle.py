#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as subject  # noqa: E402


class TrackedBoardOpticalFlowVelocityErrorSourceOracleTest(unittest.TestCase):
    def test_baseline_provenance_requires_exact_frozen_values(self) -> None:
        self.assertTrue(
            subject.baseline_provenance_pass(
                subject.BASELINE_ORIGIN_COUNT,
                subject.BASELINE_RMSE_MPS,
                subject.BASELINE_P95_MPS,
                subject.BASELINE_BEST_LAG_S,
            )
        )
        self.assertFalse(
            subject.baseline_provenance_pass(
                subject.BASELINE_ORIGIN_COUNT - 1,
                subject.BASELINE_RMSE_MPS,
                subject.BASELINE_P95_MPS,
                subject.BASELINE_BEST_LAG_S,
            )
        )

    def test_material_gate_boundaries_pass(self) -> None:
        self.assertTrue(
            subject.material_recovery_pass(
                coverage_ratio=subject.MIN_ORACLE_COVERAGE_RATIO,
                rmse_ratio=subject.MAX_RMSE_RATIO,
                p95_mps=subject.BASELINE_P95_MPS,
                best_lag_s=subject.MAX_ABS_BEST_LAG_S,
                worst_block_rmse_mps=subject.MAX_WORST_BLOCK_RMSE_MPS,
            )
        )

    def test_m0_sanity_boundaries_pass(self) -> None:
        self.assertTrue(
            subject.m0_sanity_pass(
                rmse_mps=subject.M0_MAX_RMSE_MPS,
                p95_mps=subject.M0_MAX_P95_MPS,
                best_lag_s=subject.MAX_ABS_BEST_LAG_S,
            )
        )

    def test_classification_precedence(self) -> None:
        self.assertEqual(
            subject.classify(False, True, False, False, False),
            subject.PROVENANCE_MISMATCH,
        )
        self.assertEqual(
            subject.classify(True, False, True, False, False),
            subject.MODEL_INCONSISTENT,
        )
        self.assertEqual(subject.classify(True, True, True, False, False), subject.TRACK_DOMINANT)
        self.assertEqual(subject.classify(True, True, False, True, False), subject.CAMERA_DOMINANT)
        self.assertEqual(subject.classify(True, True, False, False, True), subject.PNP_DOMINANT)
        self.assertEqual(subject.classify(True, True, True, True, False), subject.MULTICHANNEL)
        self.assertEqual(subject.classify(True, True, False, False, False), subject.NO_SINGLE_DOMINANT)

    def test_physical_geometry_reanchor_is_invariant_to_gt_global_origin(self) -> None:
        points = [np.array([10.2, -4.8, 5.1]), np.array([9.7, -5.3, 5.0])]
        origin = np.array([10.0, -5.0, 5.0])
        physical_camera = np.array([8.0, -6.0, 1.0])
        runtime_camera = np.array([1.0, 2.0, 3.0])
        anchored_points, anchored_origin = subject.reanchor_physical_geometry_to_runtime_camera(
            points,
            origin,
            physical_camera,
            np.eye(3),
            runtime_camera,
            np.eye(3),
        )
        offset = np.array([100.0, -50.0, 20.0])
        shifted_points, shifted_origin = subject.reanchor_physical_geometry_to_runtime_camera(
            [point + offset for point in points],
            origin + offset,
            physical_camera + offset,
            np.eye(3),
            runtime_camera,
            np.eye(3),
        )
        for first, second in zip(anchored_points, shifted_points):
            np.testing.assert_allclose(first, second, atol=1e-12)
        np.testing.assert_allclose(anchored_origin, shifted_origin, atol=1e-12)

    def test_same_track_identity_object_point_is_deterministic(self) -> None:
        calibration = subject.BoardCalibration(4, 0.5, (0.78, 0.78, 0.002), (0.0, 0.0, 0.0))
        point = subject.object_point_for_identity(4, 2, [calibration])
        self.assertIsNotNone(point)
        self.assertAlmostEqual(float(point[2]), 0.002)
        self.assertIsNone(subject.object_point_for_identity(5, 0, [calibration]))
        self.assertIsNone(subject.object_point_for_identity(4, 4, [calibration]))


if __name__ == "__main__":
    unittest.main()
