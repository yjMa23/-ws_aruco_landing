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

import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as subject  # noqa: E402
from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose  # noqa: E402
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp  # noqa: E402


class InstantaneousCameraTwistResidualOracleTest(unittest.TestCase):
    def test_so3_log_inverts_small_rotation(self) -> None:
        vector = np.array([0.03, -0.02, 0.04])
        recovered = subject.so3_log(so3_exp(vector))
        np.testing.assert_allclose(recovered, vector, atol=1e-12)

    def test_physical_camera_twist_recovers_constant_translation_and_yaw_rate(self) -> None:
        lower = GroundTruthPose(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        theta = 0.02
        upper_q = (math.cos(theta / 2.0), 0.0, 0.0, math.sin(theta / 2.0))
        upper = GroundTruthPose(0.02, (0.02, -0.04, 0.01), upper_q)
        query_theta = 0.01
        query_q = (math.cos(query_theta / 2.0), 0.0, 0.0, math.sin(query_theta / 2.0))
        query = GroundTruthPose(0.01, (0.01, -0.02, 0.005), query_q)
        twist = subject.physical_camera_twist_from_pose_triplet(
            lower,
            query,
            upper,
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        self.assertIsNotNone(twist)
        np.testing.assert_allclose(twist.camera_velocity_ned_mps, (1.0, -2.0, 0.5), atol=1e-10)
        np.testing.assert_allclose(twist.angular_velocity_camera_radps, (0.0, 0.0, 1.0), atol=1e-10)

    def test_physical_twist_rejects_wide_bracket(self) -> None:
        lower = GroundTruthPose(0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        query = GroundTruthPose(0.02, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        upper = GroundTruthPose(0.04, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        self.assertIsNone(
            subject.physical_camera_twist_from_pose_triplet(
                lower, query, upper, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
            )
        )

    def test_material_gate_boundaries_pass(self) -> None:
        self.assertTrue(
            subject.material_recovery_pass(
                coverage_ratio=0.99,
                rmse_ratio=0.80,
                rmse_mps=0.09,
                p95_mps=0.18,
                best_lag_s=0.05,
                worst_block_rmse_mps=0.11,
            )
        )

    def test_i0_sanity_boundaries_pass(self) -> None:
        self.assertTrue(
            subject.i0_sanity_pass(
                coverage_ratio=0.99,
                rmse_mps=0.03,
                p95_mps=0.06,
                best_lag_s=-0.05,
                worst_block_rmse_mps=0.05,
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
        self.assertEqual(
            subject.classify(True, True, True, False, False),
            subject.LINEAR_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, False, True, False),
            subject.ANGULAR_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, False, False, True),
            subject.FLOW_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, True, False),
            subject.MULTICHANNEL,
        )
        self.assertEqual(
            subject.classify(True, True, False, False, False),
            subject.NO_SINGLE_DOMINANT,
        )


if __name__ == "__main__":
    unittest.main()
