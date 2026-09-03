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

import qualify_offline_gt_pose_origin_alignment_oracle as subject  # noqa: E402
from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose  # noqa: E402


class OfflineGtPoseOriginAlignmentOracleTest(unittest.TestCase):
    def test_aligns_level_native_origin_to_base_link(self) -> None:
        pose = GroundTruthPose(1.0, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))
        aligned = subject.align_native_pose_origin(pose)
        np.testing.assert_allclose(aligned.position_ned, np.array([1.0, 2.0, 2.76]), atol=1.0e-12)
        self.assertEqual(aligned.orientation_wxyz, pose.orientation_wxyz)

    def test_rotates_body_origin_shift_with_attitude(self) -> None:
        half = np.sqrt(0.5)
        pose = GroundTruthPose(1.0, (0.0, 0.0, 0.0), (half, half, 0.0, 0.0))
        aligned = subject.align_native_pose_origin(pose)
        np.testing.assert_allclose(aligned.position_ned, np.array([0.0, 0.24, 0.0]), atol=1.0e-12)

    def test_alignment_contract_gate(self) -> None:
        self.assertTrue(subject.alignment_contract_pass(1.0, 0.03, 0.005, 0.001, 0.20))
        self.assertFalse(subject.alignment_contract_pass(0.98, 0.03, 0.005, 0.001, 0.20))
        self.assertFalse(subject.alignment_contract_pass(1.0, 0.06, 0.005, 0.001, 0.20))
        self.assertFalse(subject.alignment_contract_pass(1.0, 0.03, 0.02, 0.001, 0.20))
        self.assertFalse(subject.alignment_contract_pass(1.0, 0.03, 0.005, 0.003, 0.20))
        self.assertFalse(subject.alignment_contract_pass(1.0, 0.03, 0.005, 0.001, 0.30))

    def test_absolute_quality_gate(self) -> None:
        self.assertTrue(subject.absolute_quality_pass({"rms_px": 0.8, "p95_px": 1.5, "worst_block_rms_px": 1.2}))
        self.assertFalse(subject.absolute_quality_pass({"rms_px": 1.1, "p95_px": 1.5, "worst_block_rms_px": 1.2}))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True), subject.ALIGNMENT_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True, False, True), subject.ABSOLUTE_NOT_QUALIFIED)
        self.assertEqual(subject.classify(True, True, True, False), subject.DOWNSTREAM_LIMITED)
        self.assertEqual(subject.classify(True, True, True, True), subject.ORACLE_REQUALIFIED)


if __name__ == "__main__":
    unittest.main()
