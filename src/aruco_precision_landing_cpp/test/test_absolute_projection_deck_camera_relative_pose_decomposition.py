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

import diagnose_absolute_projection_deck_camera_relative_pose_decomposition as subject  # noqa: E402
from diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor import RigidTransform  # noqa: E402


class AbsoluteProjectionDeckCameraRelativePoseDecompositionTest(unittest.TestCase):
    def test_branch_rotation_translation_selection(self) -> None:
        gt = RigidTransform(np.eye(3), np.array([1.0, 2.0, 3.0]))
        pnp_rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        pnp = RigidTransform(pnp_rotation, np.array([4.0, 5.0, 6.0]))
        branches = subject.build_relative_pose_branches(gt, pnp)
        np.testing.assert_allclose(branches["G0"].rotation, gt.rotation)
        np.testing.assert_allclose(branches["G0"].translation, gt.translation)
        np.testing.assert_allclose(branches["R0"].rotation, pnp.rotation)
        np.testing.assert_allclose(branches["R0"].translation, gt.translation)
        np.testing.assert_allclose(branches["T0"].rotation, gt.rotation)
        np.testing.assert_allclose(branches["T0"].translation, pnp.translation)
        np.testing.assert_allclose(branches["P0"].rotation, pnp.rotation)
        np.testing.assert_allclose(branches["P0"].translation, pnp.translation)

    def test_project_board_corner(self) -> None:
        transform = RigidTransform(np.eye(3), np.array([0.0, 0.0, 2.0]))
        projected = subject.project_board_corner_normalized(transform, np.array([0.2, -0.1, 0.0]))
        np.testing.assert_allclose(projected, np.array([0.1, -0.05]), atol=1e-12)

    def test_material_recovery_gate(self) -> None:
        self.assertTrue(subject.material_recovery_pass(5.0, 7.5))
        self.assertFalse(subject.material_recovery_pass(6.1, 7.5))
        self.assertFalse(subject.material_recovery_pass(5.5, 6.4))

    def test_positive_control_gate(self) -> None:
        self.assertTrue(subject.positive_control_pass({"rms_px": 0.5, "p95_px": 1.0, "blocks": 5, "worst_block_rms_px": 0.8}))
        self.assertFalse(subject.positive_control_pass({"rms_px": 1.1, "p95_px": 1.0, "blocks": 5, "worst_block_rms_px": 0.8}))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, False, False), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, False, False), subject.POSITIVE_CONTROL_FAILED)
        self.assertEqual(subject.classify(True, True, True, False), subject.ROTATION_DOMINANT)
        self.assertEqual(subject.classify(True, True, False, True), subject.TRANSLATION_DOMINANT)
        self.assertEqual(subject.classify(True, True, True, True), subject.BOTH_INDEPENDENT)
        self.assertEqual(subject.classify(True, True, False, False), subject.RELATIVE_POSE_INTERACTION)


if __name__ == "__main__":
    unittest.main()
