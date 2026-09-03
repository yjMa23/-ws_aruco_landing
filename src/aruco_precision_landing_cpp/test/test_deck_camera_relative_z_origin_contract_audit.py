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

import diagnose_deck_camera_relative_z_origin_contract as subject  # noqa: E402
from diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor import RigidTransform  # noqa: E402


class DeckCameraRelativeZOriginContractAuditTest(unittest.TestCase):
    def test_camera_origin_from_body_pose(self) -> None:
        position = np.array([1.0, 2.0, 3.0])
        rotation = np.eye(3)
        camera = subject.camera_origin(position, rotation, np.array([0.0, 0.0, 0.14]))
        np.testing.assert_allclose(camera, np.array([1.0, 2.0, 3.14]))

    def test_relative_z_error(self) -> None:
        gt = RigidTransform(np.eye(3), np.array([0.0, 0.0, 4.75]))
        pnp = RigidTransform(np.eye(3), np.array([0.0, 0.0, 5.00]))
        self.assertAlmostEqual(subject.relative_z_error(gt, pnp), -0.25)

    def test_uav_origin_material_gate(self) -> None:
        self.assertTrue(subject.uav_origin_material_pass(0.24, 0.02, 0.245))
        self.assertFalse(subject.uav_origin_material_pass(0.10, 0.02, 0.245))
        self.assertFalse(subject.uav_origin_material_pass(0.24, 0.10, 0.245))

    def test_board_plane_material_gate(self) -> None:
        self.assertTrue(subject.board_plane_material_pass(0.05))
        self.assertFalse(subject.board_plane_material_pass(0.002))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, False), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, False), subject.SOURCE_INSUFFICIENT)
        self.assertEqual(subject.classify(True, True, True, True), subject.UAV_ORIGIN_DOMINANT)
        self.assertEqual(subject.classify(True, True, False, True), subject.BOARD_PLANE_DOMINANT)
        self.assertEqual(subject.classify(True, True, False, False), subject.UNRESOLVED)


if __name__ == "__main__":
    unittest.main()
