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

import diagnose_corrected_pose_camera_twist_reference_point_consistency as subject  # noqa: E402


class CorrectedPoseCameraTwistReferencePointConsistencyTest(unittest.TestCase):
    def test_rigid_point_velocity_shift_identity_attitude(self) -> None:
        value = subject.shift_point_velocity(
            np.array([1.0, 2.0, 3.0]),
            np.eye(3),
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 0.0, -0.24]),
        )
        np.testing.assert_allclose(value, np.array([1.0, 2.24, 3.0]), atol=1.0e-12)

    def test_body_then_camera_equals_direct_model_to_camera(self) -> None:
        rotation = np.eye(3)
        velocity_o = np.array([0.2, -0.3, 0.4])
        omega = np.array([0.4, -0.2, 0.1])
        body = subject.shift_point_velocity(velocity_o, rotation, omega, subject.BODY_ORIGIN_SHIFT_FRD_M)
        camera_via_body = subject.shift_point_velocity(body, rotation, omega, subject.CAMERA_TRANSLATION_FRD_M)
        camera_direct = subject.shift_point_velocity(velocity_o, rotation, omega, subject.MODEL_TO_CAMERA_FRD_M)
        np.testing.assert_allclose(camera_via_body, camera_direct, atol=1.0e-12)

    def test_nonlevel_attitude_rotates_cross_term(self) -> None:
        rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        value = subject.shift_point_velocity(
            np.zeros(3), rotation, np.array([1.0, 0.0, 0.0]), subject.BODY_ORIGIN_SHIFT_FRD_M
        )
        np.testing.assert_allclose(value, np.array([-0.24, 0.0, 0.0]), atol=1.0e-12)

    def test_physical_and_material_gates(self) -> None:
        self.assertTrue(subject.physical_consistency_pass(0.04, 0.07))
        self.assertFalse(subject.physical_consistency_pass(0.06, 0.07))
        self.assertTrue(subject.material_recovery_pass(0.04, 0.10))
        self.assertFalse(subject.material_recovery_pass(0.06, 0.10))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True), subject.HYPOTHESIS_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True, False, False), subject.NOT_DOWNSTREAM_DOMINANT)
        self.assertEqual(subject.classify(True, True, True, False), subject.PARTIAL_RECOVERY)
        self.assertEqual(subject.classify(True, True, True, True), subject.DOMINANT_REPAIRED)


if __name__ == "__main__":
    unittest.main()
