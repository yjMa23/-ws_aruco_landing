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

import diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor as subject  # noqa: E402


class CurrentAnchorRelativeMotionReanchorDiagnosisTest(unittest.TestCase):
    def test_rigid_transform_inverse_and_compose(self) -> None:
        rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        translation = np.array([1.0, 2.0, 3.0])
        inverse = subject.invert_transform(subject.RigidTransform(rotation, translation))
        identity = subject.compose_transform(subject.RigidTransform(rotation, translation), inverse)
        np.testing.assert_allclose(identity.rotation, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(identity.translation, np.zeros(3), atol=1e-12)

    def test_deck_relative_mapping_moves_current_point_to_previous_camera(self) -> None:
        identity = np.eye(3)
        mapping = subject.current_to_previous_deck_relative_mapping(
            previous_camera_position_ned=np.zeros(3),
            previous_rotation_ned_camera=identity,
            previous_deck_position_ned=np.zeros(3),
            previous_rotation_ned_deck=identity,
            current_camera_position_ned=np.zeros(3),
            current_rotation_ned_camera=identity,
            current_deck_position_ned=np.array([1.0, 0.0, 0.0]),
            current_rotation_ned_deck=identity,
        )
        previous_point = subject.apply_transform(mapping, np.array([3.0, 0.0, 2.0]))
        np.testing.assert_allclose(previous_point, np.array([2.0, 0.0, 2.0]), atol=1e-12)

    def test_reanchored_endpoints_preserve_current_anchor(self) -> None:
        mapping = subject.RigidTransform(np.eye(3), np.array([-0.1, 0.0, 0.0]))
        current_point = np.array([0.2, -0.1, 2.0])
        endpoints = subject.build_reanchored_endpoints(current_point, mapping)
        expected_current = np.array([0.1, -0.05])
        np.testing.assert_allclose(endpoints.current_normalized, expected_current, atol=1e-12)
        np.testing.assert_allclose(endpoints.previous_normalized, np.array([0.05, -0.05]), atol=1e-12)

    def test_reanchor_material_gate(self) -> None:
        self.assertTrue(subject.reanchor_material_recovery_pass(0.30, 0.50))
        self.assertFalse(subject.reanchor_material_recovery_pass(0.41, 0.50))
        self.assertFalse(subject.reanchor_material_recovery_pass(0.39, 0.45))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True, True), subject.SOURCE_INSUFFICIENT)
        self.assertEqual(subject.classify(True, True, False, True, True), subject.ABSOLUTE_POSITIVE_CONTROL_FAILED)
        self.assertEqual(subject.classify(True, True, True, False, True), subject.RELATIVE_MOTION_MODEL_FAILED)
        self.assertEqual(subject.classify(True, True, True, True, True), subject.ABSOLUTE_ALIGNMENT_BIAS_MATERIAL)
        self.assertEqual(subject.classify(True, True, True, True, False), subject.ABSOLUTE_ALIGNMENT_BIAS_NOT_MATERIAL)


if __name__ == "__main__":
    unittest.main()
