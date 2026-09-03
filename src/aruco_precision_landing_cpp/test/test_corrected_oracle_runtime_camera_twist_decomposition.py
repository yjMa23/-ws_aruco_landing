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

import diagnose_corrected_oracle_runtime_camera_twist_decomposition as subject  # noqa: E402
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant  # noqa: E402


class CorrectedOracleRuntimeCameraTwistDecompositionTest(unittest.TestCase):
    def setUp(self) -> None:
        self.runtime = instant.CameraTwist(
            np.eye(3), np.array([1.0, 2.0, 3.0]), np.array([0.1, 0.2, 0.3])
        )
        rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        self.physical = instant.CameraTwist(
            rotation, np.array([4.0, 5.0, 6.0]), np.array([0.4, 0.5, 0.6])
        )

    def test_build_twist_branches(self) -> None:
        branches = subject.build_twist_branches(self.runtime, self.physical)
        np.testing.assert_allclose(branches["L0"].camera_velocity_ned_mps, self.physical.camera_velocity_ned_mps)
        np.testing.assert_allclose(branches["L0"].angular_velocity_camera_radps, self.runtime.angular_velocity_camera_radps)
        np.testing.assert_allclose(branches["A0"].angular_velocity_camera_radps, self.physical.angular_velocity_camera_radps)
        np.testing.assert_allclose(branches["R0"].rotation_ned_camera, self.physical.rotation_ned_camera)
        np.testing.assert_allclose(branches["C0"].camera_velocity_ned_mps, self.physical.camera_velocity_ned_mps)
        np.testing.assert_allclose(branches["C0"].angular_velocity_camera_radps, self.physical.angular_velocity_camera_radps)
        np.testing.assert_allclose(branches["C0"].rotation_ned_camera, self.physical.rotation_ned_camera)

    def test_material_gate(self) -> None:
        self.assertTrue(subject.material_recovery_pass(0.08, 0.11))
        self.assertFalse(subject.material_recovery_pass(0.095, 0.11))
        self.assertFalse(subject.material_recovery_pass(0.07, 0.08))

    def test_absolute_gate(self) -> None:
        score = {
            "horizontal_velocity_rmse_mps": 0.09,
            "horizontal_velocity_p95_mps": 0.18,
            "worst_block_rmse_mps": 0.11,
            "best_lag_s": 0.05,
        }
        self.assertTrue(subject.absolute_quality_pass(score, 1.0, 0))
        score["horizontal_velocity_p95_mps"] = 0.21
        self.assertFalse(subject.absolute_quality_pass(score, 1.0, 0))

    def test_classification_single_and_pair_precedence(self) -> None:
        empty = {name: False for name in subject.BRANCH_NAMES}
        single = dict(empty)
        single["L0"] = True
        self.assertEqual(subject.classify(True, single), subject.LINEAR_DOMINANT)
        multiple = dict(single)
        multiple["A0"] = True
        self.assertEqual(subject.classify(True, multiple), subject.MULTIPLE_SINGLE_CHANNELS)
        pair = dict(empty)
        pair["LA0"] = True
        self.assertEqual(subject.classify(True, pair), subject.LINEAR_ANGULAR_INTERACTION)
        full = dict(empty)
        full["C0"] = True
        self.assertEqual(subject.classify(True, full), subject.THREE_WAY_INTERACTION)
        self.assertEqual(subject.classify(False, full), subject.PROVENANCE_MISMATCH)

    def test_full_physical_tuple_identity(self) -> None:
        branches = subject.build_twist_branches(self.runtime, self.physical)
        full = branches["C0"]
        np.testing.assert_allclose(full.rotation_ned_camera, self.physical.rotation_ned_camera)
        np.testing.assert_allclose(full.camera_velocity_ned_mps, self.physical.camera_velocity_ned_mps)
        np.testing.assert_allclose(full.angular_velocity_camera_radps, self.physical.angular_velocity_camera_radps)


if __name__ == "__main__":
    unittest.main()
