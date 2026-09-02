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

import diagnose_tracked_board_optical_flow_camera_motion_subchannel_oracle as subject  # noqa: E402


class CameraMotionSubchannelOracleTest(unittest.TestCase):
    def test_translation_reanchor_uses_only_relative_displacement(self) -> None:
        runtime_current = np.array([10.0, -4.0, 2.0])
        gt_previous = np.array([100.0, 200.0, -3.0])
        gt_current = np.array([100.3, 199.8, -2.9])
        previous = subject.reanchor_physical_translation_displacement(
            runtime_current, gt_previous, gt_current
        )
        np.testing.assert_allclose(previous, [9.7, -3.8, 1.9], atol=1e-12)
        offset = np.array([800.0, -1200.0, 50.0])
        shifted = subject.reanchor_physical_translation_displacement(
            runtime_current, gt_previous + offset, gt_current + offset
        )
        np.testing.assert_allclose(shifted, previous, atol=1e-12)

    def test_rotation_reanchor_preserves_runtime_current_anchor(self) -> None:
        runtime_current = subject.rotation_z(0.6)
        gt_previous = subject.rotation_z(-0.2)
        gt_current = subject.rotation_z(0.1)
        previous = subject.reanchor_physical_relative_rotation(
            runtime_current, gt_previous, gt_current
        )
        relative = previous.T @ runtime_current
        expected = gt_previous.T @ gt_current
        np.testing.assert_allclose(relative, expected, atol=1e-12)
        np.testing.assert_allclose(previous @ expected, runtime_current, atol=1e-12)

    def test_recovery_fraction(self) -> None:
        self.assertAlmostEqual(subject.recovery_fraction(0.17, 0.10, 0.03), 0.5)
        self.assertIsNone(subject.recovery_fraction(0.1, 0.1, 0.1))

    def test_classification(self) -> None:
        self.assertEqual(
            subject.classify(True, True, False), subject.TRANSLATION_DOMINANT
        )
        self.assertEqual(
            subject.classify(True, False, True), subject.ATTITUDE_DOMINANT
        )
        self.assertEqual(subject.classify(True, True, True), subject.BOTH_MATERIAL)
        self.assertEqual(subject.classify(True, False, False), subject.INTERACTION_DOMINANT)
        self.assertEqual(subject.classify(False, True, False), subject.PROVENANCE_MISMATCH)

    def test_scalar_replay_gate(self) -> None:
        self.assertTrue(
            subject.scalar_replay_pass(
                subject.B0_EXPECTED_RMSE,
                subject.B0_EXPECTED_P95,
                subject.B0_EXPECTED_LAG,
                subject.C0_EXPECTED_RMSE,
                subject.C0_EXPECTED_P95,
                subject.C0_EXPECTED_LAG,
            )
        )
        self.assertFalse(
            subject.scalar_replay_pass(
                subject.B0_EXPECTED_RMSE + 1e-6,
                subject.B0_EXPECTED_P95,
                subject.B0_EXPECTED_LAG,
                subject.C0_EXPECTED_RMSE,
                subject.C0_EXPECTED_P95,
                subject.C0_EXPECTED_LAG,
            )
        )


if __name__ == "__main__":
    unittest.main()
