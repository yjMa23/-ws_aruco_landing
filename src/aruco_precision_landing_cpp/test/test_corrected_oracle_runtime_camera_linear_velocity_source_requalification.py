#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_corrected_oracle_runtime_camera_linear_velocity_source_requalification as subject  # noqa: E402


class CorrectedOracleRuntimeCameraLinearVelocitySourceRequalificationTest(unittest.TestCase):
    def test_source_quality_gate(self) -> None:
        self.assertTrue(subject.source_quality_pass(1.0, 0.07, 0.14, 0))
        self.assertFalse(subject.source_quality_pass(0.98, 0.07, 0.14, 0))
        self.assertFalse(subject.source_quality_pass(1.0, 0.081, 0.14, 0))
        self.assertFalse(subject.source_quality_pass(1.0, 0.07, 0.151, 0))
        self.assertFalse(subject.source_quality_pass(1.0, 0.07, 0.14, 1))

    def test_deck_eligibility_gate(self) -> None:
        passing = {
            "horizontal_velocity_rmse_mps": 0.09,
            "horizontal_velocity_p95_mps": 0.18,
            "worst_block_rmse_mps": 0.11,
            "best_lag_s": 0.05,
        }
        self.assertTrue(subject.deck_eligibility_pass(passing, 1.0, 0, 0))
        self.assertFalse(subject.deck_eligibility_pass(passing, 0.98, 0, 0))
        self.assertFalse(subject.deck_eligibility_pass(passing, 1.0, 1, 0))
        self.assertFalse(subject.deck_eligibility_pass(passing, 1.0, 0, 1))

    def test_material_improvement_gate(self) -> None:
        self.assertTrue(subject.material_improvement_pass(0.08, 0.105))
        self.assertFalse(subject.material_improvement_pass(0.09, 0.105))
        self.assertFalse(subject.material_improvement_pass(0.08, 0.095))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, True, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, True, True, False, True, True), subject.VO_SUPPORTED)
        self.assertEqual(subject.classify(True, False, False, True, True, True), subject.VLP_SUPPORTED)
        self.assertEqual(subject.classify(True, False, False, False, False, True), subject.VLP_PARTIAL_RESCUE)
        self.assertEqual(subject.classify(True, False, False, False, False, False), subject.RECORDED_SOURCES_LIMITED)

    def test_future_use_counter(self) -> None:
        self.assertEqual(subject.future_use_count([(1.0, 1.0), (2.0, 1.9)]), 0)
        self.assertEqual(subject.future_use_count([(1.0, 1.0001), (2.0, 1.9)]), 1)


if __name__ == "__main__":
    unittest.main()
