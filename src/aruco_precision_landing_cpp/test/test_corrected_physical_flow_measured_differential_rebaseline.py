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

import diagnose_corrected_physical_flow_measured_differential_rebaseline as subject  # noqa: E402


class CorrectedPhysicalFlowMeasuredDifferentialRebaselineTest(unittest.TestCase):
    def test_differential_error(self) -> None:
        measured_previous = np.array([0.1, 0.2])
        measured_current = np.array([0.14, 0.24])
        physical_previous = np.array([0.11, 0.18])
        physical_current = np.array([0.13, 0.23])
        error = subject.differential_error(
            measured_previous,
            measured_current,
            physical_previous,
            physical_current,
        )
        np.testing.assert_allclose(error, np.array([0.02, -0.01]), atol=1.0e-12)

    def test_measurement_material_gate(self) -> None:
        self.assertTrue(subject.measurement_material_pass(0.06, 0.11))
        self.assertFalse(subject.measurement_material_pass(0.085, 0.10))
        self.assertFalse(subject.measurement_material_pass(0.06, 0.07))

    def test_detector_material_gate(self) -> None:
        self.assertTrue(subject.detector_material_pass(0.06, 0.10))
        self.assertFalse(subject.detector_material_pass(0.09, 0.10))

    def test_runtime_eligibility_gate(self) -> None:
        passing = {
            "candidate_count": 982,
            "horizontal_velocity_rmse_mps": 0.09,
            "horizontal_velocity_p95_mps": 0.18,
            "worst_block_rmse_mps": 0.11,
            "best_lag_s": 0.05,
        }
        self.assertTrue(subject.runtime_eligible(passing, 1.0, 0, 0))
        failing = dict(passing)
        failing["horizontal_velocity_rmse_mps"] = 0.11
        self.assertFalse(subject.runtime_eligible(failing, 1.0, 0, 0))
        self.assertFalse(subject.runtime_eligible(passing, 0.98, 0, 0))
        self.assertFalse(subject.runtime_eligible(passing, 1.0, 1, 0))

    def test_classification_precedence(self) -> None:
        self.assertEqual(
            subject.classify(False, True, True, True, True),
            subject.PROVENANCE_MISMATCH,
        )
        self.assertEqual(
            subject.classify(True, False, True, True, True),
            subject.KLT_NOT_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, True, True),
            subject.DETECTOR_RUNTIME_SUPPORTED,
        )
        self.assertEqual(
            subject.classify(True, True, True, False, False),
            subject.DETECTOR_PARTIAL_RESCUE,
        )
        self.assertEqual(
            subject.classify(True, True, False, False, False),
            subject.KLT_ERROR_DETECTOR_NOT_RESCUE,
        )


if __name__ == "__main__":
    unittest.main()
