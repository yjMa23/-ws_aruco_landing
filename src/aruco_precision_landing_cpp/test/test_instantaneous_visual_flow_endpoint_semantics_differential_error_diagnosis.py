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

import diagnose_instantaneous_visual_flow_endpoint_semantics_differential_error as subject  # noqa: E402


class InstantaneousVisualFlowEndpointSemanticsDifferentialErrorTest(unittest.TestCase):
    def test_endpoint_equivalence_error(self) -> None:
        runtime = (np.array([1.0, 2.0]), np.array([-0.5, 0.25]))
        measured = (np.array([1.0, 2.0]), np.array([-0.5, 0.25]))
        mismatch = subject.endpoint_equivalence_error(runtime, measured)
        self.assertEqual(mismatch["count"], 2)
        self.assertEqual(mismatch["max_norm"], 0.0)
        self.assertEqual(mismatch["rms_norm"], 0.0)

    def test_differential_error_algebra(self) -> None:
        measured_previous = np.array([0.10, -0.20])
        measured_current = np.array([0.14, -0.17])
        physical_previous = np.array([0.08, -0.23])
        physical_current = np.array([0.11, -0.19])
        value = subject.endpoint_differential(
            measured_previous,
            measured_current,
            physical_previous,
            physical_current,
        )
        np.testing.assert_allclose(value.endpoint_error_previous, [0.02, 0.03])
        np.testing.assert_allclose(value.endpoint_error_current, [0.03, 0.02])
        np.testing.assert_allclose(value.measured_delta, [0.04, 0.03])
        np.testing.assert_allclose(value.physical_delta, [0.03, 0.04])
        np.testing.assert_allclose(value.differential_error, [0.01, -0.01])
        np.testing.assert_allclose(
            value.differential_error,
            value.endpoint_error_current - value.endpoint_error_previous,
        )
        np.testing.assert_allclose(value.common_mode_error, [0.025, 0.025])

    def test_anchor_preserving_branches_have_physical_delta(self) -> None:
        measured_previous = (np.array([0.10, -0.20]),)
        measured_current = (np.array([0.14, -0.17]),)
        physical_previous = (np.array([0.08, -0.23]),)
        physical_current = (np.array([0.11, -0.19]),)
        branches = subject.build_anchor_preserving_branches(
            measured_previous,
            measured_current,
            physical_previous,
            physical_current,
        )
        np.testing.assert_allclose(
            branches["Acur"].current_normalized[0] - branches["Acur"].previous_normalized[0],
            physical_current[0] - physical_previous[0],
        )
        np.testing.assert_allclose(
            branches["Aprev"].current_normalized[0] - branches["Aprev"].previous_normalized[0],
            physical_current[0] - physical_previous[0],
        )
        self.assertIs(branches["C0"].previous_normalized, measured_previous)
        self.assertIs(branches["C0"].current_normalized, measured_current)
        self.assertIs(branches["F0"].previous_normalized, physical_previous)
        self.assertIs(branches["F0"].current_normalized, physical_current)

    def test_classification_precedence(self) -> None:
        self.assertEqual(
            subject.classify(False, True, True, True),
            subject.RUNTIME_ENDPOINT_SEMANTICS_MISMATCH,
        )
        self.assertEqual(
            subject.classify(True, False, True, True),
            subject.DIFFERENTIAL_SOURCE_INSUFFICIENT,
        )
        self.assertEqual(
            subject.classify(True, True, False, True),
            subject.DIFFERENTIAL_PROVENANCE_MISMATCH,
        )
        self.assertEqual(
            subject.classify(True, True, True, False),
            subject.ANCHOR_INVARIANCE_FAILED,
        )
        self.assertEqual(
            subject.classify(True, True, True, True),
            subject.DIFFERENTIAL_ERROR_CONFIRMED,
        )


if __name__ == "__main__":
    unittest.main()
