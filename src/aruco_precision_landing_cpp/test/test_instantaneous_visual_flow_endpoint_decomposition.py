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

import diagnose_instantaneous_visual_flow_endpoint_decomposition as subject  # noqa: E402


class InstantaneousVisualFlowEndpointDecompositionTest(unittest.TestCase):
    def test_endpoint_branch_selection(self) -> None:
        measured_previous = (np.array([1.0, 0.0]),)
        runtime_current = (np.array([2.0, 0.0]),)
        physical_previous = (np.array([3.0, 0.0]),)
        physical_current = (np.array([4.0, 0.0]),)
        branches = subject.build_endpoint_branches(
            measured_previous, runtime_current, physical_previous, physical_current
        )
        self.assertIs(branches["C0"].previous_normalized, measured_previous)
        self.assertIs(branches["C0"].current_normalized, runtime_current)
        self.assertIs(branches["P0"].previous_normalized, physical_previous)
        self.assertIs(branches["P0"].current_normalized, runtime_current)
        self.assertIs(branches["Q0"].previous_normalized, measured_previous)
        self.assertIs(branches["Q0"].current_normalized, physical_current)
        self.assertIs(branches["F0"].previous_normalized, physical_previous)
        self.assertIs(branches["F0"].current_normalized, physical_current)

    def test_classification_positive_control_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, {}), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, {}), subject.SOURCE_INSUFFICIENT)
        self.assertEqual(subject.classify(True, True, False, {"P0": True}), subject.POSITIVE_CONTROL_FAILED)
        self.assertEqual(
            subject.classify(True, True, True, {"P0": True, "Q0": False, "F0": True}),
            subject.PREVIOUS_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"P0": False, "Q0": True, "F0": True}),
            subject.CURRENT_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"P0": True, "Q0": True, "F0": True}),
            subject.BOTH_INDEPENDENT,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"P0": False, "Q0": False, "F0": True}),
            subject.ENDPOINT_INTERACTION,
        )


if __name__ == "__main__":
    unittest.main()
