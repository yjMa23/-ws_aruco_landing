#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_dynamic_readiness_shared_sequence_preview_robustness import (  # noqa: E402
    GT_0P55,
    PROVENANCE_FAILURE,
    SHORT,
    WITHIN_0P55,
    classify,
    first_common_horizon,
)
from diagnose_dynamic_readiness_minimum_preview_horizon import PREVIEW_HORIZONS_S  # noqa: E402


class SharedSequencePreviewRobustnessTests(unittest.TestCase):
    def test_classification_boundaries_are_frozen(self) -> None:
        self.assertEqual(classify(0.20, True), SHORT)
        self.assertEqual(classify(0.30, True), WITHIN_0P55)
        self.assertEqual(classify(0.55, True), WITHIN_0P55)
        self.assertEqual(classify(0.70, True), GT_0P55)
        self.assertEqual(classify(None, True), PROVENANCE_FAILURE)
        self.assertEqual(classify(0.20, False), PROVENANCE_FAILURE)

    def test_first_common_horizon_requires_both_episodes(self) -> None:
        a = {h: 1.0 if h >= 0.10 else 0.6 for h in PREVIEW_HORIZONS_S}
        b = {h: 1.0 if h >= 0.30 else 0.6 for h in PREVIEW_HORIZONS_S}
        self.assertEqual(first_common_horizon([a, b], 0.80), 0.30)
        self.assertEqual(first_common_horizon([a, b], 0.50), 0.00)


if __name__ == "__main__":
    unittest.main()
