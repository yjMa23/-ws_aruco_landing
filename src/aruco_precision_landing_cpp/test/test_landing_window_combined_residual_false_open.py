#!/usr/bin/env python3
"""ROS-free classification tests for combined residual false-open diagnosis."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_landing_window_combined_residual_false_open import (  # noqa: E402
    ALTERNATING,
    COMMON,
    DROPOUT,
    PX4,
    classify,
)


def residual(source: str, unsafe_fraction: float = 0.1, persistent_fraction: float = 0.0) -> dict:
    return {
        "source": {"dominance": {"classification": source}},
        "candidate_unsafe_fraction": unsafe_fraction,
        "persistent_flag_fraction": persistent_fraction,
    }


class CombinedResidualFalseOpenDiagnosisTest(unittest.TestCase):
    def test_common_deck_dominance_wins(self) -> None:
        self.assertEqual(classify([residual("DECK"), residual("DECK")]), COMMON)

    def test_common_uav_dominance_classifies_px4(self) -> None:
        self.assertEqual(classify([residual("UAV"), residual("UAV")]), PX4)

    def test_persistence_dropout_requires_seventy_percent_candidate_unsafe(self) -> None:
        self.assertEqual(
            classify([residual("MIXED", 0.8, 0.1), residual("MIXED", 0.2, 0.0)]),
            DROPOUT,
        )

    def test_different_dominant_sources_classify_alternating(self) -> None:
        self.assertEqual(classify([residual("DECK"), residual("UAV")]), ALTERNATING)

    def test_dropout_does_not_override_common_deck_source(self) -> None:
        self.assertEqual(
            classify([residual("DECK", 0.9, 0.1), residual("DECK", 0.9, 0.1)]),
            COMMON,
        )


if __name__ == "__main__":
    unittest.main()
