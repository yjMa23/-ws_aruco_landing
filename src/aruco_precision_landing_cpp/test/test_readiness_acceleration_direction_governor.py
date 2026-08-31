#!/usr/bin/env python3
"""Unit tests for readiness acceleration-direction governor replay helpers."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_readiness_acceleration_direction_governor import (  # noqa: E402
    ControlRow,
    evaluate_rows,
    govern_acceleration,
)


class ReadinessAccelerationDirectionGovernorTest(unittest.TestCase):
    def test_inactive_candidate_is_exact_baseline(self) -> None:
        candidate = govern_acceleration(0.4, -0.2, -1.0, 0.5, False)
        self.assertEqual(candidate, (0.4, -0.2, 0.0))

    def test_non_conflicting_acceleration_is_unchanged(self) -> None:
        candidate = govern_acceleration(0.4, 0.2, 1.0, 0.0, True)
        self.assertEqual(candidate, (0.4, 0.2, 0.0))

    def test_conflicting_component_is_removed_without_touching_orthogonal_component(self) -> None:
        cx, cy, removed = govern_acceleration(-0.4, 0.3, 2.0, 0.0, True)
        self.assertAlmostEqual(cx, 0.0)
        self.assertAlmostEqual(cy, 0.3)
        self.assertAlmostEqual(removed, 0.4)

    def test_zero_direction_is_unchanged(self) -> None:
        candidate = govern_acceleration(-0.4, 0.3, 0.0, 0.0, True)
        self.assertEqual(candidate, (-0.4, 0.3, 0.0))

    def test_sequence_gate_rejects_increment_violation_and_preserves_outside_rows(self) -> None:
        rows = [
            ControlRow(0.00, 1, 0.0, 0.0, 1.0, 0.0),
            ControlRow(0.05, 0, -0.8, 0.0, 1.0, 0.0),
            ControlRow(0.10, 1, -0.6, 0.0, 1.0, 0.0),
        ]
        result = evaluate_rows(rows)
        self.assertFalse(result["supported"])
        self.assertGreater(result["violations"]["increment_limit_count"], 0)
        self.assertEqual(result["violations"]["outside_readiness_difference_count"], 0)
        self.assertEqual(result["violations"]["active_conflict_after_governor_count"], 0)

    def test_sequence_gate_accepts_small_safe_projection(self) -> None:
        rows = [
            ControlRow(0.00, 1, 0.0, 0.0, 1.0, 0.0),
            ControlRow(0.05, 0, -0.10, 0.0, 1.0, 0.0),
            ControlRow(0.10, 1, 0.0, 0.0, 1.0, 0.0),
        ]
        result = evaluate_rows(rows)
        self.assertTrue(result["supported"])
        self.assertEqual(result["governor_changed_sample_count"], 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
