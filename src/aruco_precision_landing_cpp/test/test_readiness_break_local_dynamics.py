#!/usr/bin/env python3
"""Unit tests for readiness-local offline diagnostic helpers."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_readiness_break_local_dynamics import (  # noqa: E402
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
    HORIZONTAL_ERROR_BIT,
    RELATIVE_SPEED_BIT,
    cohen_d,
    gt_counterfactual_break_reason,
    gt_counterfactual_mask,
    horizontal_envelope_break_reason,
    online_break_reason,
    projection,
    safe_gt_counterfactual,
    safe_horizontal_envelope,
    streaks_from_predicate,
)


class ReadinessBreakLocalDynamicsTest(unittest.TestCase):
    def test_projection_uses_direction_norm(self) -> None:
        self.assertAlmostEqual(projection(3.0, 4.0, 0.0, 2.0) or 0.0, 4.0)
        self.assertIsNone(projection(1.0, 2.0, 0.0, 0.0))
        self.assertIsNone(projection(None, 2.0, 1.0, 0.0))

    def test_streaks_require_continuity_and_record_break_sample(self) -> None:
        samples = [
            SimpleNamespace(time_s=0.00, good=True),
            SimpleNamespace(time_s=0.05, good=True),
            SimpleNamespace(time_s=0.10, good=False),
            SimpleNamespace(time_s=0.30, good=True),
            SimpleNamespace(time_s=0.35, good=True),
            SimpleNamespace(time_s=0.40, good=False),
        ]
        streaks = streaks_from_predicate(samples, lambda item: item.good)
        self.assertEqual(len(streaks), 2)
        self.assertEqual(streaks[0]["break_index"], 2)
        self.assertAlmostEqual(streaks[0]["duration_s"], 0.05)
        self.assertEqual(streaks[1]["break_index"], 5)

    def test_break_reason_keeps_position_and_speed_distinct(self) -> None:
        self.assertEqual(online_break_reason(RELATIVE_SPEED_BIT), "relative_speed")
        self.assertEqual(online_break_reason(HORIZONTAL_ERROR_BIT), "horizontal_error")
        self.assertEqual(
            online_break_reason(HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT),
            "position_and_speed",
        )
        sample = SimpleNamespace(
            gt_error_m=ENTER_HORIZONTAL_ERROR_M + 0.01,
            gt_speed_mps=ENTER_RELATIVE_SPEED_MPS + 0.01,
        )
        self.assertEqual(horizontal_envelope_break_reason(sample), "position_and_speed")

    def test_gt_counterfactual_preserves_non_horizontal_online_gates(self) -> None:
        other_gate = 1 << 1
        sample = SimpleNamespace(
            reject_mask=other_gate | HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT,
            gt_error_m=0.10,
            gt_speed_mps=0.10,
        )
        self.assertEqual(gt_counterfactual_mask(sample), other_gate)
        self.assertFalse(safe_gt_counterfactual(sample))
        self.assertEqual(gt_counterfactual_break_reason(sample), "other_online_gate")

    def test_frozen_gt_thresholds_are_inclusive(self) -> None:
        boundary = SimpleNamespace(
            reject_mask=0,
            gt_error_m=ENTER_HORIZONTAL_ERROR_M,
            gt_speed_mps=ENTER_RELATIVE_SPEED_MPS,
        )
        self.assertTrue(safe_horizontal_envelope(boundary))
        self.assertTrue(safe_gt_counterfactual(boundary))
        unsafe = SimpleNamespace(
            reject_mask=0,
            gt_error_m=math.nextafter(ENTER_HORIZONTAL_ERROR_M, math.inf),
            gt_speed_mps=ENTER_RELATIVE_SPEED_MPS,
        )
        self.assertFalse(safe_horizontal_envelope(unsafe))
        self.assertFalse(safe_gt_counterfactual(unsafe))

    def test_cohen_d_preserves_effect_direction(self) -> None:
        self.assertGreater(cohen_d([2.0, 3.0, 4.0], [0.0, 1.0, 2.0]) or 0.0, 0.0)
        self.assertLess(cohen_d([0.0, 1.0, 2.0], [2.0, 3.0, 4.0]) or 0.0, 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
