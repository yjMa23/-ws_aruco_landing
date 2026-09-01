#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_dynamic_readiness_minimum_preview_horizon import (  # noqa: E402
    GT_0P55,
    INSUFFICIENT,
    PREVIEW_HORIZONS_S,
    SHORT,
    WITHIN_0P55,
    classification,
    first_common_horizon,
    truncated_disturbance_forecast,
)


class MinimumPreviewHorizonTests(unittest.TestCase):
    def setUp(self) -> None:
        self.future = [(float(k), -float(k)) for k in range(20)]

    def test_full_preview_matches_full_future(self) -> None:
        self.assertEqual(truncated_disturbance_forecast(self.future, 1.00), self.future)

    def test_zero_preview_holds_current_acceleration(self) -> None:
        result = truncated_disturbance_forecast(self.future, 0.00)
        self.assertEqual(result, [self.future[0]] * len(self.future))

    def test_preview_prefix_lengths_follow_registered_horizons(self) -> None:
        expected = {0.10: 2, 0.20: 4, 0.30: 6, 0.40: 8, 0.55: 11, 0.70: 14}
        previous_count = 1
        for horizon, count in expected.items():
            result = truncated_disturbance_forecast(self.future, horizon)
            self.assertEqual(result[:count], self.future[:count])
            if count < len(result):
                self.assertTrue(all(value == self.future[count - 1] for value in result[count:]))
            self.assertGreaterEqual(count, previous_count)
            previous_count = count

    def test_classification_boundaries_are_frozen(self) -> None:
        self.assertEqual(classification(0.20, True), SHORT)
        self.assertEqual(classification(0.30, True), WITHIN_0P55)
        self.assertEqual(classification(0.55, True), WITHIN_0P55)
        self.assertEqual(classification(0.70, True), GT_0P55)
        self.assertEqual(classification(None, True), INSUFFICIENT)
        self.assertEqual(classification(0.20, False), INSUFFICIENT)

    def test_first_common_horizon_requires_both_episodes(self) -> None:
        curve_a = {h: 1.0 if h >= 0.20 else 0.0 for h in PREVIEW_HORIZONS_S}
        curve_b = {h: 1.0 if h >= 0.40 else 0.0 for h in PREVIEW_HORIZONS_S}
        self.assertEqual(first_common_horizon([curve_a, curve_b], 0.80), 0.40)


if __name__ == "__main__":
    unittest.main()
