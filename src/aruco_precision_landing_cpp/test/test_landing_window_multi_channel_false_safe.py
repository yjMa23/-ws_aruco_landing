#!/usr/bin/env python3
"""ROS-free contracts for multi-channel Landing Window false-safe diagnosis."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_landing_window_multi_channel_false_safe import (  # noqa: E402
    FALSE_REJECT,
    FALSE_SAFE,
    TRUE_REJECT,
    TRUE_SAFE,
    ChannelRow,
    channel_label,
    continuous_intervals,
    dominance,
    mahalanobis_radius,
)


class LandingWindowMultiChannelFalseSafeTest(unittest.TestCase):
    def test_channel_label_four_way_classification(self) -> None:
        self.assertEqual(channel_label(0.10, 0.10, 0.15), TRUE_SAFE)
        self.assertEqual(channel_label(0.10, 0.20, 0.15), FALSE_SAFE)
        self.assertEqual(channel_label(0.20, 0.10, 0.15), FALSE_REJECT)
        self.assertEqual(channel_label(0.20, 0.20, 0.15), TRUE_REJECT)

    def test_continuous_false_safe_intervals_split_on_gap(self) -> None:
        rows = [
            ChannelRow(t, FALSE_SAFE, TRUE_SAFE, 0, 1.0, 1.0, 0.1, 0.2, 0.1, 0.1)
            for t in (0.0, 0.05, 0.10, 0.30, 0.35)
        ]
        intervals = continuous_intervals(rows, lambda row: row.position_label == FALSE_SAFE)
        self.assertEqual(len(intervals), 2)
        self.assertAlmostEqual(intervals[0][2], 0.10)
        self.assertAlmostEqual(intervals[1][2], 0.05)

    def test_deck_dominance_requires_ratio_and_fraction(self) -> None:
        result = dominance([0.30, 0.32, 0.28, 0.31], [0.10, 0.12, 0.11, 0.09])
        self.assertEqual(result["classification"], "DECK")
        mixed = dominance([0.20, 0.10, 0.20, 0.10], [0.10, 0.20, 0.10, 0.20])
        self.assertEqual(mixed["classification"], "MIXED")

    def test_uav_dominance_is_symmetric(self) -> None:
        result = dominance([0.05, 0.06, 0.05, 0.06], [0.20, 0.22, 0.21, 0.23])
        self.assertEqual(result["classification"], "UAV")

    def test_mahalanobis_radius_rejects_singular_covariance(self) -> None:
        self.assertIsNone(mahalanobis_radius(1.0, 1.0, 0.0, 0.0, 0.0))
        radius = mahalanobis_radius(1.0, 0.0, 1.0, 0.0, 1.0)
        self.assertAlmostEqual(radius, 1.0)


if __name__ == "__main__":
    unittest.main()
