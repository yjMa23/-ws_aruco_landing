#!/usr/bin/env python3
"""Regression tests for the predictive-window horizon-dependent tilt guard."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_predictive_window_guard_margin import (  # noqa: E402
    PredictedTiltPoint,
    frozen_margin_envelope,
    guard_margin_deg,
    trajectory_guard_safe,
)


class PredictiveWindowGuardMarginTest(unittest.TestCase):
    def test_linear_margin_has_frozen_endpoints(self) -> None:
        self.assertAlmostEqual(guard_margin_deg(0.0), 0.5)
        self.assertAlmostEqual(guard_margin_deg(0.35), 1.25)
        self.assertAlmostEqual(guard_margin_deg(0.70), 2.0)
        self.assertAlmostEqual(guard_margin_deg(1.0), 2.0)

    def test_margin_envelope_must_cover_each_episode_p95(self) -> None:
        validation = {
            "statistics": {
                "matrix": {"0.000000": {}, "0.700000": {}},
                "episodes": {
                    "a": {
                        "0.000000": {"normal_deg": {"p95": 0.44}},
                        "0.700000": {"normal_deg": {"p95": 1.93}},
                    },
                    "b": {
                        "0.000000": {"normal_deg": {"p95": 0.45}},
                        "0.700000": {"normal_deg": {"p95": 1.99}},
                    },
                },
            }
        }
        result = frozen_margin_envelope(validation, 0.70, 0.5, 2.0)
        self.assertTrue(result["all_frozen_samples_covered"])

        validation["statistics"]["episodes"]["b"]["0.700000"]["normal_deg"]["p95"] = 2.01
        result = frozen_margin_envelope(validation, 0.70, 0.5, 2.0)
        self.assertFalse(result["all_frozen_samples_covered"])

    def test_guard_rejects_future_boundary_with_margin(self) -> None:
        points = tuple(
            PredictedTiltPoint(index * 0.05, 3.2 if index == 14 else 2.0)
            for index in range(15)
        )
        safe, earliest, _ = trajectory_guard_safe(points, 0.70, 0.05, 5.0, 0.5, 2.0)
        self.assertFalse(safe)
        self.assertAlmostEqual(earliest or 0.0, 0.70)

    def test_guard_accepts_complete_safe_trajectory(self) -> None:
        points = tuple(PredictedTiltPoint(index * 0.05, 2.0) for index in range(15))
        safe, earliest, max_tilt = trajectory_guard_safe(
            points, 0.70, 0.05, 5.0, 0.5, 2.0
        )
        self.assertTrue(safe)
        self.assertIsNone(earliest)
        self.assertAlmostEqual(max_tilt, 2.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
