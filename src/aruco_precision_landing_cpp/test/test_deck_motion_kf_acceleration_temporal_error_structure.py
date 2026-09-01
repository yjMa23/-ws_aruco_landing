#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (  # noqa: E402
    AMPLITUDE_DOMINANT,
    LAG_DOMINANT,
    LAG_GRID_S,
    LOW_ORDER_NOT_SUPPORTED,
    MIXED,
    PROVENANCE_FAILURE,
    alignment_metrics,
    best_lag,
    build_lag_profile,
    classify,
    diagnostic_scalar_gain,
    direction_cosine,
    validate_episode_dirs,
)


class DeckMotionKfAccelerationTemporalErrorStructureTest(unittest.TestCase):
    def test_lag_grid_is_frozen(self) -> None:
        self.assertEqual(LAG_GRID_S, (0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30))

    def test_synthetic_delayed_signal_selects_expected_lag(self) -> None:
        def truth(time_s: float) -> tuple[float, float]:
            return (0.8 * time_s + 0.3, -0.4 * time_s + 0.2)

        samples = []
        for index in range(20):
            time_s = 2.0 + 0.05 * index
            samples.append((time_s, truth(time_s - 0.10)))
        profile = build_lag_profile(samples, truth)
        self.assertAlmostEqual(best_lag(profile), 0.10, places=12)
        self.assertAlmostEqual(
            float(profile[0.10]["vector_error_mps2"]["rmse"]), 0.0, places=12
        )

    def test_scalar_gain_recovers_attenuation(self) -> None:
        sources = [(1.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
        truths = [(2.0, 0.0), (0.0, 2.0), (2.0, 2.0)]
        self.assertAlmostEqual(float(diagnostic_scalar_gain(sources, truths)), 2.0, places=12)
        metrics = alignment_metrics(sources, truths)
        self.assertAlmostEqual(float(metrics["diagnostic_scalar_gain"]), 2.0, places=12)
        self.assertAlmostEqual(float(metrics["after_gain_vector_error_mps2"]["rmse"]), 0.0, places=12)

    def test_direction_cosine_handles_zero_norm(self) -> None:
        self.assertIsNone(direction_cosine((0.0, 0.0), (1.0, 0.0)))
        self.assertAlmostEqual(float(direction_cosine((1.0, 0.0), (2.0, 0.0))), 1.0)
        self.assertAlmostEqual(float(direction_cosine((-1.0, 0.0), (2.0, 0.0))), -1.0)

    @staticmethod
    def episode(lag: float, lag_ratio: float, cosine: float, gain_ratio: float) -> dict:
        return {
            "best_lag_s": lag,
            "best_to_zero_rmse_ratio": lag_ratio,
            "best_alignment": {
                "direction_cosine": {"p50": cosine},
                "after_gain_rmse_ratio": gain_ratio,
            },
        }

    def test_classification_thresholds_are_frozen(self) -> None:
        lag_a = self.episode(0.10, 0.70, 0.90, 0.95)
        lag_b = self.episode(0.15, 0.72, 0.88, 0.90)
        amp_a = self.episode(0.00, 0.95, 0.90, 0.70)
        amp_b = self.episode(0.00, 0.96, 0.91, 0.74)
        unsupported = self.episode(0.00, 0.95, 0.60, 0.90)
        self.assertEqual(classify([lag_a, lag_b], True), LAG_DOMINANT)
        self.assertEqual(classify([amp_a, amp_b], True), AMPLITUDE_DOMINANT)
        self.assertEqual(classify([lag_a, amp_a], True), MIXED)
        self.assertEqual(classify([unsupported, unsupported], True), LOW_ORDER_NOT_SUPPORTED)
        self.assertEqual(classify([lag_a, lag_b], False), PROVENANCE_FAILURE)

    def test_inconsistent_lag_is_mixed(self) -> None:
        lag_a = self.episode(0.05, 0.70, 0.90, 0.95)
        lag_b = self.episode(0.20, 0.70, 0.90, 0.95)
        self.assertEqual(classify([lag_a, lag_b], True), MIXED)

    def test_invalid_episode_set_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            validate_episode_dirs([Path("combined_s1_control"), Path("wrong_episode")])


if __name__ == "__main__":
    unittest.main()
