#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_fitted_velocity_measurement_semantics import (  # noqa: E402
    COVARIANCE_NOT_OVERCONSERVATIVE,
    MIXED,
    OVERCONSERVATIVE,
    PROVENANCE_FAILURE,
    SOURCE_INACCURATE,
    calibration_axis,
    classify,
    deck_velocity_at,
)
from dynamic_physical_truth import PhysicalDeckTruth  # noqa: E402


def deck(time_s: float, vn: float, ve: float) -> PhysicalDeckTruth:
    return PhysicalDeckTruth(time_s, time_s, 0.0, 0.0, vn, ve)


class DeckMotionFittedVelocityMeasurementSemanticsTest(unittest.TestCase):
    def test_deck_velocity_interpolation_uses_bracketing_samples(self) -> None:
        samples = [deck(1.0, 2.0, -1.0), deck(2.0, 4.0, 1.0)]
        self.assertEqual(deck_velocity_at(samples, 1.0), (2.0, -1.0))
        self.assertEqual(deck_velocity_at(samples, 1.5), (3.0, 0.0))
        self.assertIsNone(deck_velocity_at(samples, 0.9))
        self.assertIsNone(deck_velocity_at(samples, 2.1))

    def test_calibration_axis_computes_coverage_and_ratio(self) -> None:
        result = calibration_axis([0.1, -0.2, 0.05, -0.1], [1.0, 1.0, 1.0, 1.0])
        self.assertEqual(result["coverage_1sigma"], 1.0)
        self.assertEqual(result["coverage_2sigma"], 1.0)
        self.assertEqual(result["coverage_3sigma"], 1.0)
        expected_mse = (0.01 + 0.04 + 0.0025 + 0.01) / 4.0
        self.assertAlmostEqual(result["empirical_mse_mps2"], expected_mse)
        self.assertAlmostEqual(result["empirical_mse_to_reported_variance_ratio"], expected_mse)

    def test_calibration_axis_rejects_zero_variance(self) -> None:
        with self.assertRaises(ValueError):
            calibration_axis([0.1], [0.0])

    def test_classifies_accurate_overconservative(self) -> None:
        episodes = [
            {"source_quality_pass": True, "covariance_overconservative_pass": True},
            {"source_quality_pass": True, "covariance_overconservative_pass": True},
        ]
        self.assertEqual(classify(episodes, True), OVERCONSERVATIVE)

    def test_classifies_both_source_inaccurate(self) -> None:
        episodes = [
            {"source_quality_pass": False, "covariance_overconservative_pass": True},
            {"source_quality_pass": False, "covariance_overconservative_pass": False},
        ]
        self.assertEqual(classify(episodes, True), SOURCE_INACCURATE)

    def test_classifies_source_good_covariance_not_overconservative(self) -> None:
        episodes = [
            {"source_quality_pass": True, "covariance_overconservative_pass": True},
            {"source_quality_pass": True, "covariance_overconservative_pass": False},
        ]
        self.assertEqual(classify(episodes, True), COVARIANCE_NOT_OVERCONSERVATIVE)

    def test_classifies_mixed_source_quality(self) -> None:
        episodes = [
            {"source_quality_pass": True, "covariance_overconservative_pass": True},
            {"source_quality_pass": False, "covariance_overconservative_pass": True},
        ]
        self.assertEqual(classify(episodes, True), MIXED)

    def test_provenance_failure_overrides_metrics(self) -> None:
        episodes = [
            {"source_quality_pass": True, "covariance_overconservative_pass": True},
            {"source_quality_pass": True, "covariance_overconservative_pass": True},
        ]
        self.assertEqual(classify(episodes, False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
