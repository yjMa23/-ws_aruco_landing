#!/usr/bin/env python3
"""Tests for prediction-informed reference shadow evaluation."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from evaluate_prediction_informed_reference_shadow import ReferenceDecision, TimedPosition2, parse_decision, score


def make_decision(
    sequence, time_s, valid=True, in_wait=True, candidate_x=0.45, b0_x=0.0,
    relative_future_x=0.45, uav_origin_x=0.0,
):
    return ReferenceDecision(
        sequence=sequence,
        evaluation_time_s=time_s,
        candidate_valid=valid,
        reject_reasons=0 if valid else 1,
        prediction_age_s=0.05 if valid else -1.0,
        selected_relative_time_s=0.45 if valid else 0.0,
        candidate_x=candidate_x if valid else 0.0,
        candidate_y=0.0,
        b0_target_valid=True,
        b0_x=b0_x,
        b0_y=0.0,
        candidate_b0_delta_m=abs(candidate_x - b0_x) if valid else 0.0,
        in_wait_landing_window=in_wait,
        relative_future_x=relative_future_x if valid else 0.0,
        relative_future_y=0.0,
        uav_origin_valid=True,
        uav_origin_x=uav_origin_x,
        uav_origin_y=0.0,
    )


def deck_truth_series():
    return [TimedPosition2(0.05 * index, 0.05 * index, 0.0) for index in range(41)]


def uav_truth_series():
    return [TimedPosition2(0.05 * index, 0.0, 0.0) for index in range(41)]


class PredictionInformedReferenceEvaluatorTest(unittest.TestCase):
    def test_parse_decision_schema(self):
        parsed = parse_decision([
            0.0, 1.0, 1.0, 0.0, 0.05, 0.45, 1.0, 2.0, 1.0,
            0.5, 2.0, 0.5, 1.0, 0.45, 0.0, 1.0, 0.55, 2.0,
        ])
        self.assertTrue(parsed.candidate_valid)
        self.assertTrue(parsed.in_wait_landing_window)
        with self.assertRaises(ValueError):
            parse_decision([0.0] * 17)

    def test_future_reference_uses_same_horizon_truth(self):
        result = score(
            [make_decision(0, 0.0)], deck_truth_series(), uav_truth_series()
        )
        self.assertAlmostEqual(
            result["candidate_relative_future_horizontal_error_m"]["p95"], 0.0
        )
        self.assertAlmostEqual(
            result["b0_relative_future_horizontal_error_m"]["p95"], 0.45
        )
        self.assertTrue(result["gates"]["passed"])

    def test_invalid_candidate_reduces_wait_coverage(self):
        result = score(
            [make_decision(0, 0.0), make_decision(1, 0.05, valid=False)],
            deck_truth_series(), uav_truth_series(),
        )
        self.assertAlmostEqual(result["coverage"]["valid_coverage"], 0.5)
        self.assertFalse(result["gates"]["passed"])

    def test_non_wait_samples_are_excluded(self):
        result = score([
            make_decision(0, 0.0, valid=False, in_wait=False),
            make_decision(1, 0.05, candidate_x=0.50),
        ], deck_truth_series(), uav_truth_series())
        self.assertEqual(result["coverage"]["wait_decision_count"], 1)
        self.assertEqual(result["coverage"]["valid_wait_count"], 1)

    def test_sequence_gap_is_failure(self):
        result = score(
            [make_decision(0, 0.0), make_decision(2, 0.05, candidate_x=0.50)],
            deck_truth_series(), uav_truth_series(),
        )
        self.assertEqual(result["decision_stream"]["sequence_gaps"], 1)
        self.assertFalse(result["gates"]["passed"])

    def test_common_mode_px4_origin_bias_is_diagnostic_not_prediction_error(self):
        result = score(
            [make_decision(
                0, 0.0, candidate_x=0.65, b0_x=0.20,
                relative_future_x=0.45, uav_origin_x=0.20,
            )],
            deck_truth_series(), uav_truth_series(),
        )
        self.assertAlmostEqual(
            result["candidate_relative_future_horizontal_error_m"]["p95"], 0.0
        )
        self.assertAlmostEqual(
            result["candidate_absolute_future_horizontal_error_m_diagnostic"]["p95"],
            0.20,
        )
        self.assertAlmostEqual(
            result["px4_uav_origin_vs_ground_truth_m_diagnostic"]["p95"], 0.20
        )
        self.assertTrue(result["gates"]["passed"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
