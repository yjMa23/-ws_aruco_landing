#!/usr/bin/env python3
"""Regression tests for the Predictive Landing Window offline evaluator."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from evaluate_deck_motion_shadow import RigidState, quaternion_multiply  # noqa: E402
from evaluate_predictive_landing_window import (  # noqa: E402
    PredictiveWindowDecision,
    deck_tilt_deg,
    parse_decision,
    score_decisions,
)


def deck_orientation(tilt_deg: float) -> tuple[float, ...]:
    tilt_rad = math.radians(tilt_deg)
    q_tilt = (math.cos(0.5 * tilt_rad), 0.0, math.sin(0.5 * tilt_rad), 0.0)
    q_neutral = (0.0, 1.0, 0.0, 0.0)
    return quaternion_multiply(q_tilt, q_neutral)


def truth_series(tilt_deg: float, duration_s: float = 2.0) -> list[RigidState]:
    samples = []
    for index in range(int(round(duration_s / 0.05)) + 1):
        time_s = 0.05 * index
        samples.append(
            RigidState(
                time_s,
                (0.0, 0.0, 0.0),
                deck_orientation(tilt_deg),
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 0.0),
            )
        )
    return samples


def decision(
    sequence: int,
    time_s: float,
    reactive_open: bool,
    predictive_open: bool,
    predicted_earliest_unsafe_s: float | None = None,
    max_future_tilt_deg: float = 0.0,
) -> PredictiveWindowDecision:
    return PredictiveWindowDecision(
        sequence=sequence,
        evaluation_time_s=time_s,
        prediction_age_s=0.05,
        reactive_open=reactive_open,
        predictive_open=predictive_open,
        reject_reasons=0 if predictive_open else 128,
        safe_lookahead_s=0.70 if predictive_open else 0.0,
        evaluated_horizon_s=0.70,
        predicted_earliest_unsafe_s=predicted_earliest_unsafe_s,
        max_future_tilt_deg=max_future_tilt_deg,
        max_future_vertical_mps=0.0,
        max_future_angular_degps=0.0,
    )


class PredictiveWindowEvaluatorTest(unittest.TestCase):
    def test_parse_decision_requires_exact_finite_schema(self) -> None:
        parsed = parse_decision(
            [0.0, 1.0, 0.05, 1.0, 0.0, 128.0, 0.2, 0.7, 0.2, 6.0, 0.0, 0.0]
        )
        self.assertEqual(parsed.sequence, 0)
        self.assertTrue(parsed.reactive_open)
        self.assertFalse(parsed.predictive_open)
        self.assertAlmostEqual(parsed.predicted_earliest_unsafe_s or 0.0, 0.2)
        with self.assertRaises(ValueError):
            parse_decision([0.0] * 11)
        with self.assertRaises(ValueError):
            parse_decision([0.0, float("nan"), *([0.0] * 10)])

    def test_deck_tilt_matches_known_orientation(self) -> None:
        self.assertAlmostEqual(deck_tilt_deg(deck_orientation(0.0)), 0.0, places=9)
        self.assertAlmostEqual(deck_tilt_deg(deck_orientation(6.0)), 6.0, places=9)

    def test_safe_truth_and_open_prediction_pass_gate(self) -> None:
        result = score_decisions(
            [decision(0, 0.0, True, True, max_future_tilt_deg=1.0)],
            truth_series(0.0),
        )
        self.assertEqual(result["confusion"]["true_open"], 1)
        self.assertEqual(result["confusion"]["false_safe"], 0)
        self.assertTrue(result["gates"]["passed"])

    def test_false_safe_is_a_hard_gate_failure(self) -> None:
        result = score_decisions(
            [decision(0, 0.0, True, True, max_future_tilt_deg=4.0)],
            truth_series(6.0),
        )
        self.assertEqual(result["confusion"]["false_safe"], 1)
        self.assertFalse(result["gates"]["false_safe_zero"])
        self.assertFalse(result["gates"]["passed"])

    def test_guard_margin_converts_boundary_false_safe_to_veto(self) -> None:
        result = score_decisions(
            [decision(0, 0.0, True, True, max_future_tilt_deg=4.0)],
            truth_series(6.0),
            predictive_guard_tilt_deg=3.0,
        )
        self.assertEqual(result["confusion"]["false_safe"], 0)
        self.assertEqual(result["confusion"]["true_veto"], 1)
        self.assertEqual(result["decision_stream"]["raw_predictive_open_count"], 1)
        self.assertEqual(result["decision_stream"]["predictive_open_count"], 0)
        self.assertTrue(result["gates"]["passed"])

    def test_invalid_guard_margin_is_rejected(self) -> None:
        for guard in (0.0, 5.1, float("inf")):
            with self.assertRaises(ValueError):
                score_decisions(
                    [decision(0, 0.0, True, True)],
                    truth_series(0.0),
                    predictive_guard_tilt_deg=guard,
                )

    def test_true_veto_reports_ground_truth_lead(self) -> None:
        result = score_decisions(
            [decision(0, 0.0, True, False, 0.0, 6.0)],
            truth_series(6.0),
        )
        self.assertEqual(result["confusion"]["true_veto"], 1)
        self.assertEqual(result["confusion"]["false_safe"], 0)
        self.assertAlmostEqual(
            result["timing"]["true_veto_ground_truth_lead_s"]["p50"], 0.0
        )
        self.assertTrue(result["gates"]["passed"])

    def test_predictive_window_may_not_precede_reactive_window(self) -> None:
        result = score_decisions(
            [
                decision(0, 0.0, False, True),
                decision(1, 0.05, True, True),
            ],
            truth_series(0.0),
        )
        self.assertEqual(result["decision_stream"]["predictive_precedes_reactive_count"], 1)
        self.assertFalse(result["gates"]["predictive_never_precedes_reactive"])
        self.assertFalse(result["gates"]["passed"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
