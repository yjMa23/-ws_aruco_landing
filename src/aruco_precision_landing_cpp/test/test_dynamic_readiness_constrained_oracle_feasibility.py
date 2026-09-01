#!/usr/bin/env python3
"""Solver correctness contracts for dynamic readiness constrained oracle feasibility."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_dynamic_readiness_constrained_oracle_feasibility import (  # noqa: E402
    HEADROOM,
    INNER_CONSERVATIVE,
    OUTER_RELAXED,
    classify,
    envelope_limit,
    solve_axis_feasibility,
)


class DynamicReadinessConstrainedOracleFeasibilityTest(unittest.TestCase):
    def test_zero_state_zero_disturbance_is_feasible_for_both_envelopes(self) -> None:
        for envelope in (OUTER_RELAXED, INNER_CONSERVATIVE):
            limit = envelope_limit(envelope, 0.15)
            result = solve_axis_feasibility(
                0.0, 0.0, 0.0, [0.0] * 20, limit, limit
            )
            self.assertTrue(result.feasible, result.message)

    def test_initial_state_outside_outer_box_is_infeasible(self) -> None:
        result = solve_axis_feasibility(
            0.151, 0.0, 0.0, [0.0] * 20, 0.15, 0.15
        )
        self.assertFalse(result.feasible)

    def test_constant_disturbance_cancelled_by_legal_control_is_feasible(self) -> None:
        result = solve_axis_feasibility(
            0.0, 0.0, 0.5, [0.5] * 20, 0.15 / math.sqrt(2.0), 0.15 / math.sqrt(2.0)
        )
        self.assertTrue(result.feasible, result.message)

    def test_previous_control_slew_can_make_first_step_infeasible(self) -> None:
        result = solve_axis_feasibility(
            0.0,
            0.15,
            -1.5,
            [1.5] * 20,
            0.15,
            0.15,
        )
        self.assertFalse(result.feasible)

    def test_inner_feasible_implies_outer_feasible(self) -> None:
        inner = 0.15 / math.sqrt(2.0)
        inner_result = solve_axis_feasibility(
            0.04, 0.03, 0.0, [0.2] * 20, inner, inner
        )
        outer_result = solve_axis_feasibility(
            0.04, 0.03, 0.0, [0.2] * 20, 0.15, 0.15
        )
        self.assertTrue(inner_result.feasible, inner_result.message)
        self.assertTrue(outer_result.feasible, outer_result.message)

    def test_classification_reports_structural_headroom_when_both_have_inner_solution(self) -> None:
        episodes = [
            {"outer_feasible_start_count": 10, "inner_feasible_start_count": 1},
            {"outer_feasible_start_count": 5, "inner_feasible_start_count": 2},
        ]
        self.assertEqual(classify(episodes), HEADROOM)


if __name__ == "__main__":
    unittest.main()
