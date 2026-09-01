#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (  # noqa: E402
    NOT_SUPPORTED,
    PARTIAL,
    PROVENANCE_FAILURE,
    SUPPORTED,
    classify,
    solve_axis_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (  # noqa: E402
    solve_axis_feasibility,
)


class CausalZohSharedSequenceFeasibilityTests(unittest.TestCase):
    def test_identical_disturbances_match_single_feasibility(self) -> None:
        disturbance = [0.3] * 20
        single = solve_axis_feasibility(0.02, 0.01, 0.0, disturbance, 0.1, 0.1)
        shared = solve_axis_shared_feasibility(
            0.02, 0.01, 0.0, disturbance, disturbance, 0.1, 0.1
        )
        self.assertEqual(shared.feasible, single.feasible)

    def test_zero_state_zero_disturbance_is_shared_feasible(self) -> None:
        result = solve_axis_shared_feasibility(
            0.0, 0.0, 0.0, [0.0] * 20, [0.0] * 20, 0.1, 0.1
        )
        self.assertTrue(result.feasible, result.message)

    def test_opposing_large_disturbances_have_no_shared_sequence(self) -> None:
        result = solve_axis_shared_feasibility(
            0.0, 0.0, 0.0, [5.0] * 20, [-5.0] * 20, 0.1, 0.1
        )
        self.assertFalse(result.feasible)

    def test_previous_control_slew_is_preserved(self) -> None:
        result = solve_axis_shared_feasibility(
            0.0, 0.15, -1.5, [1.5] * 20, [1.5] * 20, 0.15, 0.15
        )
        self.assertFalse(result.feasible)

    def test_shared_solution_implies_each_single_problem_feasible(self) -> None:
        a = [0.2] * 20
        b = [0.25] * 20
        shared = solve_axis_shared_feasibility(0.02, 0.01, 0.0, a, b, 0.1, 0.1)
        self.assertTrue(shared.feasible, shared.message)
        self.assertTrue(solve_axis_feasibility(0.02, 0.01, 0.0, a, 0.1, 0.1).feasible)
        self.assertTrue(solve_axis_feasibility(0.02, 0.01, 0.0, b, 0.1, 0.1).feasible)

    def test_classification_thresholds_are_frozen(self) -> None:
        supported = [
            {"shared_fraction_of_full_future": 0.80},
            {"shared_fraction_of_full_future": 0.90},
        ]
        partial = [
            {"shared_fraction_of_full_future": 0.79},
            {"shared_fraction_of_full_future": 0.60},
        ]
        rejected = [
            {"shared_fraction_of_full_future": 0.90},
            {"shared_fraction_of_full_future": 0.49},
        ]
        self.assertEqual(classify(supported, True), SUPPORTED)
        self.assertEqual(classify(partial, True), PARTIAL)
        self.assertEqual(classify(rejected, True), NOT_SUPPORTED)
        self.assertEqual(classify(supported, False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
