#!/usr/bin/env python3
"""ROS-free tests for deterministic fixed-lag shadow same-input isolation."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_fixed_lag_innovation_mpc_shadow_same_input_isolation import (  # noqa: E402
    INJECTED_SHADOW_FAILURE_INDEX,
    SameInputRow,
    analyze_injected_failure,
    analyze_records,
    run_helper,
    strict_exit_code,
    validate_row,
)

HELPER = (
    WORKSPACE
    / "build"
    / "aruco_precision_landing_cpp"
    / "fixed_lag_innovation_mpc_same_input_isolation"
)
EVALUATOR = WORKSPACE / "scripts" / "evaluate_fixed_lag_innovation_mpc_shadow_same_input_isolation.py"


def synthetic_rows(count: int = 5) -> list[SameInputRow]:
    return [
        SameInputRow(
            (
                i,
                0.10 + 0.002 * i,
                -0.05 + 0.001 * i,
                0.20 - 0.004 * i,
                -0.10 + 0.003 * i,
                0.30,
                -0.08,
                1,
                0.01,
                -0.02,
                0.24 - 0.003 * i,
                -0.06 + 0.002 * i,
            )
        )
        for i in range(count)
    ]


class FixedLagInnovationMpcSameInputIsolationTest(unittest.TestCase):
    def test_row_contract_requires_integer_acceleration_flag(self) -> None:
        row = synthetic_rows(1)[0]
        validate_row(row)
        bad_float_flag = SameInputRow((*row.values[:7], 1.0, *row.values[8:]))
        with self.assertRaisesRegex(ValueError, "integer 0/1"):
            validate_row(bad_float_flag)
        bad_nonfinite = SameInputRow((*row.values[:3], math.nan, *row.values[4:]))
        with self.assertRaisesRegex(ValueError, "finite"):
            validate_row(bad_nonfinite)

    def test_same_input_production_chains_are_exact_with_finite_shadow(self) -> None:
        self.assertTrue(HELPER.exists(), f"missing helper: {HELPER}")
        records = run_helper(HELPER, synthetic_rows())
        result = analyze_records(records)
        self.assertTrue(result["same_input_isolation_pass"])
        self.assertEqual(result["production_success_mismatch_count"], 0)
        self.assertEqual(result["production_status_mismatch_count"], 0)
        self.assertEqual(result["production_first_control_mismatch_count"], 0)
        self.assertEqual(result["production_first_control_max_abs_error_mps2"], 0.0)
        self.assertEqual(result["production_active_constraint_mismatch_count"], 0)
        self.assertEqual(result["production_previous_control_mismatch_count"], 0)
        self.assertEqual(result["production_previous_control_max_abs_error_mps2"], 0.0)
        self.assertEqual(result["production_reset_decision_mismatch_count"], 0)

    def test_shadow_failure_does_not_change_production_chain(self) -> None:
        rows = synthetic_rows(5)
        normal = run_helper(HELPER, rows)
        injected = run_helper(HELPER, rows, 1)
        result = analyze_injected_failure(normal, injected, 1)
        self.assertTrue(result["shadow_failure_injection_pass"])
        self.assertEqual(result["injected_shadow_failure_flag_count"], 1)
        self.assertFalse(result["injected_cycle_shadow_success"])
        self.assertTrue(result["injected_cycle_shadow_reset"])
        self.assertTrue(result["post_injection_shadow_recovered"])
        self.assertEqual(result["production_normal_vs_injected_mismatch_count"], 0)
        self.assertEqual(result["production_normal_vs_injected_max_abs_error_mps2"], 0.0)

    def test_frozen_injection_index_is_200(self) -> None:
        self.assertEqual(INJECTED_SHADOW_FAILURE_INDEX, 200)

    def test_strict_exit_code_fails_closed(self) -> None:
        passing = {
            "all_same_input_isolation_pass": True,
            "shadow_failure_injection": {"shadow_failure_injection_pass": True},
        }
        self.assertEqual(strict_exit_code(passing), 0)
        failing = dict(passing)
        failing["all_same_input_isolation_pass"] = False
        self.assertEqual(strict_exit_code(failing), 1)
        failing_injection = {
            "all_same_input_isolation_pass": True,
            "shadow_failure_injection": {"shadow_failure_injection_pass": False},
        }
        self.assertEqual(strict_exit_code(failing_injection), 1)

    def test_evaluator_has_no_ground_truth_topic_dependency(self) -> None:
        source = EVALUATOR.read_text(encoding="utf-8")
        self.assertNotIn("/simulation/deck/ground_truth", source)
        self.assertNotIn("dynamic_physical_truth", source)


if __name__ == "__main__":
    unittest.main()
