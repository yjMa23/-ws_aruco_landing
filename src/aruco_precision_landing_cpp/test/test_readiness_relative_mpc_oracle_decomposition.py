#!/usr/bin/env python3
"""Unit tests for readiness-local Relative-MPC oracle decomposition helpers."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_readiness_acceleration_direction_governor import ControlRow  # noqa: E402
from analyze_readiness_relative_mpc_oracle_decomposition import (  # noqa: E402
    E0,
    O1,
    O2,
    O3,
    O4,
    O5,
    SampleInput,
    choose_conclusion,
    command_contract_valid,
    helper_input_row,
    long_streak_cohorts,
    one_step_true_speed,
    projection_along_true_vrel,
)


class ReadinessRelativeMpcOracleDecompositionTest(unittest.TestCase):
    def sample(self) -> SampleInput:
        return SampleInput(
            row_index=3,
            time_s=1.0,
            reject_mask=0,
            baseline_x=0.10,
            baseline_y=-0.10,
            previous_x=0.0,
            previous_y=0.0,
            estimated_ex=1.0,
            estimated_ey=2.0,
            estimated_rvx=3.0,
            estimated_rvy=4.0,
            estimated_deck_vx=5.0,
            estimated_deck_vy=6.0,
            estimated_deck_ax=7.0,
            estimated_deck_ay=8.0,
            truth_ex=11.0,
            truth_ey=12.0,
            truth_rvx=13.0,
            truth_rvy=14.0,
            truth_deck_ax=15.0,
            truth_deck_ay=16.0,
            in_long_zero_streak=True,
            in_long_speed_break_tail=True,
            is_long_speed_break_endpoint=False,
        )

    def test_oracle_variants_replace_only_pre_registered_channels(self) -> None:
        sample = self.sample()
        e0 = helper_input_row(sample, E0)
        o1 = helper_input_row(sample, O1)
        o2 = helper_input_row(sample, O2)
        o3 = helper_input_row(sample, O3)
        o4 = helper_input_row(sample, O4)
        o5 = helper_input_row(sample, O5)

        self.assertEqual(e0[1:5], (1.0, 2.0, 3.0, 4.0))
        self.assertEqual(o1[1:5], (1.0, 2.0, 13.0, 14.0))
        self.assertEqual(o2[1:5], (11.0, 12.0, 3.0, 4.0))
        self.assertEqual(o3[1:5], (1.0, 2.0, 3.0, 4.0))
        self.assertEqual(o3[8:10], (15.0, 16.0))
        self.assertEqual(o4[1:5], (11.0, 12.0, 13.0, 14.0))
        self.assertEqual(o4[8:10], (7.0, 8.0))
        self.assertEqual(o5[1:5], (11.0, 12.0, 13.0, 14.0))
        self.assertEqual(o5[8:10], (15.0, 16.0))
        for row in (e0, o1, o2, o3, o4, o5):
            self.assertEqual(row[10:12], (0.0, 0.0))
            self.assertEqual(row[12:14], (0.0, 0.0))

    def test_long_streak_cohorts_include_last_0p20s_before_speed_break(self) -> None:
        rows = [
            ControlRow(0.00, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.05, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.10, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.15, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.20, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.25, 1 << 5, 0.0, 0.0, 0.0, 0.0),
        ]
        long_zero, tail, endpoints = long_streak_cohorts(rows)
        self.assertEqual(long_zero, {0, 1, 2, 3, 4})
        self.assertEqual(tail, {0, 1, 2, 3, 4})
        self.assertEqual(endpoints, {4})

    def test_projection_sign_matches_relative_speed_damping_direction(self) -> None:
        self.assertAlmostEqual(projection_along_true_vrel(1.0, 0.0, 2.0, 0.0) or 0.0, 1.0)
        self.assertAlmostEqual(projection_along_true_vrel(-1.0, 0.0, 2.0, 0.0) or 0.0, -1.0)
        self.assertIsNone(projection_along_true_vrel(1.0, 0.0, 0.0, 0.0))

    def test_one_step_speed_uses_relative_dynamics_sign(self) -> None:
        sample = self.sample()
        damping = one_step_true_speed(sample, 16.0, 16.0)
        opposing = one_step_true_speed(sample, -16.0, -16.0)
        self.assertLess(damping, opposing)

    def test_command_contract_checks_absolute_and_increment_limits(self) -> None:
        sample = self.sample()
        self.assertTrue(command_contract_valid(sample, 0.25, -0.25))
        self.assertFalse(command_contract_valid(sample, 0.251, 0.0))
        self.assertFalse(command_contract_valid(sample, 1.6, 0.0))

    def test_conclusion_prefers_unique_velocity_oracle(self) -> None:
        aggregate = {
            E0: {"pre_registered_gate_pass": False},
            O1: {"pre_registered_gate_pass": True},
            O2: {"pre_registered_gate_pass": False},
            O3: {"pre_registered_gate_pass": False},
            O4: {"pre_registered_gate_pass": True},
            O5: {"pre_registered_gate_pass": True},
        }
        conclusion, selected = choose_conclusion(True, aggregate)
        self.assertEqual(conclusion, "CURRENT_RELATIVE_VELOCITY_IS_PRIMARY_READINESS_LOCAL_INPUT_GAP")
        self.assertEqual(selected, O1)

    def test_conclusion_reports_coupled_when_only_combined_oracle_passes(self) -> None:
        aggregate = {
            E0: {"pre_registered_gate_pass": False},
            O1: {"pre_registered_gate_pass": False},
            O2: {"pre_registered_gate_pass": False},
            O3: {"pre_registered_gate_pass": False},
            O4: {"pre_registered_gate_pass": False},
            O5: {"pre_registered_gate_pass": True},
        }
        conclusion, selected = choose_conclusion(True, aggregate)
        self.assertEqual(conclusion, "READINESS_LOCAL_CURRENT_INPUT_GAP_IS_COUPLED")
        self.assertIsNone(selected)


if __name__ == "__main__":
    unittest.main(verbosity=2)
