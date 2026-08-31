#!/usr/bin/env python3
"""Unit tests for sequential Relative-MPC oracle command-history helpers."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_readiness_acceleration_direction_governor import ControlRow  # noqa: E402
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput  # noqa: E402
from analyze_readiness_sequential_oracle_command_history import (  # noqa: E402
    S0,
    S1,
    S5,
    SpeedBreakEvent,
    choose_conclusion,
    event_window_samples,
    helper_row_with_previous,
    run_sequence,
    speed_break_events,
)


def sample(time_s: float, row_index: int = 1) -> SampleInput:
    return SampleInput(
        row_index=row_index,
        time_s=time_s,
        reject_mask=0,
        baseline_x=0.0,
        baseline_y=0.0,
        previous_x=0.0,
        previous_y=0.0,
        estimated_ex=0.1,
        estimated_ey=-0.1,
        estimated_rvx=0.2,
        estimated_rvy=-0.2,
        estimated_deck_vx=0.3,
        estimated_deck_vy=-0.3,
        estimated_deck_ax=0.4,
        estimated_deck_ay=-0.4,
        truth_ex=0.11,
        truth_ey=-0.11,
        truth_rvx=0.21,
        truth_rvy=-0.21,
        truth_deck_ax=0.41,
        truth_deck_ay=-0.41,
        in_long_zero_streak=True,
        in_long_speed_break_tail=True,
        is_long_speed_break_endpoint=False,
    )


class ReadinessSequentialOracleCommandHistoryTest(unittest.TestCase):
    def test_helper_row_overrides_previous_control_only(self) -> None:
        item = sample(1.0)
        row = helper_row_with_previous(item, "E0_ESTIMATED_REPLAY", 0.12, -0.13)
        self.assertAlmostEqual(row[10], 0.12)
        self.assertAlmostEqual(row[11], -0.13)
        self.assertAlmostEqual(row[3], item.estimated_rvx)
        self.assertAlmostEqual(row[4], item.estimated_rvy)

    def test_run_sequence_propagates_each_variant_own_previous_control(self) -> None:
        items = [sample(1.0, 1), sample(1.05, 2), sample(1.10, 3)]
        previous_seen: list[tuple[float, float]] = []

        def solver(row: tuple[float, ...]) -> tuple[bool, float, float]:
            previous_seen.append((row[10], row[11]))
            return True, row[10] + 0.05, row[11] - 0.04

        points = run_sequence(items, S0, 0.10, -0.10, solver)
        expected = [(0.10, -0.10), (0.15, -0.14), (0.20, -0.18)]
        self.assertEqual(len(previous_seen), len(expected))
        for actual, reference in zip(previous_seen, expected):
            self.assertAlmostEqual(actual[0], reference[0])
            self.assertAlmostEqual(actual[1], reference[1])
        self.assertEqual(len(points), 3)
        self.assertTrue(all(point.contract_valid for point in points))

    def test_speed_break_events_require_long_zero_streak_and_speed_bit(self) -> None:
        speed_bit = 1 << 5
        rows = [
            ControlRow(0.00, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.10, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.20, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.25, speed_bit, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.40, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.50, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.55, speed_bit, 0.0, 0.0, 0.0, 0.0),
        ]
        events = speed_break_events(rows)
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0], SpeedBreakEvent(0, 2, 3, 0.20))

    def test_event_window_uses_fixed_pre_endpoint_window(self) -> None:
        rows = [
            ControlRow(0.00, 1, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.10, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.20, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.30, 0, 0.0, 0.0, 0.0, 0.0),
            ControlRow(0.35, 1 << 5, 0.0, 0.0, 0.0, 0.0),
        ]
        samples = {index: sample(rows[index].time_s, index) for index in range(1, 4)}
        event = SpeedBreakEvent(1, 3, 4, 0.30)
        selected = event_window_samples(rows, samples, event, 0.20)
        self.assertIsNotNone(selected)
        sequence, start_index = selected or ([], -1)
        self.assertEqual(start_index, 1)
        self.assertEqual([item.row_index for item in sequence], [1, 2, 3])

    def test_choose_conclusion_selects_shortest_passing_s1_window(self) -> None:
        def gate(value: bool) -> dict[str, bool]:
            return {"pre_registered_gate_pass": value}

        aggregates = {
            "0.20s": {S0: gate(False), S1: gate(False), S5: gate(True)},
            "0.40s": {S0: gate(False), S1: gate(True), S5: gate(True)},
            "0.60s": {S0: gate(False), S1: gate(True), S5: gate(True)},
        }
        conclusion, window = choose_conclusion(aggregates)
        self.assertEqual(conclusion, "RELATIVE_VELOCITY_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION")
        self.assertAlmostEqual(window or 0.0, 0.40)

    def test_choose_conclusion_falls_back_to_full_oracle_when_s1_never_passes(self) -> None:
        def gate(value: bool) -> dict[str, bool]:
            return {"pre_registered_gate_pass": value}

        aggregates = {
            "0.20s": {S0: gate(False), S1: gate(False), S5: gate(False)},
            "0.40s": {S0: gate(False), S1: gate(False), S5: gate(True)},
            "0.60s": {S0: gate(False), S1: gate(False), S5: gate(True)},
        }
        conclusion, window = choose_conclusion(aggregates)
        self.assertEqual(conclusion, "COUPLED_CURRENT_INPUT_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION")
        self.assertAlmostEqual(window or 0.0, 0.40)


if __name__ == "__main__":
    unittest.main(verbosity=2)
