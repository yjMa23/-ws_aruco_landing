#!/usr/bin/env python3
"""Unit tests for causal relative-velocity innovation-lead offline replay."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_causal_relative_velocity_innovation_lead import (  # noqa: E402
    B0,
    C1,
    CORRECTION_MAX_AGE_S,
    O1,
    STATUS_REJECTED_OUTLIER,
    STATUS_UPDATED,
    CandidateVelocity,
    EstimatorReplayEvent,
    candidate_gate,
    candidate_velocity,
    latest_event,
    parse_replay_values,
    run_sequence,
)
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput  # noqa: E402


def replay_values(
    sequence: int,
    receipt_time_s: float,
    sample_time_s: float,
    status: int,
    velocity_x: float,
    velocity_y: float,
    estimate_valid: int = 1,
) -> list[float]:
    return [
        float(sequence), receipt_time_s, sample_time_s,
        1.0, 2.0, 3.0,
        float(status), float(estimate_valid),
        1.1, 2.1, 3.1,
        velocity_x, velocity_y, 0.0,
    ]


def sample(time_s: float = 10.0, row_index: int = 1) -> SampleInput:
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
        estimated_deck_vx=0.4,
        estimated_deck_vy=-0.4,
        estimated_deck_ax=0.0,
        estimated_deck_ay=0.0,
        truth_ex=0.1,
        truth_ey=-0.1,
        truth_rvx=0.3,
        truth_rvy=-0.3,
        truth_deck_ax=0.0,
        truth_deck_ay=0.0,
        in_long_zero_streak=True,
        in_long_speed_break_tail=True,
        is_long_speed_break_endpoint=False,
    )


class CausalRelativeVelocityInnovationLeadTest(unittest.TestCase):
    def test_replay_schema_and_updated_correction_reconstruction(self) -> None:
        first = parse_replay_values(
            replay_values(0, 1.0, 0.9, 0, 0.0, 0.0),
            100.0,
            None,
            None,
        )
        second = parse_replay_values(
            replay_values(1, 1.1, 1.0, STATUS_UPDATED, 0.12, -0.08),
            100.1,
            first,
            (first.velocity_x, first.velocity_y),
        )
        self.assertTrue(second.correction_valid)
        self.assertAlmostEqual(second.correction_x or 0.0, 0.12)
        self.assertAlmostEqual(second.correction_y or 0.0, -0.08)
        self.assertAlmostEqual(second.bag_time_s, 100.1)

    def test_replay_parser_rejects_bad_schema_status_and_sequence(self) -> None:
        with self.assertRaises(ValueError):
            parse_replay_values([0.0] * 13, 1.0, None, None)
        values = replay_values(0, 1.0, 0.9, 99, 0.0, 0.0)
        with self.assertRaises(ValueError):
            parse_replay_values(values, 1.0, None, None)
        first = parse_replay_values(
            replay_values(0, 1.0, 0.9, 0, 0.0, 0.0), 1.0, None, None
        )
        with self.assertRaises(ValueError):
            parse_replay_values(
                replay_values(2, 1.1, 1.0, STATUS_UPDATED, 0.1, 0.0),
                1.1,
                first,
                (0.0, 0.0),
            )

    def test_nonmonotonic_updated_sample_does_not_create_correction(self) -> None:
        first = parse_replay_values(
            replay_values(0, 1.0, 1.0, 0, 0.0, 0.0), 10.0, None, None
        )
        second = parse_replay_values(
            replay_values(1, 1.1, 0.95, STATUS_UPDATED, 0.2, 0.0),
            10.1,
            first,
            (0.0, 0.0),
        )
        self.assertFalse(second.correction_valid)

    def test_latest_event_uses_bag_time_and_never_future_event(self) -> None:
        events = [
            EstimatorReplayEvent(0, 10.0, 1.0, 0.9, STATUS_UPDATED, True, 0.0, 0.0, 0.1, 0.0, True),
            EstimatorReplayEvent(1, 10.1, 1.1, 1.0, STATUS_UPDATED, True, 0.1, 0.0, 0.1, 0.0, True),
        ]
        times = [event.bag_time_s for event in events]
        self.assertIsNone(latest_event(events, times, 9.99))
        self.assertEqual(latest_event(events, times, 10.05), events[0])
        self.assertEqual(latest_event(events, times, 10.10), events[1])

    def test_candidate_accepts_exact_freshness_boundary_and_falls_back_when_stale(self) -> None:
        item = sample(10.2)
        event = EstimatorReplayEvent(
            1,
            10.0,
            1.0,
            0.9,
            STATUS_UPDATED,
            True,
            0.4,
            -0.4,
            0.05,
            -0.03,
            True,
        )
        boundary = candidate_velocity(item, event)
        self.assertTrue(boundary.valid)
        self.assertAlmostEqual(boundary.relative_velocity_x, 0.25)
        self.assertAlmostEqual(boundary.relative_velocity_y, -0.23)

        stale_item = sample(10.0 + CORRECTION_MAX_AGE_S + 1.0e-4)
        stale = candidate_velocity(stale_item, event)
        self.assertFalse(stale.valid)
        self.assertAlmostEqual(stale.relative_velocity_x, stale_item.estimated_rvx)
        self.assertAlmostEqual(stale.relative_velocity_y, stale_item.estimated_rvy)

    def test_rejected_latest_event_fails_closed(self) -> None:
        item = sample(10.05)
        event = EstimatorReplayEvent(
            2,
            10.0,
            1.0,
            0.9,
            STATUS_REJECTED_OUTLIER,
            True,
            0.4,
            -0.4,
            0.05,
            -0.03,
            True,
        )
        candidate = candidate_velocity(item, event)
        self.assertFalse(candidate.valid)
        self.assertAlmostEqual(candidate.relative_velocity_x, item.estimated_rvx)

    def test_sequence_candidate_changes_only_relative_velocity_input(self) -> None:
        items = [sample(1.0, 1), sample(1.05, 2)]
        candidates = {
            1: CandidateVelocity(True, 0.05, 0.02, 0.01, 0.25, -0.18, 0.45, -0.38),
            2: CandidateVelocity(True, 0.05, 0.02, 0.01, 0.25, -0.18, 0.45, -0.38),
        }
        seen: list[tuple[float, ...]] = []

        def solver(row: tuple[float, ...]) -> tuple[bool, float, float]:
            seen.append(row)
            return True, row[10] + 0.01, row[11] - 0.01

        points = run_sequence(items, C1, candidates, 0.0, 0.0, solver)
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(seen[0][1], items[0].estimated_ex)
        self.assertAlmostEqual(seen[0][2], items[0].estimated_ey)
        self.assertAlmostEqual(seen[0][3], 0.25)
        self.assertAlmostEqual(seen[0][4], -0.18)
        self.assertAlmostEqual(seen[0][5], items[0].estimated_deck_vx)
        self.assertAlmostEqual(seen[0][6], items[0].estimated_deck_vy)
        self.assertAlmostEqual(seen[1][10], 0.01)
        self.assertAlmostEqual(seen[1][11], -0.01)

    def test_candidate_gate_requires_all_registered_conditions(self) -> None:
        estimator = {"material_regression_guard_pass": True}
        sequential = {
            "event_count": 11,
            "available_event_count": 11,
            "solve_failure_count": 0,
            "command_contract_violation_count": 0,
            "improving_fraction_gt_0p005": 0.75,
            "worsening_fraction_gt_0p005": 0.10,
            "mean_one_step_true_speed_reduction_mps": 0.006,
            "positive_effect_episode_count": 4,
        }
        self.assertTrue(candidate_gate(True, estimator, sequential))
        sequential["improving_fraction_gt_0p005"] = 0.69
        self.assertFalse(candidate_gate(True, estimator, sequential))


if __name__ == "__main__":
    unittest.main(verbosity=2)
