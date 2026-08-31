#!/usr/bin/env python3

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from analyze_causal_relative_velocity_innovation_history import (  # noqa: E402
    HISTORY,
    LATEST_EVENT_MAX_AGE_S,
    HistoryCandidate,
    build_history_index,
    history_candidate,
    history_gate,
    run_sequence,
    sequence_relative_velocity,
)
from analyze_causal_relative_velocity_innovation_lead import (  # noqa: E402
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_REJECTED_INVALID_INPUT,
    STATUS_REJECTED_NON_MONOTONIC_TIME,
    STATUS_REJECTED_OUTLIER,
    STATUS_UPDATED,
    EstimatorReplayEvent,
)
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput  # noqa: E402


def event(
    sequence: int,
    bag_time: float,
    sample_time: float | None = None,
    *,
    status: int = STATUS_UPDATED,
    correction=(0.01, 0.0),
    valid: bool = True,
) -> EstimatorReplayEvent:
    sample_time = bag_time if sample_time is None else sample_time
    correction_valid = valid and status == STATUS_UPDATED and correction is not None
    cx = correction[0] if correction is not None else None
    cy = correction[1] if correction is not None else None
    return EstimatorReplayEvent(
        sequence=sequence,
        bag_time_s=bag_time,
        receipt_time_s=bag_time,
        sample_time_s=sample_time,
        status=status,
        estimate_valid=valid,
        velocity_x=0.0,
        velocity_y=0.0,
        correction_x=cx,
        correction_y=cy,
        correction_valid=correction_valid,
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
        estimated_ex=0.0,
        estimated_ey=0.0,
        estimated_rvx=0.20,
        estimated_rvy=-0.10,
        estimated_deck_vx=0.30,
        estimated_deck_vy=-0.05,
        estimated_deck_ax=0.0,
        estimated_deck_ay=0.0,
        truth_ex=0.0,
        truth_ey=0.0,
        truth_rvx=0.0,
        truth_rvy=0.0,
        truth_deck_ax=0.0,
        truth_deck_ay=0.0,
        in_long_zero_streak=True,
        in_long_speed_break_tail=True,
        is_long_speed_break_endpoint=False,
    )


class CausalRelativeVelocityInnovationHistoryTest(unittest.TestCase):
    def test_history_sum_is_open_left_closed_right(self):
        events = [
            event(0, 0.0, correction=(1.0, 0.0)),
            event(1, 0.1, correction=(2.0, 0.0)),
            event(2, 0.2, correction=(3.0, 0.0)),
            event(3, 0.3, correction=(4.0, 0.0)),
            event(4, 0.4, correction=(5.0, 0.0)),
        ]
        candidate = history_candidate(sample(0.4), build_history_index(events))
        self.assertTrue(candidate.valid)
        self.assertAlmostEqual(candidate.correction_x, 2.0 + 3.0 + 4.0 + 5.0)
        self.assertEqual(candidate.accepted_update_count, 4)
        self.assertAlmostEqual(candidate.relative_velocity_x, 14.2)

    def test_full_history_coverage_is_required(self):
        events = [event(0, 0.10), event(1, 0.20), event(2, 0.30), event(3, 0.40)]
        candidate = history_candidate(sample(0.40), build_history_index(events))
        self.assertFalse(candidate.valid)
        self.assertEqual(candidate.accepted_update_count, 0)
        self.assertAlmostEqual(candidate.relative_velocity_x, 0.20)

    def test_latest_age_exact_boundary_is_accepted(self):
        events = [event(0, 0.0), event(1, 0.1), event(2, 0.2), event(3, 0.3), event(4, 0.4)]
        candidate = history_candidate(
            sample(0.4 + LATEST_EVENT_MAX_AGE_S), build_history_index(events)
        )
        self.assertTrue(candidate.valid)
        self.assertAlmostEqual(candidate.latest_age_s, LATEST_EVENT_MAX_AGE_S)

    def test_initialized_and_reinitialized_events_reset_history(self):
        for status in (STATUS_INITIALIZED, STATUS_REINITIALIZED):
            with self.subTest(status=status):
                events = [
                    event(0, 0.0),
                    event(1, 0.1),
                    event(2, 0.2, status=status, correction=None),
                    event(3, 0.3),
                    event(4, 0.4),
                ]
                candidate = history_candidate(sample(0.4), build_history_index(events))
                self.assertFalse(candidate.valid)
                self.assertAlmostEqual(candidate.relative_velocity_x, 0.20)

    def test_every_rejected_status_resets_history(self):
        rejected_statuses = (
            STATUS_REJECTED_INVALID_INPUT,
            STATUS_REJECTED_NON_MONOTONIC_TIME,
            STATUS_REJECTED_OUTLIER,
        )
        for status in rejected_statuses:
            with self.subTest(status=status):
                events = [
                    event(0, 0.0),
                    event(1, 0.1),
                    event(2, 0.2, status=status, correction=None),
                    event(3, 0.3),
                    event(4, 0.4),
                ]
                candidate = history_candidate(sample(0.4), build_history_index(events))
                self.assertFalse(candidate.valid)
                self.assertAlmostEqual(candidate.relative_velocity_x, 0.20)

    def test_nonfinite_updated_event_fails_closed(self):
        events = [
            event(0, 0.0),
            event(1, 0.1),
            event(2, 0.2, correction=(math.nan, 0.0)),
            event(3, 0.3),
            event(4, 0.4),
        ]
        candidate = history_candidate(sample(0.4), build_history_index(events))
        self.assertFalse(candidate.valid)
        self.assertAlmostEqual(candidate.relative_velocity_x, 0.20)

    def test_nonmonotonic_sample_time_resets_history(self):
        events = [
            event(0, 0.0, sample_time=0.0),
            event(1, 0.1, sample_time=0.1),
            event(2, 0.2, sample_time=0.05),
            event(3, 0.3, sample_time=0.3),
            event(4, 0.4, sample_time=0.4),
        ]
        candidate = history_candidate(sample(0.4), build_history_index(events))
        self.assertFalse(candidate.valid)

    def test_future_bag_event_is_excluded(self):
        events = [
            event(0, 0.0, correction=(0.0, 0.0)),
            event(1, 0.1, correction=(0.1, 0.0)),
            event(2, 0.2, correction=(0.2, 0.0)),
            event(3, 0.3, correction=(0.3, 0.0)),
            event(4, 0.4, correction=(0.4, 0.0)),
            event(5, 0.5, correction=(100.0, 0.0)),
        ]
        candidate = history_candidate(sample(0.4), build_history_index(events))
        self.assertTrue(candidate.valid)
        self.assertAlmostEqual(candidate.correction_x, 1.0)

    def test_sequence_gap_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "sequence"):
            build_history_index([event(0, 0.0), event(2, 0.1)])

    def test_sequence_variant_changes_only_relative_velocity(self):
        s = sample(1.0, row_index=7)
        candidate = HistoryCandidate(
            valid=True,
            correction_x=0.3,
            correction_y=-0.2,
            latest_age_s=0.01,
            accepted_update_count=10,
            relative_velocity_x=0.5,
            relative_velocity_y=-0.3,
            deck_velocity_x=0.6,
            deck_velocity_y=-0.25,
        )
        rvx, rvy = sequence_relative_velocity(s, HISTORY, {7: candidate})
        self.assertAlmostEqual(rvx, 0.5)
        self.assertAlmostEqual(rvy, -0.3)
        self.assertAlmostEqual(s.estimated_ex, 0.0)
        self.assertAlmostEqual(s.estimated_deck_ax, 0.0)

    def test_sequential_previous_control_is_propagated(self):
        samples = [sample(0.1, row_index=1), sample(0.2, row_index=2)]
        candidates = {
            1: HistoryCandidate(True, 0.0, 0.0, 0.0, 1, 0.2, -0.1, 0.3, -0.05),
            2: HistoryCandidate(True, 0.0, 0.0, 0.0, 1, 0.2, -0.1, 0.3, -0.05),
        }
        controls = iter(((True, 0.01, -0.02), (True, 0.03, -0.01)))

        def solver(_row):
            return next(controls)

        points = run_sequence(samples, HISTORY, candidates, 0.0, 0.0, solver)
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(points[0].previous_x, 0.0)
        self.assertAlmostEqual(points[0].previous_y, 0.0)
        self.assertAlmostEqual(points[1].previous_x, 0.01)
        self.assertAlmostEqual(points[1].previous_y, -0.02)

    def test_history_gate_requires_coverage_effect_and_p95_guard(self):
        estimator = {"material_regression_guard_pass": True}
        sequential = {
            "event_count": 11,
            "available_event_count": 11,
            "history_candidate_available_event_count": 11,
            "solve_failure_count": 0,
            "command_contract_violation_count": 0,
            "improving_fraction_gt_0p005": 0.70,
            "worsening_fraction_gt_0p005": 0.15,
            "mean_one_step_true_speed_reduction_mps": 0.005,
            "positive_effect_episode_count": 4,
        }
        self.assertTrue(history_gate(True, estimator, sequential))
        bad = dict(sequential)
        bad["history_candidate_available_event_count"] = 10
        self.assertFalse(history_gate(True, estimator, bad))
        bad = dict(sequential)
        bad["improving_fraction_gt_0p005"] = math.nextafter(0.70, 0.0)
        self.assertFalse(history_gate(True, estimator, bad))
        self.assertFalse(history_gate(False, estimator, sequential))
        self.assertFalse(
            history_gate(True, {"material_regression_guard_pass": False}, sequential)
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
