#!/usr/bin/env python3
"""ROS-free contracts for split-channel Landing Window safety qualification."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_landing_window_split_channel_causal_safety_guard import (  # noqa: E402
    GuardSample,
    TimedPosition,
    latest_before,
    persistent_flags,
    position_evidence,
    replay_window,
    select_largest_passing,
    velocity_evidence,
)


def make_sample(time_s: float, **kwargs: float | bool | int | None) -> GuardSample:
    values = {
        "baseline_error_m": 0.10,
        "baseline_speed_mps": 0.10,
        "velocity_candidate_valid": True,
        "velocity_candidate_speed_mps": 0.10,
        "position_candidate_valid": True,
        "position_candidate_error_m": 0.10,
        "marker_age_s": 0.01,
        "truth_error_m": 0.10,
        "truth_speed_mps": 0.10,
        "original_reject_mask": 0,
    }
    values.update(kwargs)
    return GuardSample(
        row_index=int(round(time_s * 20.0)),
        time_s=time_s,
        original_reject_mask=int(values["original_reject_mask"]),
        baseline_error_m=float(values["baseline_error_m"]),
        baseline_speed_mps=float(values["baseline_speed_mps"]),
        velocity_candidate_valid=bool(values["velocity_candidate_valid"]),
        velocity_candidate_speed_mps=float(values["velocity_candidate_speed_mps"]),
        position_candidate_valid=bool(values["position_candidate_valid"]),
        position_candidate_error_m=float(values["position_candidate_error_m"]),
        marker_age_s=None if values["marker_age_s"] is None else float(values["marker_age_s"]),
        truth_error_m=float(values["truth_error_m"]),
        truth_speed_mps=float(values["truth_speed_mps"]),
    )


class SplitChannelGuardTest(unittest.TestCase):
    def test_persistent_evidence_triggers_after_dwell(self) -> None:
        samples = [
            make_sample(i * 0.05, velocity_candidate_speed_mps=0.20)
            for i in range(7)
        ]
        flags = persistent_flags(samples, velocity_evidence, 0.20)
        self.assertEqual(flags[:4], [False, False, False, False])
        self.assertTrue(flags[4])

    def test_false_evidence_and_gap_reset(self) -> None:
        samples = [
            make_sample(0.00, position_candidate_error_m=0.20),
            make_sample(0.05, position_candidate_error_m=0.20),
            make_sample(0.10, position_candidate_error_m=0.10),
            make_sample(0.15, position_candidate_error_m=0.20),
            make_sample(0.35, position_candidate_error_m=0.20),
            make_sample(0.40, position_candidate_error_m=0.20),
        ]
        self.assertEqual(
            persistent_flags(samples, position_evidence, 0.10),
            [False, False, False, False, False, False],
        )

    def test_latest_before_is_causal(self) -> None:
        samples = [TimedPosition(1.0, 1.0, 0.0), TimedPosition(2.0, 2.0, 0.0)]
        self.assertIsNone(latest_before(samples, 0.9))
        selected = latest_before(samples, 1.5)
        self.assertIsNotNone(selected)
        assert selected is not None
        self.assertEqual(selected.time_s, 1.0)

    def test_select_largest_passing_dwell(self) -> None:
        choices = [
            {"dwell_s": 0.10, "pass": True},
            {"dwell_s": 0.20, "pass": True},
            {"dwell_s": 0.30, "pass": False},
        ]
        self.assertEqual(select_largest_passing(choices), 0.20)

    def test_guard_breaks_one_second_window_dwell(self) -> None:
        samples = [make_sample(i * 0.05) for i in range(25)]
        flags = [False] * len(samples)
        flags[12] = True
        self.assertEqual(replay_window(samples, flags, None).open_transition_times_s, ())

    def test_evidence_needs_baseline_safe_candidate_unsafe(self) -> None:
        self.assertTrue(
            velocity_evidence(make_sample(0.0, velocity_candidate_speed_mps=0.20))
        )
        self.assertFalse(
            velocity_evidence(
                make_sample(
                    0.0,
                    baseline_speed_mps=0.20,
                    velocity_candidate_speed_mps=0.25,
                )
            )
        )
        self.assertTrue(
            position_evidence(make_sample(0.0, position_candidate_error_m=0.20))
        )


if __name__ == "__main__":
    unittest.main()
