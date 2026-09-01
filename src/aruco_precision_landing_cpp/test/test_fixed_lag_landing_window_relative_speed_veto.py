#!/usr/bin/env python3
"""ROS-free contracts for the offline fixed-lag Landing Window veto evaluator."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_fixed_lag_landing_window_relative_speed_veto import (  # noqa: E402
    CandidateSample,
    FROZEN_W_OLD,
    FROZEN_W_RECENT,
    NOT_SUPPORTED,
    SUPPORTED,
    frozen_fit,
    promotion_summary,
    replay_augmented_window,
)


def sample(time_s: float, speed: float, *, valid: bool = True, mask: int = 0) -> CandidateSample:
    return CandidateSample(
        row_index=int(round(time_s * 20.0)),
        time_s=time_s,
        original_reject_mask=mask,
        candidate_valid=valid,
        baseline_speed_mps=0.10,
        candidate_speed_mps=speed,
        truth_horizontal_error_m=0.10,
        truth_speed_mps=0.10,
    )


class FixedLagLandingWindowRelativeSpeedVetoTest(unittest.TestCase):
    def test_frozen_fit_uses_exact_committed_coefficients(self) -> None:
        fit = frozen_fit()
        self.assertEqual(fit.w_recent, FROZEN_W_RECENT)
        self.assertEqual(fit.w_old, FROZEN_W_OLD)
        self.assertTrue(fit.identifiable)

    def test_veto_breaks_one_second_dwell(self) -> None:
        samples = [sample(index * 0.05, 0.10) for index in range(25)]
        samples[12] = sample(0.60, 0.20)
        result = replay_augmented_window(samples)
        self.assertEqual(result.open_transition_times_s, ())
        self.assertEqual(result.candidate_speed_veto_count, 1)

    def test_candidate_unavailable_is_fail_closed(self) -> None:
        samples = [sample(index * 0.05, 0.10) for index in range(25)]
        samples[10] = sample(0.50, 0.10, valid=False)
        result = replay_augmented_window(samples)
        self.assertEqual(result.open_transition_times_s, ())
        self.assertEqual(result.candidate_unavailable_veto_count, 1)

    def test_clean_dwell_opens_after_one_second(self) -> None:
        samples = [sample(index * 0.05, 0.10) for index in range(25)]
        result = replay_augmented_window(samples)
        self.assertEqual(len(result.open_transition_times_s), 1)
        self.assertAlmostEqual(result.open_transition_times_s[0], 1.0)

    def test_promotion_requires_all_independent_gates(self) -> None:
        false_open = {
            "augmented_false_open_transition_count": 0,
            "first_false_open_dwell": {
                "original_false_open_dwell_broken": True,
                "candidate_availability_fraction": 1.0,
            },
        }
        retention = [
            {
                "candidate_availability_fraction": 1.0,
                "augmented_false_open_transition_count": 0,
                "original_false_open_transition_count": 0,
                "true_open_transition_retention_fraction": 1.0,
            },
            {
                "candidate_availability_fraction": 1.0,
                "augmented_false_open_transition_count": 0,
                "original_false_open_transition_count": 0,
                "true_open_transition_retention_fraction": None,
            },
        ]
        formal = {}
        for name in ("combined_s1", "rigid_body_motion_s1"):
            formal[name] = {
                "candidate_availability_fraction": 1.0,
                "candidate_true_safe_false_veto_count": 0,
                "candidate_true_safe_evaluable_count": 1,
                "candidate_true_safe_false_veto_fraction": 0.0,
                "candidate_speed_p95_abs_error_ratio_vs_baseline": 1.0,
            }
        for name in ("combined_s2", "combined_s3", "rigid_body_motion_s2", "rigid_body_motion_s3"):
            formal[name] = {
                "candidate_availability_fraction": 1.0,
                "candidate_true_safe_false_veto_count": 1,
                "candidate_true_safe_evaluable_count": 10,
                "candidate_true_safe_false_veto_fraction": 0.10,
                "candidate_speed_p95_abs_error_ratio_vs_baseline": 1.0,
            }
        passed = promotion_summary(false_open, retention, formal)
        self.assertTrue(passed["supported"])
        self.assertEqual(passed["conclusion"], SUPPORTED)
        formal["combined_s2"]["candidate_true_safe_false_veto_fraction"] = 0.30
        failed = promotion_summary(false_open, retention, formal)
        self.assertFalse(failed["supported"])
        self.assertEqual(failed["conclusion"], NOT_SUPPORTED)


if __name__ == "__main__":
    unittest.main()
