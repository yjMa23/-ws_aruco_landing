#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_causal_fixed_lag_innovation_reconstruction import (  # noqa: E402
    FROZEN_W_OLD,
    FROZEN_W_RECENT,
    FixedLagFit,
    TwoBinFeature,
)
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput  # noqa: E402
from evaluate_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction import (  # noqa: E402
    CandidateSample,
    MAX_AGGREGATE_POSITION_RMSE_RATIO,
    MAX_POSITION_P95_RATIO,
    MAX_VELOCITY_P95_RATIO,
    challenge_gate,
    held_out_state_gate,
    position_correction,
    replay_window,
    validate_paths,
    velocity_correction,
)


def sample(time_s: float, ex: float = 0.10, speed: float = 0.10, reject_mask: int = 0) -> SampleInput:
    return SampleInput(
        row_index=int(round(time_s * 20.0)),
        time_s=time_s,
        reject_mask=reject_mask,
        baseline_x=0.0,
        baseline_y=0.0,
        previous_x=0.0,
        previous_y=0.0,
        estimated_ex=ex,
        estimated_ey=0.0,
        estimated_rvx=speed,
        estimated_rvy=0.0,
        estimated_deck_vx=0.0,
        estimated_deck_vy=0.0,
        estimated_deck_ax=0.0,
        estimated_deck_ay=0.0,
        truth_ex=0.10,
        truth_ey=0.0,
        truth_rvx=0.10,
        truth_rvy=0.0,
        truth_deck_ax=0.0,
        truth_deck_ay=0.0,
        in_long_zero_streak=False,
        in_long_speed_break_tail=False,
        is_long_speed_break_endpoint=False,
    )


def candidate(
    time_s: float,
    *,
    ex: float = 0.10,
    speed: float = 0.10,
    joint_valid: bool = True,
    candidate_error: float | None = None,
    candidate_speed: float | None = None,
) -> CandidateSample:
    source = sample(time_s, ex=ex, speed=speed)
    return CandidateSample(
        source=source,
        position_valid=joint_valid,
        velocity_valid=joint_valid,
        joint_valid=joint_valid,
        position_correction_n_m=0.0,
        position_correction_e_m=0.0,
        velocity_correction_n_mps=0.0,
        velocity_correction_e_mps=0.0,
        baseline_deck_position_error_m=0.1,
        candidate_deck_position_error_m=0.08,
        baseline_deck_velocity_error_mps=0.1,
        candidate_deck_velocity_error_mps=0.08,
        candidate_relative_error_m=ex if candidate_error is None else candidate_error,
        candidate_relative_speed_mps=speed if candidate_speed is None else candidate_speed,
    )


class JointFixedLagStateReconstructionTest(unittest.TestCase):
    def test_position_correction_uses_shared_zero_intercept_weights(self) -> None:
        feature = TwoBinFeature(True, 0.01, 1.0, -2.0, 3.0, 4.0, 2, 2)
        fit = FixedLagFit(True, 10, 2, (2.0, 1.0), 2.0, 0.5, -0.25, 0.0, 0.0)
        valid, north, east = position_correction(feature, fit)
        self.assertTrue(valid)
        self.assertAlmostEqual(north, 0.5 * 1.0 - 0.25 * 3.0)
        self.assertAlmostEqual(east, 0.5 * -2.0 - 0.25 * 4.0)

    def test_velocity_correction_keeps_frozen_coefficients(self) -> None:
        feature = TwoBinFeature(True, 0.01, 0.2, -0.3, 0.4, 0.5, 2, 2)
        valid, north, east = velocity_correction(feature)
        self.assertTrue(valid)
        self.assertAlmostEqual(north, FROZEN_W_RECENT * 0.2 + FROZEN_W_OLD * 0.4)
        self.assertAlmostEqual(east, FROZEN_W_RECENT * -0.3 + FROZEN_W_OLD * 0.5)

    def test_invalid_candidate_falls_back_to_production_state(self) -> None:
        rows = [candidate(0.05 * i, joint_valid=False) for i in range(25)]
        baseline = replay_window(rows, False)
        reconstructed = replay_window(rows, True)
        self.assertEqual(baseline.open_transition_times_s, reconstructed.open_transition_times_s)
        self.assertEqual(len(reconstructed.open_transition_times_s), 1)
        self.assertAlmostEqual(reconstructed.open_transition_times_s[0], 1.0)

    def test_candidate_target_state_can_break_one_second_dwell(self) -> None:
        rows = [candidate(0.05 * i) for i in range(25)]
        rows[10] = candidate(0.50, candidate_error=0.20)
        replayed = replay_window(rows, True)
        self.assertEqual(replayed.open_transition_times_s, ())
        self.assertLess(replayed.longest_satisfied_dwell_s, 1.0)

    def test_held_out_state_gate_requires_every_registered_ratio(self) -> None:
        def episode(position_ratio: float = 0.8, velocity_ratio: float = 1.0) -> dict:
            return {
                "candidate_availability_fraction": 1.0,
                "position_p95_ratio": position_ratio,
                "velocity_p95_ratio": velocity_ratio,
                "baseline_position_error_m": {"mean": 0.10, "rmse": 0.10},
                "candidate_position_error_m": {"mean": 0.08, "rmse": 0.08},
                "candidate_valid_count": 100,
            }

        good = [episode() for _ in range(4)]
        result = held_out_state_gate(good)
        self.assertTrue(result["pass"])
        self.assertLessEqual(result["aggregate_position_rmse_ratio"], MAX_AGGREGATE_POSITION_RMSE_RATIO)

        bad = [episode() for _ in range(4)]
        bad[2]["position_p95_ratio"] = MAX_POSITION_P95_RATIO + 0.01
        self.assertFalse(held_out_state_gate(bad)["pass"])
        bad = [episode() for _ in range(4)]
        bad[1]["velocity_p95_ratio"] = MAX_VELOCITY_P95_RATIO + 0.01
        self.assertFalse(held_out_state_gate(bad)["pass"])

    def test_data_split_rejects_held_out_leakage(self) -> None:
        design = [
            Path("x/combined_s1/bag"),
            Path("x/rigid_body_motion_s1/bag"),
        ]
        held = [
            Path("x/combined_s2/bag"),
            Path("x/combined_s3/bag"),
            Path("x/rigid_body_motion_s2/bag"),
            Path("x/rigid_body_motion_s3/bag"),
        ]
        validate_paths(
            design,
            held,
            Path("x/primary/bag"),
            Path("x/static/bag"),
            Path("x/rollpitch/bag"),
        )
        with self.assertRaises(ValueError):
            validate_paths(
                [Path("x/combined_s2/bag"), Path("x/rigid_body_motion_s1/bag")],
                held,
                Path("x/primary/bag"),
                Path("x/static/bag"),
                Path("x/rollpitch/bag"),
            )

    def test_challenge_gate_requires_zero_false_open_and_rollpitch_retention(self) -> None:
        def row(false_open: int = 0, retention: float | None = None) -> dict:
            return {
                "candidate_availability_fraction": 1.0,
                "baseline_landing_window_replay_contract": {"pass": True},
                "candidate_landing_window": {
                    "GT_false_open_transition_count": false_open,
                    "GT_valid_production_open_retention_fraction": retention,
                },
            }

        self.assertTrue(challenge_gate(row(), row(), row(retention=1.0))["pass"])
        self.assertFalse(challenge_gate(row(false_open=1), row(), row(retention=1.0))["pass"])
        self.assertFalse(challenge_gate(row(), row(), row(retention=0.0))["pass"])


if __name__ == "__main__":
    unittest.main()
