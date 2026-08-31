#!/usr/bin/env python3
"""Offline upper-bound for capture-phase PX4 effective-velocity overspeed clamping.

The formal B1+Relative-MPC bags show that even when the online Reactive Landing Window
instantaneously has ``reject_mask == 0``, the PX4 effective XY velocity target can differ
from deck velocity by 0.3+ m/s.  This candidate preserves the baseline catch-up direction
but caps its magnitude around ideal GNSS deck velocity:

    v_eff_des = v_gnss + clamp_norm(v_eff_baseline - v_gnss, 0.15 m/s)

Only capture samples (recorded reject_mask==0) are modified.  The corresponding velocity
feedforward is solved algebraically while the recorded position target is unchanged, then
passed through the existing 1.5 m/s feedforward norm limit and 1.0 m/s^2 slew limit.  On
leaving capture, the counterfactual immediately returns to the recorded baseline path.
Ground Truth is used offline only to score the effective target against true deck velocity.
No threshold, controller, or descent logic is changed by this script.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_capture_phase_relative_velocity_damping import summary
from analyze_capture_phase_velocity_weight_counterfactual import load_rejects, nearest_reject
from analyze_ideal_gnss_velocity_upper_bound import (
    PX4_XY_POSITION_GAIN,
    TimedSetpoint,
    clamp_norm,
    latest_at_or_before,
    load_controller_streams,
    nearest,
)
from analyze_prediction_informed_reference_lag import interpolate_deck, load_episode

CAPTURE_EFFECTIVE_RELATIVE_TARGET_LIMIT_MPS = 0.15
MAXIMUM_FEEDFORWARD_MPS = 1.5
MAXIMUM_FEEDFORWARD_ACCELERATION_MPS2 = 1.0
PAIR_TOLERANCE_S = 0.035
MINIMUM_WORST_P95_IMPROVEMENT = 0.20
MAXIMUM_CANDIDATE_P95_ERROR_MPS = 0.20


def nearest_setpoint(samples: Sequence[TimedSetpoint], times: Sequence[float], time_s: float) -> TimedSetpoint | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    return samples[best] if abs(times[best] - time_s) <= PAIR_TOLERANCE_S else None


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, _, landing_states = load_episode(bag)
    rejects = load_rejects(bag, landing_states)
    reject_times = [item[0] for item in rejects]
    setpoints, local_positions, gnss_velocities, _ = load_controller_streams(bag)
    local_times = [item.time_s for item in local_positions]
    gnss_times = [item.time_s for item in gnss_velocities]

    baseline_errors: list[float] = []
    candidate_errors: list[float] = []
    baseline_relative_target_norms: list[float] = []
    candidate_relative_target_norms: list[float] = []
    candidate_ff_norms: list[float] = []
    candidate_ff_step_norms: list[float] = []
    desired_ff_norms: list[float] = []
    capture_count = 0
    modified_count = 0

    candidate_ff: tuple[float, float] | None = None
    previous_time: float | None = None
    in_capture = False

    for setpoint in setpoints:
        local = nearest(local_positions, local_times, setpoint.time_s)
        gnss = latest_at_or_before(gnss_velocities, gnss_times, setpoint.time_s)
        deck_truth = interpolate_deck(deck, setpoint.time_s)
        reject_mask = nearest_reject(rejects, reject_times, setpoint.time_s)
        if local is None or gnss is None or deck_truth is None or reject_mask is None:
            in_capture = False
            candidate_ff = None
            previous_time = setpoint.time_s
            continue

        pos_term_x = PX4_XY_POSITION_GAIN * (setpoint.px - local.x)
        pos_term_y = PX4_XY_POSITION_GAIN * (setpoint.py - local.y)
        baseline_eff_x = pos_term_x + setpoint.vfx
        baseline_eff_y = pos_term_y + setpoint.vfy

        if reject_mask != 0:
            in_capture = False
            candidate_ff = None
            previous_time = setpoint.time_s
            continue

        capture_count += 1
        baseline_rel_x = baseline_eff_x - gnss.x
        baseline_rel_y = baseline_eff_y - gnss.y
        desired_rel_x, desired_rel_y = clamp_norm(
            baseline_rel_x,
            baseline_rel_y,
            CAPTURE_EFFECTIVE_RELATIVE_TARGET_LIMIT_MPS,
        )
        desired_eff_x = gnss.x + desired_rel_x
        desired_eff_y = gnss.y + desired_rel_y
        desired_ff_x = desired_eff_x - pos_term_x
        desired_ff_y = desired_eff_y - pos_term_y
        desired_ff_x, desired_ff_y = clamp_norm(
            desired_ff_x, desired_ff_y, MAXIMUM_FEEDFORWARD_MPS
        )
        desired_ff_norms.append(math.hypot(desired_ff_x, desired_ff_y))

        if not in_capture or candidate_ff is None or previous_time is None:
            candidate_ff = (setpoint.vfx, setpoint.vfy)
            dt_s = 0.05
        else:
            dt_s = max(1.0e-6, min(0.20, setpoint.time_s - previous_time))
        max_delta = MAXIMUM_FEEDFORWARD_ACCELERATION_MPS2 * dt_s
        delta_x = desired_ff_x - candidate_ff[0]
        delta_y = desired_ff_y - candidate_ff[1]
        delta_x, delta_y = clamp_norm(delta_x, delta_y, max_delta)
        next_ff = (candidate_ff[0] + delta_x, candidate_ff[1] + delta_y)
        next_ff = clamp_norm(next_ff[0], next_ff[1], MAXIMUM_FEEDFORWARD_MPS)
        candidate_ff_step_norms.append(math.hypot(next_ff[0] - candidate_ff[0], next_ff[1] - candidate_ff[1]))
        candidate_ff = next_ff
        candidate_ff_norms.append(math.hypot(candidate_ff[0], candidate_ff[1]))
        candidate_eff_x = pos_term_x + candidate_ff[0]
        candidate_eff_y = pos_term_y + candidate_ff[1]

        baseline_error = math.hypot(
            baseline_eff_x - deck_truth.velocity_x,
            baseline_eff_y - deck_truth.velocity_y,
        )
        candidate_error = math.hypot(
            candidate_eff_x - deck_truth.velocity_x,
            candidate_eff_y - deck_truth.velocity_y,
        )
        baseline_errors.append(baseline_error)
        candidate_errors.append(candidate_error)
        baseline_relative_target_norms.append(math.hypot(baseline_rel_x, baseline_rel_y))
        candidate_relative_target_norms.append(math.hypot(candidate_eff_x - gnss.x, candidate_eff_y - gnss.y))
        if candidate_error + 1.0e-9 < baseline_error:
            modified_count += 1
        in_capture = True
        previous_time = setpoint.time_s

    if not baseline_errors:
        raise RuntimeError(f"{bag}: no capture samples")
    baseline = summary(baseline_errors)
    candidate = summary(candidate_errors)
    improvement = (float(baseline["p95"]) - float(candidate["p95"])) / float(baseline["p95"])
    gates = {
        "candidate_p95_not_regressed": float(candidate["p95"]) <= float(baseline["p95"]),
        "candidate_p95_le_0p20_mps": float(candidate["p95"]) <= MAXIMUM_CANDIDATE_P95_ERROR_MPS,
        "feedforward_norm_within_1p5_mps": max(candidate_ff_norms, default=math.inf) <= MAXIMUM_FEEDFORWARD_MPS + 1.0e-9,
        "candidate_has_improving_samples": modified_count > 0,
    }
    return {
        "bag": str(bag),
        "capture_sample_count": capture_count,
        "samples_with_lower_gt_velocity_target_error": modified_count,
        "baseline_effective_velocity_target_error_mps": baseline,
        "candidate_effective_velocity_target_error_mps": candidate,
        "episode_p95_improvement_fraction": improvement,
        "baseline_effective_target_relative_to_ideal_gnss_mps": summary(baseline_relative_target_norms),
        "candidate_effective_target_relative_to_ideal_gnss_mps": summary(candidate_relative_target_norms),
        "candidate_velocity_feedforward_norm_mps": summary(candidate_ff_norms),
        "candidate_velocity_feedforward_step_norm_mps": summary(candidate_ff_step_norms),
        "desired_velocity_feedforward_norm_mps": summary(desired_ff_norms),
        "gates": gates,
        "passed": all(gates.values()),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst = max(float(item["baseline_effective_velocity_target_error_mps"]["p95"]) for item in episodes)
    candidate_worst = max(float(item["candidate_effective_velocity_target_error_mps"]["p95"]) for item in episodes)
    worst_improvement = (baseline_worst - candidate_worst) / baseline_worst
    gates = {
        "all_episode_gates_passed": all(bool(item["passed"]) for item in episodes),
        "worst_p95_improvement_ge_20pct": worst_improvement >= MINIMUM_WORST_P95_IMPROVEMENT,
    }
    supported = all(gates.values())
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline capture upper-bound evaluation only",
        "candidate": "during recorded reject_mask==0, clamp baseline PX4 effective XY velocity target to within 0.15 m/s of ideal GNSS deck velocity by modifying velocity feedforward only, with production FF norm/slew limits",
        "pre_registered_gate": {
            "capture_effective_relative_target_limit_mps": CAPTURE_EFFECTIVE_RELATIVE_TARGET_LIMIT_MPS,
            "candidate_p95_error_limit_mps": MAXIMUM_CANDIDATE_P95_ERROR_MPS,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
            "maximum_feedforward_mps": MAXIMUM_FEEDFORWARD_MPS,
            "maximum_feedforward_acceleration_mps2": MAXIMUM_FEEDFORWARD_ACCELERATION_MPS2,
        },
        "episodes": episodes,
        "baseline_worst_p95_mps": baseline_worst,
        "candidate_worst_p95_mps": candidate_worst,
        "worst_p95_improvement_fraction": worst_improvement,
        "gates": gates,
        "supported": supported,
        "conclusion": (
            "CAPTURE_PHASE_EFFECTIVE_VELOCITY_CLAMP_SUPPORTED"
            if supported
            else "CAPTURE_PHASE_EFFECTIVE_VELOCITY_CLAMP_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
