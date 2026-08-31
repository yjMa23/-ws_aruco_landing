#!/usr/bin/env python3
"""Offline upper-bound for capture-only ideal-GNSS velocity control.

The full-time GNSS_VISUAL_RELATIVE_VELOCITY experiment failed because large initial
position error drove the velocity command into saturation.  That does not test its
intended use as a *capture hold* once the existing B1+Relative-MPC controller has
already reached an instantaneous Reactive Landing Window safe sample.

For recorded samples with ``reject_mask == 0`` only, this script compares:

  baseline PX4 effective velocity target
      = 0.95 * (p_sp - p_uav) + recorded_velocity_ff

  capture candidate
      = v_deck_gnss_ideal + 0.45 * e_est

The candidate is clamped to the existing 1.5 m/s horizontal velocity limit.  Ground
Truth is used offline only to measure target error relative to deck velocity and to
classify whether the candidate-minus-baseline change points along the true
``v_deck-v_uav`` catch-up direction.  Nothing here changes online control or authorizes
descent.

Pre-registered gate:
- every episode candidate P95 velocity-target error must not regress;
- matrix worst P95 must improve >=20%;
- candidate-minus-baseline assisting fraction >=70%;
- opposing fraction <=10%.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_capture_phase_relative_velocity_damping import summary
from analyze_capture_phase_velocity_weight_counterfactual import (
    interpolate_uav,
    load_rejects,
    nearest_reject,
)
from analyze_ideal_gnss_velocity_upper_bound import (
    GNSS_TIMEOUT_S,
    PX4_XY_POSITION_GAIN,
    TimedSetpoint,
    TimedVector2,
    clamp_norm,
    latest_at_or_before,
    load_controller_streams,
    nearest,
)
from analyze_prediction_informed_mpc_reference_counterfactual import load_inputs
from analyze_prediction_informed_reference_lag import interpolate_deck, load_episode

POSITION_GAIN = 0.45
MAX_VELOCITY_MPS = 1.5
MINIMUM_WORST_P95_IMPROVEMENT = 0.20
MINIMUM_ASSISTING_FRACTION = 0.70
MAXIMUM_OPPOSING_FRACTION = 0.10
PROJECTION_DEADBAND_MPS = 0.005
PAIR_TOLERANCE_S = 0.035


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
    deck, uav, landing_states = load_episode(bag)
    rejects = load_rejects(bag, landing_states)
    reject_times = [item[0] for item in rejects]
    _, mpc_states, _, _, _ = load_inputs(bag)
    setpoints, local_positions, gnss_velocities, _ = load_controller_streams(bag)
    setpoint_times = [item.time_s for item in setpoints]
    local_times = [item.time_s for item in local_positions]
    gnss_times = [item.time_s for item in gnss_velocities]

    baseline_errors: list[float] = []
    candidate_errors: list[float] = []
    delta_projections: list[float] = []
    candidate_norms: list[float] = []
    true_speed_norms: list[float] = []
    assisting = opposing = neutral = 0
    capture_count = 0

    for state in mpc_states:
        if nearest_reject(rejects, reject_times, state.time_s) != 0:
            continue
        setpoint = nearest_setpoint(setpoints, setpoint_times, state.time_s)
        local = nearest(local_positions, local_times, state.time_s)
        gnss = latest_at_or_before(gnss_velocities, gnss_times, state.time_s)
        deck_truth = interpolate_deck(deck, state.time_s)
        uav_velocity = interpolate_uav(uav, state.time_s)
        if None in (setpoint, local, gnss, deck_truth, uav_velocity):
            continue
        assert setpoint is not None and local is not None and gnss is not None
        assert deck_truth is not None and uav_velocity is not None

        baseline_x = PX4_XY_POSITION_GAIN * (setpoint.px - local.x) + setpoint.vfx
        baseline_y = PX4_XY_POSITION_GAIN * (setpoint.py - local.y) + setpoint.vfy
        candidate_x, candidate_y = clamp_norm(
            gnss.x + POSITION_GAIN * state.ex,
            gnss.y + POSITION_GAIN * state.ey,
            MAX_VELOCITY_MPS,
        )
        baseline_errors.append(
            math.hypot(
                baseline_x - deck_truth.velocity_x,
                baseline_y - deck_truth.velocity_y,
            )
        )
        candidate_errors.append(
            math.hypot(
                candidate_x - deck_truth.velocity_x,
                candidate_y - deck_truth.velocity_y,
            )
        )
        candidate_norms.append(math.hypot(candidate_x, candidate_y))

        true_x = deck_truth.velocity_x - uav_velocity[0]
        true_y = deck_truth.velocity_y - uav_velocity[1]
        true_norm = math.hypot(true_x, true_y)
        true_speed_norms.append(true_norm)
        if true_norm > 1.0e-9:
            delta_x = candidate_x - baseline_x
            delta_y = candidate_y - baseline_y
            projection = (delta_x * true_x + delta_y * true_y) / true_norm
            delta_projections.append(projection)
            if projection > PROJECTION_DEADBAND_MPS:
                assisting += 1
            elif projection < -PROJECTION_DEADBAND_MPS:
                opposing += 1
            else:
                neutral += 1
        capture_count += 1

    if not baseline_errors:
        raise RuntimeError(f"{bag}: no paired capture samples")
    baseline = summary(baseline_errors)
    candidate = summary(candidate_errors)
    classified = assisting + opposing + neutral
    assisting_fraction = assisting / classified if classified else 0.0
    opposing_fraction = opposing / classified if classified else 1.0
    p95_not_regressed = float(candidate["p95"]) <= float(baseline["p95"])
    return {
        "bag": str(bag),
        "capture_sample_count": capture_count,
        "baseline_effective_velocity_target_error_mps": baseline,
        "candidate_ideal_gnss_velocity_target_error_mps": candidate,
        "p95_not_regressed": p95_not_regressed,
        "candidate_velocity_norm_mps": summary(candidate_norms),
        "true_relative_speed_norm_mps": summary(true_speed_norms),
        "candidate_minus_baseline_projection_along_true_vrel_mps": summary(delta_projections),
        "assisting_fraction": assisting_fraction,
        "opposing_fraction": opposing_fraction,
        "neutral_fraction": neutral / classified if classified else 0.0,
        "direction_gate_passed": (
            classified > 0
            and assisting_fraction >= MINIMUM_ASSISTING_FRACTION
            and opposing_fraction <= MAXIMUM_OPPOSING_FRACTION
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst = max(float(item["baseline_effective_velocity_target_error_mps"]["p95"]) for item in episodes)
    candidate_worst = max(float(item["candidate_ideal_gnss_velocity_target_error_mps"]["p95"]) for item in episodes)
    improvement = (baseline_worst - candidate_worst) / baseline_worst
    gates = {
        "all_episode_p95_not_regressed": all(bool(item["p95_not_regressed"]) for item in episodes),
        "worst_p95_improvement_ge_20pct": improvement >= MINIMUM_WORST_P95_IMPROVEMENT,
        "all_episode_direction_gates_passed": all(bool(item["direction_gate_passed"]) for item in episodes),
    }
    supported = all(gates.values())
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline capture upper-bound evaluation only",
        "candidate": "during recorded reject_mask==0 only, XY velocity-only = ideal GNSS deck velocity + 0.45 * online estimated relative position",
        "pre_registered_gate": {
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
            "minimum_assisting_fraction": MINIMUM_ASSISTING_FRACTION,
            "maximum_opposing_fraction": MAXIMUM_OPPOSING_FRACTION,
        },
        "episodes": episodes,
        "baseline_worst_p95_mps": baseline_worst,
        "candidate_worst_p95_mps": candidate_worst,
        "worst_p95_improvement_fraction": improvement,
        "gates": gates,
        "supported": supported,
        "conclusion": (
            "CAPTURE_PHASE_IDEAL_GNSS_VELOCITY_ONLY_SUPPORTED"
            if supported
            else "CAPTURE_PHASE_IDEAL_GNSS_VELOCITY_ONLY_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
