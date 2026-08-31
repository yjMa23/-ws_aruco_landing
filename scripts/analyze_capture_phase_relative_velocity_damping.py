#!/usr/bin/env python3
"""Offline direction gate for capture-only velocity-setpoint relative damping.

Candidate: while the recorded Reactive Landing Window reject mask is exactly zero,
add ``beta * v_rel_est`` to the PX4 horizontal velocity setpoint.  Outside that dwell the
candidate is identically zero, so the frozen far-field B1+Relative-MPC path is unchanged.

The candidate beta is fixed at 0.25.  Ground Truth is offline-only and is used to test
whether the extra velocity command points along true ``v_deck-v_uav`` (the desired catch-up
direction).  This script does not modify online control or authorize descent.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_capture_phase_velocity_weight_counterfactual import (
    load_rejects,
    nearest_reject,
    interpolate_uav,
)
from analyze_prediction_informed_mpc_reference_counterfactual import load_inputs
from analyze_prediction_informed_reference_lag import interpolate_deck, load_episode

BETA = 0.25
PROJECTION_DEADBAND_MPS = 0.005
MINIMUM_ASSISTING_FRACTION = 0.70
MAXIMUM_OPPOSING_FRACTION = 0.10
MAXIMUM_EXTRA_VELOCITY_MPS = 0.05


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    fraction = position - lower
    return float(ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction)


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, landing_states = load_episode(bag)
    rejects = load_rejects(bag, landing_states)
    reject_times = [item[0] for item in rejects]
    _, states, _, _, _ = load_inputs(bag)

    projections: list[float] = []
    extra_norms: list[float] = []
    estimated_speed_norms: list[float] = []
    true_speed_norms: list[float] = []
    assisting = opposing = neutral = 0
    for state in states:
        reject_mask = nearest_reject(rejects, reject_times, state.time_s)
        if reject_mask != 0:
            continue
        deck_truth = interpolate_deck(deck, state.time_s)
        uav_velocity = interpolate_uav(uav, state.time_s)
        if deck_truth is None or uav_velocity is None:
            continue
        true_x = deck_truth.velocity_x - uav_velocity[0]
        true_y = deck_truth.velocity_y - uav_velocity[1]
        true_norm = math.hypot(true_x, true_y)
        estimated_norm = math.hypot(state.vx, state.vy)
        delta_x = BETA * state.vx
        delta_y = BETA * state.vy
        delta_norm = math.hypot(delta_x, delta_y)
        estimated_speed_norms.append(estimated_norm)
        true_speed_norms.append(true_norm)
        extra_norms.append(delta_norm)
        if true_norm <= 1.0e-9:
            continue
        projection = (delta_x * true_x + delta_y * true_y) / true_norm
        projections.append(projection)
        if projection > PROJECTION_DEADBAND_MPS:
            assisting += 1
        elif projection < -PROJECTION_DEADBAND_MPS:
            opposing += 1
        else:
            neutral += 1

    classified = assisting + opposing + neutral
    assisting_fraction = assisting / classified if classified else 0.0
    opposing_fraction = opposing / classified if classified else 1.0
    passed = (
        classified > 0
        and assisting_fraction >= MINIMUM_ASSISTING_FRACTION
        and opposing_fraction <= MAXIMUM_OPPOSING_FRACTION
        and max(extra_norms, default=math.inf) <= MAXIMUM_EXTRA_VELOCITY_MPS
    )
    return {
        "bag": str(bag),
        "capture_sample_count": classified,
        "assisting_count": assisting,
        "opposing_count": opposing,
        "neutral_count": neutral,
        "assisting_fraction": assisting_fraction,
        "opposing_fraction": opposing_fraction,
        "projection_along_true_relative_velocity_mps": summary(projections),
        "extra_velocity_command_norm_mps": summary(extra_norms),
        "estimated_relative_speed_norm_mps": summary(estimated_speed_norms),
        "true_relative_speed_norm_mps": summary(true_speed_norms),
        "passed": passed,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(bag) for bag in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline direction gate only",
        "candidate_beta": BETA,
        "candidate_scope": "recorded reject_mask == 0 only",
        "pre_registered_gate": {
            "minimum_assisting_fraction": MINIMUM_ASSISTING_FRACTION,
            "maximum_opposing_fraction": MAXIMUM_OPPOSING_FRACTION,
            "maximum_extra_velocity_mps": MAXIMUM_EXTRA_VELOCITY_MPS,
        },
        "episodes": episodes,
        "supported": all(item["passed"] for item in episodes),
    }
    result["conclusion"] = (
        "CAPTURE_PHASE_RELATIVE_VELOCITY_DAMPING_SUPPORTED"
        if result["supported"]
        else "CAPTURE_PHASE_RELATIVE_VELOCITY_DAMPING_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
