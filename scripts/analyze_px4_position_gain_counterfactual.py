#!/usr/bin/env python3
"""Offline PX4 MPC_XY_P counterfactual on the frozen gain=0.25 B1+MPC bags.

PX4 PositionControl forms the horizontal velocity target before limiting as

    v_sp = MPC_XY_P * (p_sp - p_uav) + v_ff.

The recorded position target and velocity feedforward are held fixed. Ground Truth is used
only to score v_sp against deck velocity. This selects at most one global position P gain for
a later safe-altitude SITL A/B; it does not alter online control.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

from analyze_px4_effective_velocity_reference import (
    interpolate_uav,
    load_setpoints,
    summary,
)
from analyze_prediction_informed_reference_lag import interpolate_deck, load_episode

GAIN_GRID = (0.40, 0.55, 0.70, 0.85, 0.95, 1.10)
BASELINE_GAIN = 0.95
MINIMUM_WORST_P95_IMPROVEMENT = 0.20


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    setpoints = load_setpoints(bag, states)
    errors: dict[float, list[float]] = {gain: [] for gain in GAIN_GRID}
    paired = 0
    for setpoint in setpoints:
        uav_state = interpolate_uav(uav, setpoint.time_s)
        truth = interpolate_deck(deck, setpoint.time_s)
        if uav_state is None or truth is None:
            continue
        ex = setpoint.px - uav_state[0]
        ey = setpoint.py - uav_state[1]
        for gain in GAIN_GRID:
            vx = gain * ex + setpoint.vx
            vy = gain * ey + setpoint.vy
            errors[gain].append(math.hypot(vx - truth.velocity_x, vy - truth.velocity_y))
        paired += 1
    return {
        "bag": str(bag),
        "paired_wait_samples": paired,
        "gain_error_mps": {
            f"{gain:.2f}": summary(errors[gain]) for gain in GAIN_GRID
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(bag) for bag in args.bags]
    baseline_key = f"{BASELINE_GAIN:.2f}"
    baseline_worst = max(
        float(episode["gain_error_mps"][baseline_key]["p95"])
        for episode in episodes
    )
    candidates: list[dict[str, Any]] = []
    for gain in GAIN_GRID:
        key = f"{gain:.2f}"
        p95s = [float(episode["gain_error_mps"][key]["p95"]) for episode in episodes]
        baseline_p95s = [
            float(episode["gain_error_mps"][baseline_key]["p95"])
            for episode in episodes
        ]
        worst = max(p95s)
        improvement = (baseline_worst - worst) / baseline_worst
        all_improve = all(candidate < baseline for candidate, baseline in zip(p95s, baseline_p95s))
        candidates.append({
            "mpc_xy_p": gain,
            "worst_episode_p95_mps": worst,
            "improvement_fraction_vs_0p95": improvement,
            "all_episode_p95_improve": all_improve,
            "supported_by_gate": (
                gain != BASELINE_GAIN
                and all_improve
                and improvement >= MINIMUM_WORST_P95_IMPROVEMENT
            ),
        })
    selected = min(
        candidates,
        key=lambda item: (float(item["worst_episode_p95_mps"]), float(item["mpc_xy_p"])),
    )
    supported = bool(selected["supported_by_gate"])
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "frozen_velocity_feedforward_source": "recorded gain=0.25 TrajectorySetpoint velocity",
        "pre_registered_gain_grid": list(GAIN_GRID),
        "baseline_mpc_xy_p": BASELINE_GAIN,
        "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
        "episodes": episodes,
        "baseline_worst_episode_p95_mps": baseline_worst,
        "candidates": candidates,
        "selected_mpc_xy_p": selected["mpc_xy_p"],
        "supported": supported,
        "conclusion": (
            "PX4_XY_POSITION_GAIN_COUNTERFACTUAL_SUPPORTED"
            if supported else "PX4_XY_POSITION_GAIN_COUNTERFACTUAL_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
