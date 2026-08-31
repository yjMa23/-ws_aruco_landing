#!/usr/bin/env python3
"""Frozen-bag counterfactual for a PX4-position-loop-aware velocity feedforward adapter.

Candidate online math, before the existing feedforward limiter:

    v_eff_des = v_deck_est + k_capture * e_current
    v_ff_raw  = v_eff_des - MPC_XY_P * (p_B1 - p_uav)

The sent feedforward then uses the existing 1.5 m/s norm limit and 1.0 m/s^2 slew
limit. Thus PX4's effective XY velocity target is approximately
MPC_XY_P*(p_B1-p_uav)+v_ff_limited. Ground Truth is scoring-only.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from analyze_prediction_informed_mpc_reference_counterfactual import load_inputs, nearest_index
from analyze_px4_effective_velocity_reference import load_setpoints, interpolate_uav

MPC_XY_P = 0.95
CONTROL_DT_S = 0.05
MAX_FF_NORM_MPS = 1.5
MAX_FF_ACCEL_MPS2 = 1.0
MAX_FF_DELTA_MPS = CONTROL_DT_S * MAX_FF_ACCEL_MPS2
PAIR_TOLERANCE_S = 0.035
K_GRID = (0.0, 0.25, 0.50, 0.75, 0.95)
MIN_WORST_P95_IMPROVEMENT = 0.15
MIN_CONTRACTION_FRACTION = 0.55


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


def clamp_norm(x: float, y: float, limit: float) -> tuple[float, float]:
    norm = math.hypot(x, y)
    if norm <= limit or norm <= 0.0:
        return x, y
    scale = limit / norm
    return x * scale, y * scale


def nearest_uav(samples: Sequence[tuple[float, float, float, float, float]], time_s: float):
    times = [item[0] for item in samples]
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
    deck, uav, states = load_episode(bag)
    setpoints = load_setpoints(bag, states)
    _, mpc_states, _, deck_velocities, _ = load_inputs(bag)
    state_times = [item.time_s for item in mpc_states]
    deck_velocity_times = [item.time_s for item in deck_velocities]

    baseline_errors: list[float] = []
    candidates: dict[float, dict[str, Any]] = {
        k: {"errors": [], "contractions": 0, "count": 0, "ff_norms": [], "ff_deltas": []}
        for k in K_GRID
    }
    previous_ff: dict[float, tuple[float, float] | None] = {k: None for k in K_GRID}
    previous_time: dict[float, float | None] = {k: None for k in K_GRID}

    for sp in setpoints:
        state_index = nearest_index(state_times, sp.time_s)
        deck_velocity_index = nearest_index(deck_velocity_times, sp.time_s)
        u = nearest_uav(uav, sp.time_s)
        truth = interpolate_deck(deck, sp.time_s)
        if state_index is None or deck_velocity_index is None or u is None or truth is None:
            continue
        state = mpc_states[state_index]
        deck_velocity = deck_velocities[deck_velocity_index]
        pos_corr_x = MPC_XY_P * (sp.px - u[1])
        pos_corr_y = MPC_XY_P * (sp.py - u[2])
        baseline_vx = pos_corr_x + sp.vx
        baseline_vy = pos_corr_y + sp.vy
        baseline_errors.append(math.hypot(baseline_vx - truth.velocity_x, baseline_vy - truth.velocity_y))

        gt_ex = truth.position_x - u[1]
        gt_ey = truth.position_y - u[2]
        current_gt_error = math.hypot(gt_ex, gt_ey)
        for k in K_GRID:
            raw_ff_x = deck_velocity.x + k * state.ex - pos_corr_x
            raw_ff_y = deck_velocity.y + k * state.ey - pos_corr_y
            raw_ff_x, raw_ff_y = clamp_norm(raw_ff_x, raw_ff_y, MAX_FF_NORM_MPS)
            prev = previous_ff[k]
            prev_t = previous_time[k]
            if prev is None or prev_t is None or sp.time_s - prev_t > 0.15:
                limited_ff = clamp_norm(raw_ff_x, raw_ff_y, MAX_FF_DELTA_MPS)
            else:
                dx, dy = raw_ff_x - prev[0], raw_ff_y - prev[1]
                dx, dy = clamp_norm(dx, dy, MAX_FF_DELTA_MPS)
                limited_ff = (prev[0] + dx, prev[1] + dy)
                candidates[k]["ff_deltas"].append(math.hypot(dx, dy))
            previous_ff[k] = limited_ff
            previous_time[k] = sp.time_s
            candidates[k]["ff_norms"].append(math.hypot(*limited_ff))
            eff_x = pos_corr_x + limited_ff[0]
            eff_y = pos_corr_y + limited_ff[1]
            candidates[k]["errors"].append(math.hypot(eff_x - truth.velocity_x, eff_y - truth.velocity_y))
            next_ex = gt_ex + CONTROL_DT_S * (truth.velocity_x - eff_x)
            next_ey = gt_ey + CONTROL_DT_S * (truth.velocity_y - eff_y)
            if math.hypot(next_ex, next_ey) < current_gt_error:
                candidates[k]["contractions"] += 1
            candidates[k]["count"] += 1

    rows: dict[str, Any] = {}
    for k, data in candidates.items():
        count = int(data["count"])
        rows[f"{k:.2f}"] = {
            "effective_target_minus_gt_deck_velocity_mps": summary(data["errors"]),
            "ideal_one_step_gt_error_contraction_fraction": data["contractions"] / count if count else None,
            "sent_feedforward_norm_mps": summary(data["ff_norms"]),
            "sent_feedforward_delta_norm_mps": summary(data["ff_deltas"]),
        }
    return {
        "bag": str(bag),
        "paired_wait_samples": len(baseline_errors),
        "recorded_baseline_effective_target_minus_gt_deck_velocity_mps": summary(baseline_errors),
        "candidates": rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst = max(float(item["recorded_baseline_effective_target_minus_gt_deck_velocity_mps"]["p95"]) for item in episodes)
    table: list[dict[str, Any]] = []
    for k in K_GRID:
        key = f"{k:.2f}"
        p95s = [float(item["candidates"][key]["effective_target_minus_gt_deck_velocity_mps"]["p95"]) for item in episodes]
        contractions = [float(item["candidates"][key]["ideal_one_step_gt_error_contraction_fraction"]) for item in episodes]
        all_improve = all(
            p95 < float(item["recorded_baseline_effective_target_minus_gt_deck_velocity_mps"]["p95"])
            for p95, item in zip(p95s, episodes)
        )
        worst = max(p95s)
        improvement = (baseline_worst - worst) / baseline_worst
        table.append({
            "k_capture_per_s": k,
            "worst_episode_p95_mps": worst,
            "worst_p95_improvement_fraction": improvement,
            "minimum_episode_contraction_fraction": min(contractions),
            "all_episode_p95_improve": all_improve,
            "supported": all_improve and improvement >= MIN_WORST_P95_IMPROVEMENT and min(contractions) >= MIN_CONTRACTION_FRACTION,
        })
    selected = min(table, key=lambda row: (row["worst_episode_p95_mps"], -row["minimum_episode_contraction_fraction"], row["k_capture_per_s"]))
    supported = bool(selected["supported"])
    print(json.dumps({
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "candidate": "PX4-position-loop-aware velocity feedforward adapter",
        "constants": {
            "MPC_XY_P": MPC_XY_P,
            "max_ff_norm_mps": MAX_FF_NORM_MPS,
            "max_ff_acceleration_mps2": MAX_FF_ACCEL_MPS2,
        },
        "pre_registered_k_grid": list(K_GRID),
        "pre_registered_gate": {
            "minimum_worst_p95_improvement_fraction": MIN_WORST_P95_IMPROVEMENT,
            "all_episode_p95_must_improve": True,
            "minimum_episode_ideal_one_step_error_contraction_fraction": MIN_CONTRACTION_FRACTION,
        },
        "episodes": episodes,
        "baseline_worst_p95_mps": baseline_worst,
        "candidate_table": table,
        "selected": selected,
        "supported": supported,
        "conclusion": "POSITION_LOOP_AWARE_VELOCITY_ADAPTER_SUPPORTED" if supported else "POSITION_LOOP_AWARE_VELOCITY_ADAPTER_NOT_SUPPORTED",
    }, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
