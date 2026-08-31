#!/usr/bin/env python3
"""Frozen-bag promotion gate for the ROS-free relative velocity-command MPC.

The candidate uses only recorded online quantities: current Relative MPC position error,
current estimated deck velocity, and PX4 local UAV velocity for continuity initialization.
Ground Truth is scoring-only.  The recorded baseline comparator is PX4's effective XY
velocity target reconstructed from the existing B1 position setpoint and velocity
feedforward using the frozen MPC_XY_P=0.95.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import subprocess
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_mpc_reference_counterfactual import (
    TimedMpcState,
    TimedVector2,
    load_inputs,
    nearest_index,
)
from analyze_prediction_informed_reference_lag import interpolate_deck, load_episode, percentile
from analyze_px4_effective_velocity_reference import interpolate_uav, load_setpoints

PX4_XY_P = 0.95
PAIR_TOLERANCE_S = 0.04
MAXIMUM_COMMAND_INCREMENT_MPS = 0.075
NUMERICAL_INCREMENT_TOLERANCE_MPS = 0.003
MINIMUM_WORST_P95_IMPROVEMENT = 0.15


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


def nearest_setpoint(setpoints: Sequence[Any], time_s: float) -> Any | None:
    if not setpoints:
        return None
    times = [item.time_s for item in setpoints]
    index = bisect.bisect_left(times, time_s)
    candidates = []
    if index < len(setpoints):
        candidates.append(setpoints[index])
    if index > 0:
        candidates.append(setpoints[index - 1])
    best = min(candidates, key=lambda item: abs(item.time_s - time_s))
    return best if abs(best.time_s - time_s) <= PAIR_TOLERANCE_S else None


def run_helper(helper: Path, rows: Sequence[tuple[float, ...]]) -> list[dict[str, Any]]:
    payload = "".join(" ".join(f"{value:.17g}" for value in row) + "\n" for row in rows)
    completed = subprocess.run(
        [str(helper)], input=payload, text=True, capture_output=True, check=False
    )
    if completed.returncode != 0:
        raise RuntimeError(f"helper failed ({completed.returncode}): {completed.stderr}")
    outputs: list[dict[str, Any]] = []
    for line in completed.stdout.splitlines():
        values = line.split()
        if len(values) != 7:
            raise RuntimeError(f"unexpected helper output: {line}")
        outputs.append({
            "time_s": float(values[0]),
            "success": bool(int(values[1])),
            "vx": float(values[2]),
            "vy": float(values[3]),
            "solve_time_ms": float(values[4]),
            "iterations": int(values[5]),
            "warm_start": bool(int(values[6])),
        })
    if len(outputs) != len(rows):
        raise RuntimeError("helper row count mismatch")
    return outputs


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    _, mpc_states, _, deck_velocities, _ = load_inputs(bag)
    deck, uav, states = load_episode(bag)
    setpoints = load_setpoints(bag, states)
    deck_velocity_times = [sample.time_s for sample in deck_velocities]

    rows: list[tuple[float, ...]] = []
    metadata: list[dict[str, float]] = []
    for state in mpc_states:
        velocity_index = nearest_index(deck_velocity_times, state.time_s)
        uav_state = interpolate_uav(uav, state.time_s)
        truth = interpolate_deck(deck, state.time_s)
        setpoint = nearest_setpoint(setpoints, state.time_s)
        if velocity_index is None or uav_state is None or truth is None or setpoint is None:
            continue
        deck_velocity: TimedVector2 = deck_velocities[velocity_index]
        values = (
            state.time_s, state.ex, state.ey,
            deck_velocity.x, deck_velocity.y,
            uav_state[2], uav_state[3],
        )
        if not all(math.isfinite(value) for value in values):
            continue
        rows.append(values)
        baseline_vx = PX4_XY_P * (setpoint.px - uav_state[0]) + setpoint.vx
        baseline_vy = PX4_XY_P * (setpoint.py - uav_state[1]) + setpoint.vy
        metadata.append({
            "truth_vx": truth.velocity_x,
            "truth_vy": truth.velocity_y,
            "baseline_vx": baseline_vx,
            "baseline_vy": baseline_vy,
        })

    outputs = run_helper(helper, rows)
    solve_failures = sum(not output["success"] for output in outputs)
    candidate_errors: list[float] = []
    baseline_errors: list[float] = []
    increments: list[float] = []
    solve_times: list[float] = []
    previous: tuple[float, float] | None = None
    previous_time: float | None = None
    for output, meta in zip(outputs, metadata):
        if not output["success"]:
            previous = None
            previous_time = None
            continue
        candidate_errors.append(math.hypot(
            output["vx"] - meta["truth_vx"], output["vy"] - meta["truth_vy"]
        ))
        baseline_errors.append(math.hypot(
            meta["baseline_vx"] - meta["truth_vx"],
            meta["baseline_vy"] - meta["truth_vy"],
        ))
        solve_times.append(output["solve_time_ms"])
        if previous is not None and previous_time is not None and output["time_s"] - previous_time <= 0.10:
            increments.append(max(abs(output["vx"] - previous[0]), abs(output["vy"] - previous[1])))
        previous = (output["vx"], output["vy"])
        previous_time = output["time_s"]

    candidate = summary(candidate_errors)
    baseline = summary(baseline_errors)
    increment_summary = summary(increments)
    continuity_passed = bool(
        increment_summary["p95"] is not None
        and float(increment_summary["p95"])
        <= MAXIMUM_COMMAND_INCREMENT_MPS + NUMERICAL_INCREMENT_TOLERANCE_MPS
        and increment_summary["max"] is not None
        and float(increment_summary["max"])
        <= MAXIMUM_COMMAND_INCREMENT_MPS + NUMERICAL_INCREMENT_TOLERANCE_MPS
    )
    return {
        "bag": str(bag),
        "paired_wait_sample_count": len(rows),
        "strict_solve_failure_count": solve_failures,
        "candidate_velocity_command_minus_gt_deck_velocity_mps": candidate,
        "recorded_px4_effective_velocity_target_minus_gt_deck_velocity_mps": baseline,
        "candidate_command_increment_max_axis_mps": increment_summary,
        "candidate_solve_time_ms": summary(solve_times),
        "continuity_gate_passed": continuity_passed,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper", type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_velocity_mpc_counterfactual"),
    )
    args = parser.parse_args()
    episodes = [evaluate_episode(bag, args.helper) for bag in args.bags]
    candidate_p95s = [
        float(item["candidate_velocity_command_minus_gt_deck_velocity_mps"]["p95"])
        for item in episodes
    ]
    baseline_p95s = [
        float(item["recorded_px4_effective_velocity_target_minus_gt_deck_velocity_mps"]["p95"])
        for item in episodes
    ]
    candidate_worst = max(candidate_p95s)
    baseline_worst = max(baseline_p95s)
    improvement = (baseline_worst - candidate_worst) / baseline_worst
    all_episode_improve = all(candidate < baseline for candidate, baseline in zip(candidate_p95s, baseline_p95s))
    all_solved = all(int(item["strict_solve_failure_count"]) == 0 for item in episodes)
    all_continuous = all(bool(item["continuity_gate_passed"]) for item in episodes)
    supported = (
        all_solved and all_continuous and all_episode_improve
        and improvement >= MINIMUM_WORST_P95_IMPROVEMENT
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "candidate": "relative velocity-command MPC; no future twist/acceleration",
        "pre_registered_gate": {
            "all_replay_samples_strict_solved": True,
            "maximum_command_increment_mps": MAXIMUM_COMMAND_INCREMENT_MPS,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
            "all_episode_p95_must_improve": True,
        },
        "episodes": episodes,
        "aggregate": {
            "all_strict_solved": all_solved,
            "all_continuity_gates_passed": all_continuous,
            "all_episode_p95_improve": all_episode_improve,
            "baseline_worst_p95_mps": baseline_worst,
            "candidate_worst_p95_mps": candidate_worst,
            "worst_p95_improvement_fraction": improvement,
        },
        "supported": supported,
        "conclusion": (
            "RELATIVE_VELOCITY_COMMAND_MPC_COUNTERFACTUAL_SUPPORTED"
            if supported else "RELATIVE_VELOCITY_COMMAND_MPC_COUNTERFACTUAL_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
