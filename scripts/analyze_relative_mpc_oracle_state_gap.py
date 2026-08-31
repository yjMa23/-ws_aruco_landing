#!/usr/bin/env python3
"""Offline oracle-state gap diagnostic for the existing Relative MPC.

Ground Truth is used only to construct a counterfactual current relative state and deck
acceleration.  The same ROS-free RelativeMpcController, constraints, horizon, and recorded
previous-control slew state are preserved.  Nothing from this script enters online control.

For each WAIT_LANDING_WINDOW control sample the script compares:
1. historical MPC first control;
2. a replay of the historical estimated MPC inputs (provenance check);
3. an oracle-state solve using GT deck state minus the recorded PX4 UAV local state.

The primary diagnostic is the one-step true relative-speed norm under the historical versus
oracle control, using the exact relative dynamics v_rel+ = v_rel + dt*(a_deck-u_uav).
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_mpc_reference_counterfactual import (
    PAIR_TOLERANCE_S,
    TimedMpcState,
    TimedVector2,
    load_inputs,
    nearest_index,
)
from analyze_prediction_informed_reference_lag import interpolate_deck, load_episode
from analyze_readiness_break_mechanisms import gt_deck_acceleration

DT_S = 0.05
UNSAFE_RELATIVE_SPEED_MPS = 0.15
BASELINE_REPLAY_P95_LIMIT_MPS2 = 0.03
ORACLE_MINIMUM_BETTER_FRACTION = 0.70
ORACLE_MINIMUM_MEAN_ONE_STEP_REDUCTION_MPS = 0.005


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    x = probability * (len(ordered) - 1)
    lo = int(math.floor(x))
    hi = int(math.ceil(x))
    if lo == hi:
        return float(ordered[lo])
    weight = x - lo
    return float(ordered[lo] * (1.0 - weight) + ordered[hi] * weight)


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "min": min(values),
        "max": max(values),
    }


def interpolate_uav(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float, float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [item[0] for item in samples]
    import bisect

    index = bisect.bisect_left(times, time_s)
    if index < len(samples) and abs(samples[index][0] - time_s) <= 1.0e-6:
        item = samples[index]
        return item[1], item[2], item[3], item[4]
    if index == 0 or index >= len(samples):
        return None
    before = samples[index - 1]
    after = samples[index]
    span = after[0] - before[0]
    if span <= 0.0:
        return None
    ratio = (time_s - before[0]) / span
    return tuple(
        before[field] + ratio * (after[field] - before[field])
        for field in range(1, 5)
    )


def helper_solve(helper: Path, rows: Sequence[tuple[float, ...]]) -> list[tuple[bool, float, float]]:
    payload = "".join(" ".join(f"{value:.17g}" for value in row) + "\n" for row in rows)
    completed = subprocess.run(
        [str(helper)], input=payload, text=True, capture_output=True, check=False
    )
    if completed.returncode != 0:
        raise RuntimeError(f"helper failed ({completed.returncode}): {completed.stderr}")
    outputs: list[tuple[bool, float, float]] = []
    for line in completed.stdout.splitlines():
        values = line.split()
        if len(values) != 11:
            raise RuntimeError(f"unexpected helper output: {line}")
        outputs.append((bool(int(values[1])), float(values[2]), float(values[3])))
    if len(outputs) != len(rows):
        raise RuntimeError("helper output row count mismatch")
    return outputs


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    _, states, controls, deck_velocities, deck_accelerations = load_inputs(bag)
    deck, uav, _ = load_episode(bag)
    state_times = [item.time_s for item in states]
    velocity_times = [item.time_s for item in deck_velocities]
    acceleration_times = [item.time_s for item in deck_accelerations]

    estimated_rows: list[tuple[float, ...]] = []
    oracle_rows: list[tuple[float, ...]] = []
    metadata: list[dict[str, float]] = []
    for index in range(1, len(controls)):
        control = controls[index]
        previous = controls[index - 1]
        if control.time_s - previous.time_s > 0.10:
            continue
        state_index = nearest_index(state_times, control.time_s)
        velocity_index = nearest_index(velocity_times, control.time_s)
        acceleration_index = nearest_index(acceleration_times, control.time_s)
        if None in (state_index, velocity_index, acceleration_index):
            continue
        assert state_index is not None and velocity_index is not None and acceleration_index is not None
        estimated_state: TimedMpcState = states[state_index]
        estimated_velocity: TimedVector2 = deck_velocities[velocity_index]
        estimated_acceleration: TimedVector2 = deck_accelerations[acceleration_index]

        deck_truth = interpolate_deck(deck, control.time_s)
        uav_state = interpolate_uav(uav, control.time_s)
        deck_accel = gt_deck_acceleration(deck, control.time_s)
        if deck_truth is None or uav_state is None or deck_accel is None:
            continue
        uav_x, uav_y, uav_vx, uav_vy = uav_state
        ex = deck_truth.position_x - uav_x
        ey = deck_truth.position_y - uav_y
        vrel_x = deck_truth.velocity_x - uav_vx
        vrel_y = deck_truth.velocity_y - uav_vy
        values = (
            ex, ey, vrel_x, vrel_y,
            deck_truth.velocity_x, deck_truth.velocity_y,
            deck_accel[0], deck_accel[1],
        )
        if not all(math.isfinite(value) for value in values):
            continue
        estimated_rows.append((
            control.time_s,
            estimated_state.ex, estimated_state.ey,
            estimated_state.vx, estimated_state.vy,
            estimated_velocity.x, estimated_velocity.y,
            1.0, estimated_acceleration.x, estimated_acceleration.y,
            previous.x, previous.y,
            0.0, 0.0,
        ))
        oracle_rows.append((
            control.time_s,
            ex, ey, vrel_x, vrel_y,
            deck_truth.velocity_x, deck_truth.velocity_y,
            1.0, deck_accel[0], deck_accel[1],
            previous.x, previous.y,
            0.0, 0.0,
        ))
        metadata.append({
            "historical_ux": control.x,
            "historical_uy": control.y,
            "vrel_x": vrel_x,
            "vrel_y": vrel_y,
            "deck_ax": deck_accel[0],
            "deck_ay": deck_accel[1],
        })

    estimated_outputs = helper_solve(helper, estimated_rows)
    oracle_outputs = helper_solve(helper, oracle_rows)
    replay_errors: list[float] = []
    one_step_historical: list[float] = []
    one_step_oracle: list[float] = []
    one_step_reductions: list[float] = []
    delta_projections: list[float] = []
    better = worse = neutral = 0
    unsafe_better = unsafe_total = 0
    oracle_solve_failures = estimated_solve_failures = 0

    for meta, estimated, oracle in zip(metadata, estimated_outputs, oracle_outputs):
        if not estimated[0]:
            estimated_solve_failures += 1
            continue
        if not oracle[0]:
            oracle_solve_failures += 1
            continue
        replay_errors.append(math.hypot(
            estimated[1] - meta["historical_ux"],
            estimated[2] - meta["historical_uy"],
        ))
        vx = meta["vrel_x"]
        vy = meta["vrel_y"]
        current_norm = math.hypot(vx, vy)
        hist_next = math.hypot(
            vx + DT_S * (meta["deck_ax"] - meta["historical_ux"]),
            vy + DT_S * (meta["deck_ay"] - meta["historical_uy"]),
        )
        oracle_next = math.hypot(
            vx + DT_S * (meta["deck_ax"] - oracle[1]),
            vy + DT_S * (meta["deck_ay"] - oracle[2]),
        )
        reduction = hist_next - oracle_next
        one_step_historical.append(hist_next)
        one_step_oracle.append(oracle_next)
        one_step_reductions.append(reduction)
        if current_norm > 1.0e-9:
            delta_projection = (
                (oracle[1] - meta["historical_ux"]) * vx
                + (oracle[2] - meta["historical_uy"]) * vy
            ) / current_norm
            delta_projections.append(delta_projection)
        if reduction > 0.005:
            better += 1
        elif reduction < -0.005:
            worse += 1
        else:
            neutral += 1
        if current_norm > UNSAFE_RELATIVE_SPEED_MPS:
            unsafe_total += 1
            if reduction > 0.005:
                unsafe_better += 1

    count = better + worse + neutral
    replay_p95 = percentile(replay_errors, 0.95)
    mean_reduction = sum(one_step_reductions) / len(one_step_reductions) if one_step_reductions else None
    supported = bool(
        count > 0
        and estimated_solve_failures == 0
        and oracle_solve_failures == 0
        and replay_p95 is not None
        and replay_p95 <= BASELINE_REPLAY_P95_LIMIT_MPS2
        and better / count >= ORACLE_MINIMUM_BETTER_FRACTION
        and mean_reduction is not None
        and mean_reduction >= ORACLE_MINIMUM_MEAN_ONE_STEP_REDUCTION_MPS
    )
    return {
        "bag": str(bag),
        "paired_sample_count": len(metadata),
        "estimated_replay_solve_failure_count": estimated_solve_failures,
        "oracle_solve_failure_count": oracle_solve_failures,
        "estimated_replay_first_control_error_mps2": summary(replay_errors),
        "historical_one_step_true_relative_speed_mps": summary(one_step_historical),
        "oracle_one_step_true_relative_speed_mps": summary(one_step_oracle),
        "historical_minus_oracle_one_step_speed_mps": summary(one_step_reductions),
        "oracle_minus_historical_control_projection_along_true_vrel_mps2": summary(delta_projections),
        "oracle_one_step_outcome_fraction": {
            "better_by_gt_0p005": better / count if count else None,
            "worse_by_gt_0p005": worse / count if count else None,
            "neutral": neutral / count if count else None,
            "unsafe_current_speed_better_fraction": unsafe_better / unsafe_total if unsafe_total else None,
        },
        "oracle_state_gap_supported": supported,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual"),
    )
    args = parser.parse_args()
    episodes = [evaluate_episode(bag, args.helper) for bag in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline oracle counterfactual only",
        "pre_registered_gate": {
            "baseline_replay_p95_limit_mps2": BASELINE_REPLAY_P95_LIMIT_MPS2,
            "minimum_oracle_better_fraction": ORACLE_MINIMUM_BETTER_FRACTION,
            "minimum_mean_one_step_speed_reduction_mps": ORACLE_MINIMUM_MEAN_ONE_STEP_REDUCTION_MPS,
        },
        "episodes": episodes,
        "aggregate": {
            "all_episode_oracle_state_gap_supported": all(
                bool(item["oracle_state_gap_supported"]) for item in episodes
            ),
            "minimum_oracle_better_fraction": min(
                float(item["oracle_one_step_outcome_fraction"]["better_by_gt_0p005"])
                for item in episodes
            ),
            "minimum_unsafe_oracle_better_fraction": min(
                float(item["oracle_one_step_outcome_fraction"]["unsafe_current_speed_better_fraction"])
                for item in episodes
            ),
            "minimum_mean_one_step_reduction_mps": min(
                float(item["historical_minus_oracle_one_step_speed_mps"]["mean"])
                for item in episodes
            ),
            "maximum_replay_p95_mps2": max(
                float(item["estimated_replay_first_control_error_mps2"]["p95"])
                for item in episodes
            ),
        },
    }
    result["conclusion"] = (
        "CURRENT_STATE_ESTIMATION_IS_PRIMARY_RELATIVE_MPC_GAP"
        if result["aggregate"]["all_episode_oracle_state_gap_supported"]
        else "ORACLE_CURRENT_STATE_DOES_NOT_CLOSE_RELATIVE_MPC_GAP"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["aggregate"]["all_episode_oracle_state_gap_supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
