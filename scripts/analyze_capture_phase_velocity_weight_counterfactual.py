#!/usr/bin/env python3
"""ROS-free counterfactual for capture-only Relative MPC velocity weighting.

Only samples whose recorded Reactive Landing Window reject mask is zero are used.
The historical scale-1 QP and a candidate with only relative-velocity state weights
scaled by 2x are solved on identical recorded state/input data. Ground Truth is used
offline only to determine whether the candidate control delta damps true relative
velocity. No result from this script changes online control or authorizes descent.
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
    BASELINE_REPLAY_MAX_LIMIT_MPS2,
    BASELINE_REPLAY_P95_LIMIT_MPS2,
    load_inputs,
    nearest_index,
    summary,
)
from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
)
from evaluate_deck_motion_shadow import load_ros_modules

REJECT_TOPIC = "/landing/window_reject_reasons"
PAIR_TOLERANCE_S = 0.04
PROJECTION_DEADBAND_MPS2 = 0.01
MINIMUM_DAMPING_FRACTION = 0.65
MAXIMUM_ANTI_DAMPING_FRACTION = 0.15


def interpolate_uav(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [item[0] for item in samples]
    index = bisect.bisect_left(times, time_s)
    if index < len(samples) and abs(samples[index][0] - time_s) <= 1.0e-6:
        return samples[index][3], samples[index][4]
    if index == 0 or index >= len(samples):
        return None
    before = samples[index - 1]
    after = samples[index]
    dt_s = after[0] - before[0]
    if dt_s <= 0.0:
        return None
    ratio = (time_s - before[0]) / dt_s
    return (
        before[3] + ratio * (after[3] - before[3]),
        before[4] + ratio * (after[4] - before[4]),
    )


def load_rejects(bag: Path, states: Sequence[tuple[float, str]]) -> list[tuple[float, int]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if REJECT_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {REJECT_TOPIC}")
    message_type = get_message(topic_types[REJECT_TOPIC])
    result: list[tuple[float, int]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != REJECT_TOPIC:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_type)
        result.append((time_s, int(message.data)))
    result.sort()
    return result


def nearest_reject(rejects: Sequence[tuple[float, int]], times: Sequence[float], time_s: float) -> int | None:
    if not rejects:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(rejects):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    return rejects[best][1] if abs(times[best] - time_s) <= PAIR_TOLERANCE_S else None


def run_counterfactual(bag: Path, helper: Path) -> dict[str, Any]:
    deck, uav, landing_states = load_episode(bag)
    rejects = load_rejects(bag, landing_states)
    reject_times = [item[0] for item in rejects]
    _, states, controls, deck_velocities, deck_accelerations = load_inputs(bag)
    control_times = [item.time_s for item in controls]
    deck_velocity_times = [item.time_s for item in deck_velocities]
    deck_acceleration_times = [item.time_s for item in deck_accelerations]

    rows: list[dict[str, float]] = []
    stdin_lines: list[str] = []
    for state in states:
        reject_mask = nearest_reject(rejects, reject_times, state.time_s)
        if reject_mask != 0:
            continue
        control_index = nearest_index(control_times, state.time_s)
        deck_velocity_index = nearest_index(deck_velocity_times, state.time_s)
        deck_acceleration_index = nearest_index(deck_acceleration_times, state.time_s)
        if None in (control_index, deck_velocity_index, deck_acceleration_index):
            continue
        assert control_index is not None
        assert deck_velocity_index is not None
        assert deck_acceleration_index is not None
        if control_index == 0:
            continue
        control = controls[control_index]
        previous_control = controls[control_index - 1]
        deck_velocity = deck_velocities[deck_velocity_index]
        deck_acceleration = deck_accelerations[deck_acceleration_index]
        deck_truth = interpolate_deck(deck, state.time_s)
        uav_velocity = interpolate_uav(uav, state.time_s)
        if deck_truth is None or uav_velocity is None:
            continue
        true_rvx = deck_truth.velocity_x - uav_velocity[0]
        true_rvy = deck_truth.velocity_y - uav_velocity[1]
        stdin_lines.append(
            " ".join(
                str(value)
                for value in (
                    state.time_s,
                    state.ex,
                    state.ey,
                    state.vx,
                    state.vy,
                    deck_velocity.x,
                    deck_velocity.y,
                    1,
                    deck_acceleration.x,
                    deck_acceleration.y,
                    previous_control.x,
                    previous_control.y,
                )
            )
        )
        rows.append(
            {
                "recorded_x": control.x,
                "recorded_y": control.y,
                "true_rvx": true_rvx,
                "true_rvy": true_rvy,
            }
        )

    if not rows:
        raise RuntimeError(f"{bag}: no instantaneous capture samples")
    completed = subprocess.run(
        [str(helper)],
        input="\n".join(stdin_lines) + "\n",
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"counterfactual helper failed with {completed.returncode}: {completed.stderr.strip()}"
        )
    lines = [line for line in completed.stdout.splitlines() if line.strip()]
    if len(lines) != len(rows):
        raise RuntimeError(f"helper row mismatch: expected {len(rows)}, got {len(lines)}")

    replay_errors: list[float] = []
    projections: list[float] = []
    delta_norms: list[float] = []
    baseline_times: list[float] = []
    capture_times: list[float] = []
    baseline_success = 0
    capture_success = 0
    damping = anti = neutral = 0
    for row, line in zip(rows, lines, strict=True):
        values = [float(value) for value in line.split()]
        if len(values) != 9:
            raise RuntimeError(f"invalid helper output: {line}")
        _, b_ok, bx, by, b_ms, c_ok, cx, cy, c_ms = values
        baseline_success += int(b_ok > 0.5)
        capture_success += int(c_ok > 0.5)
        if b_ok <= 0.5 or c_ok <= 0.5:
            continue
        replay_errors.append(math.hypot(bx - row["recorded_x"], by - row["recorded_y"]))
        baseline_times.append(b_ms)
        capture_times.append(c_ms)
        dx = cx - bx
        dy = cy - by
        delta_norms.append(math.hypot(dx, dy))
        speed = math.hypot(row["true_rvx"], row["true_rvy"])
        if speed <= 1.0e-6:
            continue
        projection = (dx * row["true_rvx"] + dy * row["true_rvy"]) / speed
        projections.append(projection)
        if projection > PROJECTION_DEADBAND_MPS2:
            damping += 1
        elif projection < -PROJECTION_DEADBAND_MPS2:
            anti += 1
        else:
            neutral += 1

    replay = summary(replay_errors)
    projection_summary = summary(projections)
    classified = damping + anti + neutral
    damping_fraction = damping / classified if classified else None
    anti_fraction = anti / classified if classified else None
    gates = {
        "all_baseline_solves_succeeded": baseline_success == len(rows),
        "all_capture_solves_succeeded": capture_success == len(rows),
        "baseline_replay_p95_le_0p03_mps2": (
            replay["p95"] is not None
            and float(replay["p95"]) <= BASELINE_REPLAY_P95_LIMIT_MPS2
        ),
        "baseline_replay_max_le_0p10_mps2": (
            replay["max"] is not None
            and float(replay["max"]) <= BASELINE_REPLAY_MAX_LIMIT_MPS2
        ),
        "true_relative_velocity_samples_exist": bool(projections),
        "damping_fraction_ge_0p65": (
            damping_fraction is not None and damping_fraction >= MINIMUM_DAMPING_FRACTION
        ),
        "anti_damping_fraction_le_0p15": (
            anti_fraction is not None and anti_fraction <= MAXIMUM_ANTI_DAMPING_FRACTION
        ),
        "mean_projection_positive": (
            projection_summary["mean"] is not None
            and float(projection_summary["mean"]) > 0.0
        ),
    }
    return {
        "bag": str(bag),
        "capture_sample_count": len(rows),
        "baseline_success_count": baseline_success,
        "capture_success_count": capture_success,
        "baseline_replay_error_mps2": replay,
        "capture_minus_baseline_projection_along_true_vrel_mps2": projection_summary,
        "damping_fraction": damping_fraction,
        "anti_damping_fraction": anti_fraction,
        "neutral_fraction": neutral / classified if classified else None,
        "control_delta_norm_mps2": summary(delta_norms),
        "baseline_solve_time_ms": summary(baseline_times),
        "capture_solve_time_ms": summary(capture_times),
        "gates": gates,
        "passed": all(gates.values()),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_capture_weight_counterfactual"),
    )
    parser.add_argument(
        "--candidate-label",
        default="velocity-state weight scale 2 only when recorded Reactive Landing Window reject_mask == 0",
    )
    args = parser.parse_args()
    if not args.helper.is_file():
        parser.error(f"counterfactual helper not found: {args.helper}")
    episodes = [run_counterfactual(path, args.helper.resolve()) for path in args.bags]
    supported = all(item["passed"] for item in episodes)
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline direction gate only",
        "candidate": args.candidate_label,
        "pre_registered_gates": {
            "minimum_damping_fraction": MINIMUM_DAMPING_FRACTION,
            "maximum_anti_damping_fraction": MAXIMUM_ANTI_DAMPING_FRACTION,
            "baseline_replay_p95_limit_mps2": BASELINE_REPLAY_P95_LIMIT_MPS2,
            "baseline_replay_max_limit_mps2": BASELINE_REPLAY_MAX_LIMIT_MPS2,
        },
        "episodes": episodes,
        "supported": supported,
        "conclusion": (
            "CAPTURE_PHASE_VELOCITY_WEIGHT_COUNTERFACTUAL_SUPPORTED"
            if supported
            else "CAPTURE_PHASE_VELOCITY_WEIGHT_COUNTERFACTUAL_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
