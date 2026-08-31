#!/usr/bin/env python3
"""Held-out ARX validation using only online-available Relative MPC inputs.

The model features are reconstructed exclusively from recorded online diagnostics:
``/landing/relative_mpc/current_state``, ``/landing/relative_mpc/first_control`` and
``/landing/estimated_deck_acceleration``.  Ground Truth is used only as the offline
label for the next true deck-relative velocity.  The current ideal model is evaluated
with the same online state and estimated deck acceleration, so this is a fair gate for
whether an identified ARX model is suitable for production implementation.

Development: combined_s1 + rigid_body_motion_s1.
Held-out: seeds 2/3, frozen without retuning.
Required: >=25% held-out improvement in one-step and 1 s rollout RMSE/P95, and no
per-episode P95 regression.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_direct_relative_velocity_estimator import percentile
from analyze_relative_mpc_closed_loop_model_gap import DynamicsSample, load_episode as load_truth_episode
from evaluate_deck_motion_shadow import load_ros_modules, stamp_seconds

MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
DECK_ACCEL_TOPIC = "/landing/estimated_deck_acceleration"
LANDING_STATE_TOPIC = "/landing/state"
WAIT_STATE = "WAIT_LANDING_WINDOW"
PAIR_TOLERANCE_S = 0.03
MIN_GAP_S = 0.02
MAX_GAP_S = 0.08
ROLLOUT_HORIZON_S = 1.0
MIN_IMPROVEMENT = 0.25


@dataclass(frozen=True)
class Vec2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class OnlineState:
    time_s: float
    ex: float
    ey: float
    vx: float
    vy: float


@dataclass(frozen=True)
class OnlineRow:
    episode: str
    axis: str
    time_s: float
    dt_s: float
    e: float
    v: float
    v_prev: float
    u: float
    u_prev: float
    a: float
    a_prev: float
    truth_next_v: float


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(v * v for v in values) / len(values)),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def latest_state(states: Sequence[tuple[float, str]], time_s: float) -> str | None:
    if not states:
        return None
    times = [item[0] for item in states]
    index = bisect.bisect_right(times, time_s) - 1
    return states[index][1] if index >= 0 else None


def nearest_index(times: Sequence[float], time_s: float) -> int | None:
    if not times:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates = []
    if index < len(times):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda i: abs(times[i] - time_s))
    return best if abs(times[best] - time_s) <= PAIR_TOLERANCE_S else None


def truth_sequences(bag: Path) -> dict[str, list[DynamicsSample]]:
    result: dict[str, list[DynamicsSample]] = {"x": [], "y": []}
    for sample in load_truth_episode(bag):
        result[sample.axis].append(sample)
    for values in result.values():
        values.sort(key=lambda item: item.time_s)
    return result


def interpolate_truth_v(samples: Sequence[DynamicsSample], time_s: float) -> float | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    index = bisect.bisect_left(times, time_s)
    if index < len(samples) and abs(samples[index].time_s - time_s) <= 1.0e-6:
        return samples[index].v_rel
    if index == 0 or index >= len(samples):
        return None
    before = samples[index - 1]
    after = samples[index]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return before.v_rel + ratio * (after.v_rel - before.v_rel)


def load_online_rows(bag: Path) -> list[OnlineRow]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {MPC_STATE_TOPIC, MPC_CONTROL_TOPIC, DECK_ACCEL_TOPIC, LANDING_STATE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing online ARX topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    states_mode: list[tuple[float, str]] = []
    raw_states: list[OnlineState] = []
    controls: list[Vec2] = []
    accelerations: list[Vec2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        msg = deserialize_message(serialized, message_types[topic])
        if topic == LANDING_STATE_TOPIC:
            states_mode.append((timestamp_ns * 1.0e-9, str(msg.data)))
            continue
        t = stamp_seconds(msg.header.stamp)
        if not math.isfinite(t) or t <= 0.0:
            continue
        if topic == MPC_STATE_TOPIC:
            values = (
                float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                float(msg.twist.twist.linear.x), float(msg.twist.twist.linear.y),
            )
            if all(math.isfinite(v) for v in values):
                raw_states.append(OnlineState(t, *values))
        elif topic == MPC_CONTROL_TOPIC:
            values = (float(msg.vector.x), float(msg.vector.y))
            if all(math.isfinite(v) for v in values):
                controls.append(Vec2(t, *values))
        else:
            values = (float(msg.twist.linear.x), float(msg.twist.linear.y))
            if all(math.isfinite(v) for v in values):
                accelerations.append(Vec2(t, *values))

    # WAIT filtering uses bag receipt time in other diagnostics, but these three online
    # topics are published only from the visual tracking state-machine branch.  The
    # episode truth loader already filters to WAIT; intersecting by truth time below
    # therefore preserves the formal evaluation scope without mixing clock domains.
    raw_states.sort(key=lambda item: item.time_s)
    controls.sort(key=lambda item: item.time_s)
    accelerations.sort(key=lambda item: item.time_s)
    control_times = [item.time_s for item in controls]
    accel_times = [item.time_s for item in accelerations]
    truths = truth_sequences(bag)
    episode = bag.parent.name

    paired: list[tuple[OnlineState, Vec2, Vec2]] = []
    for state in raw_states:
        ci = nearest_index(control_times, state.time_s)
        ai = nearest_index(accel_times, state.time_s)
        if ci is None or ai is None:
            continue
        # Require a truth label at the same sample time; this also restricts to WAIT.
        if interpolate_truth_v(truths["x"], state.time_s) is None:
            continue
        paired.append((state, controls[ci], accelerations[ai]))

    rows: list[OnlineRow] = []
    for index in range(1, len(paired) - 1):
        prev_state, prev_u, prev_a = paired[index - 1]
        state, u, a = paired[index]
        next_state, _, _ = paired[index + 1]
        dt_prev = state.time_s - prev_state.time_s
        dt_s = next_state.time_s - state.time_s
        if not (MIN_GAP_S <= dt_prev <= MAX_GAP_S and MIN_GAP_S <= dt_s <= MAX_GAP_S):
            continue
        true_next_x = interpolate_truth_v(truths["x"], next_state.time_s)
        true_next_y = interpolate_truth_v(truths["y"], next_state.time_s)
        if true_next_x is None or true_next_y is None:
            continue
        rows.extend(
            (
                OnlineRow(episode, "x", state.time_s, dt_s, state.ex, state.vx, prev_state.vx,
                          u.x, prev_u.x, a.x, prev_a.x, true_next_x),
                OnlineRow(episode, "y", state.time_s, dt_s, state.ey, state.vy, prev_state.vy,
                          u.y, prev_u.y, a.y, prev_a.y, true_next_y),
            )
        )
    if not rows:
        raise RuntimeError(f"{bag}: no paired online-input ARX rows")
    return rows


def feature(row: OnlineRow, e: float | None = None, v: float | None = None, v_prev: float | None = None) -> np.ndarray:
    return np.asarray([
        1.0,
        row.e if e is None else e,
        row.v if v is None else v,
        row.v_prev if v_prev is None else v_prev,
        row.u, row.u_prev, row.a, row.a_prev,
    ], dtype=float)


def fit(rows: Sequence[OnlineRow]) -> tuple[np.ndarray, float]:
    x = np.vstack([feature(row) for row in rows])
    y = np.asarray([row.truth_next_v for row in rows], dtype=float)
    beta, _, _, _ = np.linalg.lstsq(x, y, rcond=None)
    sv = np.linalg.svd(x, compute_uv=False)
    condition = float(sv[0] / sv[-1]) if sv[-1] > 0.0 else math.inf
    return beta, condition


def ideal_next(row: OnlineRow, e: float, v: float) -> tuple[float, float]:
    return e + row.dt_s * v, v + row.dt_s * (row.a - row.u)


def evaluate_one_step(rows: Sequence[OnlineRow], beta: np.ndarray) -> dict[str, Any]:
    ideal_errors: list[float] = []
    arx_errors: list[float] = []
    episodes: dict[str, dict[str, list[float]]] = {}
    for row in rows:
        _, ideal_v = ideal_next(row, row.e, row.v)
        arx_v = float(feature(row) @ beta)
        ideal_error = abs(ideal_v - row.truth_next_v)
        arx_error = abs(arx_v - row.truth_next_v)
        ideal_errors.append(ideal_error)
        arx_errors.append(arx_error)
        bucket = episodes.setdefault(row.episode, {"ideal": [], "arx": []})
        bucket["ideal"].append(ideal_error)
        bucket["arx"].append(arx_error)
    ideal = summary(ideal_errors)
    arx = summary(arx_errors)
    return {
        "ideal_abs_error_mps": ideal,
        "arx_abs_error_mps": arx,
        "rmse_improvement_fraction": (float(ideal["rmse"]) - float(arx["rmse"])) / float(ideal["rmse"]),
        "p95_improvement_fraction": (float(ideal["p95"]) - float(arx["p95"])) / float(ideal["p95"]),
        "episodes": {
            episode: {
                "ideal_abs_error_mps": summary(values["ideal"]),
                "arx_abs_error_mps": summary(values["arx"]),
                "p95_not_regressed": float(summary(values["arx"])["p95"]) <= float(summary(values["ideal"])["p95"]),
            }
            for episode, values in sorted(episodes.items())
        },
    }


def groups(rows: Sequence[OnlineRow]) -> dict[tuple[str, str], list[OnlineRow]]:
    out: dict[tuple[str, str], list[OnlineRow]] = {}
    for row in rows:
        out.setdefault((row.episode, row.axis), []).append(row)
    for sequence in out.values():
        sequence.sort(key=lambda item: item.time_s)
    return out


def evaluate_rollout(rows: Sequence[OnlineRow], beta: np.ndarray) -> dict[str, Any]:
    ideal_errors: list[float] = []
    arx_errors: list[float] = []
    episodes: dict[str, dict[str, list[float]]] = {}
    for (episode, _axis), sequence in groups(rows).items():
        for start in range(0, len(sequence) - 2):
            total = 0.0
            end = start
            while end < len(sequence) and total < ROLLOUT_HORIZON_S - 1.0e-9:
                if end > start:
                    gap = sequence[end].time_s - sequence[end - 1].time_s
                    if not (MIN_GAP_S <= gap <= MAX_GAP_S):
                        break
                total += sequence[end].dt_s
                end += 1
            if total < ROLLOUT_HORIZON_S - 0.05:
                continue
            first = sequence[start]
            ideal_e, ideal_v = first.e, first.v
            arx_e, arx_v, arx_prev = first.e, first.v, first.v_prev
            for index in range(start, end):
                row = sequence[index]
                ideal_e, ideal_v = ideal_next(row, ideal_e, ideal_v)
                arx_next = float(feature(row, arx_e, arx_v, arx_prev) @ beta)
                arx_next_e = arx_e + row.dt_s * arx_v
                arx_prev, arx_v, arx_e = arx_v, arx_next, arx_next_e
            truth = sequence[end - 1].truth_next_v
            ie = abs(ideal_v - truth)
            ae = abs(arx_v - truth)
            ideal_errors.append(ie)
            arx_errors.append(ae)
            bucket = episodes.setdefault(episode, {"ideal": [], "arx": []})
            bucket["ideal"].append(ie)
            bucket["arx"].append(ae)
    ideal = summary(ideal_errors)
    arx = summary(arx_errors)
    return {
        "horizon_s": ROLLOUT_HORIZON_S,
        "ideal_abs_velocity_error_mps": ideal,
        "arx_abs_velocity_error_mps": arx,
        "rmse_improvement_fraction": (float(ideal["rmse"]) - float(arx["rmse"])) / float(ideal["rmse"]),
        "p95_improvement_fraction": (float(ideal["p95"]) - float(arx["p95"])) / float(ideal["p95"]),
        "episodes": {
            episode: {
                "ideal_abs_velocity_error_mps": summary(values["ideal"]),
                "arx_abs_velocity_error_mps": summary(values["arx"]),
                "p95_not_regressed": float(summary(values["arx"])["p95"]) <= float(summary(values["ideal"])["p95"]),
            }
            for episode, values in sorted(episodes.items())
        },
    }


def no_episode_regression(metrics: dict[str, Any]) -> bool:
    return all(bool(value["p95_not_regressed"]) for value in metrics["episodes"].values())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()

    episode_rows = {bag.parent.name: load_online_rows(bag) for bag in args.bags}
    development_names = sorted(name for name in episode_rows if name.endswith("_s1"))
    heldout_names = sorted(name for name in episode_rows if not name.endswith("_s1"))
    if len(development_names) != 2 or not heldout_names:
        raise RuntimeError("expected combined/rigid seed1 development plus seeds2/3 held-out")
    development = [row for name in development_names for row in episode_rows[name]]
    heldout = [row for name in heldout_names for row in episode_rows[name]]
    beta, condition = fit(development)
    one_step = evaluate_one_step(heldout, beta)
    rollout = evaluate_rollout(heldout, beta)
    gates = {
        "one_step_rmse_improvement_ge_25pct": one_step["rmse_improvement_fraction"] >= MIN_IMPROVEMENT,
        "one_step_p95_improvement_ge_25pct": one_step["p95_improvement_fraction"] >= MIN_IMPROVEMENT,
        "one_step_each_episode_p95_not_regressed": no_episode_regression(one_step),
        "rollout_rmse_improvement_ge_25pct": rollout["rmse_improvement_fraction"] >= MIN_IMPROVEMENT,
        "rollout_p95_improvement_ge_25pct": rollout["p95_improvement_fraction"] >= MIN_IMPROVEMENT,
        "rollout_each_episode_p95_not_regressed": no_episode_regression(rollout),
    }
    supported = all(gates.values())
    names = ["bias", "e", "v_k", "v_k_minus_1", "u_k", "u_k_minus_1", "a_est_k", "a_est_k_minus_1"]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline next-state label only",
        "online_features": [MPC_STATE_TOPIC, MPC_CONTROL_TOPIC, DECK_ACCEL_TOPIC],
        "development_episodes": development_names,
        "heldout_episodes": heldout_names,
        "coefficients": {name: float(value) for name, value in zip(names, beta, strict=True)},
        "design_condition_number": condition,
        "pre_registered_minimum_improvement_fraction": MIN_IMPROVEMENT,
        "heldout_one_step": one_step,
        "heldout_1s_rollout": rollout,
        "gates": gates,
        "supported": supported,
        "conclusion": "RELATIVE_MPC_ARX_ONLINE_INPUTS_SUPPORTED" if supported else "RELATIVE_MPC_ARX_ONLINE_INPUTS_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
