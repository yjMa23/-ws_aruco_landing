#!/usr/bin/env python3
"""Identify the closed-loop horizontal dynamics seen by Relative MPC.

Ground Truth is used offline only.  The current Relative MPC assumes

    v_rel_dot = a_deck - u_mpc

where ``u_mpc`` is treated as UAV acceleration.  Online, however, ``u_mpc`` is only
PX4 acceleration feedforward and PX4 also applies position/velocity feedback.  This
script quantifies that model gap and fits one isotropic low-order closed-loop model:

    v_rel_dot = c + k_e * e + k_v * v_rel + k_u * u_mpc + k_d * a_deck

Development episodes are ``combined_s1`` and ``rigid_body_motion_s1``.  The fitted
coefficients are frozen and evaluated unchanged on seeds 2/3.  No fitted quantity is
used online by this script.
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

from analyze_direct_relative_velocity_estimator import (
    TruthPosition,
    TruthVelocity,
    finite_difference_velocity,
    interpolate_velocity,
    percentile,
    summary,
)
from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    LANDING_STATE_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    finite,
    load_ros_modules,
    stamp_seconds,
)

CONTROL_TOPIC = "/landing/relative_mpc/first_control"
WAIT_STATE = "WAIT_LANDING_WINDOW"
PAIR_TOLERANCE_S = 0.03
MINIMUM_HELDOUT_P95_IMPROVEMENT = 0.25
MINIMUM_HELDOUT_RMSE_IMPROVEMENT = 0.25


@dataclass(frozen=True)
class TimedControl:
    bag_time_s: float
    sample_time_s: float
    ux: float
    uy: float


@dataclass(frozen=True)
class TimedDeckTruth:
    time_s: float
    px: float
    py: float
    vx: float
    vy: float


@dataclass(frozen=True)
class DynamicsSample:
    episode: str
    axis: str
    time_s: float
    e: float
    v_rel: float
    u: float
    a_deck: float
    v_rel_dot: float


def latest_state(states: Sequence[tuple[float, str]], time_s: float) -> str | None:
    if not states:
        return None
    times = [item[0] for item in states]
    index = bisect.bisect_right(times, time_s) - 1
    return states[index][1] if index >= 0 else None


def finite_difference_acceleration(samples: Sequence[TruthVelocity]) -> list[TruthVelocity]:
    unique = {sample.time_s: sample for sample in samples}
    ordered = [unique[key] for key in sorted(unique)]
    result: list[TruthVelocity] = []
    for index, sample in enumerate(ordered):
        lower = ordered[max(0, index - 1)]
        upper = ordered[min(len(ordered) - 1, index + 1)]
        dt_s = upper.time_s - lower.time_s
        if dt_s <= 0.0:
            continue
        result.append(
            TruthVelocity(
                sample.time_s,
                (upper.vx - lower.vx) / dt_s,
                (upper.vy - lower.vy) / dt_s,
            )
        )
    return result


def interpolate_deck(samples: Sequence[TimedDeckTruth], time_s: float) -> TimedDeckTruth | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= 1.0e-6:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TimedDeckTruth(
        time_s,
        before.px + ratio * (after.px - before.px),
        before.py + ratio * (after.py - before.py),
        before.vx + ratio * (after.vx - before.vx),
        before.vy + ratio * (after.vy - before.vy),
    )


def interpolate_position(samples: Sequence[TruthPosition], time_s: float) -> TruthPosition | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= 1.0e-6:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TruthPosition(
        time_s,
        before.x + ratio * (after.x - before.x),
        before.y + ratio * (after.y - before.y),
    )


def load_episode(bag: Path) -> list[DynamicsSample]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {CONTROL_TOPIC, GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC, LANDING_STATE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    controls: list[TimedControl] = []
    states: list[tuple[float, str]] = []
    decks: list[TimedDeckTruth] = []
    uav_positions: list[TruthPosition] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        msg = deserialize_message(serialized, message_types[topic])
        bag_time_s = timestamp_ns * 1.0e-9
        if topic == LANDING_STATE_TOPIC:
            states.append((bag_time_s, str(msg.data)))
        elif topic == CONTROL_TOPIC:
            values = (float(msg.vector.x), float(msg.vector.y))
            if finite(values):
                controls.append(
                    TimedControl(
                        bag_time_s,
                        stamp_seconds(msg.header.stamp),
                        values[0],
                        values[1],
                    )
                )
        elif topic == GROUND_TRUTH_TOPIC:
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            values = (float(p.x), float(p.y), float(v.x), float(v.y))
            if finite(values):
                decks.append(
                    TimedDeckTruth(
                        stamp_seconds(msg.header.stamp),
                        float(p.y),
                        float(p.x),
                        float(v.y),
                        float(v.x),
                    )
                )
        else:
            p = msg.pose.pose.position
            values = (float(p.x), float(p.y))
            if finite(values):
                uav_positions.append(
                    TruthPosition(stamp_seconds(msg.header.stamp), float(p.y), float(p.x))
                )

    states.sort()
    controls.sort(key=lambda item: item.bag_time_s)
    decks.sort(key=lambda item: item.time_s)
    uav_positions.sort(key=lambda item: item.time_s)
    uav_velocity = finite_difference_velocity(uav_positions)
    uav_acceleration = finite_difference_acceleration(uav_velocity)
    deck_velocity = [TruthVelocity(item.time_s, item.vx, item.vy) for item in decks]
    deck_acceleration = finite_difference_acceleration(deck_velocity)

    # Build true relative velocity and its derivative on the UAV GT sample grid.
    relative_velocity: list[TruthVelocity] = []
    for uav in uav_velocity:
        deck = interpolate_velocity(deck_velocity, uav.time_s)
        if deck is None:
            continue
        relative_velocity.append(
            TruthVelocity(uav.time_s, deck.vx - uav.vx, deck.vy - uav.vy)
        )
    relative_acceleration = finite_difference_acceleration(relative_velocity)

    result: list[DynamicsSample] = []
    episode = bag.parent.name
    for control in controls:
        if latest_state(states, control.bag_time_s) != WAIT_STATE:
            continue
        t = control.sample_time_s
        if not math.isfinite(t) or t <= 0.0:
            continue
        deck = interpolate_deck(decks, t)
        uav_pos = interpolate_position(uav_positions, t)
        vrel = interpolate_velocity(relative_velocity, t)
        vrel_dot = interpolate_velocity(relative_acceleration, t)
        adeck = interpolate_velocity(deck_acceleration, t)
        if None in (deck, uav_pos, vrel, vrel_dot, adeck):
            continue
        assert deck is not None and uav_pos is not None and vrel is not None
        assert vrel_dot is not None and adeck is not None
        ex = deck.px - uav_pos.x
        ey = deck.py - uav_pos.y
        values = (
            ex, ey, vrel.vx, vrel.vy,
            control.ux, control.uy,
            adeck.vx, adeck.vy,
            vrel_dot.vx, vrel_dot.vy,
        )
        if not all(math.isfinite(value) for value in values):
            continue
        result.extend(
            (
                DynamicsSample(episode, "x", t, ex, vrel.vx, control.ux, adeck.vx, vrel_dot.vx),
                DynamicsSample(episode, "y", t, ey, vrel.vy, control.uy, adeck.vy, vrel_dot.vy),
            )
        )
    if not result:
        raise RuntimeError(f"{bag}: no usable WAIT closed-loop dynamics samples")
    return result


def design_matrix(samples: Sequence[DynamicsSample]) -> tuple[np.ndarray, np.ndarray]:
    x = np.asarray(
        [[1.0, item.e, item.v_rel, item.u, item.a_deck] for item in samples], dtype=float
    )
    y = np.asarray([item.v_rel_dot for item in samples], dtype=float)
    return x, y


def errors(samples: Sequence[DynamicsSample], beta: np.ndarray | None) -> tuple[list[float], list[float]]:
    ideal: list[float] = []
    identified: list[float] = []
    for item in samples:
        ideal_prediction = item.a_deck - item.u
        ideal.append(abs(ideal_prediction - item.v_rel_dot))
        if beta is not None:
            features = np.asarray([1.0, item.e, item.v_rel, item.u, item.a_deck])
            prediction = float(features @ beta)
            identified.append(abs(prediction - item.v_rel_dot))
    return ideal, identified


def group_metrics(samples: Sequence[DynamicsSample], beta: np.ndarray | None) -> dict[str, Any]:
    ideal, identified = errors(samples, beta)
    output: dict[str, Any] = {"sample_count": len(samples), "ideal_model_abs_error_mps2": summary(ideal)}
    if beta is not None:
        output["identified_model_abs_error_mps2"] = summary(identified)
        ideal_rmse = float(output["ideal_model_abs_error_mps2"]["rmse"])
        identified_rmse = float(output["identified_model_abs_error_mps2"]["rmse"])
        ideal_p95 = float(output["ideal_model_abs_error_mps2"]["p95"])
        identified_p95 = float(output["identified_model_abs_error_mps2"]["p95"])
        output["rmse_improvement_fraction"] = (ideal_rmse - identified_rmse) / ideal_rmse
        output["p95_improvement_fraction"] = (ideal_p95 - identified_p95) / ideal_p95
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episode_samples = {bag.parent.name: load_episode(bag) for bag in args.bags}
    development_names = [name for name in episode_samples if name.endswith("_s1")]
    heldout_names = [name for name in episode_samples if not name.endswith("_s1")]
    if len(development_names) < 2 or not heldout_names:
        raise RuntimeError("expected combined/rigid seed1 development plus held-out seeds2/3")

    development = [sample for name in development_names for sample in episode_samples[name]]
    x, y = design_matrix(development)
    beta, _, _, _ = np.linalg.lstsq(x, y, rcond=None)

    per_episode = {
        name: group_metrics(samples, beta) for name, samples in episode_samples.items()
    }
    heldout = [sample for name in heldout_names for sample in episode_samples[name]]
    heldout_metrics = group_metrics(heldout, beta)
    supported = (
        float(heldout_metrics["rmse_improvement_fraction"]) >= MINIMUM_HELDOUT_RMSE_IMPROVEMENT
        and float(heldout_metrics["p95_improvement_fraction"]) >= MINIMUM_HELDOUT_P95_IMPROVEMENT
        and all(
            float(per_episode[name]["rmse_improvement_fraction"]) > 0.0
            and float(per_episode[name]["p95_improvement_fraction"]) > 0.0
            for name in heldout_names
        )
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline system-identification diagnostic only",
        "current_model": "v_rel_dot = a_deck - u_mpc",
        "identified_model": "v_rel_dot = c + k_e*e + k_v*v_rel + k_u*u_mpc + k_d*a_deck",
        "development_episodes": development_names,
        "heldout_episodes": heldout_names,
        "coefficients": {
            "c_mps2": float(beta[0]),
            "k_e_s2": float(beta[1]),
            "k_v_s1": float(beta[2]),
            "k_u": float(beta[3]),
            "k_deck_acceleration": float(beta[4]),
        },
        "pre_registered_gate": {
            "minimum_heldout_rmse_improvement_fraction": MINIMUM_HELDOUT_RMSE_IMPROVEMENT,
            "minimum_heldout_p95_improvement_fraction": MINIMUM_HELDOUT_P95_IMPROVEMENT,
            "all_heldout_episodes_must_improve_rmse_and_p95": True,
        },
        "episodes": per_episode,
        "heldout_aggregate": heldout_metrics,
        "identified_closed_loop_model_supported": supported,
        "conclusion": (
            "IDENTIFIED_CLOSED_LOOP_MODEL_SUPPORTED"
            if supported else "IDENTIFIED_CLOSED_LOOP_MODEL_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
