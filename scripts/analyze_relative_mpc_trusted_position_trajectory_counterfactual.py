#!/usr/bin/env python3
"""ROS-free counterfactual for a trusted-position time-varying Relative MPC objective.

The production Relative MPC predicts deck translation with current deck velocity and
acceleration.  The already validated DeckMotionEstimator trajectory provides future deck
*position* out to the frozen 0.55 s horizontal-position trusted horizon.  This candidate
uses only the position disagreement between those two models:

    e_ref[k] = r_internal[k] - r_trusted[k],    tau_k <= 0.55 s
    e_ref[k] = 0,                              tau_k > 0.55 s

where both ``r`` values are deck position relative to the same frozen current UAV origin.
No future velocity or acceleration from the trajectory is used.  Ground Truth is offline
only to classify whether the candidate-minus-baseline control delta assists true current
relative-speed damping.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_direct_relative_velocity_estimator import (
    TruthPosition,
    TruthVelocity,
    finite_difference_velocity,
    interpolate_velocity,
    percentile,
    summary,
)
from analyze_prediction_informed_mpc_reference_counterfactual import (
    DECK_ACCELERATION_TOPIC,
    DECK_ODOMETRY_TOPIC,
    MPC_CONTROL_TOPIC,
    MPC_STATE_TOPIC,
    PAIR_TOLERANCE_S,
    TimedMpcState,
    TimedVector2,
    duration_seconds,
    nearest_index,
)
from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state
from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    LANDING_STATE_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    finite,
    load_ros_modules,
    stamp_seconds,
)

TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
HORIZON_STEPS = 20
DT_S = 0.05
TRUSTED_HORIZON_S = 0.55
MINIMUM_CORRECTION_NORM_M = 0.02
UNSAFE_RELATIVE_SPEED_MPS = 0.15
PROJECTION_EPSILON_MPS2 = 0.02
BASELINE_REPLAY_P95_LIMIT_MPS2 = 0.03
BASELINE_REPLAY_MAX_LIMIT_MPS2 = 0.10
MINIMUM_ASSISTING_FRACTION = 0.65
MAXIMUM_OPPOSING_FRACTION = 0.15


@dataclass(frozen=True)
class TimedTrajectory:
    bag_time_s: float
    sample_time_s: float
    points: tuple[tuple[float, float, float], ...]


def interpolate_trajectory_position(
    points: Sequence[tuple[float, float, float]], tau_s: float
) -> tuple[float, float] | None:
    if not points or tau_s < points[0][0] - 1.0e-9 or tau_s > points[-1][0] + 1.0e-9:
        return None
    times = [item[0] for item in points]
    upper = bisect.bisect_left(times, tau_s)
    if upper < len(points) and abs(points[upper][0] - tau_s) <= 1.0e-6:
        return points[upper][1], points[upper][2]
    if upper == 0 or upper >= len(points):
        return None
    before = points[upper - 1]
    after = points[upper]
    span = after[0] - before[0]
    if span <= 0.0:
        return None
    ratio = (tau_s - before[0]) / span
    return (
        before[1] + ratio * (after[1] - before[1]),
        before[2] + ratio * (after[2] - before[2]),
    )


def interpolate_position(samples: Sequence[TruthPosition], time_s: float) -> TruthPosition | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [item.time_s for item in samples]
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


def load_bag(bag: Path) -> tuple[
    list[TimedTrajectory], list[TimedMpcState], list[TimedVector2],
    list[TimedVector2], list[TimedVector2], list[TruthVelocity], list[TruthVelocity]
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        TRAJECTORY_TOPIC, MPC_CONTROL_TOPIC, MPC_STATE_TOPIC,
        DECK_ODOMETRY_TOPIC, DECK_ACCELERATION_TOPIC, LANDING_STATE_TOPIC,
        GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    states: list[tuple[float, str]] = []
    raw: list[tuple[str, float, Any]] = []
    deck_truth: list[TruthVelocity] = []
    uav_truth_positions: list[TruthPosition] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        bag_time_s = timestamp_ns * 1.0e-9
        if topic == LANDING_STATE_TOPIC:
            states.append((bag_time_s, str(message.data)))
        elif topic == GROUND_TRUTH_TOPIC:
            velocity = message.twist.twist.linear
            values = (float(velocity.x), float(velocity.y))
            if finite(values):
                deck_truth.append(
                    TruthVelocity(
                        stamp_seconds(message.header.stamp),
                        float(velocity.y), float(velocity.x),
                    )
                )
        elif topic == UAV_GROUND_TRUTH_TOPIC:
            position = message.pose.pose.position
            values = (float(position.x), float(position.y))
            if finite(values):
                uav_truth_positions.append(
                    TruthPosition(
                        stamp_seconds(message.header.stamp),
                        float(position.y), float(position.x),
                    )
                )
        else:
            raw.append((topic, bag_time_s, message))
    states.sort()

    trajectories: list[TimedTrajectory] = []
    mpc_states: list[TimedMpcState] = []
    controls: list[TimedVector2] = []
    deck_velocities: list[TimedVector2] = []
    deck_accelerations: list[TimedVector2] = []
    for topic, bag_time_s, message in raw:
        if latest_state(states, bag_time_s) != WAIT_STATE:
            continue
        if topic == MPC_CONTROL_TOPIC:
            values = (float(message.vector.x), float(message.vector.y))
            if finite(values):
                controls.append(TimedVector2(bag_time_s, *values))
        elif topic == MPC_STATE_TOPIC:
            values = (
                float(message.pose.pose.position.x), float(message.pose.pose.position.y),
                float(message.twist.twist.linear.x), float(message.twist.twist.linear.y),
            )
            if finite(values):
                mpc_states.append(TimedMpcState(bag_time_s, *values))
        elif topic == DECK_ODOMETRY_TOPIC:
            values = (float(message.twist.twist.linear.x), float(message.twist.twist.linear.y))
            if finite(values):
                deck_velocities.append(TimedVector2(bag_time_s, *values))
        elif topic == DECK_ACCELERATION_TOPIC:
            values = (float(message.twist.linear.x), float(message.twist.linear.y))
            if finite(values):
                deck_accelerations.append(TimedVector2(bag_time_s, *values))
        else:
            points: list[tuple[float, float, float]] = []
            for point in message.points:
                if len(point.transforms) != 1:
                    continue
                tau = duration_seconds(point.time_from_start)
                translation = point.transforms[0].translation
                values = (tau, float(translation.x), float(translation.y))
                if finite(values):
                    points.append(values)
            points.sort()
            if points:
                trajectories.append(
                    TimedTrajectory(
                        bag_time_s,
                        stamp_seconds(message.header.stamp),
                        tuple(points),
                    )
                )

    for sequence in (trajectories, mpc_states, controls, deck_velocities, deck_accelerations):
        sequence.sort(key=lambda item: item.bag_time_s if isinstance(item, TimedTrajectory) else item.time_s)
    deck_truth.sort(key=lambda item: item.time_s)
    uav_truth = finite_difference_velocity(uav_truth_positions)
    return trajectories, mpc_states, controls, deck_velocities, deck_accelerations, deck_truth, uav_truth


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    trajectories, states, controls, deck_velocities, deck_accelerations, deck_truth, uav_truth = load_bag(bag)
    state_times = [item.time_s for item in states]
    control_times = [item.time_s for item in controls]
    velocity_times = [item.time_s for item in deck_velocities]
    acceleration_times = [item.time_s for item in deck_accelerations]

    rows: list[dict[str, Any]] = []
    lines: list[str] = []
    for trajectory in trajectories:
        state_index = nearest_index(state_times, trajectory.bag_time_s)
        control_index = nearest_index(control_times, trajectory.bag_time_s)
        velocity_index = nearest_index(velocity_times, trajectory.bag_time_s)
        acceleration_index = nearest_index(acceleration_times, trajectory.bag_time_s)
        if None in (state_index, control_index, velocity_index, acceleration_index):
            continue
        assert state_index is not None and control_index is not None
        assert velocity_index is not None and acceleration_index is not None
        if control_index == 0:
            continue
        state = states[state_index]
        recorded = controls[control_index]
        previous = controls[control_index - 1]
        deck_velocity = deck_velocities[velocity_index]
        deck_acceleration = deck_accelerations[acceleration_index]
        origin = interpolate_trajectory_position(trajectory.points, 0.0)
        true_deck_velocity = interpolate_velocity(deck_truth, trajectory.sample_time_s)
        true_uav_velocity = interpolate_velocity(uav_truth, trajectory.sample_time_s)
        if origin is None or true_deck_velocity is None or true_uav_velocity is None:
            continue

        references: list[tuple[float, float]] = []
        max_correction = 0.0
        valid = True
        for step in range(HORIZON_STEPS + 1):
            tau = DT_S * step
            if tau <= TRUSTED_HORIZON_S + 1.0e-9:
                trusted = interpolate_trajectory_position(trajectory.points, tau)
                if trusted is None:
                    valid = False
                    break
                internal_x = origin[0] + deck_velocity.x * tau + 0.5 * deck_acceleration.x * tau * tau
                internal_y = origin[1] + deck_velocity.y * tau + 0.5 * deck_acceleration.y * tau * tau
                reference = (internal_x - trusted[0], internal_y - trusted[1])
                max_correction = max(max_correction, math.hypot(*reference))
            else:
                reference = (0.0, 0.0)
            references.append(reference)
        if not valid:
            continue
        vrel_x = true_deck_velocity.vx - true_uav_velocity.vx
        vrel_y = true_deck_velocity.vy - true_uav_velocity.vy
        vrel_norm = math.hypot(vrel_x, vrel_y)
        values = [
            trajectory.bag_time_s,
            state.ex, state.ey, state.vx, state.vy,
            deck_velocity.x, deck_velocity.y,
            1.0, deck_acceleration.x, deck_acceleration.y,
            previous.x, previous.y,
        ]
        for reference in references:
            values.extend(reference)
        lines.append(" ".join(f"{value:.17g}" for value in values))
        rows.append({
            "recorded_x": recorded.x,
            "recorded_y": recorded.y,
            "vrel_x": vrel_x,
            "vrel_y": vrel_y,
            "vrel_norm": vrel_norm,
            "max_correction_m": max_correction,
        })

    if not rows:
        raise RuntimeError(f"{bag}: no paired trajectory-reference counterfactual rows")
    completed = subprocess.run(
        [str(helper)], input="\n".join(lines) + "\n",
        text=True, capture_output=True, check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(f"helper failed ({completed.returncode}): {completed.stderr}")
    outputs = [line.split() for line in completed.stdout.splitlines() if line.strip()]
    if len(outputs) != len(rows):
        raise RuntimeError(f"helper output row mismatch: {len(outputs)} != {len(rows)}")

    replay_errors: list[float] = []
    candidate_solve_failures = baseline_solve_failures = 0
    eligible = assisting = opposing = neutral = 0
    projections: list[float] = []
    deltas: list[float] = []
    baseline_solve_times: list[float] = []
    candidate_solve_times: list[float] = []
    correction_norms: list[float] = []
    for row, values in zip(rows, outputs):
        if len(values) != 11:
            raise RuntimeError(f"unexpected helper output: {' '.join(values)}")
        baseline_success = bool(int(values[1]))
        baseline_x, baseline_y = float(values[2]), float(values[3])
        candidate_success = bool(int(values[6]))
        candidate_x, candidate_y = float(values[7]), float(values[8])
        if not baseline_success:
            baseline_solve_failures += 1
            continue
        baseline_solve_times.append(float(values[4]))
        replay_errors.append(math.hypot(
            baseline_x - row["recorded_x"], baseline_y - row["recorded_y"]
        ))
        if not candidate_success:
            candidate_solve_failures += 1
            continue
        candidate_solve_times.append(float(values[9]))
        delta_x = candidate_x - baseline_x
        delta_y = candidate_y - baseline_y
        deltas.append(math.hypot(delta_x, delta_y))
        correction_norms.append(float(row["max_correction_m"]))
        if row["vrel_norm"] <= UNSAFE_RELATIVE_SPEED_MPS or row["max_correction_m"] < MINIMUM_CORRECTION_NORM_M:
            continue
        eligible += 1
        projection = (
            delta_x * row["vrel_x"] + delta_y * row["vrel_y"]
        ) / row["vrel_norm"]
        projections.append(projection)
        if projection > PROJECTION_EPSILON_MPS2:
            assisting += 1
        elif projection < -PROJECTION_EPSILON_MPS2:
            opposing += 1
        else:
            neutral += 1

    replay_summary = summary(replay_errors)
    projection_summary = summary(projections)
    assisting_fraction = assisting / eligible if eligible else 0.0
    opposing_fraction = opposing / eligible if eligible else 1.0
    passed = (
        baseline_solve_failures == 0
        and candidate_solve_failures == 0
        and float(replay_summary["p95"]) <= BASELINE_REPLAY_P95_LIMIT_MPS2
        and float(replay_summary["max"]) <= BASELINE_REPLAY_MAX_LIMIT_MPS2
        and eligible > 0
        and assisting_fraction >= MINIMUM_ASSISTING_FRACTION
        and opposing_fraction <= MAXIMUM_OPPOSING_FRACTION
    )
    return {
        "bag": str(bag),
        "row_count": len(rows),
        "baseline_solve_failures": baseline_solve_failures,
        "candidate_solve_failures": candidate_solve_failures,
        "baseline_replay_error_mps2": replay_summary,
        "candidate_minus_baseline_control_delta_mps2": summary(deltas),
        "trusted_model_correction_norm_m": summary(correction_norms),
        "eligible_true_speed_and_correction_sample_count": eligible,
        "assisting_count": assisting,
        "opposing_count": opposing,
        "neutral_count": neutral,
        "assisting_fraction": assisting_fraction,
        "opposing_fraction": opposing_fraction,
        "damping_projection_mps2": projection_summary,
        "baseline_solve_time_ms": summary(baseline_solve_times),
        "candidate_solve_time_ms": summary(candidate_solve_times),
        "passed": passed,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper", type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_trajectory_reference_counterfactual"),
    )
    args = parser.parse_args()
    episodes = [evaluate_episode(bag, args.helper) for bag in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline directional gate only",
        "trusted_horizontal_position_horizon_s": TRUSTED_HORIZON_S,
        "reference_semantics": "internal constant-acceleration deck position minus trusted DeckMotionEstimator future position; zero after trusted horizon",
        "future_velocity_or_acceleration_used": False,
        "pre_registered_gate": {
            "baseline_replay_p95_limit_mps2": BASELINE_REPLAY_P95_LIMIT_MPS2,
            "baseline_replay_max_limit_mps2": BASELINE_REPLAY_MAX_LIMIT_MPS2,
            "minimum_assisting_fraction": MINIMUM_ASSISTING_FRACTION,
            "maximum_opposing_fraction": MAXIMUM_OPPOSING_FRACTION,
            "minimum_true_relative_speed_mps": UNSAFE_RELATIVE_SPEED_MPS,
            "minimum_model_correction_norm_m": MINIMUM_CORRECTION_NORM_M,
        },
        "episodes": episodes,
        "supported": all(item["passed"] for item in episodes),
    }
    result["conclusion"] = (
        "TRUSTED_POSITION_TRAJECTORY_MPC_COUNTERFACTUAL_SUPPORTED"
        if result["supported"]
        else "TRUSTED_POSITION_TRAJECTORY_MPC_COUNTERFACTUAL_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
