#!/usr/bin/env python3
"""Frozen-bag counterfactual for aligning Relative MPC with the B1 future-position target.

This script never changes online control. It reconstructs the inputs of the existing
Relative MPC from recorded diagnostic topics, asks a ROS-free C++ helper to solve the
historical zero-reference QP and a candidate non-zero relative-position-reference QP,
and compares only same-state control outputs. Ground Truth is not required.

The candidate reference is derived without future twist:

    e_ref_xy = e_current_xy - r_future_xy(0.45 s)

where e = p_deck(current TargetStateEstimator) - p_uav and r_future is the already
validated PredictionInformedReference future deck position relative to the current UAV
origin. Thus e_ref is exactly the relative-state value corresponding to the same B1
absolute position target already sent to the PX4 position loop.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence, TypeVar

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, percentile
from evaluate_deck_motion_shadow import load_ros_modules

TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
DECK_ODOMETRY_TOPIC = "/landing/estimated_deck_odometry"
DECK_ACCELERATION_TOPIC = "/landing/estimated_deck_acceleration"
LANDING_STATE_TOPIC = "/landing/state"
LOOKAHEAD_S = 0.45
PAIR_TOLERANCE_S = 0.035
MINIMUM_LEAD_NORM_M = 0.05
BASELINE_REPLAY_P95_LIMIT_MPS2 = 0.03
BASELINE_REPLAY_MAX_LIMIT_MPS2 = 0.10
MINIMUM_OPPOSING_FRACTION_REDUCTION = 0.15
MINIMUM_MEAN_PROJECTION_IMPROVEMENT_MPS2 = 0.10
MINIMUM_DELTA_ASSISTING_FRACTION = 0.70


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedMpcState:
    time_s: float
    ex: float
    ey: float
    vx: float
    vy: float


@dataclass(frozen=True)
class TimedFutureReference:
    time_s: float
    origin_x: float
    origin_y: float
    future_x: float
    future_y: float


T = TypeVar("T")


def duration_seconds(duration: Any) -> float:
    return float(duration.sec) + 1.0e-9 * float(duration.nanosec)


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


def nearest_index(times: Sequence[float], time_s: float) -> int | None:
    if not times:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(times):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda candidate: abs(times[candidate] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return best


def load_inputs(bag_path: Path) -> tuple[
    list[TimedFutureReference],
    list[TimedMpcState],
    list[TimedVector2],
    list[TimedVector2],
    list[TimedVector2],
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        TRAJECTORY_TOPIC,
        MPC_CONTROL_TOPIC,
        MPC_STATE_TOPIC,
        DECK_ODOMETRY_TOPIC,
        DECK_ACCELERATION_TOPIC,
        LANDING_STATE_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    raw: list[tuple[str, float, Any]] = []
    states: list[tuple[float, str]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == LANDING_STATE_TOPIC:
            states.append((time_s, str(message.data)))
        else:
            raw.append((topic, time_s, message))
    states.sort()

    futures: list[TimedFutureReference] = []
    mpc_states: list[TimedMpcState] = []
    controls: list[TimedVector2] = []
    deck_velocities: list[TimedVector2] = []
    deck_accelerations: list[TimedVector2] = []
    for topic, time_s, message in raw:
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        if topic == MPC_CONTROL_TOPIC:
            values = (float(message.vector.x), float(message.vector.y))
            if all(math.isfinite(value) for value in values):
                controls.append(TimedVector2(time_s, *values))
        elif topic == MPC_STATE_TOPIC:
            values = (
                float(message.pose.pose.position.x),
                float(message.pose.pose.position.y),
                float(message.twist.twist.linear.x),
                float(message.twist.twist.linear.y),
            )
            if all(math.isfinite(value) for value in values):
                mpc_states.append(TimedMpcState(time_s, *values))
        elif topic == DECK_ODOMETRY_TOPIC:
            values = (float(message.twist.twist.linear.x), float(message.twist.twist.linear.y))
            if all(math.isfinite(value) for value in values):
                deck_velocities.append(TimedVector2(time_s, *values))
        elif topic == DECK_ACCELERATION_TOPIC:
            values = (float(message.twist.linear.x), float(message.twist.linear.y))
            if all(math.isfinite(value) for value in values):
                deck_accelerations.append(TimedVector2(time_s, *values))
        else:
            origin = None
            future = None
            for point in message.points:
                if len(point.transforms) != 1:
                    continue
                tau = duration_seconds(point.time_from_start)
                transform = point.transforms[0]
                xy = (float(transform.translation.x), float(transform.translation.y))
                if not all(math.isfinite(value) for value in xy):
                    continue
                if abs(tau) <= 1.0e-6:
                    origin = xy
                if abs(tau - LOOKAHEAD_S) <= 1.0e-6:
                    future = xy
            if origin is not None and future is not None:
                futures.append(TimedFutureReference(time_s, *origin, *future))

    for sequence in (futures, mpc_states, controls, deck_velocities, deck_accelerations):
        sequence.sort(key=lambda sample: sample.time_s)
    return futures, mpc_states, controls, deck_velocities, deck_accelerations


def run_counterfactual(
    bag_path: Path,
    helper: Path,
) -> dict[str, Any]:
    futures, states, controls, deck_velocities, deck_accelerations = load_inputs(bag_path)
    state_times = [sample.time_s for sample in states]
    control_times = [sample.time_s for sample in controls]
    deck_velocity_times = [sample.time_s for sample in deck_velocities]
    deck_acceleration_times = [sample.time_s for sample in deck_accelerations]

    rows: list[dict[str, Any]] = []
    stdin_lines: list[str] = []
    for future in futures:
        state_index = nearest_index(state_times, future.time_s)
        control_index = nearest_index(control_times, future.time_s)
        deck_velocity_index = nearest_index(deck_velocity_times, future.time_s)
        deck_acceleration_index = nearest_index(deck_acceleration_times, future.time_s)
        if None in (state_index, control_index, deck_velocity_index, deck_acceleration_index):
            continue
        assert state_index is not None
        assert control_index is not None
        assert deck_velocity_index is not None
        assert deck_acceleration_index is not None
        if control_index == 0:
            continue
        state = states[state_index]
        control = controls[control_index]
        previous_control = controls[control_index - 1]
        deck_velocity = deck_velocities[deck_velocity_index]
        deck_acceleration = deck_accelerations[deck_acceleration_index]
        lead_x = future.future_x - future.origin_x
        lead_y = future.future_y - future.origin_y
        lead_norm = math.hypot(lead_x, lead_y)
        if lead_norm < MINIMUM_LEAD_NORM_M:
            continue
        # The PX4 B1 target is p_uav + r_future. With e = p_deck(KF)-p_uav,
        # the matching relative-position objective is e_ref = e_current-r_future.
        reference_x = state.ex - future.future_x
        reference_y = state.ey - future.future_y
        stdin_lines.append(
            " ".join(
                str(value)
                for value in (
                    future.time_s,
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
                    reference_x,
                    reference_y,
                )
            )
        )
        rows.append(
            {
                "time_s": future.time_s,
                "lead_x": lead_x,
                "lead_y": lead_y,
                "lead_norm": lead_norm,
                "recorded_control_x": control.x,
                "recorded_control_y": control.y,
            }
        )

    if not rows:
        raise RuntimeError("no paired WAIT_LANDING_WINDOW counterfactual samples")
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
    output_lines = [line for line in completed.stdout.splitlines() if line.strip()]
    if len(output_lines) != len(rows):
        raise RuntimeError(
            f"counterfactual output row mismatch: expected {len(rows)}, got {len(output_lines)}"
        )

    replay_errors: list[float] = []
    zero_projections: list[float] = []
    offset_projections: list[float] = []
    delta_projections: list[float] = []
    control_deltas: list[float] = []
    zero_opposing = 0
    offset_opposing = 0
    delta_assisting = 0
    zero_success_count = 0
    offset_success_count = 0
    zero_solve_times: list[float] = []
    offset_solve_times: list[float] = []
    zero_active: list[float] = []
    offset_active: list[float] = []

    for row, line in zip(rows, output_lines, strict=True):
        values = line.split()
        if len(values) != 11:
            raise RuntimeError(f"invalid helper output schema: {line}")
        (
            _,
            zero_success,
            zero_x,
            zero_y,
            zero_solve_ms,
            zero_active_constraints,
            offset_success,
            offset_x,
            offset_y,
            offset_solve_ms,
            offset_active_constraints,
        ) = (float(value) for value in values)
        zero_success_count += int(zero_success > 0.5)
        offset_success_count += int(offset_success > 0.5)
        if zero_success <= 0.5 or offset_success <= 0.5:
            continue
        replay_errors.append(
            math.hypot(zero_x - row["recorded_control_x"], zero_y - row["recorded_control_y"])
        )
        unit_x = row["lead_x"] / row["lead_norm"]
        unit_y = row["lead_y"] / row["lead_norm"]
        zero_projection = zero_x * unit_x + zero_y * unit_y
        offset_projection = offset_x * unit_x + offset_y * unit_y
        delta_projection = (offset_x - zero_x) * unit_x + (offset_y - zero_y) * unit_y
        zero_projections.append(zero_projection)
        offset_projections.append(offset_projection)
        delta_projections.append(delta_projection)
        control_deltas.append(math.hypot(offset_x - zero_x, offset_y - zero_y))
        zero_opposing += int(zero_projection < -0.05)
        offset_opposing += int(offset_projection < -0.05)
        delta_assisting += int(delta_projection > 0.05)
        zero_solve_times.append(zero_solve_ms)
        offset_solve_times.append(offset_solve_ms)
        zero_active.append(zero_active_constraints)
        offset_active.append(offset_active_constraints)

    valid_count = len(replay_errors)
    replay = summary(replay_errors)
    zero_projection_summary = summary(zero_projections)
    offset_projection_summary = summary(offset_projections)
    delta_projection_summary = summary(delta_projections)
    zero_opposing_fraction = zero_opposing / valid_count if valid_count else None
    offset_opposing_fraction = offset_opposing / valid_count if valid_count else None
    opposing_reduction = (
        zero_opposing_fraction - offset_opposing_fraction
        if zero_opposing_fraction is not None and offset_opposing_fraction is not None
        else None
    )
    projection_improvement = (
        float(offset_projection_summary["mean"]) - float(zero_projection_summary["mean"])
        if offset_projection_summary["mean"] is not None and zero_projection_summary["mean"] is not None
        else None
    )
    delta_assisting_fraction = delta_assisting / valid_count if valid_count else None

    gates = {
        "all_zero_reference_solves_succeeded": zero_success_count == len(rows),
        "all_offset_reference_solves_succeeded": offset_success_count == len(rows),
        "zero_reference_replay_p95_le_0p03_mps2": (
            replay["p95"] is not None and float(replay["p95"]) <= BASELINE_REPLAY_P95_LIMIT_MPS2
        ),
        "zero_reference_replay_max_le_0p10_mps2": (
            replay["max"] is not None and float(replay["max"]) <= BASELINE_REPLAY_MAX_LIMIT_MPS2
        ),
        "opposing_fraction_reduced_by_at_least_0p15": (
            opposing_reduction is not None
            and opposing_reduction >= MINIMUM_OPPOSING_FRACTION_REDUCTION
        ),
        "mean_future_lead_projection_improves_by_at_least_0p10_mps2": (
            projection_improvement is not None
            and projection_improvement >= MINIMUM_MEAN_PROJECTION_IMPROVEMENT_MPS2
        ),
        "control_delta_assists_future_lead_at_least_70pct": (
            delta_assisting_fraction is not None
            and delta_assisting_fraction >= MINIMUM_DELTA_ASSISTING_FRACTION
        ),
    }
    return {
        "bag": str(bag_path),
        "paired_sample_count": len(rows),
        "valid_comparison_count": valid_count,
        "zero_reference_success_count": zero_success_count,
        "offset_reference_success_count": offset_success_count,
        "zero_reference_replay_error_mps2": replay,
        "zero_reference_projection_along_future_lead_mps2": zero_projection_summary,
        "offset_reference_projection_along_future_lead_mps2": offset_projection_summary,
        "offset_minus_zero_projection_along_future_lead_mps2": delta_projection_summary,
        "zero_reference_opposing_fraction": zero_opposing_fraction,
        "offset_reference_opposing_fraction": offset_opposing_fraction,
        "opposing_fraction_reduction": opposing_reduction,
        "mean_projection_improvement_mps2": projection_improvement,
        "delta_assisting_fraction": delta_assisting_fraction,
        "control_change_norm_mps2": summary(control_deltas),
        "zero_solve_time_ms": summary(zero_solve_times),
        "offset_solve_time_ms": summary(offset_solve_times),
        "zero_active_constraints": summary(zero_active),
        "offset_active_constraints": summary(offset_active),
        "gates": gates,
        "passed": all(gates.values()),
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
    if not args.helper.is_file():
        parser.error(f"counterfactual helper not found: {args.helper}")
    episodes = [run_counterfactual(path, args.helper.resolve()) for path in args.bags]
    result = {
        "schema_version": 1,
        "lookahead_s": LOOKAHEAD_S,
        "ground_truth_usage": "none",
        "candidate": "constant non-zero relative-position objective aligned with the existing B1 absolute future-position target; velocity reference remains zero",
        "pre_registered_gates": {
            "baseline_replay_p95_limit_mps2": BASELINE_REPLAY_P95_LIMIT_MPS2,
            "baseline_replay_max_limit_mps2": BASELINE_REPLAY_MAX_LIMIT_MPS2,
            "minimum_opposing_fraction_reduction": MINIMUM_OPPOSING_FRACTION_REDUCTION,
            "minimum_mean_projection_improvement_mps2": MINIMUM_MEAN_PROJECTION_IMPROVEMENT_MPS2,
            "minimum_delta_assisting_fraction": MINIMUM_DELTA_ASSISTING_FRACTION,
        },
        "episodes": episodes,
        "supported": all(episode["passed"] for episode in episodes),
    }
    result["conclusion"] = (
        "REFERENCE_ALIGNED_MPC_COUNTERFACTUAL_SUPPORTED"
        if result["supported"]
        else "REFERENCE_ALIGNED_MPC_COUNTERFACTUAL_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
