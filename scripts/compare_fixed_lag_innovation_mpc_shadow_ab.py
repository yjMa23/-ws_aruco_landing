#!/usr/bin/env python3
"""Compare paired baseline/shadow bags for production command/state isolation.

The comparison is Ground-Truth free.  A fixed number of production trajectory-setpoint
cycles after the first WAIT_LANDING_WINDOW observation defines the formal window.  Bags
are paired by logical message order inside that window; rosbag write timestamps and PX4
message timestamps are provenance only and are not required to match bitwise.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import load_ros_modules

STATE_TOPIC = "/landing/state"
TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
MPC_STATUS_TOPIC = "/landing/relative_mpc/status"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
MPC_FALLBACK_COUNT_TOPIC = "/landing/relative_mpc/fallback_count"
FORMAL_COMMAND_CYCLES = 400


@dataclass(frozen=True)
class TimedState:
    bag_time_s: float
    state: str


@dataclass(frozen=True)
class TimedTrajectorySetpoint:
    bag_time_s: float
    timestamp_us: int
    values: tuple[float, ...]


@dataclass(frozen=True)
class TimedStatus:
    bag_time_s: float
    status: str


@dataclass(frozen=True)
class TimedControl:
    bag_time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedFallbackCount:
    bag_time_s: float
    count: int


@dataclass(frozen=True)
class BagProductionTrace:
    states: tuple[TimedState, ...]
    setpoints: tuple[TimedTrajectorySetpoint, ...]
    mpc_status: tuple[TimedStatus, ...]
    mpc_control: tuple[TimedControl, ...]
    fallback_counts: tuple[TimedFallbackCount, ...]


def scalar_equal(left: float, right: float) -> bool:
    if math.isnan(left) or math.isnan(right):
        return math.isnan(left) and math.isnan(right)
    if not math.isfinite(left) or not math.isfinite(right):
        return False
    return left == right


def vector_mismatch(left: Sequence[float], right: Sequence[float]) -> tuple[bool, float]:
    if len(left) != len(right):
        return True, math.inf
    mismatch = False
    max_abs_error = 0.0
    for left_value, right_value in zip(left, right):
        left_float = float(left_value)
        right_float = float(right_value)
        if not scalar_equal(left_float, right_float):
            mismatch = True
        if math.isfinite(left_float) and math.isfinite(right_float):
            max_abs_error = max(max_abs_error, abs(left_float - right_float))
    return mismatch, max_abs_error


def collapse_states(states: Sequence[TimedState], start_s: float, end_s: float) -> tuple[str, ...]:
    collapsed: list[str] = []
    for sample in states:
        if sample.bag_time_s < start_s or sample.bag_time_s > end_s:
            continue
        if not collapsed or sample.state != collapsed[-1]:
            collapsed.append(sample.state)
    return tuple(collapsed)


def first_wait_time(states: Sequence[TimedState]) -> float | None:
    for sample in states:
        if sample.state == "WAIT_LANDING_WINDOW":
            return sample.bag_time_s
    return None


def select_formal_setpoints(
    setpoints: Sequence[TimedTrajectorySetpoint],
    start_s: float,
    formal_cycles: int = FORMAL_COMMAND_CYCLES,
) -> tuple[TimedTrajectorySetpoint, ...]:
    selected = tuple(sample for sample in setpoints if sample.bag_time_s >= start_s)
    return selected[:formal_cycles]


def filter_window(samples: Sequence[Any], start_s: float, end_s: float) -> tuple[Any, ...]:
    return tuple(
        sample for sample in samples
        if sample.bag_time_s >= start_s and sample.bag_time_s <= end_s
    )


def compare_setpoints(
    baseline: Sequence[TimedTrajectorySetpoint],
    shadow: Sequence[TimedTrajectorySetpoint],
) -> tuple[int, float | None]:
    if len(baseline) != len(shadow):
        return abs(len(baseline) - len(shadow)) + min(len(baseline), len(shadow)), None
    mismatches = 0
    max_abs_error = 0.0
    for baseline_sample, shadow_sample in zip(baseline, shadow):
        mismatch, error = vector_mismatch(baseline_sample.values, shadow_sample.values)
        mismatches += int(mismatch)
        max_abs_error = max(max_abs_error, error)
    return mismatches, max_abs_error


def compare_controls(
    baseline: Sequence[TimedControl],
    shadow: Sequence[TimedControl],
) -> tuple[int, float | None]:
    if len(baseline) != len(shadow):
        return abs(len(baseline) - len(shadow)) + min(len(baseline), len(shadow)), None
    mismatches = 0
    max_abs_error = 0.0
    for baseline_sample, shadow_sample in zip(baseline, shadow):
        mismatch, error = vector_mismatch(
            (baseline_sample.x, baseline_sample.y),
            (shadow_sample.x, shadow_sample.y),
        )
        mismatches += int(mismatch)
        max_abs_error = max(max_abs_error, error)
    return mismatches, max_abs_error


def compare_production_traces(
    baseline: BagProductionTrace,
    shadow: BagProductionTrace,
    formal_cycles: int = FORMAL_COMMAND_CYCLES,
) -> dict[str, Any]:
    baseline_start = first_wait_time(baseline.states)
    shadow_start = first_wait_time(shadow.states)
    if baseline_start is None or shadow_start is None:
        return {
            "formal_command_cycles": formal_cycles,
            "baseline_wait_landing_window_seen": baseline_start is not None,
            "shadow_wait_landing_window_seen": shadow_start is not None,
            "isolation_pass": False,
            "failure": "WAIT_LANDING_WINDOW missing from one or both bags",
        }

    baseline_setpoints = select_formal_setpoints(baseline.setpoints, baseline_start, formal_cycles)
    shadow_setpoints = select_formal_setpoints(shadow.setpoints, shadow_start, formal_cycles)
    enough_setpoints = bool(
        len(baseline_setpoints) == formal_cycles and len(shadow_setpoints) == formal_cycles
    )
    if not baseline_setpoints or not shadow_setpoints:
        return {
            "formal_command_cycles": formal_cycles,
            "baseline_wait_landing_window_seen": True,
            "shadow_wait_landing_window_seen": True,
            "baseline_formal_setpoint_count": len(baseline_setpoints),
            "shadow_formal_setpoint_count": len(shadow_setpoints),
            "isolation_pass": False,
            "failure": "no production trajectory setpoints in formal window",
        }

    baseline_end = baseline_setpoints[-1].bag_time_s
    shadow_end = shadow_setpoints[-1].bag_time_s
    baseline_states = collapse_states(baseline.states, baseline_start, baseline_end)
    shadow_states = collapse_states(shadow.states, shadow_start, shadow_end)
    baseline_status = filter_window(baseline.mpc_status, baseline_start, baseline_end)
    shadow_status = filter_window(shadow.mpc_status, shadow_start, shadow_end)
    baseline_control = filter_window(baseline.mpc_control, baseline_start, baseline_end)
    shadow_control = filter_window(shadow.mpc_control, shadow_start, shadow_end)
    baseline_fallback = filter_window(baseline.fallback_counts, baseline_start, baseline_end)
    shadow_fallback = filter_window(shadow.fallback_counts, shadow_start, shadow_end)

    setpoint_mismatches, setpoint_max_error = compare_setpoints(
        baseline_setpoints, shadow_setpoints
    )
    control_mismatches, control_max_error = compare_controls(
        baseline_control, shadow_control
    )
    status_equal = tuple(item.status for item in baseline_status) == tuple(
        item.status for item in shadow_status
    )
    fallback_equal = tuple(item.count for item in baseline_fallback) == tuple(
        item.count for item in shadow_fallback
    )
    states_equal = baseline_states == shadow_states
    isolation_pass = bool(
        enough_setpoints
        and setpoint_mismatches == 0
        and control_mismatches == 0
        and status_equal
        and fallback_equal
        and states_equal
    )
    return {
        "formal_command_cycles": formal_cycles,
        "baseline_wait_landing_window_seen": True,
        "shadow_wait_landing_window_seen": True,
        "baseline_formal_setpoint_count": len(baseline_setpoints),
        "shadow_formal_setpoint_count": len(shadow_setpoints),
        "setpoint_value_mismatch_count": setpoint_mismatches,
        "setpoint_max_abs_error": setpoint_max_error,
        "baseline_state_sequence": baseline_states,
        "shadow_state_sequence": shadow_states,
        "state_transition_sequence_equal": states_equal,
        "baseline_relative_mpc_status_count": len(baseline_status),
        "shadow_relative_mpc_status_count": len(shadow_status),
        "relative_mpc_status_sequence_equal": status_equal,
        "baseline_relative_mpc_control_count": len(baseline_control),
        "shadow_relative_mpc_control_count": len(shadow_control),
        "relative_mpc_control_mismatch_count": control_mismatches,
        "relative_mpc_control_max_abs_error": control_max_error,
        "baseline_fallback_count_samples": len(baseline_fallback),
        "shadow_fallback_count_samples": len(shadow_fallback),
        "relative_mpc_fallback_sequence_equal": fallback_equal,
        "ground_truth_runtime_usage": "none",
        "isolation_pass": isolation_pass,
    }


def load_trace(bag: Path) -> BagProductionTrace:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {
        STATE_TOPIC,
        TRAJECTORY_SETPOINT_TOPIC,
        MPC_STATUS_TOPIC,
        MPC_CONTROL_TOPIC,
        MPC_FALLBACK_COUNT_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    states: list[TimedState] = []
    setpoints: list[TimedTrajectorySetpoint] = []
    statuses: list[TimedStatus] = []
    controls: list[TimedControl] = []
    fallback_counts: list[TimedFallbackCount] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        bag_time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == STATE_TOPIC:
            states.append(TimedState(bag_time_s, str(message.data)))
        elif topic == TRAJECTORY_SETPOINT_TOPIC:
            values = tuple(float(value) for value in message.position)
            values += tuple(float(value) for value in message.velocity)
            values += tuple(float(value) for value in message.acceleration)
            values += (float(message.yaw), float(message.yawspeed))
            if any(math.isinf(value) for value in values):
                raise RuntimeError(f"{bag}: production trajectory setpoint contains Inf")
            setpoints.append(
                TimedTrajectorySetpoint(
                    bag_time_s,
                    int(message.timestamp),
                    values,
                )
            )
        elif topic == MPC_STATUS_TOPIC:
            statuses.append(TimedStatus(bag_time_s, str(message.data)))
        elif topic == MPC_CONTROL_TOPIC:
            x = float(message.vector.x)
            y = float(message.vector.y)
            if not math.isfinite(x) or not math.isfinite(y):
                raise RuntimeError(f"{bag}: production Relative-MPC control is nonfinite")
            controls.append(TimedControl(bag_time_s, x, y))
        else:
            fallback_counts.append(TimedFallbackCount(bag_time_s, int(message.data)))

    return BagProductionTrace(
        states=tuple(states),
        setpoints=tuple(setpoints),
        mpc_status=tuple(statuses),
        mpc_control=tuple(controls),
        fallback_counts=tuple(fallback_counts),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("shadow", type=Path)
    parser.add_argument("--formal-command-cycles", type=int, default=FORMAL_COMMAND_CYCLES)
    args = parser.parse_args()
    if args.formal_command_cycles <= 0:
        parser.error("--formal-command-cycles must be positive")
    result = compare_production_traces(
        load_trace(args.baseline),
        load_trace(args.shadow),
        args.formal_command_cycles,
    )
    output = {
        "schema_version": 1,
        "baseline_bag": str(args.baseline),
        "shadow_bag": str(args.shadow),
        **result,
    }
    print(json.dumps(output, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result.get("isolation_pass") is True else 1


if __name__ == "__main__":
    raise SystemExit(main())
