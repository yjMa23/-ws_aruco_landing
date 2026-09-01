#!/usr/bin/env python3
"""Strict replay evaluator for the fixed-lag innovation Relative-MPC production shadow.

The evaluator is intentionally Ground-Truth free.  It reconstructs the causal two-bin
innovation candidate from the estimator replay topic, checks the fixed 31-field control
schema, and re-solves non-terminal shadow MPC cycles with the existing ROS-free helper.
It is intended for the clean-commit safe-altitude validation stage; bags recorded before
this shadow topic existed are not accepted.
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

from analyze_causal_fixed_lag_innovation_reconstruction import (
    FROZEN_W_OLD,
    FROZEN_W_RECENT,
    HISTORY_WINDOW_S,
    LATEST_EVENT_MAX_AGE_S,
    RECENT_BOUNDARY_S,
    build_causal_history_index,
)
from analyze_causal_relative_velocity_innovation_history import event_is_continuous_update
from analyze_causal_relative_velocity_innovation_lead import load_replay_events
from evaluate_deck_motion_shadow import load_ros_modules

SHADOW_CONTROL_TOPIC = "/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
DECK_ODOMETRY_TOPIC = "/landing/estimated_deck_odometry"
DECK_ACCELERATION_TOPIC = "/landing/estimated_deck_acceleration"
FIELD_NAMES = (
    "sequence",
    "query_time_s",
    "candidate_valid",
    "fallback_reason_code",
    "latest_age_valid",
    "latest_age_s",
    "recent_sum_n_mps",
    "recent_sum_e_mps",
    "recent_count",
    "old_sum_n_mps",
    "old_sum_e_mps",
    "old_count",
    "reconstruction_n_mps",
    "reconstruction_e_mps",
    "production_vrel_n_mps",
    "production_vrel_e_mps",
    "shadow_vrel_n_mps",
    "shadow_vrel_e_mps",
    "shadow_previous_control_n_mps2",
    "shadow_previous_control_e_mps2",
    "shadow_solve_status",
    "shadow_success",
    "shadow_first_control_n_mps2",
    "shadow_first_control_e_mps2",
    "shadow_solve_time_ms",
    "shadow_command_contract_valid",
    "production_first_control_n_mps2",
    "production_first_control_e_mps2",
    "production_success",
    "terminal_phase",
    "tracking_mode",
)
FIELD_COUNT = len(FIELD_NAMES)
HISTORY_TIME_TOLERANCE_S = 1.0e-9
STRICT_TIME_TOLERANCE_S = 1.0e-6
VALUE_TOLERANCE = 1.0e-6
MPC_CONTROL_TOLERANCE_MPS2 = 1.0e-6
PAIR_TOLERANCE_S = 0.03
MAX_ACCELERATION_MPS2 = 1.5
MAX_INCREMENT_MPS2 = 0.25

FALLBACK_NONE = 0
FALLBACK_NO_ESTIMATOR_EVENT = 2
FALLBACK_HISTORY_RESET_OR_GAP = 3
FALLBACK_LATEST_EVENT_STALE = 4
FALLBACK_INSUFFICIENT_HISTORY = 5
FALLBACK_NONFINITE_HISTORY = 6
FALLBACK_PRODUCTION_INPUT_INVALID = 7
FALLBACK_TERMINAL_PHASE = 8
FALLBACK_SHADOW_SOLVE_FAILED = 10
FALLBACK_SHADOW_RESULT_NONFINITE = 11
FALLBACK_COMMAND_CONTRACT = 12


@dataclass(frozen=True)
class ShadowControlRecord:
    bag_time_s: float
    values: tuple[float, ...]

    def value(self, name: str) -> float:
        return self.values[FIELD_NAMES.index(name)]

    def integer(self, name: str) -> int:
        return integer_field(self.value(name), name)

    def flag(self, name: str) -> bool:
        value = self.integer(name)
        if value not in (0, 1):
            raise ValueError(f"{name} must be 0 or 1")
        return bool(value)


@dataclass(frozen=True)
class TimedMpcState:
    query_time_s: float
    ex: float
    ey: float
    rvx: float
    rvy: float


@dataclass(frozen=True)
class TimedVector2:
    query_time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class ReconstructedCandidate:
    valid: bool
    fallback_reason: int
    latest_age_valid: bool
    latest_age_s: float
    recent_x: float
    recent_y: float
    recent_count: int
    old_x: float
    old_y: float
    old_count: int
    correction_x: float
    correction_y: float
    shadow_rvx: float
    shadow_rvy: float


def finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def integer_field(value: float, name: str) -> int:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    result = int(round(value))
    if abs(value - result) > 1.0e-9:
        raise ValueError(f"{name} must be integer-valued")
    return result


def parse_shadow_values(values: Sequence[float], bag_time_s: float) -> ShadowControlRecord:
    if len(values) != FIELD_COUNT:
        raise ValueError(f"expected {FIELD_COUNT} shadow fields, got {len(values)}")
    data = tuple(float(value) for value in values)
    if not finite(data) or not math.isfinite(bag_time_s):
        raise ValueError("shadow replay fields and bag time must be finite")
    record = ShadowControlRecord(float(bag_time_s), data)
    for name in (
        "sequence",
        "fallback_reason_code",
        "recent_count",
        "old_count",
        "shadow_solve_status",
        "tracking_mode",
    ):
        record.integer(name)
    for name in (
        "candidate_valid",
        "latest_age_valid",
        "shadow_success",
        "shadow_command_contract_valid",
        "production_success",
        "terminal_phase",
    ):
        record.flag(name)
    if record.integer("recent_count") < 0 or record.integer("old_count") < 0:
        raise ValueError("history counts must be non-negative")
    return record


def header_time_s(message: Any) -> float:
    return float(message.header.stamp.sec) + 1.0e-9 * float(message.header.stamp.nanosec)


def load_bag_inputs(
    bag: Path,
) -> tuple[list[ShadowControlRecord], list[TimedMpcState], list[TimedVector2], list[TimedVector2]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {SHADOW_CONTROL_TOPIC, MPC_STATE_TOPIC, DECK_ODOMETRY_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics: {sorted(missing)}")
    message_types = {
        topic: get_message(topic_types[topic])
        for topic in required | ({DECK_ACCELERATION_TOPIC} if DECK_ACCELERATION_TOPIC in topic_types else set())
    }

    shadow: list[ShadowControlRecord] = []
    states: list[TimedMpcState] = []
    deck_velocities: list[TimedVector2] = []
    deck_accelerations: list[TimedVector2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == SHADOW_CONTROL_TOPIC:
            shadow.append(parse_shadow_values(message.data, timestamp_ns * 1.0e-9))
            continue
        query_time = header_time_s(message)
        if topic == MPC_STATE_TOPIC:
            values = (
                float(message.pose.pose.position.x),
                float(message.pose.pose.position.y),
                float(message.twist.twist.linear.x),
                float(message.twist.twist.linear.y),
            )
            if finite(values):
                states.append(TimedMpcState(query_time, *values))
        elif topic == DECK_ODOMETRY_TOPIC:
            values = (float(message.twist.twist.linear.x), float(message.twist.twist.linear.y))
            if finite(values):
                deck_velocities.append(TimedVector2(query_time, *values))
        else:
            values = (float(message.twist.linear.x), float(message.twist.linear.y))
            if finite(values):
                deck_accelerations.append(TimedVector2(query_time, *values))

    if not shadow:
        raise RuntimeError(f"{bag}: no {SHADOW_CONTROL_TOPIC} records")
    for sequence in (states, deck_velocities, deck_accelerations):
        sequence.sort(key=lambda item: item.query_time_s)
    return shadow, states, deck_velocities, deck_accelerations


def nearest(times: Sequence[float], query: float, tolerance: float = PAIR_TOLERANCE_S) -> int | None:
    if not times:
        return None
    position = bisect.bisect_left(times, query)
    choices = []
    if position < len(times):
        choices.append(position)
    if position > 0:
        choices.append(position - 1)
    index = min(choices, key=lambda candidate: abs(times[candidate] - query))
    return index if abs(times[index] - query) <= tolerance else None


def reconstruct_candidate(index: Any, record: ShadowControlRecord) -> ReconstructedCandidate:
    query_time = record.value("query_time_s")
    production_rvx = record.value("production_vrel_n_mps")
    production_rvy = record.value("production_vrel_e_mps")
    if not finite((query_time, production_rvx, production_rvy)):
        return ReconstructedCandidate(
            False, FALLBACK_PRODUCTION_INPUT_INVALID, False, 0.0,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, 0.0, 0.0,
        )
    if record.flag("terminal_phase"):
        return ReconstructedCandidate(
            False, FALLBACK_TERMINAL_PHASE, False, 0.0,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, production_rvx, production_rvy,
        )

    latest_index = bisect.bisect_right(
        index.availability_times, record.bag_time_s + HISTORY_TIME_TOLERANCE_S
    ) - 1
    if latest_index < 0:
        return ReconstructedCandidate(
            False, FALLBACK_NO_ESTIMATOR_EVENT, False, 0.0,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, production_rvx, production_rvy,
        )
    latest = index.events[latest_index]
    age = query_time - index.event_times[latest_index]
    if not math.isfinite(age):
        return ReconstructedCandidate(
            False, FALLBACK_NONFINITE_HISTORY, False, 0.0,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, production_rvx, production_rvy,
        )
    if not event_is_continuous_update(latest) or age < -HISTORY_TIME_TOLERANCE_S:
        return ReconstructedCandidate(
            False, FALLBACK_HISTORY_RESET_OR_GAP, True, age,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, production_rvx, production_rvy,
        )
    if age > LATEST_EVENT_MAX_AGE_S + HISTORY_TIME_TOLERANCE_S:
        return ReconstructedCandidate(
            False, FALLBACK_LATEST_EVENT_STALE, True, age,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, production_rvx, production_rvy,
        )

    oldest_boundary = query_time - HISTORY_WINDOW_S
    segment_start = index.segment_start_time_s[latest_index]
    if segment_start is None:
        reason = FALLBACK_HISTORY_RESET_OR_GAP
    elif segment_start > oldest_boundary + HISTORY_TIME_TOLERANCE_S:
        reason = FALLBACK_INSUFFICIENT_HISTORY
    else:
        reason = FALLBACK_NONE
    if reason != FALLBACK_NONE:
        return ReconstructedCandidate(
            False, reason, True, age,
            0.0, 0.0, 0, 0.0, 0.0, 0, 0.0, 0.0, production_rvx, production_rvy,
        )

    oldest_left = bisect.bisect_right(
        index.event_times, oldest_boundary + HISTORY_TIME_TOLERANCE_S, 0, latest_index + 1
    )
    recent_boundary = query_time - RECENT_BOUNDARY_S
    recent_left = bisect.bisect_left(
        index.event_times, recent_boundary - HISTORY_TIME_TOLERANCE_S, 0, latest_index + 1
    )
    recent_left = max(oldest_left, min(recent_left, latest_index + 1))
    right = latest_index + 1
    recent_x = float(index.prefix_correction_x[right] - index.prefix_correction_x[recent_left])
    recent_y = float(index.prefix_correction_y[right] - index.prefix_correction_y[recent_left])
    recent_count = int(index.prefix_valid_count[right] - index.prefix_valid_count[recent_left])
    old_x = float(index.prefix_correction_x[recent_left] - index.prefix_correction_x[oldest_left])
    old_y = float(index.prefix_correction_y[recent_left] - index.prefix_correction_y[oldest_left])
    old_count = int(index.prefix_valid_count[recent_left] - index.prefix_valid_count[oldest_left])
    if recent_count <= 0 or not finite((recent_x, recent_y, old_x, old_y)):
        return ReconstructedCandidate(
            False, FALLBACK_NONFINITE_HISTORY, True, age,
            recent_x if math.isfinite(recent_x) else 0.0,
            recent_y if math.isfinite(recent_y) else 0.0,
            max(recent_count, 0),
            old_x if math.isfinite(old_x) else 0.0,
            old_y if math.isfinite(old_y) else 0.0,
            max(old_count, 0),
            0.0, 0.0, production_rvx, production_rvy,
        )
    correction_x = FROZEN_W_RECENT * recent_x + FROZEN_W_OLD * old_x
    correction_y = FROZEN_W_RECENT * recent_y + FROZEN_W_OLD * old_y
    if not finite((correction_x, correction_y)):
        return ReconstructedCandidate(
            False, FALLBACK_NONFINITE_HISTORY, True, age,
            recent_x, recent_y, recent_count, old_x, old_y, old_count,
            0.0, 0.0, production_rvx, production_rvy,
        )
    return ReconstructedCandidate(
        True, FALLBACK_NONE, True, age,
        recent_x, recent_y, recent_count, old_x, old_y, old_count,
        correction_x, correction_y,
        production_rvx + correction_x, production_rvy + correction_y,
    )


def candidate_differences(record: ShadowControlRecord, expected: ReconstructedCandidate) -> dict[str, float]:
    numeric_pairs = {
        "latest_age_s": expected.latest_age_s if expected.latest_age_valid else 0.0,
        "recent_sum_n_mps": expected.recent_x,
        "recent_sum_e_mps": expected.recent_y,
        "old_sum_n_mps": expected.old_x,
        "old_sum_e_mps": expected.old_y,
        "reconstruction_n_mps": expected.correction_x,
        "reconstruction_e_mps": expected.correction_y,
        "shadow_vrel_n_mps": expected.shadow_rvx,
        "shadow_vrel_e_mps": expected.shadow_rvy,
    }
    return {name: abs(record.value(name) - value) for name, value in numeric_pairs.items()}


def run_helper(helper: Path, rows: Sequence[tuple[float, ...]]) -> list[tuple[bool, float, float]]:
    if not rows:
        return []
    payload = "".join(" ".join(str(value) for value in row) + "\n" for row in rows)
    process = subprocess.run(
        [str(helper)], input=payload, text=True, capture_output=True, check=False
    )
    if process.returncode != 0:
        raise RuntimeError(
            f"helper failed with code {process.returncode}: {process.stderr.strip()}"
        )
    output: list[tuple[bool, float, float]] = []
    for line in process.stdout.splitlines():
        values = line.split()
        if len(values) != 11:
            raise RuntimeError(f"unexpected helper row: {line}")
        # relative_mpc_reference_counterfactual prints zero-reference result first.
        output.append((bool(int(values[1])), float(values[2]), float(values[3])))
    if len(output) != len(rows):
        raise RuntimeError("helper output row count mismatch")
    return output


def evaluate_bag(bag: Path, helper: Path) -> dict[str, Any]:
    records, states, deck_velocities, deck_accelerations = load_bag_inputs(bag)
    events = load_replay_events(bag)
    history_index = build_causal_history_index(events, "receipt")
    state_times = [item.query_time_s for item in states]
    deck_velocity_times = [item.query_time_s for item in deck_velocities]
    deck_acceleration_times = [item.query_time_s for item in deck_accelerations]

    sequence_errors = 0
    schema_errors = 0
    candidate_exact = 0
    candidate_max_error = 0.0
    candidate_fallback_mismatches = 0
    candidate_count_mismatches = 0
    production_state_mismatches = 0
    helper_rows: list[tuple[float, ...]] = []
    helper_records: list[ShadowControlRecord] = []

    for position, record in enumerate(records):
        if record.integer("sequence") != position:
            sequence_errors += 1
        expected = reconstruct_candidate(history_index, record)
        diffs = candidate_differences(record, expected)
        candidate_max_error = max(candidate_max_error, max(diffs.values(), default=0.0))
        exact_flags = (
            record.flag("candidate_valid") == expected.valid
            and record.flag("latest_age_valid") == expected.latest_age_valid
        )
        if not exact_flags:
            schema_errors += 1
        if record.integer("fallback_reason_code") != expected.fallback_reason:
            candidate_fallback_mismatches += 1
        if (
            record.integer("recent_count") != expected.recent_count
            or record.integer("old_count") != expected.old_count
        ):
            candidate_count_mismatches += 1
        if exact_flags and max(diffs.values(), default=0.0) <= VALUE_TOLERANCE:
            candidate_exact += 1

        if record.flag("terminal_phase"):
            continue
        state_index = nearest(
            state_times, record.value("query_time_s"), STRICT_TIME_TOLERANCE_S
        )
        velocity_index = nearest(
            deck_velocity_times, record.value("query_time_s"), PAIR_TOLERANCE_S
        )
        if state_index is None or velocity_index is None:
            production_state_mismatches += 1
            continue
        state = states[state_index]
        if max(
            abs(state.rvx - record.value("production_vrel_n_mps")),
            abs(state.rvy - record.value("production_vrel_e_mps")),
        ) > VALUE_TOLERANCE:
            production_state_mismatches += 1
            continue
        acceleration_index = nearest(
            deck_acceleration_times, record.value("query_time_s"), PAIR_TOLERANCE_S
        )
        acceleration_valid = acceleration_index is not None
        acceleration = (
            deck_accelerations[acceleration_index]
            if acceleration_index is not None else TimedVector2(record.value("query_time_s"), 0.0, 0.0)
        )
        deck_velocity = deck_velocities[velocity_index]
        helper_rows.append((
            record.value("query_time_s"),
            state.ex,
            state.ey,
            record.value("shadow_vrel_n_mps"),
            record.value("shadow_vrel_e_mps"),
            deck_velocity.x,
            deck_velocity.y,
            1.0 if acceleration_valid else 0.0,
            acceleration.x,
            acceleration.y,
            record.value("shadow_previous_control_n_mps2"),
            record.value("shadow_previous_control_e_mps2"),
            0.0,
            0.0,
        ))
        helper_records.append(record)

    helper_outputs = run_helper(helper, helper_rows)
    shadow_control_max_error = 0.0
    shadow_control_mismatches = 0
    shadow_status_mismatches = 0
    for record, (solved, control_x, control_y) in zip(helper_records, helper_outputs):
        if solved != record.flag("shadow_success"):
            shadow_status_mismatches += 1
        error = max(
            abs(control_x - record.value("shadow_first_control_n_mps2")),
            abs(control_y - record.value("shadow_first_control_e_mps2")),
        )
        shadow_control_max_error = max(shadow_control_max_error, error)
        if error > MPC_CONTROL_TOLERANCE_MPS2:
            shadow_control_mismatches += 1

    shadow_failures = sum(
        1 for record in records
        if record.integer("fallback_reason_code") in (
            FALLBACK_SHADOW_SOLVE_FAILED,
            FALLBACK_SHADOW_RESULT_NONFINITE,
            FALLBACK_COMMAND_CONTRACT,
        )
    )
    strict_pass = bool(
        sequence_errors == 0
        and schema_errors == 0
        and candidate_fallback_mismatches == 0
        and candidate_count_mismatches == 0
        and candidate_exact == len(records)
        and production_state_mismatches == 0
        and shadow_control_mismatches == 0
        and shadow_status_mismatches == 0
        and shadow_failures == 0
    )
    return {
        "schema_version": 1,
        "bag": str(bag),
        "field_count": FIELD_COUNT,
        "record_count": len(records),
        "sequence_errors": sequence_errors,
        "schema_flag_errors": schema_errors,
        "candidate_strict_match_count": candidate_exact,
        "candidate_max_abs_error": candidate_max_error,
        "candidate_fallback_mismatches": candidate_fallback_mismatches,
        "candidate_count_mismatches": candidate_count_mismatches,
        "production_state_pair_mismatches": production_state_mismatches,
        "shadow_helper_row_count": len(helper_rows),
        "shadow_control_max_abs_error_mps2": shadow_control_max_error,
        "shadow_control_mismatches": shadow_control_mismatches,
        "shadow_success_status_mismatches": shadow_status_mismatches,
        "shadow_solve_nonfinite_contract_failure_count": shadow_failures,
        "ground_truth_runtime_usage": "none",
        "future_horizontal_twist_usage": "none",
        "strict_replay_pass": strict_pass,
    }


def strict_exit_code(all_strict_replay_pass: bool) -> int:
    return 0 if all_strict_replay_pass else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual"),
    )
    args = parser.parse_args()
    helper = args.helper.resolve()
    if not helper.exists():
        parser.error(f"Relative-MPC helper not found: {helper}")
    results = [evaluate_bag(path, helper) for path in args.bags]
    output = {
        "schema_version": 1,
        "field_names": FIELD_NAMES,
        "bags": results,
        "all_strict_replay_pass": all(result["strict_replay_pass"] for result in results),
    }
    print(json.dumps(output, indent=2, ensure_ascii=False, allow_nan=False))
    return strict_exit_code(output["all_strict_replay_pass"])


if __name__ == "__main__":
    raise SystemExit(main())
