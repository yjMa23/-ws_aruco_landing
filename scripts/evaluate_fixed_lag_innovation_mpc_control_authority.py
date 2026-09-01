#!/usr/bin/env python3
"""Validate fixed-lag innovation MPC safe-altitude control-authority telemetry."""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import load_ros_modules

TOPIC = "/landing/fixed_lag_innovation_mpc_control_authority/replay_provenance/control"
FIELD_NAMES = (
    "sequence",
    "query_time_s",
    "enabled",
    "query_valid",
    "query_fallback_reason",
    "production_vrel_n_mps",
    "production_vrel_e_mps",
    "reconstruction_n_mps",
    "reconstruction_e_mps",
    "candidate_vrel_n_mps",
    "candidate_vrel_e_mps",
    "previous_actual_control_n_mps2",
    "previous_actual_control_e_mps2",
    "production_success",
    "production_control_n_mps2",
    "production_control_e_mps2",
    "candidate_success",
    "candidate_status",
    "candidate_control_n_mps2",
    "candidate_control_e_mps2",
    "candidate_solve_time_ms",
    "candidate_contract_valid",
    "candidate_active",
    "selected_control_n_mps2",
    "selected_control_e_mps2",
    "terminal_phase",
    "tracking_mode",
)
FIELD_COUNT = len(FIELD_NAMES)
MAX_ACCELERATION_MPS2 = 1.5
MAX_INCREMENT_MPS2 = 0.25
TOLERANCE = 1.0e-6


@dataclass(frozen=True)
class ControlAuthorityRecord:
    bag_time_s: float
    values: tuple[float, ...]

    def value(self, name: str) -> float:
        return self.values[FIELD_NAMES.index(name)]

    def integer(self, name: str) -> int:
        value = self.value(name)
        result = int(round(value))
        if abs(value - result) > 1.0e-9:
            raise ValueError(f"{name} must be integer-valued")
        return result

    def flag(self, name: str) -> bool:
        value = self.integer(name)
        if value not in (0, 1):
            raise ValueError(f"{name} must be 0 or 1")
        return bool(value)


def parse_authority_values(values: Sequence[float], bag_time_s: float) -> ControlAuthorityRecord:
    if len(values) != FIELD_COUNT:
        raise ValueError(f"expected {FIELD_COUNT} control-authority fields, got {len(values)}")
    data = tuple(float(value) for value in values)
    if not math.isfinite(float(bag_time_s)) or not all(math.isfinite(value) for value in data):
        raise ValueError("control-authority replay values and bag time must be finite")
    record = ControlAuthorityRecord(float(bag_time_s), data)
    for name in ("sequence", "query_fallback_reason", "candidate_status", "tracking_mode"):
        record.integer(name)
    for name in (
        "enabled",
        "query_valid",
        "production_success",
        "candidate_success",
        "candidate_contract_valid",
        "candidate_active",
        "terminal_phase",
    ):
        record.flag(name)
    return record


def load_records(bag: Path) -> list[ControlAuthorityRecord]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing required topic {TOPIC}")
    message_type = get_message(topic_types[TOPIC])
    records: list[ControlAuthorityRecord] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        records.append(parse_authority_values(message.data, timestamp_ns * 1.0e-9))
    if not records:
        raise RuntimeError(f"{bag}: no control-authority records")
    return records


def evaluate_records(records: Sequence[ControlAuthorityRecord]) -> dict[str, Any]:
    if not records:
        raise ValueError("records must not be empty")
    sequence_mismatch_count = 0
    candidate_active_count = 0
    candidate_contract_violation_count = 0
    active_selection_mismatch_count = 0
    production_fallback_selection_mismatch_count = 0
    maximum_candidate_abs_acceleration = 0.0
    maximum_active_increment = 0.0
    candidate_solve_times_ms: list[float] = []

    previous_sequence: int | None = None
    for record in records:
        sequence = record.integer("sequence")
        if previous_sequence is not None and sequence != previous_sequence + 1:
            sequence_mismatch_count += 1
        previous_sequence = sequence
        if not record.flag("enabled"):
            raise ValueError("active control-authority telemetry contains enabled=false")

        candidate_control = (
            record.value("candidate_control_n_mps2"),
            record.value("candidate_control_e_mps2"),
        )
        selected_control = (
            record.value("selected_control_n_mps2"),
            record.value("selected_control_e_mps2"),
        )
        production_control = (
            record.value("production_control_n_mps2"),
            record.value("production_control_e_mps2"),
        )
        previous_actual = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        if record.flag("candidate_success"):
            candidate_solve_times_ms.append(record.value("candidate_solve_time_ms"))
            maximum_candidate_abs_acceleration = max(
                maximum_candidate_abs_acceleration,
                abs(candidate_control[0]),
                abs(candidate_control[1]),
            )

        if record.flag("candidate_active"):
            candidate_active_count += 1
            if not (
                record.flag("query_valid")
                and record.flag("production_success")
                and record.flag("candidate_success")
                and record.flag("candidate_contract_valid")
                and not record.flag("terminal_phase")
            ):
                candidate_contract_violation_count += 1
            delta = max(
                abs(candidate_control[0] - previous_actual[0]),
                abs(candidate_control[1] - previous_actual[1]),
            )
            maximum_active_increment = max(maximum_active_increment, delta)
            if max(
                abs(selected_control[0] - candidate_control[0]),
                abs(selected_control[1] - candidate_control[1]),
            ) > TOLERANCE:
                active_selection_mismatch_count += 1
        elif record.flag("production_success") and not record.flag("terminal_phase"):
            if max(
                abs(selected_control[0] - production_control[0]),
                abs(selected_control[1] - production_control[1]),
            ) > TOLERANCE:
                production_fallback_selection_mismatch_count += 1

    solve_times = sorted(candidate_solve_times_ms)
    p95_solve = None
    if solve_times:
        index = int(math.ceil(0.95 * len(solve_times))) - 1
        p95_solve = solve_times[max(0, min(index, len(solve_times) - 1))]
    hard_gate_pass = (
        sequence_mismatch_count == 0
        and candidate_contract_violation_count == 0
        and active_selection_mismatch_count == 0
        and production_fallback_selection_mismatch_count == 0
        and maximum_candidate_abs_acceleration <= MAX_ACCELERATION_MPS2 + TOLERANCE
        and maximum_active_increment <= MAX_INCREMENT_MPS2 + TOLERANCE
    )
    return {
        "record_count": len(records),
        "candidate_active_count": candidate_active_count,
        "candidate_active_fraction": candidate_active_count / len(records),
        "sequence_mismatch_count": sequence_mismatch_count,
        "candidate_contract_violation_count": candidate_contract_violation_count,
        "active_selection_mismatch_count": active_selection_mismatch_count,
        "production_fallback_selection_mismatch_count": production_fallback_selection_mismatch_count,
        "maximum_candidate_abs_acceleration_mps2": maximum_candidate_abs_acceleration,
        "maximum_active_increment_mps2": maximum_active_increment,
        "candidate_solve_time_p95_ms": p95_solve,
        "hard_gate_pass": hard_gate_pass,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    result = {
        "schema_version": 1,
        "topic": TOPIC,
        "ground_truth_runtime_usage": 0,
        "future_horizontal_twist_runtime_usage": 0,
        **evaluate_records(load_records(args.bag)),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["hard_gate_pass"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
