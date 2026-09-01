#!/usr/bin/env python3
"""Deterministic same-input isolation replay for the fixed-lag MPC shadow.

This evaluator is Ground-Truth free and does not run ROS nodes. It reconstructs the
recorded production Relative-MPC input sequence from an existing shadow bag, then feeds
that exact sequence to a ROS-free helper that owns independent production-only,
production-with-shadow, and shadow RelativeMpcController instances.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_fixed_lag_innovation_mpc_shadow import (
    PAIR_TOLERANCE_S,
    STRICT_TIME_TOLERANCE_S,
    VALUE_TOLERANCE,
    TimedVector2,
    load_bag_inputs,
    nearest,
)

ROW_FIELD_COUNT = 12
OUTPUT_FIELD_COUNT = 25
PRODUCTION_TOLERANCE_MPS2 = 1.0e-12
INJECTED_SHADOW_FAILURE_INDEX = 200


@dataclass(frozen=True)
class SameInputRow:
    values: tuple[float | int, ...]


@dataclass(frozen=True)
class HelperRecord:
    values: tuple[float, ...]

    def value(self, index: int) -> float:
        return self.values[index]

    def integer(self, index: int) -> int:
        value = self.values[index]
        if not math.isfinite(value):
            raise ValueError("integer field must be finite")
        rounded = int(round(value))
        if abs(value - rounded) > 1.0e-9:
            raise ValueError("integer field must be integer-valued")
        return rounded


def finite(values: Sequence[float | int]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def validate_row(row: SameInputRow) -> None:
    if len(row.values) != ROW_FIELD_COUNT:
        raise ValueError(f"expected {ROW_FIELD_COUNT} input fields, got {len(row.values)}")
    if not finite(row.values):
        raise ValueError("same-input row must contain only finite values")
    acceleration_valid = row.values[7]
    if not isinstance(acceleration_valid, int) or isinstance(acceleration_valid, bool):
        raise ValueError("acceleration_valid must be serialized as integer 0/1")
    if acceleration_valid not in (0, 1):
        raise ValueError("acceleration_valid must be 0 or 1")


def build_rows(bag: Path) -> list[SameInputRow]:
    records, states, deck_velocities, deck_accelerations = load_bag_inputs(bag)
    state_times = [item.query_time_s for item in states]
    deck_velocity_times = [item.query_time_s for item in deck_velocities]
    deck_acceleration_times = [item.query_time_s for item in deck_accelerations]

    rows: list[SameInputRow] = []
    for record in records:
        if record.flag("terminal_phase"):
            continue
        query_time_s = record.value("query_time_s")
        state_index = nearest(state_times, query_time_s, STRICT_TIME_TOLERANCE_S)
        velocity_index = nearest(deck_velocity_times, query_time_s, PAIR_TOLERANCE_S)
        if state_index is None or velocity_index is None:
            raise RuntimeError(f"{bag}: cannot pair production state/deck velocity at {query_time_s}")
        state = states[state_index]
        if max(
            abs(state.rvx - record.value("production_vrel_n_mps")),
            abs(state.rvy - record.value("production_vrel_e_mps")),
        ) > VALUE_TOLERANCE:
            raise RuntimeError(f"{bag}: production relative-state pairing mismatch at {query_time_s}")
        acceleration_index = nearest(
            deck_acceleration_times, query_time_s, PAIR_TOLERANCE_S
        )
        acceleration_valid = 1 if acceleration_index is not None else 0
        acceleration = (
            deck_accelerations[acceleration_index]
            if acceleration_index is not None
            else TimedVector2(query_time_s, 0.0, 0.0)
        )
        deck_velocity = deck_velocities[velocity_index]
        row = SameInputRow(
            (
                record.value("sequence"),
                state.ex,
                state.ey,
                record.value("production_vrel_n_mps"),
                record.value("production_vrel_e_mps"),
                deck_velocity.x,
                deck_velocity.y,
                acceleration_valid,
                acceleration.x,
                acceleration.y,
                record.value("shadow_vrel_n_mps"),
                record.value("shadow_vrel_e_mps"),
            )
        )
        validate_row(row)
        rows.append(row)
    if not rows:
        raise RuntimeError(f"{bag}: no non-terminal same-input rows")
    return rows


def parse_helper_line(line: str) -> HelperRecord:
    values = tuple(float(value) for value in line.split())
    if len(values) != OUTPUT_FIELD_COUNT:
        raise ValueError(f"expected {OUTPUT_FIELD_COUNT} helper fields, got {len(values)}")
    if not finite(values):
        raise ValueError("helper output must be finite")
    record = HelperRecord(values)
    for index in (0, 1, 2, 5, 8, 9, 10, 13, 16, 17, 18, 23, 24):
        record.integer(index)
    return record


def run_helper(
    helper: Path,
    rows: Sequence[SameInputRow],
    injected_shadow_failure_index: int = -1,
) -> list[HelperRecord]:
    if injected_shadow_failure_index < -1:
        raise ValueError("injected shadow failure index must be >= -1")
    for row in rows:
        validate_row(row)
    payload = "".join(
        " ".join(str(value) for value in row.values) + "\n" for row in rows
    )
    process = subprocess.run(
        [str(helper), str(injected_shadow_failure_index)],
        input=payload,
        text=True,
        capture_output=True,
        check=False,
    )
    if process.returncode != 0:
        raise RuntimeError(
            f"same-input helper failed with code {process.returncode}: {process.stderr.strip()}"
        )
    output = [parse_helper_line(line) for line in process.stdout.splitlines() if line.strip()]
    if len(output) != len(rows):
        raise RuntimeError(
            f"same-input helper output row count mismatch: {len(output)} != {len(rows)}"
        )
    return output


def analyze_records(records: Sequence[HelperRecord]) -> dict[str, Any]:
    success_mismatch = 0
    status_mismatch = 0
    control_mismatch = 0
    active_constraint_mismatch = 0
    previous_control_mismatch = 0
    reset_mismatch = 0
    max_control_error = 0.0
    max_previous_error = 0.0
    for record in records:
        a_success = record.integer(1)
        b_success = record.integer(9)
        success_mismatch += int(a_success != b_success)
        status_mismatch += int(record.integer(2) != record.integer(10))
        control_error = max(
            abs(record.value(3) - record.value(11)),
            abs(record.value(4) - record.value(12)),
        )
        max_control_error = max(max_control_error, control_error)
        control_mismatch += int(control_error > PRODUCTION_TOLERANCE_MPS2)
        active_constraint_mismatch += int(record.integer(5) != record.integer(13))
        previous_error = max(
            abs(record.value(6) - record.value(14)),
            abs(record.value(7) - record.value(15)),
        )
        max_previous_error = max(max_previous_error, previous_error)
        previous_control_mismatch += int(previous_error > PRODUCTION_TOLERANCE_MPS2)
        reset_mismatch += int(record.integer(8) != record.integer(16))
    passed = bool(
        success_mismatch == 0
        and status_mismatch == 0
        and control_mismatch == 0
        and active_constraint_mismatch == 0
        and previous_control_mismatch == 0
        and reset_mismatch == 0
    )
    return {
        "record_count": len(records),
        "production_success_mismatch_count": success_mismatch,
        "production_status_mismatch_count": status_mismatch,
        "production_first_control_max_abs_error_mps2": max_control_error,
        "production_first_control_mismatch_count": control_mismatch,
        "production_active_constraint_mismatch_count": active_constraint_mismatch,
        "production_previous_control_max_abs_error_mps2": max_previous_error,
        "production_previous_control_mismatch_count": previous_control_mismatch,
        "production_reset_decision_mismatch_count": reset_mismatch,
        "same_input_isolation_pass": passed,
    }


def analyze_injected_failure(
    normal: Sequence[HelperRecord],
    injected: Sequence[HelperRecord],
    injection_index: int,
) -> dict[str, Any]:
    if len(normal) != len(injected):
        raise ValueError("normal/injected record counts differ")
    if not (0 <= injection_index < len(injected)):
        raise ValueError("injection index outside replay")

    production_cross_run_mismatch = 0
    production_cross_run_max_error = 0.0
    for normal_record, injected_record in zip(normal, injected):
        for left_index, right_index in ((3, 3), (4, 4), (11, 11), (12, 12), (6, 6), (7, 7), (14, 14), (15, 15)):
            error = abs(normal_record.value(left_index) - injected_record.value(right_index))
            production_cross_run_max_error = max(production_cross_run_max_error, error)
            production_cross_run_mismatch += int(error > PRODUCTION_TOLERANCE_MPS2)
        for index in (1, 2, 5, 8, 9, 10, 13, 16):
            production_cross_run_mismatch += int(
                normal_record.integer(index) != injected_record.integer(index)
            )

    injected_flags = [record.integer(24) for record in injected]
    shadow_reset_flags = [record.integer(23) for record in injected]
    shadow_success_flags = [record.integer(17) for record in injected]
    injected_flag_count = sum(injected_flags)
    injected_record = injected[injection_index]
    recovery_index = injection_index + 1
    recovered = bool(
        recovery_index < len(injected)
        and injected[recovery_index].integer(17) == 1
        and injected[recovery_index].integer(24) == 0
    )
    passed = bool(
        injected_flag_count == 1
        and injected_record.integer(24) == 1
        and injected_record.integer(17) == 0
        and injected_record.integer(23) == 1
        and production_cross_run_mismatch == 0
        and analyze_records(injected)["same_input_isolation_pass"] is True
        and recovered
    )
    return {
        "injected_shadow_failure_index": injection_index,
        "injected_shadow_failure_flag_count": injected_flag_count,
        "injected_cycle_shadow_success": bool(injected_record.integer(17)),
        "injected_cycle_shadow_reset": bool(injected_record.integer(23)),
        "post_injection_shadow_recovered": recovered,
        "production_normal_vs_injected_mismatch_count": production_cross_run_mismatch,
        "production_normal_vs_injected_max_abs_error_mps2": production_cross_run_max_error,
        "injected_same_input_isolation_pass": analyze_records(injected)[
            "same_input_isolation_pass"
        ],
        "shadow_failure_injection_pass": passed,
        "diagnostic_shadow_reset_count": sum(shadow_reset_flags),
        "diagnostic_shadow_success_count": sum(shadow_success_flags),
    }


def strict_exit_code(output: dict[str, Any]) -> int:
    if not output.get("all_same_input_isolation_pass", False):
        return 1
    injection = output.get("shadow_failure_injection")
    if injection is not None and not injection.get("shadow_failure_injection_pass", False):
        return 1
    return 0


def evaluate_bag(bag: Path, helper: Path) -> tuple[list[SameInputRow], list[HelperRecord], dict[str, Any]]:
    rows = build_rows(bag)
    records = run_helper(helper, rows)
    result = {
        "bag": str(bag),
        **analyze_records(records),
        "ground_truth_runtime_usage": "none",
    }
    return rows, records, result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path(
            "build/aruco_precision_landing_cpp/"
            "fixed_lag_innovation_mpc_same_input_isolation"
        ),
    )
    parser.add_argument(
        "--inject-bag-index",
        type=int,
        default=0,
        help="bag index used for the fixed index-200 shadow-only failure injection",
    )
    args = parser.parse_args()
    helper = args.helper.resolve()
    if not helper.exists():
        parser.error(f"same-input helper not found: {helper}")
    if not (0 <= args.inject_bag_index < len(args.bags)):
        parser.error("--inject-bag-index outside supplied bag list")

    bag_rows: list[list[SameInputRow]] = []
    bag_records: list[list[HelperRecord]] = []
    bag_results: list[dict[str, Any]] = []
    for bag in args.bags:
        rows, records, result = evaluate_bag(bag, helper)
        bag_rows.append(rows)
        bag_records.append(records)
        bag_results.append(result)

    injection_rows = bag_rows[args.inject_bag_index]
    injection_normal = bag_records[args.inject_bag_index]
    if len(injection_rows) <= INJECTED_SHADOW_FAILURE_INDEX:
        raise RuntimeError("injection bag has fewer than 201 replay rows")
    injection_records = run_helper(
        helper,
        injection_rows,
        INJECTED_SHADOW_FAILURE_INDEX,
    )
    injection_result = analyze_injected_failure(
        injection_normal,
        injection_records,
        INJECTED_SHADOW_FAILURE_INDEX,
    )

    output = {
        "schema_version": 1,
        "production_tolerance_mps2": PRODUCTION_TOLERANCE_MPS2,
        "bags": bag_results,
        "all_same_input_isolation_pass": all(
            result["same_input_isolation_pass"] for result in bag_results
        ),
        "shadow_failure_injection_bag": str(args.bags[args.inject_bag_index]),
        "shadow_failure_injection": injection_result,
        "ground_truth_runtime_usage": "none",
    }
    print(json.dumps(output, indent=2, ensure_ascii=False, allow_nan=False))
    return strict_exit_code(output)


if __name__ == "__main__":
    raise SystemExit(main())
