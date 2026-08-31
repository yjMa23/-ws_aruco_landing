#!/usr/bin/env python3
"""Analyze readiness direction feasibility under the frozen Relative-MPC input contract.

This is a parameter-free, Ground-Truth-free frozen-bag geometry diagnostic.  For each
recorded WAIT_LANDING_WINDOW command row it reconstructs PX4's current effective
horizontal velocity correction direction ``d_v`` using the same online quantities as
``analyze_readiness_acceleration_direction_governor.py``.  The candidate next command
is restricted by the already-frozen acceleration and per-cycle increment boxes.

For readiness samples, the diagnostic asks whether that box intersects the non-opposing
half-space

    dot(u_k, d_v) >= 0.

It does not propose or simulate a controller.  A closest feasible point is reported only
as an analytic geometry witness.  Ground Truth, future horizontal twist, scenario-specific
parameters, and numerical optimization are deliberately excluded.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_acceleration_direction_governor import (
    LONG_STREAK_S,
    MAX_ACCELERATION_MPS2,
    MAX_CONTROL_GAP_S,
    MAX_INCREMENT_MPS2,
    PAIR_TOLERANCE_S,
    RELATIVE_SPEED_BIT,
    ControlRow,
    episode_name,
    load_rows,
    percentile,
    scenario_name,
)

DIRECTION_EPSILON = 1.0e-6
GEOMETRY_TOLERANCE = 1.0e-9
LIMIT_TOLERANCE = 1.0e-6
MIN_AGGREGATE_BREAK_FEASIBLE_FRACTION = 0.80
MIN_EPISODE_BREAK_FEASIBLE_FRACTION = 0.50

BASELINE_NON_CONFLICTING = "BASELINE_NON_CONFLICTING"
BASELINE_CONFLICTING_BUT_FEASIBLE = "BASELINE_CONFLICTING_BUT_FEASIBLE"
BASELINE_CONFLICTING_AND_INFEASIBLE = "BASELINE_CONFLICTING_AND_INFEASIBLE"
DIRECTION_DEGENERATE = "DIRECTION_DEGENERATE"


@dataclass(frozen=True)
class FeasibleBox:
    lower_x: float
    upper_x: float
    lower_y: float
    upper_y: float


@dataclass(frozen=True)
class GeometryResult:
    classification: str
    baseline_dot: float | None
    maximum_feasible_dot: float | None
    witness_x: float | None
    witness_y: float | None
    witness_change_x: float | None
    witness_change_y: float | None
    witness_change_l2: float | None
    baseline_contract_valid: bool


def finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "max": max(clean),
    }


def frozen_feasible_box(previous_x: float, previous_y: float) -> FeasibleBox:
    if not finite((previous_x, previous_y)):
        raise ValueError("previous control must be finite")
    return FeasibleBox(
        max(-MAX_ACCELERATION_MPS2, previous_x - MAX_INCREMENT_MPS2),
        min(MAX_ACCELERATION_MPS2, previous_x + MAX_INCREMENT_MPS2),
        max(-MAX_ACCELERATION_MPS2, previous_y - MAX_INCREMENT_MPS2),
        min(MAX_ACCELERATION_MPS2, previous_y + MAX_INCREMENT_MPS2),
    )


def point_in_box(x: float, y: float, box: FeasibleBox, tolerance: float = GEOMETRY_TOLERANCE) -> bool:
    return (
        box.lower_x - tolerance <= x <= box.upper_x + tolerance
        and box.lower_y - tolerance <= y <= box.upper_y + tolerance
    )


def dot(x: float, y: float, direction_x: float, direction_y: float) -> float:
    return x * direction_x + y * direction_y


def maximum_dot_in_box(box: FeasibleBox, direction_x: float, direction_y: float) -> float:
    x = box.upper_x if direction_x >= 0.0 else box.lower_x
    y = box.upper_y if direction_y >= 0.0 else box.lower_y
    return dot(x, y, direction_x, direction_y)


def _append_candidate(
    candidates: list[tuple[float, float]], x: float, y: float, box: FeasibleBox,
    direction_x: float, direction_y: float,
) -> None:
    if not finite((x, y)):
        return
    if not point_in_box(x, y, box):
        return
    if dot(x, y, direction_x, direction_y) < -GEOMETRY_TOLERANCE:
        return
    if not any(abs(x - old_x) <= 1.0e-10 and abs(y - old_y) <= 1.0e-10 for old_x, old_y in candidates):
        candidates.append((x, y))


def closest_feasible_point(
    baseline_x: float,
    baseline_y: float,
    direction_x: float,
    direction_y: float,
    box: FeasibleBox,
) -> tuple[float, float] | None:
    """Return the nearest point in ``box ∩ {u: dot(u,d)>=0}`` analytically.

    The feasible polygon is a box clipped by one half-space.  The Euclidean nearest
    point to a conflicting baseline must be either its orthogonal projection onto the
    clipping line or one of the line/box-edge intersections.  Feasible box corners are
    included for numerical robustness.  No numerical optimizer is used.
    """
    values = (baseline_x, baseline_y, direction_x, direction_y)
    if not finite(values):
        raise ValueError("geometry inputs must be finite")
    norm_squared = direction_x * direction_x + direction_y * direction_y
    if norm_squared <= DIRECTION_EPSILON * DIRECTION_EPSILON:
        return (baseline_x, baseline_y) if point_in_box(baseline_x, baseline_y, box) else None
    if point_in_box(baseline_x, baseline_y, box) and (
        dot(baseline_x, baseline_y, direction_x, direction_y) >= -GEOMETRY_TOLERANCE
    ):
        return baseline_x, baseline_y
    if maximum_dot_in_box(box, direction_x, direction_y) < -GEOMETRY_TOLERANCE:
        return None

    candidates: list[tuple[float, float]] = []
    baseline_dot = dot(baseline_x, baseline_y, direction_x, direction_y)
    projected_x = baseline_x - baseline_dot * direction_x / norm_squared
    projected_y = baseline_y - baseline_dot * direction_y / norm_squared
    _append_candidate(candidates, projected_x, projected_y, box, direction_x, direction_y)

    if abs(direction_y) > DIRECTION_EPSILON:
        for x in (box.lower_x, box.upper_x):
            y = -direction_x * x / direction_y
            _append_candidate(candidates, x, y, box, direction_x, direction_y)
    if abs(direction_x) > DIRECTION_EPSILON:
        for y in (box.lower_y, box.upper_y):
            x = -direction_y * y / direction_x
            _append_candidate(candidates, x, y, box, direction_x, direction_y)

    for x in (box.lower_x, box.upper_x):
        for y in (box.lower_y, box.upper_y):
            _append_candidate(candidates, x, y, box, direction_x, direction_y)

    if not candidates:
        return None
    return min(
        candidates,
        key=lambda item: (item[0] - baseline_x) ** 2 + (item[1] - baseline_y) ** 2,
    )


def classify_geometry(row: ControlRow, previous: ControlRow) -> GeometryResult:
    values = (
        row.baseline_x, row.baseline_y, row.direction_x, row.direction_y,
        previous.baseline_x, previous.baseline_y,
    )
    if not finite(values):
        raise ValueError("control geometry must be finite")
    box = frozen_feasible_box(previous.baseline_x, previous.baseline_y)
    contract_valid = point_in_box(
        row.baseline_x, row.baseline_y, box, tolerance=LIMIT_TOLERANCE
    )
    norm = math.hypot(row.direction_x, row.direction_y)
    if norm <= DIRECTION_EPSILON:
        return GeometryResult(
            DIRECTION_DEGENERATE, None, None,
            row.baseline_x, row.baseline_y, 0.0, 0.0, 0.0, contract_valid,
        )

    baseline_dot = dot(row.baseline_x, row.baseline_y, row.direction_x, row.direction_y)
    maximum_dot = maximum_dot_in_box(box, row.direction_x, row.direction_y)
    if baseline_dot >= -GEOMETRY_TOLERANCE:
        return GeometryResult(
            BASELINE_NON_CONFLICTING, baseline_dot, maximum_dot,
            row.baseline_x, row.baseline_y, 0.0, 0.0, 0.0, contract_valid,
        )
    if maximum_dot < -GEOMETRY_TOLERANCE:
        return GeometryResult(
            BASELINE_CONFLICTING_AND_INFEASIBLE, baseline_dot, maximum_dot,
            None, None, None, None, None, contract_valid,
        )

    witness = closest_feasible_point(
        row.baseline_x, row.baseline_y, row.direction_x, row.direction_y, box
    )
    if witness is None:
        raise RuntimeError("analytic feasibility mismatch: half-space reachable but no witness")
    change_x = witness[0] - row.baseline_x
    change_y = witness[1] - row.baseline_y
    return GeometryResult(
        BASELINE_CONFLICTING_BUT_FEASIBLE,
        baseline_dot,
        maximum_dot,
        witness[0],
        witness[1],
        change_x,
        change_y,
        math.hypot(change_x, change_y),
        contract_valid,
    )


def long_zero_streak_indices(rows: Sequence[ControlRow]) -> set[int]:
    indices: set[int] = set()
    start: int | None = None
    previous: int | None = None
    for index, row in enumerate(rows):
        if row.reject_mask == 0:
            if (
                start is None
                or previous is None
                or row.time_s - rows[previous].time_s > MAX_CONTROL_GAP_S + PAIR_TOLERANCE_S
            ):
                start = index
            previous = index
            continue
        if start is not None and previous is not None:
            if rows[previous].time_s - rows[start].time_s >= LONG_STREAK_S:
                indices.update(range(start, previous + 1))
        start = None
        previous = None
    return indices


def long_speed_break_endpoint_indices(rows: Sequence[ControlRow]) -> list[int]:
    endpoints: list[int] = []
    start: int | None = None
    previous: int | None = None
    for index, row in enumerate(rows):
        if row.reject_mask == 0:
            if (
                start is None
                or previous is None
                or row.time_s - rows[previous].time_s > MAX_CONTROL_GAP_S + PAIR_TOLERANCE_S
            ):
                start = index
            previous = index
            continue
        if start is not None and previous is not None:
            if (
                rows[previous].time_s - rows[start].time_s >= LONG_STREAK_S
                and bool(row.reject_mask & RELATIVE_SPEED_BIT)
            ):
                endpoints.append(previous)
        start = None
        previous = None
    return endpoints


def summarize_subset(results: Sequence[GeometryResult]) -> dict[str, Any]:
    counts = {
        BASELINE_NON_CONFLICTING: 0,
        BASELINE_CONFLICTING_BUT_FEASIBLE: 0,
        BASELINE_CONFLICTING_AND_INFEASIBLE: 0,
        DIRECTION_DEGENERATE: 0,
    }
    for result in results:
        counts[result.classification] += 1
    conflicting = counts[BASELINE_CONFLICTING_BUT_FEASIBLE] + counts[BASELINE_CONFLICTING_AND_INFEASIBLE]
    changes_x = [abs(result.witness_change_x) for result in results if result.witness_change_x is not None]
    changes_y = [abs(result.witness_change_y) for result in results if result.witness_change_y is not None]
    changes_l2 = [result.witness_change_l2 for result in results if result.witness_change_l2 is not None]
    return {
        "sample_count": len(results),
        "classification_counts": counts,
        "conflicting_sample_count": conflicting,
        "conflicting_feasible_fraction": fraction(
            counts[BASELINE_CONFLICTING_BUT_FEASIBLE], conflicting
        ),
        "minimum_change_abs_x_mps2": summary(changes_x),
        "minimum_change_abs_y_mps2": summary(changes_y),
        "minimum_change_l2_mps2": summary(changes_l2),
        "baseline_contract_invalid_count": sum(not result.baseline_contract_valid for result in results),
    }


def evaluate_episode(bag: Path) -> dict[str, Any]:
    rows = load_rows(bag)
    results: list[GeometryResult | None] = [None] * len(rows)
    for index in range(1, len(rows)):
        results[index] = classify_geometry(rows[index], rows[index - 1])

    readiness_indices = [index for index in range(1, len(rows)) if rows[index].reject_mask == 0]
    long_indices = sorted(index for index in long_zero_streak_indices(rows) if index >= 1)
    endpoint_indices = [index for index in long_speed_break_endpoint_indices(rows) if index >= 1]
    readiness_results = [results[index] for index in readiness_indices if results[index] is not None]
    long_results = [results[index] for index in long_indices if results[index] is not None]
    endpoint_results = [results[index] for index in endpoint_indices if results[index] is not None]
    assert all(result is not None for result in readiness_results + long_results + endpoint_results)

    readiness_summary = summarize_subset([result for result in readiness_results if result is not None])
    long_summary = summarize_subset([result for result in long_results if result is not None])
    endpoint_summary = summarize_subset([result for result in endpoint_results if result is not None])
    endpoint_conflicting = int(endpoint_summary["conflicting_sample_count"])
    endpoint_feasible_fraction = endpoint_summary["conflicting_feasible_fraction"]
    episode_gate = (
        endpoint_feasible_fraction is None
        or float(endpoint_feasible_fraction) >= MIN_EPISODE_BREAK_FEASIBLE_FRACTION
    )
    geometry_finite = len(readiness_results) == len(readiness_indices)

    return {
        "bag": str(bag),
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        "paired_wait_row_count": len(rows),
        "geometry_finite": geometry_finite,
        "readiness": readiness_summary,
        "long_zero_reject_streak_samples": long_summary,
        "long_speed_break_endpoints": endpoint_summary,
        "long_speed_break_endpoint_count": len(endpoint_indices),
        "conflicting_long_speed_break_endpoint_count": endpoint_conflicting,
        "episode_conflicting_endpoint_gate_pass": episode_gate,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()

    episodes = [evaluate_episode(bag) for bag in args.bags]
    total_conflicting_endpoints = sum(
        int(item["conflicting_long_speed_break_endpoint_count"]) for item in episodes
    )
    total_feasible_conflicting_endpoints = sum(
        int(item["long_speed_break_endpoints"]["classification_counts"][BASELINE_CONFLICTING_BUT_FEASIBLE])
        for item in episodes
    )
    aggregate_fraction = fraction(total_feasible_conflicting_endpoints, total_conflicting_endpoints)
    all_finite = all(bool(item["geometry_finite"]) for item in episodes)
    all_episode_gates = all(bool(item["episode_conflicting_endpoint_gate_pass"]) for item in episodes)
    aggregate_gate = (
        aggregate_fraction is not None
        and aggregate_fraction >= MIN_AGGREGATE_BREAK_FEASIBLE_FRACTION
    )
    witness_axis_changes = []
    for item in episodes:
        for subset in ("readiness", "long_zero_reject_streak_samples", "long_speed_break_endpoints"):
            for axis in ("minimum_change_abs_x_mps2", "minimum_change_abs_y_mps2"):
                value = item[subset][axis]["p50"]
                if value is not None:
                    witness_axis_changes.append(float(value))
    median_change_gate = max(witness_axis_changes, default=0.0) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
    baseline_contract_valid = all(
        int(item["readiness"]["baseline_contract_invalid_count"]) == 0 for item in episodes
    )
    supported = (
        len(episodes) == 6
        and all_finite
        and baseline_contract_valid
        and aggregate_gate
        and all_episode_gates
        and median_change_gate
    )

    result = {
        "schema_version": 1,
        "ground_truth_usage": "none",
        "future_horizontal_twist_usage": "none",
        "method": "analytic intersection of frozen acceleration/increment box and dot(u,d_v)>=0 half-space; no numerical optimizer",
        "frozen_contract": {
            "maximum_acceleration_mps2_per_axis": MAX_ACCELERATION_MPS2,
            "maximum_increment_mps2_per_cycle_per_axis": MAX_INCREMENT_MPS2,
            "px4_position_p": 0.95,
        },
        "pre_registered_gate": {
            "episode_count": 6,
            "all_episode_geometry_finite": True,
            "aggregate_conflicting_long_speed_break_endpoint_feasible_fraction_minimum": MIN_AGGREGATE_BREAK_FEASIBLE_FRACTION,
            "per_episode_conflicting_long_speed_break_endpoint_feasible_fraction_minimum": MIN_EPISODE_BREAK_FEASIBLE_FRACTION,
            "median_minimum_change_per_axis_mps2_maximum": MAX_INCREMENT_MPS2,
            "ground_truth_or_future_horizontal_twist_allowed": False,
        },
        "episodes": episodes,
        "aggregate": {
            "episode_count": len(episodes),
            "geometry_finite_episode_count": sum(bool(item["geometry_finite"]) for item in episodes),
            "baseline_contract_valid": baseline_contract_valid,
            "long_speed_break_endpoint_count": sum(
                int(item["long_speed_break_endpoint_count"]) for item in episodes
            ),
            "conflicting_long_speed_break_endpoint_count": total_conflicting_endpoints,
            "feasible_conflicting_long_speed_break_endpoint_count": total_feasible_conflicting_endpoints,
            "conflicting_long_speed_break_endpoint_feasible_fraction": aggregate_fraction,
            "aggregate_endpoint_gate_pass": aggregate_gate,
            "all_episode_endpoint_gates_pass": all_episode_gates,
            "median_minimum_change_gate_pass": median_change_gate,
        },
        "supported": supported,
        "conclusion": (
            "READINESS_DIRECTION_CONFLICT_GEOMETRICALLY_FEASIBLE"
            if supported else
            "READINESS_DIRECTION_CONFLICT_NOT_REACHABLE_UNDER_FROZEN_RATE_CONTRACT"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
