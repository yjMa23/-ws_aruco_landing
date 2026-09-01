#!/usr/bin/env python3
"""Offline 1 s constrained-oracle feasibility for dynamic landing readiness.

The evaluator accepts exactly the two frozen seed1 active-control bags. Ground Truth is
used only for offline initial relative state and future deck-acceleration disturbance.
Production acceleration/slew limits remain frozen. Two component-wise linear envelopes
bound the true circular Landing Window constraints:

- OUTER_RELAXED: |x|,|y| <= threshold (necessary condition);
- INNER_CONSERVATIVE: |x|,|y| <= threshold/sqrt(2) (sufficient condition).

No result from this script enters runtime control.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from scipy.optimize import linprog

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput, load_samples
from diagnose_fixed_lag_control_authority_residual_readiness import (
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
    MAX_CONTROL_GAP_S,
    formal_gt_safe,
    nearest_authority_record,
)
from dynamic_physical_truth import load_physical_truth
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

DT_S = 0.05
HORIZON_STEPS = 20
HORIZON_S = DT_S * HORIZON_STEPS
MAX_ACCELERATION_MPS2 = 1.5
MAX_INCREMENT_MPS2 = 0.25
OUTER_RELAXED = "OUTER_RELAXED"
INNER_CONSERVATIVE = "INNER_CONSERVATIVE"
ENVELOPES = (OUTER_RELAXED, INNER_CONSERVATIVE)
EXPECTED_EPISODES = frozenset({"combined_s1_control", "rigid_body_motion_s1_control"})

INFEASIBLE = "DYNAMIC_READINESS_CONTROL_LIMITS_INFEASIBLE"
HEADROOM = "DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS"
MIXED = "DYNAMIC_READINESS_FEASIBILITY_MIXED_BY_SCENARIO"
INCONCLUSIVE = "DYNAMIC_READINESS_FEASIBILITY_INCONCLUSIVE_BETWEEN_BOUNDS"


@dataclass(frozen=True)
class AxisFeasibilityResult:
    feasible: bool
    status: int
    message: str
    control: tuple[float, ...]


def episode_name(path: Path) -> str:
    return path.parent.name if path.name == "bag" else path.name


def envelope_limit(envelope: str, threshold: float) -> float:
    if envelope == OUTER_RELAXED:
        return threshold
    if envelope == INNER_CONSERVATIVE:
        return threshold / math.sqrt(2.0)
    raise ValueError(f"unknown envelope: {envelope}")


def solve_axis_feasibility(
    initial_position: float,
    initial_velocity: float,
    previous_control: float,
    deck_accelerations: Sequence[float],
    position_limit: float,
    velocity_limit: float,
    *,
    dt_s: float = DT_S,
    max_acceleration_mps2: float = MAX_ACCELERATION_MPS2,
    max_increment_mps2: float = MAX_INCREMENT_MPS2,
) -> AxisFeasibilityResult:
    """Solve one-axis readiness-box feasibility with frozen acceleration/slew limits."""
    if len(deck_accelerations) <= 0:
        raise ValueError("deck_accelerations must not be empty")
    values = (
        initial_position,
        initial_velocity,
        previous_control,
        position_limit,
        velocity_limit,
        dt_s,
        max_acceleration_mps2,
        max_increment_mps2,
        *deck_accelerations,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("feasibility inputs must be finite")
    if (
        position_limit < 0.0
        or velocity_limit < 0.0
        or dt_s <= 0.0
        or max_acceleration_mps2 < 0.0
        or max_increment_mps2 < 0.0
    ):
        raise ValueError("limits must be nonnegative and dt positive")

    steps = len(deck_accelerations)
    state_count = steps + 1
    p0 = 0
    v0 = state_count
    u0 = 2 * state_count
    variable_count = 2 * state_count + steps

    c = np.zeros(variable_count, dtype=float)
    a_eq: list[np.ndarray] = []
    b_eq: list[float] = []

    row = np.zeros(variable_count, dtype=float)
    row[p0] = 1.0
    a_eq.append(row)
    b_eq.append(float(initial_position))

    row = np.zeros(variable_count, dtype=float)
    row[v0] = 1.0
    a_eq.append(row)
    b_eq.append(float(initial_velocity))

    dt2_half = 0.5 * dt_s * dt_s
    for k, deck_accel in enumerate(deck_accelerations):
        row_p = np.zeros(variable_count, dtype=float)
        row_p[p0 + k + 1] = 1.0
        row_p[p0 + k] = -1.0
        row_p[v0 + k] = -dt_s
        row_p[u0 + k] = dt2_half
        a_eq.append(row_p)
        b_eq.append(dt2_half * float(deck_accel))

        row_v = np.zeros(variable_count, dtype=float)
        row_v[v0 + k + 1] = 1.0
        row_v[v0 + k] = -1.0
        row_v[u0 + k] = dt_s
        a_eq.append(row_v)
        b_eq.append(dt_s * float(deck_accel))

    a_ub: list[np.ndarray] = []
    b_ub: list[float] = []

    # First-cycle slew relative to the recorded previous actual acceleration.
    row = np.zeros(variable_count, dtype=float)
    row[u0] = 1.0
    a_ub.append(row)
    b_ub.append(float(previous_control) + max_increment_mps2)
    row = np.zeros(variable_count, dtype=float)
    row[u0] = -1.0
    a_ub.append(row)
    b_ub.append(-float(previous_control) + max_increment_mps2)

    for k in range(1, steps):
        row = np.zeros(variable_count, dtype=float)
        row[u0 + k] = 1.0
        row[u0 + k - 1] = -1.0
        a_ub.append(row)
        b_ub.append(max_increment_mps2)
        row = np.zeros(variable_count, dtype=float)
        row[u0 + k] = -1.0
        row[u0 + k - 1] = 1.0
        a_ub.append(row)
        b_ub.append(max_increment_mps2)

    bounds = (
        [(-position_limit, position_limit)] * state_count
        + [(-velocity_limit, velocity_limit)] * state_count
        + [(-max_acceleration_mps2, max_acceleration_mps2)] * steps
    )

    result = linprog(
        c,
        A_ub=np.asarray(a_ub, dtype=float),
        b_ub=np.asarray(b_ub, dtype=float),
        A_eq=np.asarray(a_eq, dtype=float),
        b_eq=np.asarray(b_eq, dtype=float),
        bounds=bounds,
        method="highs",
    )
    control: tuple[float, ...] = ()
    if result.success and result.x is not None:
        control = tuple(float(value) for value in result.x[u0 : u0 + steps])
    return AxisFeasibilityResult(
        feasible=bool(result.success),
        status=int(result.status),
        message=str(result.message),
        control=control,
    )


def solve_xy_feasibility(
    sample: SampleInput,
    previous_control_xy: tuple[float, float],
    deck_acceleration_xy: Sequence[tuple[float, float]],
    envelope: str,
) -> dict[str, Any]:
    p_limit = envelope_limit(envelope, ENTER_HORIZONTAL_ERROR_M)
    v_limit = envelope_limit(envelope, ENTER_RELATIVE_SPEED_MPS)
    north = solve_axis_feasibility(
        sample.truth_ex,
        sample.truth_rvx,
        previous_control_xy[0],
        [item[0] for item in deck_acceleration_xy],
        p_limit,
        v_limit,
    )
    east = solve_axis_feasibility(
        sample.truth_ey,
        sample.truth_rvy,
        previous_control_xy[1],
        [item[1] for item in deck_acceleration_xy],
        p_limit,
        v_limit,
    )
    return {
        "feasible": bool(north.feasible and east.feasible),
        "north_status": north.status,
        "east_status": east.status,
        "position_component_limit_m": p_limit,
        "velocity_component_limit_mps": v_limit,
    }


def future_deck_acceleration(
    physical_deck: Sequence[Any], start_time_s: float
) -> list[tuple[float, float]] | None:
    output: list[tuple[float, float]] = []
    for step in range(HORIZON_STEPS):
        time_s = start_time_s + DT_S * step
        acceleration = physical_acceleration(physical_deck, time_s)
        if acceleration is None or not all(math.isfinite(float(value)) for value in acceleration):
            return None
        output.append((float(acceleration[0]), float(acceleration[1])))
    return output


def maximum_formal_gt_dwell(samples: Sequence[SampleInput]) -> float:
    start_time: float | None = None
    last_time: float | None = None
    longest = 0.0
    for sample in samples:
        if formal_gt_safe(sample):
            if (
                start_time is None
                or last_time is None
                or sample.time_s - last_time > MAX_CONTROL_GAP_S + 1.0e-9
            ):
                start_time = sample.time_s
            last_time = sample.time_s
            longest = max(longest, max(0.0, last_time - start_time))
        else:
            start_time = None
            last_time = None
    return longest


def evaluate_episode(bag: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    evaluated = 0
    record_pair_failures = 0
    disturbance_coverage_failures = 0
    initially_outer_safe = 0
    initially_inner_safe = 0
    feasible_counts = {OUTER_RELAXED: 0, INNER_CONSERVATIVE: 0}
    feasible_times = {OUTER_RELAXED: [], INNER_CONSERVATIVE: []}

    outer_p = envelope_limit(OUTER_RELAXED, ENTER_HORIZONTAL_ERROR_M)
    outer_v = envelope_limit(OUTER_RELAXED, ENTER_RELATIVE_SPEED_MPS)
    inner_p = envelope_limit(INNER_CONSERVATIVE, ENTER_HORIZONTAL_ERROR_M)
    inner_v = envelope_limit(INNER_CONSERVATIVE, ENTER_RELATIVE_SPEED_MPS)

    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            record_pair_failures += 1
            continue
        disturbance = future_deck_acceleration(physical_deck, sample.time_s)
        if disturbance is None:
            disturbance_coverage_failures += 1
            continue
        evaluated += 1
        outer_safe = bool(
            abs(sample.truth_ex) <= outer_p
            and abs(sample.truth_ey) <= outer_p
            and abs(sample.truth_rvx) <= outer_v
            and abs(sample.truth_rvy) <= outer_v
        )
        inner_safe = bool(
            abs(sample.truth_ex) <= inner_p
            and abs(sample.truth_ey) <= inner_p
            and abs(sample.truth_rvx) <= inner_v
            and abs(sample.truth_rvy) <= inner_v
        )
        initially_outer_safe += int(outer_safe)
        initially_inner_safe += int(inner_safe)
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        for envelope in ENVELOPES:
            result = solve_xy_feasibility(sample, previous_control, disturbance, envelope)
            if bool(result["feasible"]):
                feasible_counts[envelope] += 1
                feasible_times[envelope].append(sample.time_s)

    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "evaluable_start_count": evaluated,
        "record_pair_failure_count": record_pair_failures,
        "future_disturbance_coverage_failure_count": disturbance_coverage_failures,
        "actual_formal_gt_max_dwell_s": maximum_formal_gt_dwell(samples),
        "initial_outer_safe_count": initially_outer_safe,
        "initial_inner_safe_count": initially_inner_safe,
        "outer_feasible_start_count": feasible_counts[OUTER_RELAXED],
        "outer_feasible_start_fraction": (
            feasible_counts[OUTER_RELAXED] / evaluated if evaluated else None
        ),
        "inner_feasible_start_count": feasible_counts[INNER_CONSERVATIVE],
        "inner_feasible_start_fraction": (
            feasible_counts[INNER_CONSERVATIVE] / evaluated if evaluated else None
        ),
        "outer_first_feasible_time_s": (
            feasible_times[OUTER_RELAXED][0] if feasible_times[OUTER_RELAXED] else None
        ),
        "inner_first_feasible_time_s": (
            feasible_times[INNER_CONSERVATIVE][0] if feasible_times[INNER_CONSERVATIVE] else None
        ),
    }


def classify(episodes: Sequence[dict[str, Any]]) -> str:
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two design episodes")
    outer = [int(item["outer_feasible_start_count"]) for item in episodes]
    inner = [int(item["inner_feasible_start_count"]) for item in episodes]
    if all(count == 0 for count in outer):
        return INFEASIBLE
    if all(count > 0 for count in inner):
        return HEADROOM
    if any(count == 0 for count in outer) and any(count > 0 for count in inner):
        return MIXED
    return INCONCLUSIVE


def validate_paths(paths: Sequence[Path]) -> None:
    names = frozenset(episode_name(path) for path in paths)
    if len(paths) != 2 or names != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    resolved = [str(path.resolve()) for path in paths]
    if len(resolved) != len(set(resolved)):
        raise ValueError("bags must be unique")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    args = parser.parse_args()
    validate_paths(args.bags)
    episodes = [evaluate_episode(bag) for bag in args.bags]
    conclusion = classify(episodes)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline initial state and future deck-acceleration feasibility oracle only",
        "new_sitl_run": False,
        "dynamics": {
            "dt_s": DT_S,
            "horizon_steps": HORIZON_STEPS,
            "horizon_s": HORIZON_S,
            "maximum_acceleration_mps2": MAX_ACCELERATION_MPS2,
            "maximum_increment_mps2_per_cycle": MAX_INCREMENT_MPS2,
        },
        "envelopes": {
            OUTER_RELAXED: {
                "position_component_limit_m": envelope_limit(
                    OUTER_RELAXED, ENTER_HORIZONTAL_ERROR_M
                ),
                "velocity_component_limit_mps": envelope_limit(
                    OUTER_RELAXED, ENTER_RELATIVE_SPEED_MPS
                ),
                "semantic": "necessary-condition outer box for the true circular readiness constraints",
            },
            INNER_CONSERVATIVE: {
                "position_component_limit_m": envelope_limit(
                    INNER_CONSERVATIVE, ENTER_HORIZONTAL_ERROR_M
                ),
                "velocity_component_limit_mps": envelope_limit(
                    INNER_CONSERVATIVE, ENTER_RELATIVE_SPEED_MPS
                ),
                "semantic": "sufficient-condition inner box for the true circular readiness constraints",
            },
        },
        "episodes": episodes,
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
