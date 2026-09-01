#!/usr/bin/env python3
"""Offline shared-sequence feasibility for current-acceleration ZOH readiness models.

For each frozen full-future INNER-feasible start, this evaluator asks whether one common
horizontal acceleration sequence can satisfy INNER_CONSERVATIVE readiness constraints
under both the actual future deck-acceleration disturbance and the H=0 current-
acceleration ZOH disturbance. Ground Truth is offline-only; nothing enters runtime.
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

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    DT_S,
    EXPECTED_EPISODES,
    HORIZON_STEPS,
    INNER_CONSERVATIVE,
    MAX_ACCELERATION_MPS2,
    MAX_INCREMENT_MPS2,
    envelope_limit,
    episode_name,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

EXPECTED_FULL_FUTURE_COUNTS = {
    "combined_s1_control": 127,
    "rigid_body_motion_s1_control": 114,
}
SUPPORTED = "CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_SUPPORTED"
PARTIAL = "CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL"
NOT_SUPPORTED = "CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_NOT_SUPPORTED"
PROVENANCE_FAILURE = "CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class SharedAxisFeasibilityResult:
    feasible: bool
    status: int
    message: str
    control: tuple[float, ...]


def validate_paths(paths: Sequence[Path]) -> None:
    names = [episode_name(path) for path in paths]
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(names) != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("bags must be unique")


def solve_axis_shared_feasibility(
    initial_position: float,
    initial_velocity: float,
    previous_control: float,
    disturbance_a: Sequence[float],
    disturbance_b: Sequence[float],
    position_limit: float,
    velocity_limit: float,
    *,
    dt_s: float = DT_S,
    max_acceleration_mps2: float = MAX_ACCELERATION_MPS2,
    max_increment_mps2: float = MAX_INCREMENT_MPS2,
) -> SharedAxisFeasibilityResult:
    """Find one control sequence satisfying the same state box for two disturbances."""
    if not disturbance_a or len(disturbance_a) != len(disturbance_b):
        raise ValueError("disturbance sequences must have equal nonzero length")
    values = (
        initial_position,
        initial_velocity,
        previous_control,
        position_limit,
        velocity_limit,
        dt_s,
        max_acceleration_mps2,
        max_increment_mps2,
        *disturbance_a,
        *disturbance_b,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("shared-feasibility inputs must be finite")
    if (
        position_limit < 0.0
        or velocity_limit < 0.0
        or dt_s <= 0.0
        or max_acceleration_mps2 < 0.0
        or max_increment_mps2 < 0.0
    ):
        raise ValueError("limits must be nonnegative and dt positive")

    steps = len(disturbance_a)
    state_count = steps + 1
    pa0 = 0
    va0 = state_count
    pb0 = 2 * state_count
    vb0 = 3 * state_count
    u0 = 4 * state_count
    variable_count = 4 * state_count + steps

    c = np.zeros(variable_count, dtype=float)
    a_eq: list[np.ndarray] = []
    b_eq: list[float] = []

    for base, value in (
        (pa0, initial_position),
        (va0, initial_velocity),
        (pb0, initial_position),
        (vb0, initial_velocity),
    ):
        row = np.zeros(variable_count, dtype=float)
        row[base] = 1.0
        a_eq.append(row)
        b_eq.append(float(value))

    dt2_half = 0.5 * dt_s * dt_s
    for k, (da, db) in enumerate(zip(disturbance_a, disturbance_b)):
        for p0, v0, disturbance in ((pa0, va0, da), (pb0, vb0, db)):
            row_p = np.zeros(variable_count, dtype=float)
            row_p[p0 + k + 1] = 1.0
            row_p[p0 + k] = -1.0
            row_p[v0 + k] = -dt_s
            row_p[u0 + k] = dt2_half
            a_eq.append(row_p)
            b_eq.append(dt2_half * float(disturbance))

            row_v = np.zeros(variable_count, dtype=float)
            row_v[v0 + k + 1] = 1.0
            row_v[v0 + k] = -1.0
            row_v[u0 + k] = dt_s
            a_eq.append(row_v)
            b_eq.append(dt_s * float(disturbance))

    a_ub: list[np.ndarray] = []
    b_ub: list[float] = []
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
        + [(-position_limit, position_limit)] * state_count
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
    return SharedAxisFeasibilityResult(
        feasible=bool(result.success),
        status=int(result.status),
        message=str(result.message),
        control=control,
    )


def solve_xy_shared_feasibility(
    sample: Any,
    previous_control_xy: tuple[float, float],
    disturbance_actual: Sequence[tuple[float, float]],
    disturbance_zoh: Sequence[tuple[float, float]],
) -> bool:
    p_limit = envelope_limit(INNER_CONSERVATIVE, 0.15)
    v_limit = envelope_limit(INNER_CONSERVATIVE, 0.15)
    north = solve_axis_shared_feasibility(
        sample.truth_ex,
        sample.truth_rvx,
        previous_control_xy[0],
        [item[0] for item in disturbance_actual],
        [item[0] for item in disturbance_zoh],
        p_limit,
        v_limit,
    )
    east = solve_axis_shared_feasibility(
        sample.truth_ey,
        sample.truth_rvy,
        previous_control_xy[1],
        [item[1] for item in disturbance_actual],
        [item[1] for item in disturbance_zoh],
        p_limit,
        v_limit,
    )
    return bool(north.feasible and east.feasible)


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    fractions = [float(item["shared_fraction_of_full_future"]) for item in episodes]
    if all(value >= 0.80 - 1.0e-12 for value in fractions):
        return SUPPORTED
    if all(value >= 0.50 - 1.0e-12 for value in fractions):
        return PARTIAL
    return NOT_SUPPORTED


def evaluate_episode(bag: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    record_pair_failures = 0
    disturbance_coverage_failures = 0
    full_future_count = 0
    zoh_only_count = 0
    shared_count = 0
    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            record_pair_failures += 1
            continue
        actual = future_deck_acceleration(physical_deck, sample.time_s)
        if actual is None:
            disturbance_coverage_failures += 1
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        actual_result = solve_xy_feasibility(
            sample, previous_control, actual, INNER_CONSERVATIVE
        )
        if not bool(actual_result["feasible"]):
            continue
        full_future_count += 1
        zoh = [actual[0]] * HORIZON_STEPS
        zoh_result = solve_xy_feasibility(
            sample, previous_control, zoh, INNER_CONSERVATIVE
        )
        zoh_feasible = bool(zoh_result["feasible"])
        zoh_only_count += int(zoh_feasible)
        if zoh_feasible and solve_xy_shared_feasibility(sample, previous_control, actual, zoh):
            shared_count += 1

    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "record_pair_failure_count": record_pair_failures,
        "future_disturbance_coverage_failure_count": disturbance_coverage_failures,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_name(bag)],
        "zoh_only_feasible_count": zoh_only_count,
        "shared_feasible_count": shared_count,
        "shared_fraction_of_full_future": (
            shared_count / full_future_count if full_future_count else 0.0
        ),
        "shared_fraction_of_zoh_feasible": (
            shared_count / zoh_only_count if zoh_only_count else 0.0
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    args = parser.parse_args()
    validate_paths(args.bags)

    episodes = [evaluate_episode(path) for path in args.bags]
    provenance_ok = all(
        int(item["full_future_inner_count"]) == int(item["expected_full_future_inner_count"])
        for item in episodes
    )
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline shared-sequence disturbance-set feasibility only",
        "new_sitl_run": False,
        "dynamics": {
            "dt_s": DT_S,
            "horizon_steps": HORIZON_STEPS,
            "maximum_acceleration_mps2": MAX_ACCELERATION_MPS2,
            "maximum_increment_mps2_per_cycle": MAX_INCREMENT_MPS2,
        },
        "shared_sequence_semantics": "one u[0..19] must satisfy INNER readiness under actual-future and current-acceleration-ZOH disturbances",
        "episodes": episodes,
        "gate": {
            "full_future_cohort_provenance_pass": provenance_ok,
            "supported_fraction_minimum": 0.80,
            "partial_fraction_minimum": 0.50,
        },
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion != PROVENANCE_FAILURE else 2


if __name__ == "__main__":
    raise SystemExit(main())
