#!/usr/bin/env python3
"""Offline diagnosis of a fixed 0.20 s causal acceleration-history jerk forecast.

E0 reproduces the production runtime trajectory acceleration ZOH. E1 uses only already-
published production trajectory acceleration history: a fixed 0.20 s backward difference
estimates horizontal jerk, which is linearly extrapolated over 0/0.05/0.10/0.15 s and
then held for the rest of the 1 s feasibility horizon. Ground Truth is scoring-only.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    EXPECTED_EPISODES,
    HORIZON_STEPS,
    INNER_CONSERVATIVE,
    episode_name,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_dynamic_readiness_online_predictor_0p20s_acceleration import (
    PREVIEW_OFFSETS_S,
    RuntimeTrajectory,
    forecast_to_one_second,
    parse_runtime_trajectories,
    point_acceleration_at_target,
    select_causal_forecast,
    summary,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

HISTORY_TARGET_S = 0.20
MIN_HISTORY_DT_S = 0.17
MAX_HISTORY_DT_S = 0.23
CAUSAL_BAG_TOLERANCE_S = 0.001
CAUSAL_ORIGIN_TOLERANCE_S = 1.0e-6
MIN_AVAILABILITY = 0.95
MIN_SHARED_FRACTION = 0.80
EXPECTED_E0_SHARED = {
    "combined_s1_control": 3,
    "rigid_body_motion_s1_control": 1,
}

SUPPORTED = "CAUSAL_0P20S_JERK_FORECAST_SUPPORTED_FOR_SHADOW_SEQUENCE_DESIGN"
NOT_SUPPORTED = "CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED"
PROVENANCE_FAILURE = "CAUSAL_0P20S_JERK_FORECAST_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class JerkForecast:
    current_acceleration_xy: tuple[float, float]
    previous_acceleration_xy: tuple[float, float]
    history_dt_s: float
    jerk_xy_mps3: tuple[float, float]
    preview_xy: tuple[tuple[float, float], ...]


def validate_paths(paths: Sequence[Path]) -> None:
    names = [episode_name(path) for path in paths]
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(names) != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("bags must be unique")


def latest_trajectory_before(
    trajectories: Sequence[RuntimeTrajectory],
    maximum_bag_time_s: float,
    maximum_origin_time_s: float,
) -> RuntimeTrajectory | None:
    if not trajectories:
        return None
    bag_times = [item.bag_time_s for item in trajectories]
    upper = bisect.bisect_right(bag_times, maximum_bag_time_s + CAUSAL_BAG_TOLERANCE_S)
    for index in range(upper - 1, -1, -1):
        item = trajectories[index]
        if item.origin_time_s <= maximum_origin_time_s + CAUSAL_ORIGIN_TOLERANCE_S:
            return item
    return None


def build_jerk_forecast(
    trajectories: Sequence[RuntimeTrajectory],
    control_bag_time_s: float,
    control_query_time_s: float,
) -> JerkForecast | None:
    current = select_causal_forecast(trajectories, control_bag_time_s, control_query_time_s)
    if current is None:
        return None
    a0 = point_acceleration_at_target(current.trajectory, control_query_time_s)
    if a0 is None:
        return None

    historical_bag_target = control_bag_time_s - HISTORY_TARGET_S
    historical_query_target = control_query_time_s - HISTORY_TARGET_S
    previous_trajectory = latest_trajectory_before(
        trajectories, historical_bag_target, historical_query_target
    )
    if previous_trajectory is None:
        return None
    a_prev = point_acceleration_at_target(previous_trajectory, historical_query_target)
    if a_prev is None:
        return None

    history_dt_s = current.trajectory.origin_time_s - previous_trajectory.origin_time_s
    if not (MIN_HISTORY_DT_S - 1.0e-12 <= history_dt_s <= MAX_HISTORY_DT_S + 1.0e-12):
        return None
    jerk = (
        (a0[0] - a_prev[0]) / history_dt_s,
        (a0[1] - a_prev[1]) / history_dt_s,
    )
    if not all(math.isfinite(value) for value in (*a0, *a_prev, *jerk)):
        return None
    preview = tuple(
        (a0[0] + jerk[0] * offset_s, a0[1] + jerk[1] * offset_s)
        for offset_s in PREVIEW_OFFSETS_S
    )
    return JerkForecast(a0, a_prev, history_dt_s, jerk, preview)


def error_summary(
    physical_deck: Sequence[Any],
    sample_time_s: float,
    preview: Sequence[tuple[float, float]],
    errors_by_offset: dict[float, list[float]],
    pooled: list[float],
) -> None:
    for offset_s, predicted in zip(PREVIEW_OFFSETS_S, preview):
        truth = physical_acceleration(physical_deck, sample_time_s + offset_s)
        if truth is None:
            continue
        error = math.hypot(predicted[0] - truth[0], predicted[1] - truth[1])
        errors_by_offset[offset_s].append(error)
        pooled.append(error)


def evaluate_episode(bag: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    trajectories, invalid_trajectory_messages = parse_runtime_trajectories(bag)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    e0_shared_count = 0
    e1_available_count = 0
    e1_shared_count = 0
    nonfinite_count = 0
    history_dts: list[float] = []
    jerk_norms: list[float] = []
    e0_errors_by_offset = {offset: [] for offset in PREVIEW_OFFSETS_S}
    e1_errors_by_offset = {offset: [] for offset in PREVIEW_OFFSETS_S}
    e0_pooled: list[float] = []
    e1_pooled: list[float] = []

    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        actual = future_deck_acceleration(physical_deck, sample.time_s)
        if actual is None:
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        actual_result = solve_xy_feasibility(sample, previous_control, actual, INNER_CONSERVATIVE)
        if not bool(actual_result["feasible"]):
            continue
        full_future_count += 1

        query_time_s = record.value("query_time_s")
        current = select_causal_forecast(trajectories, sample.time_s, query_time_s)
        if current is None:
            continue
        e0_preview = current.accelerations_xy
        error_summary(physical_deck, sample.time_s, e0_preview, e0_errors_by_offset, e0_pooled)
        e0_forecast = forecast_to_one_second(e0_preview)
        if solve_xy_shared_feasibility(sample, previous_control, actual, e0_forecast):
            e0_shared_count += 1

        candidate = build_jerk_forecast(trajectories, sample.time_s, query_time_s)
        if candidate is None:
            continue
        e1_available_count += 1
        values = (*candidate.jerk_xy_mps3, *[value for pair in candidate.preview_xy for value in pair])
        if not all(math.isfinite(value) for value in values):
            nonfinite_count += 1
            continue
        history_dts.append(candidate.history_dt_s)
        jerk_norms.append(math.hypot(*candidate.jerk_xy_mps3))
        error_summary(physical_deck, sample.time_s, candidate.preview_xy, e1_errors_by_offset, e1_pooled)
        e1_forecast = forecast_to_one_second(candidate.preview_xy)
        if solve_xy_shared_feasibility(sample, previous_control, actual, e1_forecast):
            e1_shared_count += 1

    name = episode_name(bag)
    e0_rmse = summary(e0_pooled)["rmse"]
    e1_rmse = summary(e1_pooled)["rmse"]
    return {
        "bag": str(bag),
        "episode": name,
        "runtime_trajectory_message_count": len(trajectories),
        "invalid_runtime_trajectory_message_count": invalid_trajectory_messages,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[name],
        "e0_shared_count": e0_shared_count,
        "expected_e0_shared_count": EXPECTED_E0_SHARED[name],
        "e0_shared_fraction": e0_shared_count / full_future_count if full_future_count else 0.0,
        "e1_available_count": e1_available_count,
        "e1_availability_fraction": e1_available_count / full_future_count if full_future_count else 0.0,
        "e1_nonfinite_count": nonfinite_count,
        "history_dt_s": summary(history_dts),
        "jerk_norm_mps3": summary(jerk_norms),
        "e0_acceleration_vector_error_mps2_by_offset": {
            f"{offset:.2f}": summary(e0_errors_by_offset[offset]) for offset in PREVIEW_OFFSETS_S
        },
        "e1_acceleration_vector_error_mps2_by_offset": {
            f"{offset:.2f}": summary(e1_errors_by_offset[offset]) for offset in PREVIEW_OFFSETS_S
        },
        "e0_pooled_acceleration_vector_error_mps2": summary(e0_pooled),
        "e1_pooled_acceleration_vector_error_mps2": summary(e1_pooled),
        "e1_to_e0_pooled_rmse_ratio": (
            float(e1_rmse) / float(e0_rmse)
            if e0_rmse is not None and e1_rmse is not None and float(e0_rmse) > 0.0
            else None
        ),
        "e1_shared_count": e1_shared_count,
        "e1_shared_fraction": e1_shared_count / full_future_count if full_future_count else 0.0,
    }


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    supported = all(
        float(item["e1_availability_fraction"]) >= MIN_AVAILABILITY
        and int(item["e1_nonfinite_count"]) == 0
        and float(item["e1_shared_fraction"]) >= MIN_SHARED_FRACTION
        and item["e1_to_e0_pooled_rmse_ratio"] is not None
        and float(item["e1_to_e0_pooled_rmse_ratio"]) < 1.0
        for item in episodes
    )
    return SUPPORTED if supported else NOT_SUPPORTED


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    args = parser.parse_args()
    validate_paths(args.bags)

    episodes = [evaluate_episode(path) for path in args.bags]
    provenance_ok = all(
        int(item["full_future_inner_count"]) == int(item["expected_full_future_inner_count"])
        and int(item["e0_shared_count"]) == int(item["expected_e0_shared_count"])
        for item in episodes
    )
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline acceleration-error and actual-vs-causal-forecast shared-set scoring only",
        "new_sitl_run": False,
        "candidate": {
            "history_target_s": HISTORY_TARGET_S,
            "history_dt_range_s": [MIN_HISTORY_DT_S, MAX_HISTORY_DT_S],
            "forecast_offsets_s": list(PREVIEW_OFFSETS_S),
            "equation": "j=(a0-a_prev)/dt; a(tau)=a0+j*tau; hold a(0.15) after 0.20 s",
            "gain_filter_clipping": False,
        },
        "episodes": episodes,
        "gate": {
            "provenance_pass": provenance_ok,
            "minimum_availability": MIN_AVAILABILITY,
            "minimum_shared_fraction": MIN_SHARED_FRACTION,
            "requires_rmse_improvement_both_episodes": True,
        },
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
