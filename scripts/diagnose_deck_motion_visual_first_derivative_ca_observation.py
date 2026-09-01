#!/usr/bin/env python3
"""Qualify a fixed visual first-derivative deck-velocity observation in DeckMotion CA."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_deck_motion_fitted_velocity_measurement_semantics import vector_error_summary
from diagnose_deck_motion_ideal_deck_velocity_observation_information import (
    VELOCITY_STD_REALISTIC_MPS,
    build_ideal_deck_velocity_observations,
    replay_velocity_observed_ca_sources,
)
from diagnose_deck_motion_ideal_relative_position_information import (
    BASELINE_TOLERANCE,
    compare_ca_to_production,
    replay_ca_sources,
    validate_episode_dirs,
)
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    best_lag,
    build_lag_profile,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_UPDATED,
    InputRecord,
    parse_input_records,
)
from diagnose_deck_motion_singer_acceleration_model import (
    load_singer_config,
    run_production_replay,
)
from diagnose_deck_motion_uav_origin_input_consistency import (
    header_velocity_xy_samples,
    interpolate_header_velocity_xy,
    score_candidate_set,
)
from dynamic_physical_truth import load_physical_truth

WINDOW_S = 0.20
MINIMUM_SAMPLES = 6
MINIMUM_FIT_SPAN_S = 0.15
MIN_SOURCE_AVAILABILITY = 0.95
MAX_SOURCE_RMSE_MPS = 0.15
MAX_SOURCE_P95_MPS = 0.25
MAX_SOURCE_BEST_LAG_S = 0.15
TIME_TOLERANCE_S = 1.0e-9

SUPPORTED = "VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN"
SOURCE_INSUFFICIENT = "VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT"
MATERIAL_NOT_SUPPORTED = "VISUAL_FIRST_DERIVATIVE_CA_MATERIAL_RECOVERY_NOT_SUPPORTED"
MIXED = "VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_MIXED"
PROVENANCE_FAILURE = "VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_PROVENANCE_FAILURE"

EXPECTED_V0 = {
    "combined_s1_control": {"rmse": 0.082527282, "lag": 0.15, "shared": 63},
    "rigid_body_motion_s1_control": {"rmse": 0.085869357, "lag": 0.15, "shared": 54},
}


def trailing_quadratic_relative_velocity(
    records: Sequence[InputRecord], end_index: int
) -> tuple[tuple[float, float], int, float] | None:
    """Return current d/dt(relative position) using only a fixed causal trailing window."""
    if end_index < 0 or end_index >= len(records):
        raise IndexError("end_index out of range")
    end = records[end_index]
    minimum_time = end.sample_time_s - WINDOW_S
    samples: list[InputRecord] = []
    index = end_index
    while index >= 0:
        record = records[index]
        if record.sample_time_s < minimum_time - TIME_TOLERANCE_S:
            break
        samples.append(record)
        index -= 1
    if len(samples) < MINIMUM_SAMPLES:
        return None
    samples.reverse()
    if any(sample.sample_time_s > end.sample_time_s + TIME_TOLERANCE_S for sample in samples):
        raise RuntimeError("visual derivative attempted to use a future sample")
    span_s = samples[-1].sample_time_s - samples[0].sample_time_s
    if span_s + TIME_TOLERANCE_S < MINIMUM_FIT_SPAN_S:
        return None
    times = np.asarray(
        [sample.sample_time_s - end.sample_time_s for sample in samples], dtype=float
    )
    positions = np.asarray(
        [[sample.position_ned_m[0], sample.position_ned_m[1]] for sample in samples],
        dtype=float,
    )
    if not np.isfinite(times).all() or not np.isfinite(positions).all():
        return None
    design = np.column_stack((np.ones_like(times), times, 0.5 * times * times))
    try:
        coefficients, _, rank, _ = np.linalg.lstsq(design, positions, rcond=None)
    except np.linalg.LinAlgError:
        return None
    if int(rank) < 3:
        return None
    velocity = coefficients[1, :]
    if not np.isfinite(velocity).all():
        return None
    return (float(velocity[0]), float(velocity[1])), len(samples), float(span_s)


def visual_deck_velocity(
    records: Sequence[InputRecord], end_index: int
) -> tuple[tuple[float, float], int, float] | None:
    fit = trailing_quadratic_relative_velocity(records, end_index)
    if fit is None:
        return None
    relative_velocity, sample_count, span_s = fit
    record = records[end_index]
    uav = record.uav_velocity_ned_mps
    value = (relative_velocity[0] + uav[0], relative_velocity[1] + uav[1])
    if not all(math.isfinite(component) for component in value):
        return None
    return value, sample_count, span_s


def build_visual_deck_velocity_observations(
    recorded_inputs: Sequence[InputRecord], statuses: Sequence[tuple[float, int]]
) -> tuple[dict[int, tuple[float, float]], dict[str, Any]]:
    if len(recorded_inputs) != len(statuses):
        raise ValueError("INPUT/status counts must match")
    observations: dict[int, tuple[float, float]] = {}
    fit_sample_counts: list[float] = []
    fit_spans: list[float] = []
    accepted_count = 0
    unavailable_count = 0
    future_sample_usage_count = 0
    nonfinite_count = 0
    for index, (record, (status_time_s, status)) in enumerate(zip(recorded_inputs, statuses)):
        if abs(float(status_time_s) - record.sample_time_s) > TIME_TOLERANCE_S:
            raise RuntimeError("visual derivative status/input sample-time mismatch")
        if status not in (STATUS_INITIALIZED, STATUS_UPDATED, STATUS_REINITIALIZED):
            continue
        accepted_count += 1
        result = visual_deck_velocity(recorded_inputs, index)
        if result is None:
            unavailable_count += 1
            continue
        value, sample_count, span_s = result
        if any(
            recorded_inputs[j].sample_time_s > record.sample_time_s + TIME_TOLERANCE_S
            for j in range(index + 1)
        ):
            future_sample_usage_count += 1
            continue
        if not all(math.isfinite(component) for component in value):
            nonfinite_count += 1
            continue
        observations[record.index] = value
        fit_sample_counts.append(float(sample_count))
        fit_spans.append(float(span_s))
    return observations, {
        "accepted_input_count": accepted_count,
        "observation_count": len(observations),
        "coverage": len(observations) / accepted_count if accepted_count else 0.0,
        "unavailable_count": unavailable_count,
        "future_sample_usage_count": future_sample_usage_count,
        "nonfinite_count": nonfinite_count,
        "fit_sample_count": _summary(fit_sample_counts),
        "fit_span_s": _summary(fit_spans),
    }


def _percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(float(value) for value in values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def _summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": _percentile(values, 0.50),
        "p95": _percentile(values, 0.95),
        "max": max(values),
    }


def source_quality_diagnostics(
    recorded_inputs: Sequence[InputRecord],
    observations: dict[int, tuple[float, float]],
    physical_deck: Sequence[Any],
) -> dict[str, Any]:
    truth_samples = header_velocity_xy_samples(physical_deck)
    vectors: list[tuple[float, float]] = []
    truths: list[tuple[float, float]] = []
    timed: list[tuple[float, tuple[float, float]]] = []
    missing_truth_count = 0
    for record in recorded_inputs:
        observation = observations.get(record.index)
        if observation is None:
            continue
        truth = interpolate_header_velocity_xy(truth_samples, record.sample_time_s)
        if truth is None:
            missing_truth_count += 1
            continue
        vectors.append(observation)
        truths.append(truth)
        timed.append((record.sample_time_s, observation))
    metrics = vector_error_summary(vectors, truths)

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        return interpolate_header_velocity_xy(truth_samples, time_s)

    lag_profile = build_lag_profile(timed, truth_lookup, LAG_GRID_S)
    lag = best_lag(lag_profile) if timed else None
    rmse = metrics["rmse"]
    p95 = metrics["p95"]
    return {
        "paired_count": len(vectors),
        "missing_truth_count": missing_truth_count,
        "current_vector_error_mps": metrics,
        "lag_profile": lag_profile,
        "best_lag_s": lag,
        "value_quality_pass": bool(
            rmse is not None
            and p95 is not None
            and lag is not None
            and float(rmse) <= MAX_SOURCE_RMSE_MPS + 1.0e-12
            and float(p95) <= MAX_SOURCE_P95_MPS + 1.0e-12
            and float(lag) <= MAX_SOURCE_BEST_LAG_S + 1.0e-12
        ),
    }


def v0_cross_stage_pass(episode: dict[str, Any]) -> bool:
    expected = EXPECTED_V0[episode["episode"]]
    candidate = episode["cross_stage_v0"]
    rmse = candidate["current_acceleration"]["vector_error_mps2"]["rmse"]
    lag = candidate["best_lag_s"]
    shared = candidate["current_zoh_shared_feasible_count"]
    return bool(
        rmse is not None
        and abs(float(rmse) - expected["rmse"]) <= 1.0e-8
        and lag is not None
        and abs(float(lag) - expected["lag"]) <= TIME_TOLERANCE_S
        and int(shared) == int(expected["shared"])
    )


def episode_source_pass(episode: dict[str, Any]) -> bool:
    observation = episode["visual_observation_builder"]
    quality = episode["visual_deck_velocity_source"]
    return bool(
        float(observation["coverage"]) >= MIN_SOURCE_AVAILABILITY - 1.0e-12
        and int(observation["future_sample_usage_count"]) == 0
        and int(observation["nonfinite_count"]) == 0
        and bool(quality["value_quality_pass"])
    )


def episode_provenance_pass(episode: dict[str, Any]) -> bool:
    baseline = episode["baseline"]
    k0_rmse = baseline["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and episode["python_ca_vs_cpp_k0"]["pass"]
        and int(baseline["full_future_inner_count"])
        == int(baseline["expected_full_future_inner_count"])
        and int(baseline["source_pair_failure_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(baseline["expected_k0_current_rmse_mps2"]))
        <= BASELINE_TOLERANCE
        and int(baseline["k0_current_zoh_shared_feasible_count"])
        == int(baseline["expected_k0_current_zoh_shared_feasible_count"])
        and v0_cross_stage_pass(episode)
        and int(episode["d0_replay"]["velocity_nonfinite_count"]) == 0
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    source = [episode_source_pass(item) for item in episodes]
    material = [bool(item["d0"]["material_recovery_pass"]) for item in episodes]
    if source == [True, True] and material == [True, True]:
        return SUPPORTED
    if source == [False, False]:
        return SOURCE_INSUFFICIENT
    if source == [True, True] and material == [False, False]:
        return MATERIAL_NOT_SUPPORTED
    return MIXED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    recorded_inputs = parse_input_records(replay_input)
    recorded_sources, _recorded_diag = replay_ca_sources(
        replay_input, statuses, config, replacements=None
    )
    ca_comparison = compare_ca_to_production(recorded_sources, production_sources)
    physical_deck, _physical_uav = load_physical_truth(episode_dir / "bag")

    ideal_observations, _ideal_diag = build_ideal_deck_velocity_observations(
        recorded_inputs, physical_deck
    )
    v0_sources, v0_diag = replay_velocity_observed_ca_sources(
        replay_input,
        statuses,
        config,
        ideal_observations,
        VELOCITY_STD_REALISTIC_MPS,
        replacements=None,
    )

    observations, observation_diag = build_visual_deck_velocity_observations(
        recorded_inputs, statuses
    )
    source_diag = source_quality_diagnostics(recorded_inputs, observations, physical_deck)
    d0_sources, d0_diag = replay_velocity_observed_ca_sources(
        replay_input,
        statuses,
        config,
        observations,
        VELOCITY_STD_REALISTIC_MPS,
        replacements=None,
    )

    baseline, scored = score_candidate_set(
        episode_dir,
        production_sources,
        {"v0": v0_sources, "d0": d0_sources},
        {"v0": v0_diag, "d0": d0_diag},
        replay_inputs,
        physical_deck,
    )
    return {
        "episode": episode_dir.name,
        "bag": str(episode_dir / "bag"),
        "replay_equivalence": replay_equivalence,
        "python_ca_vs_cpp_k0": ca_comparison,
        "baseline": baseline,
        "cross_stage_v0": scored["v0"],
        "visual_observation_builder": observation_diag,
        "visual_deck_velocity_source": source_diag,
        "d0_replay": d0_diag,
        "d0": scored["d0"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode_dirs", nargs=2, type=Path)
    parser.add_argument(
        "--replay-executable",
        type=Path,
        default=Path(
            "install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/"
            "deck_motion_estimator_replay"
        ),
    )
    args = parser.parse_args()
    validate_episode_dirs(args.episode_dirs)
    if not args.replay_executable.is_file():
        raise FileNotFoundError(f"missing replay executable: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(episode_provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    result = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline source/acceleration scoring only",
        "candidate": {
            "window_s": WINDOW_S,
            "minimum_samples": MINIMUM_SAMPLES,
            "minimum_fit_span_s": MINIMUM_FIT_SPAN_S,
            "velocity_observation_std_mps": VELOCITY_STD_REALISTIC_MPS,
        },
        "source_quality_gate": {
            "minimum_availability": MIN_SOURCE_AVAILABILITY,
            "maximum_rmse_mps": MAX_SOURCE_RMSE_MPS,
            "maximum_p95_mps": MAX_SOURCE_P95_MPS,
            "maximum_best_lag_s": MAX_SOURCE_BEST_LAG_S,
        },
        "material_recovery_gate": "same frozen gate as ideal V0",
        "gate": {"provenance_pass": provenance_ok},
        "episodes": episodes,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    if conclusion == SUPPORTED:
        return 0
    if conclusion in (SOURCE_INSUFFICIENT, MATERIAL_NOT_SUPPORTED):
        return 2
    if conclusion == MIXED:
        return 3
    return 4


if __name__ == "__main__":
    raise SystemExit(main())
