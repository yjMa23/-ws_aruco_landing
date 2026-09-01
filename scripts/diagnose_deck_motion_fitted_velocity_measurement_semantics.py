#!/usr/bin/env python3
"""Diagnose fitted deck-velocity accuracy, lag, and covariance semantics on frozen design bags."""
from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import select_causal_source, summary
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    best_lag,
    build_lag_profile,
)
from diagnose_deck_motion_velocity_assisted_acceleration_observer import (
    KinematicSourceRecord,
    run_design_replay,
    validate_episode_dirs,
)
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import PhysicalDeckTruth, load_physical_truth
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    EXPECTED_EPISODES,
    INNER_CONSERVATIVE,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

MIN_SOURCE_AVAILABILITY = 0.95
MAX_CURRENT_VELOCITY_RMSE_MPS = 0.10
MAX_BEST_LAG_S = 0.15
MIN_TWO_SIGMA_COVERAGE = 0.99
MAX_EMPIRICAL_MSE_TO_REPORTED_VARIANCE = 0.25
VARIANCE_EPSILON = 1.0e-12

OVERCONSERVATIVE = "FITTED_VELOCITY_SOURCE_ACCURATE_COVARIANCE_OVERCONSERVATIVE"
SOURCE_INACCURATE = "FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED"
COVARIANCE_NOT_OVERCONSERVATIVE = "FITTED_VELOCITY_COVARIANCE_NOT_OVERCONSERVATIVE"
MIXED = "FITTED_VELOCITY_MEASUREMENT_SEMANTICS_MIXED"
PROVENANCE_FAILURE = "FITTED_VELOCITY_MEASUREMENT_SEMANTICS_PROVENANCE_FAILURE"


def deck_velocity_at(
    samples: Sequence[PhysicalDeckTruth], time_s: float
) -> tuple[float, float] | None:
    if not samples or time_s < samples[0].receipt_time_s or time_s > samples[-1].receipt_time_s:
        return None
    times = [sample.receipt_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].receipt_time_s - time_s) <= 1.0e-9:
        sample = samples[upper]
        return (sample.velocity_north_mps, sample.velocity_east_mps)
    if upper == 0 or upper >= len(samples):
        return None
    lower = samples[upper - 1]
    higher = samples[upper]
    span = higher.receipt_time_s - lower.receipt_time_s
    if span <= 0.0:
        return None
    ratio = (time_s - lower.receipt_time_s) / span
    velocity_north = (1.0 - ratio) * lower.velocity_north_mps + ratio * higher.velocity_north_mps
    velocity_east = (1.0 - ratio) * lower.velocity_east_mps + ratio * higher.velocity_east_mps
    if not math.isfinite(velocity_north) or not math.isfinite(velocity_east):
        return None
    return (velocity_north, velocity_east)


def calibration_axis(errors: Sequence[float], variances: Sequence[float]) -> dict[str, Any]:
    if len(errors) != len(variances) or not errors:
        raise ValueError("calibration errors/variances must be nonempty and aligned")
    normalized_squared_errors: list[float] = []
    stds: list[float] = []
    coverages = {1: 0, 2: 0, 3: 0}
    error_squares: list[float] = []
    for error, variance in zip(errors, variances):
        if not math.isfinite(error) or not math.isfinite(variance) or variance <= VARIANCE_EPSILON:
            raise ValueError("calibration inputs require finite positive variance")
        std = math.sqrt(variance)
        squared = error * error
        error_squares.append(squared)
        stds.append(std)
        normalized_squared_errors.append(squared / variance)
        for sigma in coverages:
            coverages[sigma] += int(abs(error) <= sigma * std)
    mean_variance = sum(variances) / len(variances)
    mse = sum(error_squares) / len(error_squares)
    return {
        "reported_std_mps": summary(stds),
        "normalized_squared_error": summary(normalized_squared_errors),
        "coverage_1sigma": coverages[1] / len(errors),
        "coverage_2sigma": coverages[2] / len(errors),
        "coverage_3sigma": coverages[3] / len(errors),
        "empirical_mse_mps2": mse,
        "mean_reported_variance_mps2": mean_variance,
        "empirical_mse_to_reported_variance_ratio": mse / mean_variance,
        "signed_bias_mps": sum(errors) / len(errors),
    }


def vector_error_summary(
    fitted: Sequence[tuple[float, float]], truth: Sequence[tuple[float, float]]
) -> dict[str, Any]:
    if len(fitted) != len(truth):
        raise ValueError("fitted/truth vector counts must match")
    return summary(
        [math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(fitted, truth)]
    )


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    acceleration_sources, kinematic_sources, replay_inputs, replay_equivalence = run_design_replay(
        episode_dir, executable
    )
    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    source_available_count = 0
    source_pair_failure_count = 0
    future_source_usage_count = 0
    invalid_variance_count = 0
    fitted_vectors: list[tuple[float, float]] = []
    truth_vectors: list[tuple[float, float]] = []
    fitted_timed: list[tuple[float, tuple[float, float]]] = []
    errors_n: list[float] = []
    errors_e: list[float] = []
    variances_n: list[float] = []
    variances_e: list[float] = []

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
        if not bool(solve_xy_feasibility(sample, previous_control, actual, INNER_CONSERVATIVE)["feasible"]):
            continue
        full_future_count += 1
        selection = select_causal_source(
            trajectories,
            acceleration_sources,
            sample.time_s,
            record.value("query_time_s"),
        )
        if selection is None:
            source_pair_failure_count += 1
            continue
        kinematic: KinematicSourceRecord | None = kinematic_sources.get(selection.trajectory_index)
        if (
            kinematic is None
            or not kinematic.valid
            or not bool(kinematic.fit_valid)
            or kinematic.sample_time_s is None
            or kinematic.fitted_velocity_ned_mps is None
            or kinematic.fitted_velocity_variance_ned_mps2 is None
        ):
            source_pair_failure_count += 1
            continue
        if kinematic.sample_time_s > record.value("query_time_s") + 1.0e-9:
            future_source_usage_count += 1
            continue
        variance_n = float(kinematic.fitted_velocity_variance_ned_mps2[0])
        variance_e = float(kinematic.fitted_velocity_variance_ned_mps2[1])
        if (
            not math.isfinite(variance_n)
            or not math.isfinite(variance_e)
            or variance_n <= VARIANCE_EPSILON
            or variance_e <= VARIANCE_EPSILON
        ):
            invalid_variance_count += 1
            continue
        truth = deck_velocity_at(physical_deck, sample.time_s)
        if truth is None:
            raise RuntimeError("full-future cohort lost physical deck velocity")
        fitted = (
            float(kinematic.fitted_velocity_ned_mps[0]),
            float(kinematic.fitted_velocity_ned_mps[1]),
        )
        if not all(math.isfinite(value) for value in (*truth, *fitted)):
            raise RuntimeError("nonfinite fitted/truth velocity")
        source_available_count += 1
        fitted_vectors.append(fitted)
        truth_vectors.append(truth)
        fitted_timed.append((float(sample.time_s), fitted))
        errors_n.append(fitted[0] - truth[0])
        errors_e.append(fitted[1] - truth[1])
        variances_n.append(variance_n)
        variances_e.append(variance_e)

    current_metrics = vector_error_summary(fitted_vectors, truth_vectors)

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        return deck_velocity_at(physical_deck, time_s)

    lag_profile = build_lag_profile(fitted_timed, truth_lookup, LAG_GRID_S)
    selected_lag = best_lag(lag_profile) if fitted_timed else None
    north = calibration_axis(errors_n, variances_n)
    east = calibration_axis(errors_e, variances_e)
    availability = source_available_count / full_future_count if full_future_count else 0.0
    current_rmse = current_metrics["rmse"]
    source_quality_pass = bool(
        availability >= MIN_SOURCE_AVAILABILITY - 1.0e-12
        and future_source_usage_count == 0
        and invalid_variance_count == 0
        and current_rmse is not None
        and float(current_rmse) <= MAX_CURRENT_VELOCITY_RMSE_MPS + 1.0e-12
        and selected_lag is not None
        and float(selected_lag) <= MAX_BEST_LAG_S + 1.0e-12
    )
    covariance_overconservative_pass = bool(
        north["coverage_2sigma"] >= MIN_TWO_SIGMA_COVERAGE - 1.0e-12
        and east["coverage_2sigma"] >= MIN_TWO_SIGMA_COVERAGE - 1.0e-12
        and north["empirical_mse_to_reported_variance_ratio"]
        <= MAX_EMPIRICAL_MSE_TO_REPORTED_VARIANCE + 1.0e-12
        and east["empirical_mse_to_reported_variance_ratio"]
        <= MAX_EMPIRICAL_MSE_TO_REPORTED_VARIANCE + 1.0e-12
    )
    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_available_count": source_available_count,
        "source_availability_fraction": availability,
        "source_pair_failure_count": source_pair_failure_count,
        "future_source_usage_count": future_source_usage_count,
        "invalid_variance_count": invalid_variance_count,
        "current_fitted_velocity_vector_error_mps": current_metrics,
        "lag_profile": {format(lag, ".2f"): metrics for lag, metrics in lag_profile.items()},
        "best_lag_s": selected_lag,
        "north_calibration": north,
        "east_calibration": east,
        "source_quality_pass": source_quality_pass,
        "covariance_overconservative_pass": covariance_overconservative_pass,
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and int(episode["future_source_usage_count"]) == 0
        and int(episode["invalid_variance_count"]) == 0
        and int(episode["source_available_count"]) > 0
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    qualities = [bool(item["source_quality_pass"]) for item in episodes]
    over = [bool(item["covariance_overconservative_pass"]) for item in episodes]
    if all(qualities) and all(over):
        return OVERCONSERVATIVE
    if not any(qualities):
        return SOURCE_INACCURATE
    if all(qualities) and not all(over):
        return COVARIANCE_NOT_OVERCONSERVATIVE
    return MIXED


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
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    validate_episode_dirs(args.episode_dirs)
    if frozenset(path.name for path in args.episode_dirs) != EXPECTED_EPISODES:
        raise SystemExit("unexpected episode set")
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline deck-velocity accuracy, lag, and covariance-calibration scoring only",
        "episodes": episodes,
        "gate": {
            "minimum_source_availability": MIN_SOURCE_AVAILABILITY,
            "maximum_current_velocity_rmse_mps": MAX_CURRENT_VELOCITY_RMSE_MPS,
            "maximum_best_lag_s": MAX_BEST_LAG_S,
            "minimum_two_sigma_coverage": MIN_TWO_SIGMA_COVERAGE,
            "maximum_empirical_mse_to_reported_variance": MAX_EMPIRICAL_MSE_TO_REPORTED_VARIANCE,
            "provenance_pass": provenance_ok,
        },
        "conclusion": conclusion,
    }
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if conclusion == OVERCONSERVATIVE else 2


if __name__ == "__main__":
    raise SystemExit(main())
