#!/usr/bin/env python3
"""Compare underlying CA-KF velocity against quadratic-fit velocity on frozen design bags."""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
import subprocess
from typing import Any, Sequence

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    parse_acceleration_source_output,
    select_causal_source,
    summary,
)
from diagnose_deck_motion_fitted_velocity_measurement_semantics import (
    calibration_axis,
    deck_velocity_at,
    vector_error_summary,
)
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    best_lag,
    build_lag_profile,
)
from diagnose_deck_motion_velocity_assisted_acceleration_observer import validate_episode_dirs
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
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
from replay_deck_motion_estimator import (
    build_replay_input,
    compare_replay,
    compare_timing_provenance,
    load_episode_inputs,
    parse_replay_output,
)

MIN_KV_AVAILABILITY = 0.95
MAX_KV_TO_FV_RMSE_RATIO = 0.75
MAX_KV_CURRENT_RMSE_MPS = 0.15
MAX_KV_BEST_LAG_S = 0.15
BASELINE_TOLERANCE = 1.0e-9
VARIANCE_EPSILON = 1.0e-12
EXPECTED_FV_RMSE = {
    "combined_s1_control": 0.24780041964601235,
    "rigid_body_motion_s1_control": 0.24052981028479656,
}
EXPECTED_FV_BEST_LAG = {
    "combined_s1_control": 0.15,
    "rigid_body_motion_s1_control": 0.10,
}

DOMINATES = "UNDERLYING_KF_VELOCITY_DOMINATES_FITTED_VELOCITY"
NOT_SUPPORTED = "UNDERLYING_KF_VELOCITY_NOT_SUPPORTED"
MIXED = "VELOCITY_SOURCE_ARCHITECTURE_MIXED"
PROVENANCE_FAILURE = "VELOCITY_SOURCE_ARCHITECTURE_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class VelocitySourceRecord:
    index: int
    valid: bool
    sample_time_s: float | None
    fit_valid: bool | None
    kf_velocity_ned_mps: tuple[float, float, float] | None
    kf_velocity_variance_ned_mps2: tuple[float, float, float] | None
    fitted_velocity_ned_mps: tuple[float, float, float] | None


def inject_velocity_source_queries(replay_input: str) -> str:
    lines: list[str] = []
    for line in replay_input.splitlines():
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            lines.append(f"ACCEL_SOURCE {fields[1]}")
            lines.append(f"VELOCITY_SOURCE {fields[1]}")
    return "\n".join(lines) + "\n"


def parse_velocity_source_output(text: str) -> dict[int, VelocitySourceRecord]:
    output: dict[int, VelocitySourceRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "V":
            continue
        if len(fields) < 3:
            raise RuntimeError(f"malformed velocity-source line: {line}")
        index = int(fields[1])
        if index in output:
            raise RuntimeError(f"duplicate velocity-source index: {index}")
        valid = fields[2] == "1"
        if not valid:
            if len(fields) != 3:
                raise RuntimeError(f"invalid velocity-source field count: {len(fields)}")
            output[index] = VelocitySourceRecord(index, False, None, None, None, None, None)
            continue
        if len(fields) != 14:
            raise RuntimeError(f"unexpected velocity-source field count for {index}: {len(fields)}")
        sample_time_s = float(fields[3])
        fit_flag = int(fields[4])
        values = tuple(float(value) for value in fields[5:14])
        if (
            not math.isfinite(sample_time_s)
            or fit_flag not in (0, 1)
            or not all(math.isfinite(value) for value in values)
            or any(value < 0.0 for value in values[3:6])
        ):
            raise RuntimeError(f"invalid velocity-source values for {index}")
        output[index] = VelocitySourceRecord(
            index=index,
            valid=True,
            sample_time_s=sample_time_s,
            fit_valid=bool(fit_flag),
            kf_velocity_ned_mps=values[0:3],  # type: ignore[arg-type]
            kf_velocity_variance_ned_mps2=values[3:6],  # type: ignore[arg-type]
            fitted_velocity_ned_mps=values[6:9],  # type: ignore[arg-type]
        )
    return output


def run_velocity_source_replay(
    episode_dir: Path, executable: Path
) -> tuple[dict[int, Any], dict[int, VelocitySourceRecord], dict[str, Any], dict[str, Any]]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    completed = subprocess.run(
        [str(executable)],
        input=inject_velocity_source_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(f"velocity-source replay failed for {episode_dir.name}: {completed.stderr.strip()}")
    predictions, _updates, timings = parse_replay_output(completed.stdout)
    equivalence, _frames = compare_replay(inputs["trajectories"], predictions)
    timing_metrics = compare_timing_provenance(inputs["odometry_timing"], timings)
    ordering = inputs.get("estimator_event_ordering")
    equivalence["timing_provenance_pass"] = bool(timing_metrics["pass"])
    equivalence["estimator_event_ordering_pass"] = bool(ordering is not None and ordering["pass"])
    equivalence["strict_equivalence_pass"] = bool(
        equivalence["strict_equivalence_pass"]
        and equivalence["timing_provenance_pass"]
        and equivalence["estimator_event_ordering_pass"]
    )
    return (
        parse_acceleration_source_output(completed.stdout),
        parse_velocity_source_output(completed.stdout),
        inputs,
        equivalence,
    )


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    acceleration_sources, velocity_sources, replay_inputs, replay_equivalence = run_velocity_source_replay(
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
    invalid_kv_variance_count = 0
    fv_vectors: list[tuple[float, float]] = []
    kv_vectors: list[tuple[float, float]] = []
    truth_vectors: list[tuple[float, float]] = []
    fv_timed: list[tuple[float, tuple[float, float]]] = []
    kv_timed: list[tuple[float, tuple[float, float]]] = []
    kv_errors_n: list[float] = []
    kv_errors_e: list[float] = []
    kv_variances_n: list[float] = []
    kv_variances_e: list[float] = []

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
        source = velocity_sources.get(selection.trajectory_index)
        if (
            source is None
            or not source.valid
            or not bool(source.fit_valid)
            or source.sample_time_s is None
            or source.kf_velocity_ned_mps is None
            or source.kf_velocity_variance_ned_mps2 is None
            or source.fitted_velocity_ned_mps is None
        ):
            source_pair_failure_count += 1
            continue
        if source.sample_time_s > record.value("query_time_s") + 1.0e-9:
            future_source_usage_count += 1
            continue
        variance_n = float(source.kf_velocity_variance_ned_mps2[0])
        variance_e = float(source.kf_velocity_variance_ned_mps2[1])
        if (
            not math.isfinite(variance_n)
            or not math.isfinite(variance_e)
            or variance_n <= VARIANCE_EPSILON
            or variance_e <= VARIANCE_EPSILON
        ):
            invalid_kv_variance_count += 1
            continue
        truth = deck_velocity_at(physical_deck, sample.time_s)
        if truth is None:
            raise RuntimeError("full-future cohort lost physical deck velocity")
        fv = (
            float(source.fitted_velocity_ned_mps[0]),
            float(source.fitted_velocity_ned_mps[1]),
        )
        kv = (
            float(source.kf_velocity_ned_mps[0]),
            float(source.kf_velocity_ned_mps[1]),
        )
        if not all(math.isfinite(value) for value in (*truth, *fv, *kv)):
            raise RuntimeError("nonfinite velocity source/truth")
        source_available_count += 1
        fv_vectors.append(fv)
        kv_vectors.append(kv)
        truth_vectors.append(truth)
        fv_timed.append((float(sample.time_s), fv))
        kv_timed.append((float(sample.time_s), kv))
        kv_errors_n.append(kv[0] - truth[0])
        kv_errors_e.append(kv[1] - truth[1])
        kv_variances_n.append(variance_n)
        kv_variances_e.append(variance_e)

    fv_metrics = vector_error_summary(fv_vectors, truth_vectors)
    kv_metrics = vector_error_summary(kv_vectors, truth_vectors)

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        return deck_velocity_at(physical_deck, time_s)

    fv_lag_profile = build_lag_profile(fv_timed, truth_lookup, LAG_GRID_S)
    kv_lag_profile = build_lag_profile(kv_timed, truth_lookup, LAG_GRID_S)
    fv_best = best_lag(fv_lag_profile) if fv_timed else None
    kv_best = best_lag(kv_lag_profile) if kv_timed else None
    fv_rmse = fv_metrics["rmse"]
    kv_rmse = kv_metrics["rmse"]
    ratio = (
        float(kv_rmse) / float(fv_rmse)
        if fv_rmse is not None and kv_rmse is not None and float(fv_rmse) > 0.0
        else None
    )
    availability = source_available_count / full_future_count if full_future_count else 0.0
    kv_north_calibration = calibration_axis(kv_errors_n, kv_variances_n)
    kv_east_calibration = calibration_axis(kv_errors_e, kv_variances_e)
    dominance_pass = bool(
        availability >= MIN_KV_AVAILABILITY - 1.0e-12
        and future_source_usage_count == 0
        and invalid_kv_variance_count == 0
        and ratio is not None
        and ratio <= MAX_KV_TO_FV_RMSE_RATIO + 1.0e-12
        and kv_rmse is not None
        and float(kv_rmse) <= MAX_KV_CURRENT_RMSE_MPS + 1.0e-12
        and kv_best is not None
        and float(kv_best) <= MAX_KV_BEST_LAG_S + 1.0e-12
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
        "invalid_kv_variance_count": invalid_kv_variance_count,
        "fv_current_vector_error_mps": fv_metrics,
        "expected_fv_current_rmse_mps": EXPECTED_FV_RMSE[episode_dir.name],
        "fv_lag_profile": {format(lag, ".2f"): metrics for lag, metrics in fv_lag_profile.items()},
        "fv_best_lag_s": fv_best,
        "expected_fv_best_lag_s": EXPECTED_FV_BEST_LAG[episode_dir.name],
        "kv_current_vector_error_mps": kv_metrics,
        "kv_lag_profile": {format(lag, ".2f"): metrics for lag, metrics in kv_lag_profile.items()},
        "kv_best_lag_s": kv_best,
        "kv_to_fv_current_rmse_ratio": ratio,
        "kv_north_calibration": kv_north_calibration,
        "kv_east_calibration": kv_east_calibration,
        "dominance_pass": dominance_pass,
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    fv_rmse = episode["fv_current_vector_error_mps"]["rmse"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and int(episode["future_source_usage_count"]) == 0
        and int(episode["invalid_kv_variance_count"]) == 0
        and int(episode["source_available_count"]) > 0
        and fv_rmse is not None
        and abs(float(fv_rmse) - float(episode["expected_fv_current_rmse_mps"]))
        <= BASELINE_TOLERANCE
        and episode["fv_best_lag_s"] is not None
        and abs(float(episode["fv_best_lag_s"]) - float(episode["expected_fv_best_lag_s"]))
        <= BASELINE_TOLERANCE
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    passes = [bool(item["dominance_pass"]) for item in episodes]
    if all(passes):
        return DOMINATES
    if any(passes):
        return MIXED
    return NOT_SUPPORTED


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
        "ground_truth_usage": "offline fitted-vs-KF deck-velocity accuracy, lag, and covariance scoring only",
        "episodes": episodes,
        "gate": {
            "minimum_kv_availability": MIN_KV_AVAILABILITY,
            "maximum_kv_to_fv_rmse_ratio": MAX_KV_TO_FV_RMSE_RATIO,
            "maximum_kv_current_rmse_mps": MAX_KV_CURRENT_RMSE_MPS,
            "maximum_kv_best_lag_s": MAX_KV_BEST_LAG_S,
            "baseline_tolerance": BASELINE_TOLERANCE,
            "provenance_pass": provenance_ok,
        },
        "conclusion": conclusion,
    }
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if conclusion == DOMINATES else 2


if __name__ == "__main__":
    raise SystemExit(main())
