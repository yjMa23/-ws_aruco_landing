#!/usr/bin/env python3
"""Offline UAV-origin input-consistency upper bound for DeckMotionEstimator K0."""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import select_causal_source, summary
from diagnose_deck_motion_ideal_relative_position_information import (
    BASELINE_TOLERANCE,
    EXACT_HORIZONTAL_STD_M,
    ConstantAccelerationTranslationReplay,
    build_ideal_inputs,
    compare_ca_to_production,
    header_xy_samples,
    ideal_relative_xy,
    interpolate_header_xy,
    material_recovery,
    replay_ca_sources,
    validate_episode_dirs,
)
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    alignment_metrics,
    best_lag,
    build_lag_profile,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (
    InputRecord,
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_UPDATED,
    parse_input_records,
)
from diagnose_deck_motion_singer_acceleration_model import (
    CandidateSource,
    EXPECTED_K0_RMSE,
    EXPECTED_K0_SHARED,
    load_singer_config,
    run_production_replay,
    truth_acceleration_xy,
)
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    HORIZON_STEPS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    INNER_CONSERVATIVE,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

TIME_TOLERANCE_S = 1.0e-9
MIN_AVAILABILITY = 0.95
MAX_CURRENT_RMSE_RATIO = 0.60
MAX_BEST_LAG_S = 0.15
MIN_SHARED_MULTIPLIER = 2.0

ORIGIN_DOMINANT = "UAV_ORIGIN_VELOCITY_ERROR_DOMINANT"
JOINT_SUPPORTED = "JOINT_RELATIVE_POSITION_UAV_ORIGIN_INFORMATION_SUPPORTED"
HIGH_BANDWIDTH_SUPPORTED = "HIGH_BANDWIDTH_CA_PATH_SUPPORTED_WITH_CONSISTENT_UAV_ORIGIN"
PATH_NOT_SUFFICIENT = "POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT"
MIXED = "UAV_ORIGIN_INPUT_CONSISTENCY_MIXED"
PROVENANCE_FAILURE = "UAV_ORIGIN_INPUT_CONSISTENCY_PROVENANCE_FAILURE"

EXPECTED_CROSS_STAGE = {
    "combined_s1_control": {
        "o1_rmse": 0.247672665798557,
        "o1_lag": 0.30,
        "o1_shared": 26,
        "o2_rmse": 1.1535982273549388,
        "o2_lag": 0.00,
        "o2_shared": 46,
    },
    "rigid_body_motion_s1_control": {
        "o1_rmse": 0.22927762908219762,
        "o1_lag": 0.30,
        "o1_shared": 30,
        "o2_rmse": 0.4834326821242909,
        "o2_lag": 0.00,
        "o2_shared": 45,
    },
}


@dataclass(frozen=True)
class HeaderVelocityXY:
    time_s: float
    north_mps: float
    east_mps: float


def header_velocity_xy_samples(samples: Sequence[Any]) -> list[HeaderVelocityXY]:
    unique: dict[float, HeaderVelocityXY] = {}
    for sample in samples:
        values = (
            float(sample.header_time_s),
            float(sample.velocity_north_mps),
            float(sample.velocity_east_mps),
        )
        if not all(math.isfinite(value) for value in values):
            continue
        unique[values[0]] = HeaderVelocityXY(*values)
    return [unique[key] for key in sorted(unique)]


def interpolate_header_velocity_xy(
    samples: Sequence[HeaderVelocityXY], time_s: float
) -> tuple[float, float] | None:
    if not samples or not math.isfinite(time_s):
        return None
    if time_s < samples[0].time_s - TIME_TOLERANCE_S or time_s > samples[-1].time_s + TIME_TOLERANCE_S:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper].north_mps, samples[upper].east_mps
    if upper == 0 or upper >= len(samples):
        return None
    lower = samples[upper - 1]
    higher = samples[upper]
    span = higher.time_s - lower.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - lower.time_s) / span
    north = (1.0 - ratio) * lower.north_mps + ratio * higher.north_mps
    east = (1.0 - ratio) * lower.east_mps + ratio * higher.east_mps
    return (north, east) if all(math.isfinite(value) for value in (north, east)) else None


def replace_horizontal_uav_velocity(
    record: InputRecord, ideal_velocity_xy: tuple[float, float]
) -> InputRecord:
    if not all(math.isfinite(value) for value in ideal_velocity_xy):
        raise ValueError("ideal UAV velocity values must be finite")
    return InputRecord(
        index=record.index,
        sample_time_s=record.sample_time_s,
        position_ned_m=record.position_ned_m,
        uav_velocity_ned_mps=(
            ideal_velocity_xy[0],
            ideal_velocity_xy[1],
            record.uav_velocity_ned_mps[2],
        ),
    )


def build_ideal_uav_velocity_inputs(
    recorded_inputs: Sequence[InputRecord], uav_truth: Sequence[Any]
) -> tuple[dict[int, InputRecord], dict[str, Any]]:
    velocities = header_velocity_xy_samples(uav_truth)
    replacements: dict[int, InputRecord] = {}
    missing: list[int] = []
    vector_errors: list[float] = []
    bias_n: list[float] = []
    bias_e: list[float] = []
    for record in recorded_inputs:
        velocity = interpolate_header_velocity_xy(velocities, record.sample_time_s)
        if velocity is None:
            missing.append(record.index)
            continue
        replacements[record.index] = replace_horizontal_uav_velocity(record, velocity)
        dn = float(record.uav_velocity_ned_mps[0]) - velocity[0]
        de = float(record.uav_velocity_ned_mps[1]) - velocity[1]
        vector_errors.append(math.hypot(dn, de))
        bias_n.append(dn)
        bias_e.append(de)
    return replacements, {
        "recorded_input_count": len(recorded_inputs),
        "ideal_velocity_input_count": len(replacements),
        "coverage": len(replacements) / len(recorded_inputs) if recorded_inputs else 0.0,
        "missing_input_count": len(missing),
        "first_missing_indices": missing[:10],
        "uav_truth_velocity_header_range_s": (
            [velocities[0].time_s, velocities[-1].time_s] if velocities else None
        ),
        "recorded_minus_gt_horizontal_velocity_error_mps": summary(vector_errors),
        "recorded_minus_gt_signed_bias_n_mps": sum(bias_n) / len(bias_n) if bias_n else None,
        "recorded_minus_gt_signed_bias_e_mps": sum(bias_e) / len(bias_e) if bias_e else None,
    }


def compose_replacements(
    recorded_inputs: Sequence[InputRecord],
    ideal_position_inputs: dict[int, InputRecord] | None,
    ideal_velocity_inputs: dict[int, InputRecord] | None,
) -> dict[int, InputRecord]:
    replacements: dict[int, InputRecord] = {}
    for recorded in recorded_inputs:
        position_source = (
            ideal_position_inputs.get(recorded.index)
            if ideal_position_inputs is not None
            else None
        )
        velocity_source = (
            ideal_velocity_inputs.get(recorded.index)
            if ideal_velocity_inputs is not None
            else None
        )
        if ideal_position_inputs is not None and position_source is None:
            continue
        if ideal_velocity_inputs is not None and velocity_source is None:
            continue
        position = position_source.position_ned_m if position_source is not None else recorded.position_ned_m
        velocity = (
            velocity_source.uav_velocity_ned_mps
            if velocity_source is not None
            else recorded.uav_velocity_ned_mps
        )
        replacements[recorded.index] = InputRecord(
            index=recorded.index,
            sample_time_s=recorded.sample_time_s,
            position_ned_m=position,
            uav_velocity_ned_mps=velocity,
        )
    return replacements


def vector_error_summary(errors: Sequence[tuple[float, float]]) -> dict[str, Any]:
    norms = [math.hypot(item[0], item[1]) for item in errors]
    return {
        "vector_error": summary(norms),
        "signed_bias_n": sum(item[0] for item in errors) / len(errors) if errors else None,
        "signed_bias_e": sum(item[1] for item in errors) / len(errors) if errors else None,
    }


def displacement_consistency_diagnostics(
    recorded_inputs: Sequence[InputRecord],
    statuses: Sequence[tuple[float, int]],
    deck_truth: Sequence[Any],
    uav_truth: Sequence[Any],
    ideal_velocity_inputs: dict[int, InputRecord],
) -> dict[str, Any]:
    if len(recorded_inputs) != len(statuses):
        raise ValueError("recorded INPUT/status counts must match")
    deck_positions = header_xy_samples(deck_truth)
    uav_positions = header_xy_samples(uav_truth)
    recorded_uav_displacement_errors: list[tuple[float, float]] = []
    ideal_uav_displacement_errors: list[tuple[float, float]] = []
    recorded_implied_deck_errors: list[tuple[float, float]] = []
    ideal_implied_deck_errors: list[tuple[float, float]] = []
    invalid_interval_count = 0
    accepted_interval_count = 0
    previous: InputRecord | None = None
    previous_ideal_velocity: InputRecord | None = None

    for record, (status_time_s, status) in zip(recorded_inputs, statuses):
        if abs(float(status_time_s) - record.sample_time_s) > TIME_TOLERANCE_S:
            raise ValueError("status/input sample-time mismatch")
        ideal_velocity = ideal_velocity_inputs.get(record.index)
        accepted = status in (STATUS_INITIALIZED, STATUS_UPDATED, STATUS_REINITIALIZED)
        if not accepted or ideal_velocity is None:
            continue
        if status == STATUS_UPDATED and previous is not None and previous_ideal_velocity is not None:
            dt_s = record.sample_time_s - previous.sample_time_s
            deck_prev = interpolate_header_xy(deck_positions, previous.sample_time_s)
            deck_curr = interpolate_header_xy(deck_positions, record.sample_time_s)
            uav_prev = interpolate_header_xy(uav_positions, previous.sample_time_s)
            uav_curr = interpolate_header_xy(uav_positions, record.sample_time_s)
            rel_prev = ideal_relative_xy(deck_positions, uav_positions, previous.sample_time_s)
            rel_curr = ideal_relative_xy(deck_positions, uav_positions, record.sample_time_s)
            if (
                dt_s <= 0.0
                or deck_prev is None
                or deck_curr is None
                or uav_prev is None
                or uav_curr is None
                or rel_prev is None
                or rel_curr is None
            ):
                invalid_interval_count += 1
            else:
                accepted_interval_count += 1
                gt_uav_delta = (uav_curr[0] - uav_prev[0], uav_curr[1] - uav_prev[1])
                gt_deck_delta = (deck_curr[0] - deck_prev[0], deck_curr[1] - deck_prev[1])
                rel_delta = (rel_curr[0] - rel_prev[0], rel_curr[1] - rel_prev[1])
                rec_trap = (
                    0.5 * (previous.uav_velocity_ned_mps[0] + record.uav_velocity_ned_mps[0]) * dt_s,
                    0.5 * (previous.uav_velocity_ned_mps[1] + record.uav_velocity_ned_mps[1]) * dt_s,
                )
                ideal_trap = (
                    0.5
                    * (
                        previous_ideal_velocity.uav_velocity_ned_mps[0]
                        + ideal_velocity.uav_velocity_ned_mps[0]
                    )
                    * dt_s,
                    0.5
                    * (
                        previous_ideal_velocity.uav_velocity_ned_mps[1]
                        + ideal_velocity.uav_velocity_ned_mps[1]
                    )
                    * dt_s,
                )
                recorded_uav_displacement_errors.append(
                    (rec_trap[0] - gt_uav_delta[0], rec_trap[1] - gt_uav_delta[1])
                )
                ideal_uav_displacement_errors.append(
                    (ideal_trap[0] - gt_uav_delta[0], ideal_trap[1] - gt_uav_delta[1])
                )
                recorded_implied = (rel_delta[0] + rec_trap[0], rel_delta[1] + rec_trap[1])
                ideal_implied = (rel_delta[0] + ideal_trap[0], rel_delta[1] + ideal_trap[1])
                recorded_implied_deck_errors.append(
                    (recorded_implied[0] - gt_deck_delta[0], recorded_implied[1] - gt_deck_delta[1])
                )
                ideal_implied_deck_errors.append(
                    (ideal_implied[0] - gt_deck_delta[0], ideal_implied[1] - gt_deck_delta[1])
                )
        previous = record
        previous_ideal_velocity = ideal_velocity

    return {
        "accepted_interval_count": accepted_interval_count,
        "invalid_interval_count": invalid_interval_count,
        "recorded_trapezoid_uav_displacement_minus_gt_m": vector_error_summary(
            recorded_uav_displacement_errors
        ),
        "ideal_trapezoid_uav_displacement_minus_gt_m": vector_error_summary(
            ideal_uav_displacement_errors
        ),
        "ideal_relative_plus_recorded_origin_implied_deck_minus_gt_m": vector_error_summary(
            recorded_implied_deck_errors
        ),
        "ideal_relative_plus_ideal_origin_implied_deck_minus_gt_m": vector_error_summary(
            ideal_implied_deck_errors
        ),
    }


def score_candidate_set(
    episode_dir: Path,
    production_sources: dict[int, Any],
    candidate_sources: dict[str, dict[int, CandidateSource]],
    candidate_replay_diag: dict[str, dict[str, Any]],
    replay_inputs: dict[str, Any],
    physical_deck: Sequence[Any],
) -> tuple[dict[str, Any], dict[str, Any]]:
    bag = episode_dir / "bag"
    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)

    full_future_count = 0
    source_pair_failure_count = 0
    k0_vectors: list[tuple[float, float]] = []
    k0_truths: list[tuple[float, float]] = []
    k0_shared_count = 0
    vectors = {key: [] for key in candidate_sources}
    truths = {key: [] for key in candidate_sources}
    timed = {key: [] for key in candidate_sources}
    available = {key: 0 for key in candidate_sources}
    future_usage = {key: 0 for key in candidate_sources}
    shared = {key: 0 for key in candidate_sources}

    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        actual_future = future_deck_acceleration(physical_deck, sample.time_s)
        if actual_future is None:
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        if not bool(
            solve_xy_feasibility(sample, previous_control, actual_future, INNER_CONSERVATIVE)[
                "feasible"
            ]
        ):
            continue
        full_future_count += 1
        selection = select_causal_source(
            trajectories,
            production_sources,
            sample.time_s,
            record.value("query_time_s"),
        )
        if (
            selection is None
            or selection.source.kf_acceleration_ned_mps2 is None
            or selection.source.sample_time_s is None
        ):
            source_pair_failure_count += 1
            continue
        truth = truth_acceleration_xy(physical_deck, sample.time_s)
        if truth is None:
            source_pair_failure_count += 1
            continue
        k0 = (
            float(selection.source.kf_acceleration_ned_mps2[0]),
            float(selection.source.kf_acceleration_ned_mps2[1]),
        )
        k0_vectors.append(k0)
        k0_truths.append(truth)
        if solve_xy_shared_feasibility(
            sample, previous_control, actual_future, [k0] * HORIZON_STEPS
        ):
            k0_shared_count += 1

        query_time_s = record.value("query_time_s")
        for key, sources in candidate_sources.items():
            source = sources.get(selection.trajectory_index)
            if (
                source is None
                or not source.valid
                or source.sample_time_s is None
                or source.acceleration_ned_mps2 is None
            ):
                continue
            if source.sample_time_s > query_time_s + TIME_TOLERANCE_S:
                future_usage[key] += 1
                continue
            candidate = (
                float(source.acceleration_ned_mps2[0]),
                float(source.acceleration_ned_mps2[1]),
            )
            if not all(math.isfinite(value) for value in candidate):
                continue
            available[key] += 1
            vectors[key].append(candidate)
            truths[key].append(truth)
            timed[key].append((float(sample.time_s), candidate))
            if solve_xy_shared_feasibility(
                sample, previous_control, actual_future, [candidate] * HORIZON_STEPS
            ):
                shared[key] += 1

    k0_metrics = alignment_metrics(k0_vectors, k0_truths)
    k0_rmse = k0_metrics["vector_error_mps2"]["rmse"]
    minimum_shared_count = math.ceil(MIN_SHARED_MULTIPLIER * k0_shared_count - 1.0e-12)

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        return truth_acceleration_xy(physical_deck, time_s)

    results: dict[str, Any] = {}
    for key in candidate_sources:
        current = alignment_metrics(vectors[key], truths[key])
        profile = build_lag_profile(timed[key], truth_lookup, LAG_GRID_S)
        lag = best_lag(profile) if timed[key] else None
        candidate_rmse = current["vector_error_mps2"]["rmse"]
        ratio = (
            float(candidate_rmse) / float(k0_rmse)
            if candidate_rmse is not None and k0_rmse is not None and float(k0_rmse) > 0.0
            else None
        )
        result = {
            "replay": candidate_replay_diag[key],
            "availability_count": available[key],
            "availability_fraction": available[key] / full_future_count if full_future_count else 0.0,
            "future_source_usage_count": future_usage[key],
            "current_acceleration": current,
            "current_rmse_to_k0_ratio": ratio,
            "lag_profile": {format(lag_s, ".2f"): value for lag_s, value in profile.items()},
            "best_lag_s": lag,
            "current_zoh_shared_feasible_count": shared[key],
            "minimum_required_shared_count": minimum_shared_count,
        }
        result["material_recovery_pass"] = material_recovery(result, minimum_shared_count)
        results[key] = result

    baseline = {
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_pair_failure_count": source_pair_failure_count,
        "k0_current_acceleration": k0_metrics,
        "expected_k0_current_rmse_mps2": EXPECTED_K0_RMSE[episode_dir.name],
        "k0_current_zoh_shared_feasible_count": k0_shared_count,
        "expected_k0_current_zoh_shared_feasible_count": EXPECTED_K0_SHARED[episode_dir.name],
    }
    return baseline, results


def cross_stage_provenance_pass(episode: dict[str, Any]) -> bool:
    expected = EXPECTED_CROSS_STAGE[episode["episode"]]
    for key in ("o1", "o2"):
        candidate = episode["candidates"][key]
        rmse = candidate["current_acceleration"]["vector_error_mps2"]["rmse"]
        lag = candidate["best_lag_s"]
        shared = candidate["current_zoh_shared_feasible_count"]
        if (
            rmse is None
            or abs(float(rmse) - float(expected[f"{key}_rmse"])) > BASELINE_TOLERANCE
            or lag is None
            or abs(float(lag) - float(expected[f"{key}_lag"])) > TIME_TOLERANCE_S
            or int(shared) != int(expected[f"{key}_shared"])
        ):
            return False
    return True


def provenance_pass(episode: dict[str, Any]) -> bool:
    baseline = episode["baseline"]
    k0_rmse = baseline["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    position = episode["ideal_position_provenance"]
    velocity = episode["ideal_uav_velocity_provenance"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and bool(episode["python_ca_vs_cpp_k0"]["pass"])
        and int(baseline["full_future_inner_count"])
        == int(baseline["expected_full_future_inner_count"])
        and int(baseline["source_pair_failure_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(baseline["expected_k0_current_rmse_mps2"]))
        <= BASELINE_TOLERANCE
        and int(baseline["k0_current_zoh_shared_feasible_count"])
        == int(baseline["expected_k0_current_zoh_shared_feasible_count"])
        and float(position["coverage"]) >= 1.0 - 1.0e-12
        and int(position["missing_input_count"]) == 0
        and float(velocity["coverage"]) >= 1.0 - 1.0e-12
        and int(velocity["missing_input_count"]) == 0
        and int(episode["displacement_consistency"]["invalid_interval_count"]) == 0
        and cross_stage_provenance_pass(episode)
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    if all(bool(item["candidates"]["u0"]["material_recovery_pass"]) for item in episodes):
        return ORIGIN_DOMINANT
    if all(bool(item["candidates"]["u1"]["material_recovery_pass"]) for item in episodes):
        return JOINT_SUPPORTED
    if all(bool(item["candidates"]["u2"]["material_recovery_pass"]) for item in episodes):
        return HIGH_BANDWIDTH_SUPPORTED
    if all(not bool(item["candidates"]["u2"]["material_recovery_pass"]) for item in episodes):
        return PATH_NOT_SUFFICIENT
    return MIXED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    exact_config = replace(config, measurement_horizontal_std_m=EXACT_HORIZONTAL_STD_M)
    recorded_inputs = parse_input_records(replay_input)

    recorded_sources, recorded_diag = replay_ca_sources(
        replay_input, statuses, config, replacements=None
    )
    ca_comparison = compare_ca_to_production(recorded_sources, production_sources)

    physical_deck, physical_uav = load_physical_truth(bag)
    ideal_position_inputs, position_diag = build_ideal_inputs(
        recorded_inputs, physical_deck, physical_uav
    )
    ideal_velocity_inputs, velocity_diag = build_ideal_uav_velocity_inputs(
        recorded_inputs, physical_uav
    )
    u0_inputs = compose_replacements(recorded_inputs, None, ideal_velocity_inputs)
    u1_inputs = compose_replacements(recorded_inputs, ideal_position_inputs, ideal_velocity_inputs)

    candidate_definitions = {
        "o1": (config, ideal_position_inputs),
        "o2": (exact_config, ideal_position_inputs),
        "u0": (config, u0_inputs),
        "u1": (config, u1_inputs),
        "u2": (exact_config, u1_inputs),
    }
    candidate_sources: dict[str, dict[int, CandidateSource]] = {}
    candidate_diag: dict[str, dict[str, Any]] = {}
    for key, (candidate_config, replacements) in candidate_definitions.items():
        sources, diagnostics = replay_ca_sources(
            replay_input, statuses, candidate_config, replacements=replacements
        )
        candidate_sources[key] = sources
        candidate_diag[key] = diagnostics

    baseline, candidate_results = score_candidate_set(
        episode_dir,
        production_sources,
        candidate_sources,
        candidate_diag,
        replay_inputs,
        physical_deck,
    )
    displacement_diag = displacement_consistency_diagnostics(
        recorded_inputs,
        statuses,
        physical_deck,
        physical_uav,
        ideal_velocity_inputs,
    )

    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "python_ca_recorded_input_replay": recorded_diag,
        "python_ca_vs_cpp_k0": ca_comparison,
        "ideal_position_provenance": position_diag,
        "ideal_uav_velocity_provenance": velocity_diag,
        "displacement_consistency": displacement_diag,
        "baseline": baseline,
        "candidates": candidate_results,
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
    provenance_ok = all(provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    result = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": (
            "offline same-sample relative-position/UAV-velocity oracle and scoring only; never runtime/control"
        ),
        "oracle_candidates": {
            "U0": "recorded horizontal relative position + ideal horizontal UAV velocity + production R",
            "U1": "ideal horizontal relative position + ideal horizontal UAV velocity + production R",
            "U2": (
                "ideal horizontal relative position + ideal horizontal UAV velocity + "
                f"offline horizontal measurement std={EXACT_HORIZONTAL_STD_M:g} m"
            ),
        },
        "gate": {
            "minimum_availability": MIN_AVAILABILITY,
            "maximum_current_rmse_to_k0_ratio": MAX_CURRENT_RMSE_RATIO,
            "maximum_best_lag_s": MAX_BEST_LAG_S,
            "minimum_shared_multiplier_vs_k0": MIN_SHARED_MULTIPLIER,
            "lag_grid_s": list(LAG_GRID_S),
            "provenance_pass": provenance_ok,
        },
        "episodes": episodes,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    if conclusion in (ORIGIN_DOMINANT, JOINT_SUPPORTED, HIGH_BANDWIDTH_SUPPORTED):
        return 0
    if conclusion == PATH_NOT_SUFFICIENT:
        return 2
    if conclusion == MIXED:
        return 3
    return 4


if __name__ == "__main__":
    raise SystemExit(main())
