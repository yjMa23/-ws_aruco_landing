#!/usr/bin/env python3
"""Qualify raw deck GNSS velocity as a causal DeckMotion CA velocity observation."""
from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from diagnose_deck_motion_acceleration_source_architecture import summary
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
from diagnose_deck_motion_position_innovation_acceleration_information import (
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_UPDATED,
    parse_input_records,
)
from diagnose_deck_motion_singer_acceleration_model import (
    CandidateSource,
    load_singer_config,
    run_production_replay,
)
from diagnose_deck_motion_uav_origin_input_consistency import (
    score_candidate_set,
    header_velocity_xy_samples,
    interpolate_header_velocity_xy,
)
from diagnose_deck_motion_ideal_deck_velocity_observation_information import (
    VelocityObservedCAReplay,
)
from dynamic_physical_truth import load_physical_truth
from evaluate_deck_motion_shadow import load_ros_modules, stamp_seconds

GNSS_TOPIC = "/deck/gps/velocity"
TIME_TOLERANCE_S = 1.0e-9
MAX_WALL_TO_ROS_OFFSET_SPAN_S = 0.01
MIN_SOURCE_RMSE_QUALITY_MPS = 0.15
MAX_SOURCE_P95_QUALITY_MPS = 0.25
MIN_CAUSAL_AVAILABILITY = 0.95

SUPPORTED = "RAW_GNSS_VELOCITY_OBSERVATION_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN"
VALUE_INSUFFICIENT = "RAW_GNSS_VELOCITY_VALUE_QUALITY_INSUFFICIENT"
TIMING_INSUFFICIENT = "RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT"
MIXED = "RAW_GNSS_VELOCITY_SOURCE_MIXED"
PROVENANCE_FAILURE = "RAW_GNSS_VELOCITY_SOURCE_PROVENANCE_FAILURE"

EXPECTED_V0 = {
    "combined_s1_control": {"rmse": 0.082527282, "lag": 0.15, "shared": 63},
    "rigid_body_motion_s1_control": {"rmse": 0.085869357, "lag": 0.15, "shared": 54},
}


@dataclass(frozen=True)
class RawGnssVelocity:
    index: int
    bag_time_s: float
    header_time_s: float
    north_mps: float
    east_mps: float


@dataclass(frozen=True)
class SelectedGnssObservation:
    gnss_index: int
    velocity_xy_mps: tuple[float, float]
    source_sample_age_s: float
    release_age_s: float


def load_raw_gnss_velocity(bag: Path) -> list[RawGnssVelocity]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if GNSS_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {GNSS_TOPIC}")
    message_type = get_message(topic_types[GNSS_TOPIC])
    output: list[RawGnssVelocity] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != GNSS_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        values = (
            timestamp_ns * 1.0e-9,
            stamp_seconds(message.header.stamp),
            float(message.twist.linear.y),
            float(message.twist.linear.x),
        )
        if not all(math.isfinite(value) for value in values):
            continue
        output.append(
            RawGnssVelocity(
                index=len(output),
                bag_time_s=values[0],
                header_time_s=values[1],
                north_mps=values[2],
                east_mps=values[3],
            )
        )
    output.sort(key=lambda item: item.bag_time_s)
    if not output:
        raise RuntimeError(f"{bag}: no finite raw GNSS velocity records")
    return [
        RawGnssVelocity(index=i, bag_time_s=item.bag_time_s, header_time_s=item.header_time_s,
                        north_mps=item.north_mps, east_mps=item.east_mps)
        for i, item in enumerate(output)
    ]


def wall_to_ros_mapping(estimator_inputs: Sequence[Any]) -> dict[str, Any]:
    offsets = [
        float(item.bag_time_s) - float(item.callback_receipt_time_s)
        for item in estimator_inputs
        if math.isfinite(float(item.bag_time_s)) and math.isfinite(float(item.callback_receipt_time_s))
    ]
    if not offsets:
        raise RuntimeError("no estimator input offsets for wall-to-ROS mapping")
    span = max(offsets) - min(offsets)
    return {
        "count": len(offsets),
        "median_offset_s": statistics.median(offsets),
        "minimum_offset_s": min(offsets),
        "maximum_offset_s": max(offsets),
        "span_s": span,
        "pass": span <= MAX_WALL_TO_ROS_OFFSET_SPAN_S + 1.0e-12,
    }


def nearest_causal_gnss(records: Sequence[RawGnssVelocity], visual_bag_time_s: float) -> RawGnssVelocity | None:
    if not records or not math.isfinite(visual_bag_time_s):
        return None
    times = [item.bag_time_s for item in records]
    index = bisect.bisect_right(times, visual_bag_time_s) - 1
    return records[index] if index >= 0 else None


def build_causal_gnss_observations(
    recorded_inputs: Sequence[Any],
    estimator_inputs: Sequence[Any],
    gnss_records: Sequence[RawGnssVelocity],
    median_wall_to_ros_offset_s: float,
) -> tuple[dict[int, SelectedGnssObservation], dict[str, Any]]:
    if len(recorded_inputs) != len(estimator_inputs):
        raise RuntimeError(
            f"recorded/provenance input count mismatch: {len(recorded_inputs)} vs {len(estimator_inputs)}"
        )
    selected: dict[int, SelectedGnssObservation] = {}
    source_ages: list[float] = []
    release_ages: list[float] = []
    future_count = 0
    missing_count = 0
    repeated_selection_count = 0
    previous_selected_index: int | None = None
    for record, provenance in zip(recorded_inputs, estimator_inputs):
        gnss = nearest_causal_gnss(gnss_records, float(provenance.bag_time_s))
        if gnss is None:
            missing_count += 1
            continue
        if gnss.bag_time_s > float(provenance.bag_time_s) + TIME_TOLERANCE_S:
            future_count += 1
            continue
        release_ros_time_s = gnss.bag_time_s - median_wall_to_ros_offset_s
        sample_age_s = float(record.sample_time_s) - gnss.header_time_s
        release_age_s = float(provenance.callback_receipt_time_s) - release_ros_time_s
        if not all(math.isfinite(value) for value in (sample_age_s, release_age_s)):
            missing_count += 1
            continue
        selected[record.index] = SelectedGnssObservation(
            gnss_index=gnss.index,
            velocity_xy_mps=(gnss.north_mps, gnss.east_mps),
            source_sample_age_s=sample_age_s,
            release_age_s=release_age_s,
        )
        source_ages.append(sample_age_s)
        release_ages.append(release_age_s)
        if previous_selected_index == gnss.index:
            repeated_selection_count += 1
        previous_selected_index = gnss.index
    return selected, {
        "recorded_input_count": len(recorded_inputs),
        "selected_input_count": len(selected),
        "availability_fraction": len(selected) / len(recorded_inputs) if recorded_inputs else 0.0,
        "missing_input_count": missing_count,
        "future_receipt_usage_count": future_count,
        "repeated_selection_count": repeated_selection_count,
        "sample_age_s": summary(source_ages),
        "release_age_s": summary(release_ages),
    }


def raw_gnss_source_diagnostics(
    records: Sequence[RawGnssVelocity],
    physical_deck: Sequence[Any],
    median_wall_to_ros_offset_s: float,
) -> dict[str, Any]:
    truth_samples = header_velocity_xy_samples(physical_deck)
    errors: list[float] = []
    bias_n: list[float] = []
    bias_e: list[float] = []
    release_latency: list[float] = []
    missing_truth = 0
    for item in records:
        truth = interpolate_header_velocity_xy(truth_samples, item.header_time_s)
        if truth is None:
            missing_truth += 1
            continue
        dn = item.north_mps - truth[0]
        de = item.east_mps - truth[1]
        errors.append(math.hypot(dn, de))
        bias_n.append(dn)
        bias_e.append(de)
        release_latency.append(
            (item.bag_time_s - median_wall_to_ros_offset_s) - item.header_time_s
        )
    error_summary = summary(errors)
    value_quality_pass = bool(
        error_summary["rmse"] is not None
        and error_summary["p95"] is not None
        and float(error_summary["rmse"]) <= MIN_SOURCE_RMSE_QUALITY_MPS + 1.0e-12
        and float(error_summary["p95"]) <= MAX_SOURCE_P95_QUALITY_MPS + 1.0e-12
    )
    return {
        "record_count": len(records),
        "paired_truth_count": len(errors),
        "missing_truth_count": missing_truth,
        "vector_error_mps": error_summary,
        "signed_bias_n_mps": sum(bias_n) / len(bias_n) if bias_n else None,
        "signed_bias_e_mps": sum(bias_e) / len(bias_e) if bias_e else None,
        "release_latency_s": summary(release_latency),
        "value_quality_pass": value_quality_pass,
    }


def replay_raw_gnss_observed_ca_sources(
    replay_input: str,
    statuses: Sequence[tuple[float, int]],
    config: Any,
    observations: dict[int, SelectedGnssObservation],
) -> tuple[dict[int, CandidateSource], dict[str, Any]]:
    recorded = parse_input_records(replay_input)
    if len(recorded) != len(statuses):
        raise RuntimeError("raw-GNSS CA INPUT/status count mismatch")
    replay = VelocityObservedCAReplay(config)
    sources: dict[int, CandidateSource] = {}
    input_index = 0
    last_used_gnss_index: int | None = None
    missing_selected_count = 0
    duplicate_suppressed_count = 0
    rejected_without_velocity_update_count = 0
    used_gnss_indices: list[int] = []
    for line in replay_input.splitlines():
        if line.startswith("INPUT "):
            record = recorded[input_index]
            status_time_s, status = statuses[input_index]
            if abs(status_time_s - record.sample_time_s) > TIME_TOLERANCE_S:
                raise RuntimeError("raw-GNSS CA status time mismatch")
            replay.process(record, status)
            if status in (STATUS_INITIALIZED, STATUS_UPDATED, STATUS_REINITIALIZED):
                observation = observations.get(record.index)
                if observation is None:
                    missing_selected_count += 1
                elif observation.gnss_index == last_used_gnss_index:
                    duplicate_suppressed_count += 1
                else:
                    replay.apply_horizontal_velocity_measurement(
                        observation.velocity_xy_mps, VELOCITY_STD_REALISTIC_MPS
                    )
                    last_used_gnss_index = observation.gnss_index
                    used_gnss_indices.append(observation.gnss_index)
            else:
                rejected_without_velocity_update_count += 1
            input_index += 1
        elif line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            index = int(fields[1])
            if index in sources:
                raise RuntimeError(f"duplicate raw-GNSS source index: {index}")
            sources[index] = replay.source(index)
    if input_index != len(recorded):
        raise RuntimeError("raw-GNSS replay did not consume all INPUT events")
    return sources, {
        "source_record_count": len(sources),
        "input_count": len(recorded),
        "velocity_update_count": replay.velocity_update_count,
        "unique_gnss_update_count": len(set(used_gnss_indices)),
        "duplicate_update_identity_count": len(used_gnss_indices) - len(set(used_gnss_indices)),
        "duplicate_suppressed_count": duplicate_suppressed_count,
        "missing_selected_observation_count": missing_selected_count,
        "rejected_input_without_velocity_update_count": rejected_without_velocity_update_count,
        "velocity_nonfinite_count": replay.velocity_nonfinite_count,
        "velocity_nis": summary(replay.velocity_nis_values),
        "position_updated_count": replay.updated_count,
        "initialized_count": replay.initialized_count,
        "reinitialized_count": replay.reinitialized_count,
        "position_rejected_count": replay.rejected_count,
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


def episode_provenance_pass(episode: dict[str, Any]) -> bool:
    baseline = episode["baseline"]
    k0_rmse = baseline["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    mapping = episode["wall_to_ros_mapping"]
    causal = episode["causal_gnss_selection"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and episode["python_ca_vs_cpp_k0"]["pass"]
        and int(baseline["full_future_inner_count"]) == int(baseline["expected_full_future_inner_count"])
        and int(baseline["source_pair_failure_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(baseline["expected_k0_current_rmse_mps2"])) <= BASELINE_TOLERANCE
        and int(baseline["k0_current_zoh_shared_feasible_count"]) == int(baseline["expected_k0_current_zoh_shared_feasible_count"])
        and bool(mapping["pass"])
        and int(causal["future_receipt_usage_count"]) == 0
        and v0_cross_stage_pass(episode)
        and int(episode["g0_replay"]["duplicate_update_identity_count"]) == 0
        and int(episode["g0_replay"]["velocity_nonfinite_count"]) == 0
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    support = [
        bool(item["g0"]["material_recovery_pass"])
        and float(item["causal_gnss_selection"]["availability_fraction"]) >= MIN_CAUSAL_AVAILABILITY - 1.0e-12
        and int(item["causal_gnss_selection"]["future_receipt_usage_count"]) == 0
        for item in episodes
    ]
    if support == [True, True]:
        return SUPPORTED
    value_pass = [bool(item["raw_gnss_source"]["value_quality_pass"]) for item in episodes]
    if value_pass == [False, False]:
        return VALUE_INSUFFICIENT
    if value_pass == [True, True] and support == [False, False]:
        return TIMING_INSUFFICIENT
    return MIXED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    recorded_inputs = parse_input_records(replay_input)
    estimator_inputs = replay_inputs["estimator_inputs"]
    if len(recorded_inputs) != len(estimator_inputs):
        raise RuntimeError("recorded INPUT / estimator provenance count mismatch")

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

    raw_gnss = load_raw_gnss_velocity(episode_dir / "bag")
    mapping = wall_to_ros_mapping(estimator_inputs)
    raw_diagnostics = raw_gnss_source_diagnostics(
        raw_gnss, physical_deck, float(mapping["median_offset_s"])
    )
    selected_observations, selection_diag = build_causal_gnss_observations(
        recorded_inputs,
        estimator_inputs,
        raw_gnss,
        float(mapping["median_offset_s"]),
    )
    g0_sources, g0_diag = replay_raw_gnss_observed_ca_sources(
        replay_input, statuses, config, selected_observations
    )

    all_sources = {"v0": v0_sources, "g0": g0_sources}
    all_diag = {"v0": v0_diag, "g0": g0_diag}
    baseline, scored = score_candidate_set(
        episode_dir,
        production_sources,
        all_sources,
        all_diag,
        replay_inputs,
        physical_deck,
    )

    source_context_pass = bool(
        raw_diagnostics["value_quality_pass"]
        and float(selection_diag["availability_fraction"]) >= MIN_CAUSAL_AVAILABILITY - 1.0e-12
        and int(selection_diag["future_receipt_usage_count"]) == 0
    )
    return {
        "episode": episode_dir.name,
        "bag": str(episode_dir / "bag"),
        "replay_equivalence": replay_equivalence,
        "python_ca_vs_cpp_k0": ca_comparison,
        "wall_to_ros_mapping": mapping,
        "raw_gnss_source": raw_diagnostics,
        "causal_gnss_selection": selection_diag,
        "source_context_pass": source_context_pass,
        "baseline": baseline,
        "cross_stage_v0": scored["v0"],
        "g0_replay": g0_diag,
        "g0": scored["g0"],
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
        "ground_truth_usage": "offline raw-source scoring and acceleration scoring only",
        "raw_source": GNSS_TOPIC,
        "velocity_observation_std_mps": VELOCITY_STD_REALISTIC_MPS,
        "source_context_gate": {
            "maximum_rmse_mps": MIN_SOURCE_RMSE_QUALITY_MPS,
            "maximum_p95_mps": MAX_SOURCE_P95_QUALITY_MPS,
            "minimum_causal_availability": MIN_CAUSAL_AVAILABILITY,
            "maximum_wall_to_ros_offset_span_s": MAX_WALL_TO_ROS_OFFSET_SPAN_S,
        },
        "gate": {
            "provenance_pass": provenance_ok,
            "material_recovery": "same frozen gate as ideal V0 stage",
        },
        "episodes": episodes,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    if conclusion == SUPPORTED:
        return 0
    if conclusion in (VALUE_INSUFFICIENT, TIMING_INSUFFICIENT):
        return 2
    if conclusion == MIXED:
        return 3
    return 4


if __name__ == "__main__":
    raise SystemExit(main())
