#!/usr/bin/env python3
"""Qualify causal fixed-lag/OOS raw GNSS velocity updates in the DeckMotion CA replay."""
from __future__ import annotations

import argparse
import bisect
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_deck_motion_acceleration_source_architecture import summary
from diagnose_deck_motion_ideal_deck_velocity_observation_information import (
    VELOCITY_STD_REALISTIC_MPS,
    VelocityObservedCAReplay,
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
    InputRecord,
    parse_input_records,
)
from diagnose_deck_motion_raw_gnss_velocity_source import (
    RawGnssVelocity,
    build_causal_gnss_observations,
    load_raw_gnss_velocity,
    raw_gnss_source_diagnostics,
    replay_raw_gnss_observed_ca_sources,
    wall_to_ros_mapping,
)
from diagnose_deck_motion_singer_acceleration_model import (
    CandidateSource,
    SingerConfig,
    load_singer_config,
    run_production_replay,
)
from diagnose_deck_motion_uav_origin_input_consistency import score_candidate_set
from dynamic_physical_truth import load_physical_truth

TIME_TOLERANCE_S = 1.0e-9
MIN_CAUSAL_AVAILABILITY = 0.95

SUPPORTED = "DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN"
NOT_SUPPORTED = "DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED"
MIXED = "DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_MIXED"
PROVENANCE_FAILURE = "DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_PROVENANCE_FAILURE"

EXPECTED = {
    "combined_s1_control": {
        "v0_rmse": 0.082527282,
        "v0_lag": 0.15,
        "v0_shared": 63,
        "g0_rmse": 0.15736929533124497,
        "g0_lag": 0.25,
        "g0_shared": 51,
    },
    "rigid_body_motion_s1_control": {
        "v0_rmse": 0.085869357,
        "v0_lag": 0.15,
        "v0_shared": 54,
        "g0_rmse": 0.16745479786483008,
        "g0_lag": 0.30,
        "g0_shared": 46,
    },
}

ACCEPTED_STATUSES = frozenset((STATUS_INITIALIZED, STATUS_UPDATED, STATUS_REINITIALIZED))


@dataclass(frozen=True)
class PredictQuery:
    source_index: int
    accepted_input_index: int | None


class OosVelocityObservedCAReplay(VelocityObservedCAReplay):
    """CA replay that separates state time from accepted-visual origin-compensation time."""

    def __init__(self, config: SingerConfig) -> None:
        super().__init__(config)
        self.last_visual_sample_time_s: float | None = None
        self.previous_visual_uav_velocity = np.zeros(3, dtype=float)
        self.oos_velocity_update_count = 0
        self.preinitialization_velocity_skip_count = 0

    def initialize(self, record: InputRecord, reinitialized: bool = False) -> None:
        super().initialize(record, reinitialized=reinitialized)
        self.last_visual_sample_time_s = float(record.sample_time_s)
        self.previous_visual_uav_velocity = np.asarray(record.uav_velocity_ned_mps, dtype=float)

    def propagate_to(self, time_s: float) -> None:
        if not self.initialized:
            raise RuntimeError("OOS propagation before initialization")
        if not math.isfinite(time_s):
            raise ValueError("OOS propagation time must be finite")
        dt_s = float(time_s) - self.state_time_s
        if dt_s < -TIME_TOLERANCE_S:
            raise RuntimeError("OOS event time moved backwards")
        if dt_s <= TIME_TOLERANCE_S:
            self.state_time_s = max(self.state_time_s, float(time_s))
            return
        remaining = dt_s
        while remaining > 1.0e-15:
            step = min(remaining, self.config.maximum_sample_dt_s)
            self.propagate_substep(step)
            remaining = max(0.0, remaining - step)
        self.state_time_s = float(time_s)

    def apply_updated_measurement(self, record: InputRecord) -> None:
        if not self.initialized or self.last_visual_sample_time_s is None:
            raise RuntimeError("OOS visual update before initialization")
        visual_dt_s = float(record.sample_time_s) - self.last_visual_sample_time_s
        if not math.isfinite(visual_dt_s) or visual_dt_s <= 0.0:
            raise RuntimeError("OOS visual interval must be positive")

        self.propagate_to(float(record.sample_time_s))
        current_uav_velocity = np.asarray(record.uav_velocity_ned_mps, dtype=float)
        uav_displacement = 0.5 * (
            self.previous_visual_uav_velocity + current_uav_velocity
        ) * visual_dt_s
        self.state[:3] -= uav_displacement

        h = np.zeros((3, 9), dtype=float)
        h[:, :3] = np.eye(3, dtype=float)
        measurement_covariance = np.diag(
            [
                self.config.measurement_horizontal_std_m**2,
                self.config.measurement_horizontal_std_m**2,
                self.config.measurement_vertical_std_m**2,
            ]
        )
        measurement = np.asarray(record.position_ned_m, dtype=float)
        innovation = measurement - h @ self.state
        innovation_covariance = h @ self.covariance @ h.T + measurement_covariance
        try:
            normalized = np.linalg.solve(innovation_covariance, innovation)
            gain = self.covariance @ h.T @ np.linalg.solve(
                innovation_covariance, np.eye(3, dtype=float)
            )
        except np.linalg.LinAlgError as exc:
            raise RuntimeError("OOS position covariance solve failed") from exc
        nis = float(innovation @ normalized)
        if not math.isfinite(nis) or not np.isfinite(gain).all():
            self.nonfinite_count += 1
            raise RuntimeError("nonfinite OOS position update")
        self.nis_values.append(nis)
        self.state = self.state + gain @ innovation
        identity = np.eye(9, dtype=float)
        correction = identity - gain @ h
        self.covariance = (
            correction @ self.covariance @ correction.T
            + gain @ measurement_covariance @ gain.T
        )
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        if not np.isfinite(self.state).all() or not np.isfinite(self.covariance).all():
            self.nonfinite_count += 1
            raise RuntimeError("nonfinite OOS visual posterior")

        self.previous_uav_velocity = current_uav_velocity
        self.previous_visual_uav_velocity = current_uav_velocity
        self.last_visual_sample_time_s = float(record.sample_time_s)
        self.updated_count += 1

    def apply_oos_horizontal_velocity(
        self, time_s: float, velocity_xy_mps: tuple[float, float]
    ) -> bool:
        if not self.initialized:
            self.preinitialization_velocity_skip_count += 1
            return False
        self.propagate_to(time_s)
        self.apply_horizontal_velocity_measurement(
            velocity_xy_mps, VELOCITY_STD_REALISTIC_MPS
        )
        self.oos_velocity_update_count += 1
        return True


def build_predict_queries(replay_input: str, statuses: Sequence[tuple[float, int]]) -> list[PredictQuery]:
    queries: list[PredictQuery] = []
    input_index = 0
    latest_accepted: int | None = None
    for line in replay_input.splitlines():
        if line.startswith("INPUT "):
            if input_index >= len(statuses):
                raise RuntimeError("INPUT/status count overflow while building OOS queries")
            if statuses[input_index][1] in ACCEPTED_STATUSES:
                latest_accepted = input_index
            input_index += 1
        elif line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            queries.append(PredictQuery(int(fields[1]), latest_accepted))
    if input_index != len(statuses):
        raise RuntimeError("INPUT/status count mismatch while building OOS queries")
    if len({item.source_index for item in queries}) != len(queries):
        raise RuntimeError("duplicate OOS PREDICT source index")
    return queries


def released_gnss_count(records: Sequence[RawGnssVelocity], boundary_bag_time_s: float) -> int:
    bag_times = [item.bag_time_s for item in records]
    return bisect.bisect_right(bag_times, boundary_bag_time_s + TIME_TOLERANCE_S)


def replay_oos_to_accepted_input(
    recorded_inputs: Sequence[InputRecord],
    statuses: Sequence[tuple[float, int]],
    estimator_inputs: Sequence[Any],
    gnss_records: Sequence[RawGnssVelocity],
    accepted_input_index: int,
    config: SingerConfig,
) -> tuple[CandidateSource, dict[str, Any]]:
    if accepted_input_index < 0 or accepted_input_index >= len(recorded_inputs):
        raise IndexError("invalid accepted input index")
    if statuses[accepted_input_index][1] not in ACCEPTED_STATUSES:
        raise ValueError("OOS replay boundary must be an accepted visual input")

    boundary_bag_time_s = float(estimator_inputs[accepted_input_index].bag_time_s)
    boundary_sample_time_s = float(recorded_inputs[accepted_input_index].sample_time_s)
    gnss_count = released_gnss_count(gnss_records, boundary_bag_time_s)

    # Only measurements that both have arrived and belong to the causal sample-time past
    # may participate in this historical replay.
    available_gnss = [
        item for item in gnss_records[:gnss_count]
        if item.header_time_s <= boundary_sample_time_s + TIME_TOLERANCE_S
    ]
    future_release_count = sum(
        1 for item in available_gnss if item.bag_time_s > boundary_bag_time_s + TIME_TOLERANCE_S
    )
    future_sample_count = sum(
        1 for item in available_gnss if item.header_time_s > boundary_sample_time_s + TIME_TOLERANCE_S
    )

    events: list[tuple[float, int, int]] = []
    for index in range(accepted_input_index + 1):
        events.append((float(recorded_inputs[index].sample_time_s), 0, index))
    for item in available_gnss:
        events.append((float(item.header_time_s), 1, item.index))
    events.sort(key=lambda value: (value[0], value[1], value[2]))

    replay = OosVelocityObservedCAReplay(config)
    used_gnss: list[int] = []
    replay_failure_count = 0
    for _event_time, modality, identity in events:
        try:
            if modality == 0:
                replay.process(recorded_inputs[identity], statuses[identity][1])
            else:
                item = gnss_records[identity]
                if replay.apply_oos_horizontal_velocity(
                    item.header_time_s, (item.north_mps, item.east_mps)
                ):
                    used_gnss.append(identity)
        except (RuntimeError, ValueError, np.linalg.LinAlgError):
            replay_failure_count += 1
            break

    duplicate_identity_count = len(used_gnss) - len(set(used_gnss))
    valid = bool(
        replay_failure_count == 0
        and replay.initialized
        and replay.last_visual_sample_time_s is not None
        and abs(replay.last_visual_sample_time_s - boundary_sample_time_s) <= TIME_TOLERANCE_S
        and abs(replay.state_time_s - boundary_sample_time_s) <= TIME_TOLERANCE_S
        and duplicate_identity_count == 0
        and future_release_count == 0
        and future_sample_count == 0
        and replay.nonfinite_count == 0
        and replay.velocity_nonfinite_count == 0
    )
    source = replay.source(-1) if valid else CandidateSource(-1, False, None, None)
    history_span_s = (
        boundary_sample_time_s - float(recorded_inputs[0].sample_time_s)
        if recorded_inputs else 0.0
    )
    newest_gnss_age_s = (
        boundary_sample_time_s - available_gnss[-1].header_time_s
        if available_gnss else None
    )
    return source, {
        "boundary_input_index": accepted_input_index,
        "boundary_sample_time_s": boundary_sample_time_s,
        "released_gnss_count": gnss_count,
        "eligible_gnss_count": len(available_gnss),
        "velocity_updates_used": len(used_gnss),
        "duplicate_gnss_identity_count": duplicate_identity_count,
        "preinitialization_velocity_skip_count": replay.preinitialization_velocity_skip_count,
        "future_release_usage_count": future_release_count,
        "future_sample_usage_count": future_sample_count,
        "replay_failure_count": replay_failure_count,
        "nonfinite_count": replay.nonfinite_count + replay.velocity_nonfinite_count,
        "history_span_s": history_span_s,
        "newest_gnss_sample_age_s": newest_gnss_age_s,
    }


def replay_fixed_lag_oos_sources(
    replay_input: str,
    statuses: Sequence[tuple[float, int]],
    estimator_inputs: Sequence[Any],
    gnss_records: Sequence[RawGnssVelocity],
    config: SingerConfig,
) -> tuple[dict[int, CandidateSource], dict[str, Any]]:
    recorded_inputs = parse_input_records(replay_input)
    if len(recorded_inputs) != len(statuses) or len(recorded_inputs) != len(estimator_inputs):
        raise RuntimeError("OOS INPUT/status/provenance count mismatch")
    queries = build_predict_queries(replay_input, statuses)
    sources: dict[int, CandidateSource] = {}
    update_counts: list[float] = []
    history_spans: list[float] = []
    gnss_ages: list[float] = []
    replay_times_ms: list[float] = []
    future_release_usage_count = 0
    future_sample_usage_count = 0
    duplicate_identity_count = 0
    replay_failure_count = 0
    nonfinite_count = 0
    unavailable_count = 0

    cache: dict[int, tuple[CandidateSource, dict[str, Any]]] = {}
    for query in queries:
        if query.accepted_input_index is None:
            sources[query.source_index] = CandidateSource(query.source_index, False, None, None)
            unavailable_count += 1
            continue
        accepted_index = query.accepted_input_index
        if accepted_index not in cache:
            start = time.perf_counter()
            candidate, diagnostics = replay_oos_to_accepted_input(
                recorded_inputs,
                statuses,
                estimator_inputs,
                gnss_records,
                accepted_index,
                config,
            )
            replay_times_ms.append((time.perf_counter() - start) * 1000.0)
            cache[accepted_index] = (candidate, diagnostics)
        candidate, diagnostics = cache[accepted_index]
        if candidate.valid:
            sources[query.source_index] = CandidateSource(
                query.source_index,
                True,
                candidate.sample_time_s,
                candidate.acceleration_ned_mps2,
            )
        else:
            sources[query.source_index] = CandidateSource(query.source_index, False, None, None)
            unavailable_count += 1
        update_counts.append(float(diagnostics["velocity_updates_used"]))
        history_spans.append(float(diagnostics["history_span_s"]))
        if diagnostics["newest_gnss_sample_age_s"] is not None:
            gnss_ages.append(float(diagnostics["newest_gnss_sample_age_s"]))
        future_release_usage_count += int(diagnostics["future_release_usage_count"])
        future_sample_usage_count += int(diagnostics["future_sample_usage_count"])
        duplicate_identity_count += int(diagnostics["duplicate_gnss_identity_count"])
        replay_failure_count += int(diagnostics["replay_failure_count"])
        nonfinite_count += int(diagnostics["nonfinite_count"])

    return sources, {
        "source_record_count": len(sources),
        "predict_query_count": len(queries),
        "unique_accepted_boundary_count": len(cache),
        "unavailable_source_count": unavailable_count,
        "velocity_updates_used_per_query": summary(update_counts),
        "history_span_s": summary(history_spans),
        "newest_gnss_sample_age_s": summary(gnss_ages),
        "offline_replay_compute_ms": summary(replay_times_ms),
        "future_release_usage_count": future_release_usage_count,
        "future_sample_usage_count": future_sample_usage_count,
        "duplicate_gnss_identity_count": duplicate_identity_count,
        "replay_failure_count": replay_failure_count,
        "nonfinite_count": nonfinite_count,
    }


def cross_stage_pass(episode: dict[str, Any]) -> bool:
    expected = EXPECTED[episode["episode"]]
    for key in ("v0", "g0"):
        candidate = episode[f"cross_stage_{key}"]
        rmse = candidate["current_acceleration"]["vector_error_mps2"]["rmse"]
        lag = candidate["best_lag_s"]
        shared = candidate["current_zoh_shared_feasible_count"]
        if (
            rmse is None
            or abs(float(rmse) - float(expected[f"{key}_rmse"])) > 1.0e-8
            or lag is None
            or abs(float(lag) - float(expected[f"{key}_lag"])) > TIME_TOLERANCE_S
            or int(shared) != int(expected[f"{key}_shared"])
        ):
            return False
    return True


def episode_provenance_pass(episode: dict[str, Any]) -> bool:
    baseline = episode["baseline"]
    k0_rmse = baseline["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    raw = episode["raw_gnss_source"]
    oos = episode["oos_replay"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and episode["python_ca_vs_cpp_k0"]["pass"]
        and int(baseline["full_future_inner_count"]) == int(baseline["expected_full_future_inner_count"])
        and int(baseline["source_pair_failure_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(baseline["expected_k0_current_rmse_mps2"])) <= BASELINE_TOLERANCE
        and int(baseline["k0_current_zoh_shared_feasible_count"])
        == int(baseline["expected_k0_current_zoh_shared_feasible_count"])
        and cross_stage_pass(episode)
        and raw["vector_error_mps"]["rmse"] is not None
        and abs(float(raw["vector_error_mps"]["rmse"])) <= 1.0e-12
        and int(oos["future_release_usage_count"]) == 0
        and int(oos["future_sample_usage_count"]) == 0
        and int(oos["duplicate_gnss_identity_count"]) == 0
        and int(oos["replay_failure_count"]) == 0
        and int(oos["nonfinite_count"]) == 0
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    support = [
        bool(item["oos0"]["material_recovery_pass"])
        and float(item["oos0"]["availability_fraction"]) >= MIN_CAUSAL_AVAILABILITY - 1.0e-12
        and int(item["oos_replay"]["future_release_usage_count"]) == 0
        and int(item["oos_replay"]["future_sample_usage_count"]) == 0
        and int(item["oos_replay"]["replay_failure_count"]) == 0
        for item in episodes
    ]
    if support == [True, True]:
        return SUPPORTED
    if support == [False, False]:
        return NOT_SUPPORTED
    return MIXED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    recorded_inputs = parse_input_records(replay_input)
    estimator_inputs = replay_inputs["estimator_inputs"]
    if len(recorded_inputs) != len(estimator_inputs):
        raise RuntimeError("OOS recorded/provenance INPUT count mismatch")

    recorded_sources, _ = replay_ca_sources(replay_input, statuses, config, replacements=None)
    ca_comparison = compare_ca_to_production(recorded_sources, production_sources)

    physical_deck, _physical_uav = load_physical_truth(episode_dir / "bag")
    ideal_observations, _ = build_ideal_deck_velocity_observations(recorded_inputs, physical_deck)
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

    oos_sources, oos_diag = replay_fixed_lag_oos_sources(
        replay_input,
        statuses,
        estimator_inputs,
        raw_gnss,
        config,
    )

    all_sources = {"v0": v0_sources, "g0": g0_sources, "oos0": oos_sources}
    all_diag = {"v0": v0_diag, "g0": g0_diag, "oos0": oos_diag}
    baseline, scored = score_candidate_set(
        episode_dir,
        production_sources,
        all_sources,
        all_diag,
        replay_inputs,
        physical_deck,
    )

    return {
        "episode": episode_dir.name,
        "bag": str(episode_dir / "bag"),
        "replay_equivalence": replay_equivalence,
        "python_ca_vs_cpp_k0": ca_comparison,
        "wall_to_ros_mapping": mapping,
        "raw_gnss_source": raw_diagnostics,
        "causal_gnss_selection": selection_diag,
        "baseline": baseline,
        "cross_stage_v0": scored["v0"],
        "cross_stage_g0": scored["g0"],
        "oos_replay": oos_diag,
        "oos0": scored["oos0"],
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
        "ground_truth_usage": "offline source and acceleration scoring only",
        "candidate": "causal fixed-lag/OOS 5 Hz GNSS horizontal velocity update in DeckMotion CA replay",
        "velocity_observation_std_mps": VELOCITY_STD_REALISTIC_MPS,
        "gate": {
            "minimum_availability": MIN_CAUSAL_AVAILABILITY,
            "material_recovery": "same frozen V0/G0 acceleration RMSE/lag/shared gate",
            "provenance_pass": provenance_ok,
        },
        "episodes": episodes,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    if conclusion == SUPPORTED:
        return 0
    if conclusion == NOT_SUPPORTED:
        return 2
    if conclusion == MIXED:
        return 3
    return 4


if __name__ == "__main__":
    raise SystemExit(main())
