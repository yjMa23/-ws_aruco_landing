#!/usr/bin/env python3
"""Offline ideal deck-velocity observation information upper bound for DeckMotion K0."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_deck_motion_acceleration_source_architecture import summary
from diagnose_deck_motion_ideal_relative_position_information import (
    BASELINE_TOLERANCE,
    ConstantAccelerationTranslationReplay,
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
    MAX_BEST_LAG_S,
    MAX_CURRENT_RMSE_RATIO,
    MIN_AVAILABILITY,
    MIN_SHARED_MULTIPLIER,
    build_ideal_uav_velocity_inputs,
    compose_replacements,
    header_velocity_xy_samples,
    interpolate_header_velocity_xy,
    score_candidate_set,
)
from diagnose_deck_motion_ideal_relative_position_information import build_ideal_inputs
from dynamic_physical_truth import load_physical_truth

VELOCITY_STD_REALISTIC_MPS = 0.10
VELOCITY_STD_NEAR_EXACT_MPS = 1.0e-6
TIME_TOLERANCE_S = 1.0e-9

REALISTIC_SUPPORTED = "IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED"
JOINT_SUPPORTED = "JOINT_POSITION_ORIGIN_VELOCITY_OBSERVATION_SUPPORTED"
HIGH_QUALITY_REQUIRED = "HIGH_QUALITY_DECK_VELOCITY_OBSERVATION_REQUIRED"
PATH_NOT_SUFFICIENT = "DECK_VELOCITY_OBSERVATION_INFORMATION_PATH_NOT_SUFFICIENT"
MIXED = "DECK_VELOCITY_OBSERVATION_INFORMATION_MIXED"
PROVENANCE_FAILURE = "DECK_VELOCITY_OBSERVATION_INFORMATION_PROVENANCE_FAILURE"

EXPECTED_UAV_ORIGIN_STAGE = {
    "combined_s1_control": {
        "u1_rmse": 0.216027550,
        "u1_lag": 0.30,
        "u1_shared": 30,
        "u2_rmse": 1.129901255,
        "u2_lag": 0.00,
        "u2_shared": 58,
    },
    "rigid_body_motion_s1_control": {
        "u1_rmse": 0.200338692,
        "u1_lag": 0.30,
        "u1_shared": 34,
        "u2_rmse": 0.410982303,
        "u2_lag": 0.05,
        "u2_shared": 61,
    },
}


class VelocityObservedCAReplay(ConstantAccelerationTranslationReplay):
    """Production-semantics CA replay with an offline same-sample horizontal velocity update."""

    def __init__(self, config: Any) -> None:
        super().__init__(config)
        self.velocity_nis_values: list[float] = []
        self.velocity_update_count = 0
        self.velocity_nonfinite_count = 0

    def apply_horizontal_velocity_measurement(
        self, velocity_xy_mps: tuple[float, float], velocity_std_mps: float
    ) -> None:
        if not self.initialized:
            raise RuntimeError("velocity observation before CA initialization")
        if (
            not all(math.isfinite(value) for value in velocity_xy_mps)
            or not math.isfinite(velocity_std_mps)
            or velocity_std_mps <= 0.0
        ):
            raise ValueError("velocity observation/std must be finite and valid")
        h = np.zeros((2, 9), dtype=float)
        h[0, 3] = 1.0
        h[1, 4] = 1.0
        r = (velocity_std_mps * velocity_std_mps) * np.eye(2, dtype=float)
        measurement = np.asarray(velocity_xy_mps, dtype=float)
        innovation = measurement - h @ self.state
        s = h @ self.covariance @ h.T + r
        try:
            normalized = np.linalg.solve(s, innovation)
            gain = self.covariance @ h.T @ np.linalg.solve(s, np.eye(2, dtype=float))
        except np.linalg.LinAlgError as exc:
            raise RuntimeError("velocity observation covariance solve failed") from exc
        nis = float(innovation @ normalized)
        if not math.isfinite(nis) or not np.isfinite(gain).all():
            self.velocity_nonfinite_count += 1
            raise RuntimeError("nonfinite velocity observation update")
        self.state = self.state + gain @ innovation
        identity = np.eye(9, dtype=float)
        correction = identity - gain @ h
        self.covariance = correction @ self.covariance @ correction.T + gain @ r @ gain.T
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        if not np.isfinite(self.state).all() or not np.isfinite(self.covariance).all():
            self.velocity_nonfinite_count += 1
            raise RuntimeError("nonfinite velocity-observed CA posterior")
        self.velocity_nis_values.append(nis)
        self.velocity_update_count += 1


def build_ideal_deck_velocity_observations(
    recorded_inputs: Sequence[Any], deck_truth: Sequence[Any]
) -> tuple[dict[int, tuple[float, float]], dict[str, Any]]:
    samples = header_velocity_xy_samples(deck_truth)
    observations: dict[int, tuple[float, float]] = {}
    missing: list[int] = []
    for record in recorded_inputs:
        value = interpolate_header_velocity_xy(samples, record.sample_time_s)
        if value is None:
            missing.append(record.index)
            continue
        observations[record.index] = value
    return observations, {
        "recorded_input_count": len(recorded_inputs),
        "observation_count": len(observations),
        "coverage": len(observations) / len(recorded_inputs) if recorded_inputs else 0.0,
        "missing_input_count": len(missing),
        "first_missing_indices": missing[:10],
        "deck_truth_velocity_header_range_s": (
            [samples[0].time_s, samples[-1].time_s] if samples else None
        ),
    }


def replay_velocity_observed_ca_sources(
    replay_input: str,
    statuses: Sequence[tuple[float, int]],
    config: Any,
    observations: dict[int, tuple[float, float]],
    velocity_std_mps: float,
    replacements: dict[int, Any] | None = None,
) -> tuple[dict[int, CandidateSource], dict[str, Any]]:
    recorded = parse_input_records(replay_input)
    if len(recorded) != len(statuses):
        raise RuntimeError("velocity-observed CA INPUT/status count mismatch")
    replay = VelocityObservedCAReplay(config)
    sources: dict[int, CandidateSource] = {}
    input_index = 0
    replacement_count = 0
    missing_velocity_count = 0
    rejected_velocity_count = 0
    for line in replay_input.splitlines():
        if line.startswith("INPUT "):
            record = recorded[input_index]
            if replacements is not None and record.index in replacements:
                record = replacements[record.index]
                replacement_count += 1
            status_time_s, status = statuses[input_index]
            if abs(status_time_s - record.sample_time_s) > TIME_TOLERANCE_S:
                raise RuntimeError("velocity-observed CA status time mismatch")
            replay.process(record, status)
            if status in (STATUS_INITIALIZED, STATUS_UPDATED, STATUS_REINITIALIZED):
                observation = observations.get(record.index)
                if observation is None:
                    missing_velocity_count += 1
                else:
                    replay.apply_horizontal_velocity_measurement(
                        observation, velocity_std_mps
                    )
            else:
                rejected_velocity_count += 1
            input_index += 1
        elif line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            index = int(fields[1])
            if index in sources:
                raise RuntimeError(f"duplicate velocity-observed source index: {index}")
            sources[index] = replay.source(index)
    if input_index != len(recorded):
        raise RuntimeError("velocity-observed CA did not consume all INPUT events")
    return sources, {
        "source_record_count": len(sources),
        "input_count": len(recorded),
        "replacement_count": replacement_count,
        "velocity_update_count": replay.velocity_update_count,
        "missing_velocity_observation_count": missing_velocity_count,
        "rejected_input_without_velocity_update_count": rejected_velocity_count,
        "velocity_nonfinite_count": replay.velocity_nonfinite_count,
        "velocity_nis": summary(replay.velocity_nis_values),
        "position_updated_count": replay.updated_count,
        "initialized_count": replay.initialized_count,
        "reinitialized_count": replay.reinitialized_count,
        "position_rejected_count": replay.rejected_count,
    }


def cross_stage_u1_u2_pass(episode: dict[str, Any]) -> bool:
    expected = EXPECTED_UAV_ORIGIN_STAGE[episode["episode"]]
    for key in ("u1", "u2"):
        candidate = episode["cross_stage_candidates"][key]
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


def provenance_pass(episode: dict[str, Any]) -> bool:
    baseline = episode["baseline"]
    k0_rmse = baseline["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    position = episode["ideal_position_provenance"]
    uav_velocity = episode["ideal_uav_velocity_provenance"]
    deck_velocity = episode["ideal_deck_velocity_provenance"]
    candidate_diag = episode["candidate_replay_diagnostics"]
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
        and float(uav_velocity["coverage"]) >= 1.0 - 1.0e-12
        and int(uav_velocity["missing_input_count"]) == 0
        and float(deck_velocity["coverage"]) >= 1.0 - 1.0e-12
        and int(deck_velocity["missing_input_count"]) == 0
        and cross_stage_u1_u2_pass(episode)
        and all(int(item["missing_velocity_observation_count"]) == 0 for item in candidate_diag.values())
        and all(int(item["velocity_nonfinite_count"]) == 0 for item in candidate_diag.values())
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    if all(bool(item["candidates"]["v0"]["material_recovery_pass"]) for item in episodes):
        return REALISTIC_SUPPORTED
    if all(bool(item["candidates"]["v1"]["material_recovery_pass"]) for item in episodes):
        return JOINT_SUPPORTED
    if all(bool(item["candidates"]["v2"]["material_recovery_pass"]) for item in episodes):
        return HIGH_QUALITY_REQUIRED
    if all(not bool(item["candidates"]["v2"]["material_recovery_pass"]) for item in episodes):
        return PATH_NOT_SUFFICIENT
    return MIXED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    recorded_inputs = parse_input_records(replay_input)
    recorded_sources, recorded_diag = replay_ca_sources(
        replay_input, statuses, config, replacements=None
    )
    ca_comparison = compare_ca_to_production(recorded_sources, production_sources)

    physical_deck, physical_uav = load_physical_truth(episode_dir / "bag")
    ideal_position_inputs, ideal_position_diag = build_ideal_inputs(
        recorded_inputs, physical_deck, physical_uav
    )
    ideal_uav_inputs, ideal_uav_diag = build_ideal_uav_velocity_inputs(
        recorded_inputs, physical_uav
    )
    u1_inputs = compose_replacements(
        recorded_inputs, ideal_position_inputs, ideal_uav_inputs
    )
    deck_velocity_observations, deck_velocity_diag = (
        build_ideal_deck_velocity_observations(recorded_inputs, physical_deck)
    )

    # Reproduce U1/U2 exactly as the previous stage for cross-stage provenance.
    u1_sources, u1_diag = replay_ca_sources(
        replay_input, statuses, config, replacements=u1_inputs
    )
    from dataclasses import replace as dc_replace
    exact_position_config = dc_replace(config, measurement_horizontal_std_m=1.0e-6)
    u2_sources, u2_diag = replay_ca_sources(
        replay_input, statuses, exact_position_config, replacements=u1_inputs
    )

    v0_sources, v0_diag = replay_velocity_observed_ca_sources(
        replay_input,
        statuses,
        config,
        deck_velocity_observations,
        VELOCITY_STD_REALISTIC_MPS,
        replacements=None,
    )
    v1_sources, v1_diag = replay_velocity_observed_ca_sources(
        replay_input,
        statuses,
        config,
        deck_velocity_observations,
        VELOCITY_STD_REALISTIC_MPS,
        replacements=u1_inputs,
    )
    v2_sources, v2_diag = replay_velocity_observed_ca_sources(
        replay_input,
        statuses,
        config,
        deck_velocity_observations,
        VELOCITY_STD_NEAR_EXACT_MPS,
        replacements=u1_inputs,
    )

    all_sources = {
        "u1": u1_sources,
        "u2": u2_sources,
        "v0": v0_sources,
        "v1": v1_sources,
        "v2": v2_sources,
    }
    all_diag = {
        "u1": u1_diag,
        "u2": u2_diag,
        "v0": v0_diag,
        "v1": v1_diag,
        "v2": v2_diag,
    }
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
        "python_ca_recorded_input_replay": recorded_diag,
        "python_ca_vs_cpp_k0": ca_comparison,
        "ideal_position_provenance": ideal_position_diag,
        "ideal_uav_velocity_provenance": ideal_uav_diag,
        "ideal_deck_velocity_provenance": deck_velocity_diag,
        "baseline": baseline,
        "cross_stage_candidates": {"u1": scored["u1"], "u2": scored["u2"]},
        "candidate_replay_diagnostics": {
            "v0": v0_diag,
            "v1": v1_diag,
            "v2": v2_diag,
        },
        "candidates": {"v0": scored["v0"], "v1": scored["v1"], "v2": scored["v2"]},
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
        "ground_truth_usage": "offline same-sample ideal deck-velocity observation and scoring only",
        "velocity_observation_std_mps": {
            "realistic_noise_scale": VELOCITY_STD_REALISTIC_MPS,
            "near_exact_upper_bound": VELOCITY_STD_NEAR_EXACT_MPS,
        },
        "gate": {
            "minimum_availability": MIN_AVAILABILITY,
            "maximum_current_rmse_to_k0_ratio": MAX_CURRENT_RMSE_RATIO,
            "maximum_best_lag_s": MAX_BEST_LAG_S,
            "minimum_shared_multiplier_vs_k0": MIN_SHARED_MULTIPLIER,
            "provenance_pass": provenance_ok,
        },
        "episodes": episodes,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    if conclusion in (REALISTIC_SUPPORTED, JOINT_SUPPORTED, HIGH_QUALITY_REQUIRED):
        return 0
    if conclusion == PATH_NOT_SUFFICIENT:
        return 2
    if conclusion == MIXED:
        return 3
    return 4


if __name__ == "__main__":
    raise SystemExit(main())
