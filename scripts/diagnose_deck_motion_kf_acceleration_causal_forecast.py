#!/usr/bin/env python3
"""Diagnose a frozen causal short-horizon forecast from DeckMotionEstimator K0 acceleration."""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    AccelerationSourceRecord,
    run_source_replay,
    select_causal_source,
    summary,
)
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
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_dynamic_readiness_online_predictor_0p20s_acceleration import (
    PREVIEW_OFFSETS_S,
    TRAJECTORY_BAG_FUTURE_TOLERANCE_S,
    TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S,
    forecast_to_one_second,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

HISTORY_WINDOW_S = 0.20
MIN_HISTORY_SAMPLES = 4
MIN_HISTORY_SPAN_S = 0.15
PAIR_TOLERANCE_S = 1.0e-6
MIN_KJ1_AVAILABILITY = 0.95
MAX_KJ1_TO_KZ0_POOLED_RMSE_RATIO = 0.90
MIN_KJ1_SHARED_FRACTION = 0.80
BASELINE_TOLERANCE = 1.0e-9
EXPECTED_K0_CURRENT_RMSE = {
    "combined_s1_control": 0.3971665641003438,
    "rigid_body_motion_s1_control": 0.37236721407163076,
}
EXPECTED_K0_SHARED_COUNTS = {
    "combined_s1_control": 10,
    "rigid_body_motion_s1_control": 15,
}

SUPPORTED = "KF_CAUSAL_ACCELERATION_FORECAST_SUPPORTED_FOR_SHADOW_SEQUENCE_DESIGN"
NOT_SUPPORTED = "KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED"
MIXED = "KF_CAUSAL_ACCELERATION_FORECAST_MIXED"
PROVENANCE_FAILURE = "KF_CAUSAL_ACCELERATION_FORECAST_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class SourceTimelinePoint:
    trajectory_index: int
    bag_time_s: float
    publish_time_s: float
    acceleration_xy_mps2: tuple[float, float]


@dataclass(frozen=True)
class AnchoredForecast:
    jerk_xy_mps3: tuple[float, float]
    preview_xy_mps2: tuple[tuple[float, float], ...]
    history_count: int
    history_span_s: float
    history_points: tuple[SourceTimelinePoint, ...]


def validate_episode_dirs(paths: Sequence[Path]) -> None:
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(path.name for path in paths) != EXPECTED_EPISODES:
        raise ValueError(f"episode dirs must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("episode dirs must be unique")
    for path in paths:
        if not (path / "bag" / "metadata.yaml").is_file():
            raise ValueError(f"missing rosbag metadata: {path / 'bag' / 'metadata.yaml'}")
        if not (path / "controller_config.yaml").is_file():
            raise ValueError(f"missing controller config: {path / 'controller_config.yaml'}")


def build_source_timeline(
    trajectories: Sequence[Any], sources: dict[int, AccelerationSourceRecord]
) -> list[SourceTimelinePoint]:
    points: list[SourceTimelinePoint] = []
    for trajectory in trajectories:
        source = sources.get(int(trajectory.index))
        if source is None or not source.valid or source.kf_acceleration_ned_mps2 is None:
            continue
        ax, ay = source.kf_acceleration_ned_mps2[:2]
        values = (
            float(trajectory.bag_time_s),
            float(trajectory.publish_time_s),
            float(ax),
            float(ay),
        )
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("K0 timeline contains nonfinite value")
        points.append(
            SourceTimelinePoint(
                trajectory_index=int(trajectory.index),
                bag_time_s=float(trajectory.bag_time_s),
                publish_time_s=float(trajectory.publish_time_s),
                acceleration_xy_mps2=(float(ax), float(ay)),
            )
        )
    points.sort(key=lambda item: item.trajectory_index)
    return points


def build_anchored_forecast(
    timeline: Sequence[SourceTimelinePoint], current: SourceTimelinePoint
) -> AnchoredForecast | None:
    lower_time_s = current.publish_time_s - HISTORY_WINDOW_S
    history = tuple(
        point
        for point in timeline
        if point.trajectory_index <= current.trajectory_index
        and point.publish_time_s <= current.publish_time_s + PAIR_TOLERANCE_S
        and point.publish_time_s >= lower_time_s - PAIR_TOLERANCE_S
    )
    if len(history) < MIN_HISTORY_SAMPLES:
        return None
    first_time_s = min(point.publish_time_s for point in history)
    span_s = current.publish_time_s - first_time_s
    if span_s < MIN_HISTORY_SPAN_S - PAIR_TOLERANCE_S:
        return None

    current_ax, current_ay = current.acceleration_xy_mps2
    denominator = 0.0
    numerators = [0.0, 0.0]
    for point in history:
        dt_s = point.publish_time_s - current.publish_time_s
        if dt_s > PAIR_TOLERANCE_S:
            raise RuntimeError("future source leaked into K0 history")
        denominator += dt_s * dt_s
        numerators[0] += dt_s * (point.acceleration_xy_mps2[0] - current_ax)
        numerators[1] += dt_s * (point.acceleration_xy_mps2[1] - current_ay)
    if denominator <= 0.0 or not math.isfinite(denominator):
        return None
    jerk = (numerators[0] / denominator, numerators[1] / denominator)
    preview = tuple(
        (current_ax + jerk[0] * offset_s, current_ay + jerk[1] * offset_s)
        for offset_s in PREVIEW_OFFSETS_S
    )
    if not all(math.isfinite(value) for vector in preview for value in vector) or not all(
        math.isfinite(value) for value in jerk
    ):
        raise RuntimeError("KJ1 forecast contains nonfinite value")
    return AnchoredForecast(jerk, preview, len(history), span_s, history)


def vector_error(source: tuple[float, float], truth: tuple[float, float]) -> float:
    return math.hypot(source[0] - truth[0], source[1] - truth[1])


def offset_error_summary(
    errors_by_offset: dict[float, list[float]], pooled: Sequence[float]
) -> dict[str, Any]:
    return {
        "by_offset_s": {
            format(offset, ".2f"): summary(values)
            for offset, values in sorted(errors_by_offset.items())
        },
        "pooled": summary(pooled),
    }


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    passes = [bool(item["promotion_pass"]) for item in episodes]
    if all(passes):
        return SUPPORTED
    if any(passes):
        return MIXED
    return NOT_SUPPORTED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    sources, replay_inputs, replay_equivalence = run_source_replay(episode_dir, executable)
    trajectories = replay_inputs["trajectories"]
    timeline = build_source_timeline(trajectories, sources)
    timeline_by_index = {point.trajectory_index: point for point in timeline}
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    current_source_count = 0
    current_k0_errors: list[float] = []
    kz0_shared_count = 0
    kj1_available_count = 0
    kj1_shared_count = 0
    source_pair_failure_count = 0
    history_future_usage_count = 0
    kj1_nonfinite_count = 0
    kj1_anchor_mismatch_count = 0
    history_counts: list[float] = []
    history_spans: list[float] = []
    jerk_norms: list[float] = []
    kz0_errors_by_offset = {offset: [] for offset in PREVIEW_OFFSETS_S}
    kj1_errors_by_offset = {offset: [] for offset in PREVIEW_OFFSETS_S}
    kz0_pooled_errors: list[float] = []
    kj1_pooled_errors: list[float] = []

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

        control_query_time_s = record.value("query_time_s")
        selection = select_causal_source(
            trajectories, sources, sample.time_s, control_query_time_s
        )
        if selection is None:
            source_pair_failure_count += 1
            continue
        current = timeline_by_index.get(selection.trajectory_index)
        if current is None:
            source_pair_failure_count += 1
            continue
        if (
            current.bag_time_s > sample.time_s + TRAJECTORY_BAG_FUTURE_TOLERANCE_S
            or current.publish_time_s
            > control_query_time_s + TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S
        ):
            source_pair_failure_count += 1
            continue

        current_source_count += 1
        k0 = current.acceleration_xy_mps2
        truth_now = physical_acceleration(physical_deck, sample.time_s)
        if truth_now is None:
            raise RuntimeError("full-future cohort lost current truth acceleration")
        truth_now_xy = (float(truth_now[0]), float(truth_now[1]))
        current_k0_errors.append(vector_error(k0, truth_now_xy))

        kz0_preview = tuple(k0 for _offset in PREVIEW_OFFSETS_S)
        kz0_one_second = forecast_to_one_second(kz0_preview)
        if solve_xy_shared_feasibility(sample, previous_control, actual, kz0_one_second):
            kz0_shared_count += 1

        for offset_s, forecast in zip(PREVIEW_OFFSETS_S, kz0_preview):
            truth = physical_acceleration(physical_deck, sample.time_s + offset_s)
            if truth is None:
                raise RuntimeError("full-future cohort lost preview truth acceleration")
            error = vector_error(forecast, (float(truth[0]), float(truth[1])))
            kz0_errors_by_offset[offset_s].append(error)
            kz0_pooled_errors.append(error)

        kj1 = build_anchored_forecast(timeline, current)
        if kj1 is None:
            continue
        if any(
            point.bag_time_s > sample.time_s + TRAJECTORY_BAG_FUTURE_TOLERANCE_S
            or point.publish_time_s
            > control_query_time_s + TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S
            for point in kj1.history_points
        ):
            history_future_usage_count += 1
            continue
        if not all(
            math.isfinite(value)
            for vector in kj1.preview_xy_mps2
            for value in vector
        ):
            kj1_nonfinite_count += 1
            continue
        if vector_error(kj1.preview_xy_mps2[0], k0) > BASELINE_TOLERANCE:
            kj1_anchor_mismatch_count += 1
            continue

        kj1_available_count += 1
        history_counts.append(float(kj1.history_count))
        history_spans.append(kj1.history_span_s)
        jerk_norms.append(math.hypot(*kj1.jerk_xy_mps3))
        kj1_one_second = forecast_to_one_second(kj1.preview_xy_mps2)
        if solve_xy_shared_feasibility(sample, previous_control, actual, kj1_one_second):
            kj1_shared_count += 1

        for offset_s, forecast in zip(PREVIEW_OFFSETS_S, kj1.preview_xy_mps2):
            truth = physical_acceleration(physical_deck, sample.time_s + offset_s)
            if truth is None:
                raise RuntimeError("full-future cohort lost KJ1 truth acceleration")
            error = vector_error(forecast, (float(truth[0]), float(truth[1])))
            kj1_errors_by_offset[offset_s].append(error)
            kj1_pooled_errors.append(error)

    current_metrics = summary(current_k0_errors)
    kz0_metrics = offset_error_summary(kz0_errors_by_offset, kz0_pooled_errors)
    kj1_metrics = offset_error_summary(kj1_errors_by_offset, kj1_pooled_errors)
    kz0_rmse = kz0_metrics["pooled"]["rmse"]
    kj1_rmse = kj1_metrics["pooled"]["rmse"]
    rmse_ratio = (
        float(kj1_rmse) / float(kz0_rmse)
        if kz0_rmse is not None and kj1_rmse is not None and float(kz0_rmse) > 0.0
        else None
    )
    availability = kj1_available_count / full_future_count if full_future_count else 0.0
    shared_fraction = kj1_shared_count / full_future_count if full_future_count else 0.0
    promotion_pass = bool(
        availability >= MIN_KJ1_AVAILABILITY - 1.0e-12
        and history_future_usage_count == 0
        and kj1_nonfinite_count == 0
        and kj1_anchor_mismatch_count == 0
        and rmse_ratio is not None
        and rmse_ratio <= MAX_KJ1_TO_KZ0_POOLED_RMSE_RATIO + 1.0e-12
        and kj1_shared_count > kz0_shared_count
        and shared_fraction >= MIN_KJ1_SHARED_FRACTION - 1.0e-12
    )
    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "current_source_count": current_source_count,
        "source_pair_failure_count": source_pair_failure_count,
        "k0_current_vector_error_mps2": current_metrics,
        "expected_k0_current_rmse_mps2": EXPECTED_K0_CURRENT_RMSE[episode_dir.name],
        "kz0": kz0_metrics,
        "kz0_shared_feasible_count": kz0_shared_count,
        "expected_kz0_shared_feasible_count": EXPECTED_K0_SHARED_COUNTS[episode_dir.name],
        "kj1_availability_count": kj1_available_count,
        "kj1_availability_fraction": availability,
        "kj1_history_future_usage_count": history_future_usage_count,
        "kj1_nonfinite_count": kj1_nonfinite_count,
        "kj1_anchor_mismatch_count": kj1_anchor_mismatch_count,
        "kj1_history_sample_count": summary(history_counts),
        "kj1_history_span_s": summary(history_spans),
        "kj1_jerk_norm_mps3": summary(jerk_norms),
        "kj1": kj1_metrics,
        "kj1_to_kz0_pooled_rmse_ratio": rmse_ratio,
        "kj1_shared_feasible_count": kj1_shared_count,
        "kj1_shared_fraction_of_full_future": shared_fraction,
        "kj1_shared_improvement_count": kj1_shared_count - kz0_shared_count,
        "promotion_pass": promotion_pass,
    }


def baseline_provenance_pass(episode: dict[str, Any]) -> bool:
    current_rmse = episode["k0_current_vector_error_mps2"]["rmse"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["current_source_count"]) == int(episode["full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and current_rmse is not None
        and abs(float(current_rmse) - float(episode["expected_k0_current_rmse_mps2"]))
        <= BASELINE_TOLERANCE
        and int(episode["kz0_shared_feasible_count"])
        == int(episode["expected_kz0_shared_feasible_count"])
    )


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
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(baseline_provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline forecast scoring and shared-control-set LP only",
        "candidate": {
            "baseline": "KZ0_CURRENT_KF_ACCELERATION_ZOH",
            "forecast": "KJ1_0P20S_THROUGH_CURRENT_ANCHORED_LEAST_SQUARES_JERK",
            "history_window_s": HISTORY_WINDOW_S,
            "minimum_history_samples": MIN_HISTORY_SAMPLES,
            "minimum_history_span_s": MIN_HISTORY_SPAN_S,
            "preview_offsets_s": list(PREVIEW_OFFSETS_S),
        },
        "episodes": episodes,
        "gate": {
            "minimum_kj1_availability": MIN_KJ1_AVAILABILITY,
            "maximum_kj1_to_kz0_pooled_rmse_ratio": MAX_KJ1_TO_KZ0_POOLED_RMSE_RATIO,
            "minimum_kj1_shared_fraction": MIN_KJ1_SHARED_FRACTION,
            "baseline_tolerance": BASELINE_TOLERANCE,
            "provenance_pass": provenance_ok,
        },
        "conclusion": conclusion,
    }
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
