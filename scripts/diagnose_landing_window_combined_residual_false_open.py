#!/usr/bin/env python3
"""Diagnose residual Landing Window false-opens after frozen combined offline guards.

Ground Truth is offline scoring only. This script does not design or tune any new guard.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any, Sequence

from analyze_causal_fixed_lag_innovation_reconstruction import load_episode_context
from diagnose_landing_window_baseline_false_open_reproducibility import load_episode_trace
from diagnose_landing_window_multi_channel_false_safe import (
    build_source_attribution,
    dominance,
    latest_event_block,
    source_rows_for_times,
)
from evaluate_landing_window_marker_event_position_envelope_guard import (
    build_envelope_guard_samples,
    position_envelope_evidence,
)
from evaluate_landing_window_split_channel_causal_safety_guard import (
    evaluate_replay,
    persistent_flags,
    velocity_evidence,
)
from analyze_causal_relative_velocity_innovation_lead import load_replay_events

VELOCITY_DWELL_S = 0.20
POSITION_DWELL_S = 0.30
ANALYSIS_PRE_S = 1.25
ANALYSIS_POST_S = 0.25
SCORING_DWELL_S = 1.00
DOMINANCE_RATIO = 1.5
DOMINANCE_FRACTION = 0.70
EVIDENCE_DROPOUT_FRACTION = 0.70

COMMON = "COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR"
DROPOUT = "GUARD_EVIDENCE_PERSISTENCE_DROPOUT"
ALTERNATING = "ALTERNATING_INDEPENDENT_CHANNEL_FALSE_SAFE"
PX4 = "PX4_UAV_STATE_DOMINANT_RESIDUAL"
MULTI = "MULTI_FACTOR_RESIDUAL_FALSE_OPEN"
UNKNOWN = "ROOT_CAUSE_NOT_IDENTIFIED"


def fraction(n: int, d: int) -> float | None:
    return n / d if d else None


def median(values: Sequence[float]) -> float | None:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    return statistics.median(clean) if clean else None


def residual_source_summary(rows: Sequence[Any], channel: str) -> dict[str, Any]:
    if channel == "position":
        deck = [row.deck_position_error_m for row in rows]
        uav = [row.uav_position_error_m for row in rows]
        reconstruction = [row.position_reconstruction_error_m for row in rows]
    elif channel == "velocity":
        deck = [row.deck_velocity_error_mps for row in rows]
        uav = [row.uav_velocity_error_mps for row in rows]
        reconstruction = [row.velocity_reconstruction_error_mps for row in rows]
    else:
        raise ValueError(f"unknown channel: {channel}")
    dom = dominance(deck, uav)
    return {
        "sample_count": len(rows),
        "deck_error_median": median(deck),
        "uav_error_median": median(uav),
        "reconstruction_error_median": median(reconstruction),
        "dominance": dom,
    }


def classify(residuals: Sequence[dict[str, Any]]) -> str:
    if len(residuals) != 2:
        return UNKNOWN
    channel_dominance = [item["source"]["dominance"]["classification"] for item in residuals]
    common_deck = all(value == "DECK" for value in channel_dominance)
    common_uav = all(value == "UAV" for value in channel_dominance)
    dropout = any(
        item["candidate_unsafe_fraction"] is not None
        and float(item["candidate_unsafe_fraction"]) >= EVIDENCE_DROPOUT_FRACTION
        and float(item["persistent_flag_fraction"] or 0.0) < float(item["candidate_unsafe_fraction"])
        for item in residuals
    )
    if common_deck:
        return COMMON
    if common_uav:
        return PX4
    if dropout:
        return DROPOUT
    if len(set(channel_dominance)) > 1:
        return ALTERNATING
    if all(value in {"DECK", "UAV", "MIXED"} for value in channel_dominance):
        return MULTI
    return UNKNOWN


def cadence(times: Sequence[float]) -> dict[str, float | int | None]:
    intervals = [float(b) - float(a) for a, b in zip(times, times[1:]) if b >= a]
    return {
        "count": len(times),
        "interval_median_s": median(intervals),
        "interval_max_s": max(intervals) if intervals else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    args = parser.parse_args()

    samples = build_envelope_guard_samples(args.bag)
    velocity_flags = persistent_flags(samples, velocity_evidence, VELOCITY_DWELL_S)
    position_flags = persistent_flags(samples, position_envelope_evidence, POSITION_DWELL_S)
    replay = evaluate_replay(args.bag, samples, velocity_flags, position_flags)
    residual_transitions = [item for item in replay["augmented_transitions"] if not item["truth_dwell_passed"]]
    if len(residual_transitions) != 2:
        raise RuntimeError(f"expected exactly two frozen residual false-opens, got {len(residual_transitions)}")

    trace = load_episode_trace(args.bag)
    sources = build_source_attribution(trace)
    events = load_replay_events(args.bag)
    context = load_episode_context(args.bag, event_time_source="receipt")
    features = context["features"]

    residuals: list[dict[str, Any]] = []
    for transition in residual_transitions:
        open_time = float(transition["open_time_s"])
        channel = "position" if transition.get("failure") == "gt_horizontal_error_exceeded" else "velocity"
        indexed = [
            (index, sample) for index, sample in enumerate(samples)
            if open_time - SCORING_DWELL_S - 1.0e-9 <= sample.time_s <= open_time + 1.0e-9
        ]
        indices = [index for index, _sample in indexed]
        dwell_samples = [sample for _index, sample in indexed]
        analysis_samples = [
            sample for sample in samples
            if open_time - ANALYSIS_PRE_S - 1.0e-9 <= sample.time_s <= open_time + ANALYSIS_POST_S + 1.0e-9
        ]
        source_rows = source_rows_for_times(sources, [sample.time_s for sample in dwell_samples])
        if channel == "position":
            candidate_available = [sample.position_candidate_valid for sample in dwell_samples]
            candidate_unsafe = [position_envelope_evidence(sample) for sample in dwell_samples]
            flags = [position_flags[index] for index in indices]
            online_values = [sample.baseline_error_m for sample in dwell_samples]
            truth_values = [sample.truth_error_m for sample in dwell_samples]
            candidate_values = [
                sample.position_candidate_error_m for sample in dwell_samples if sample.position_candidate_valid
            ]
        else:
            candidate_available = [sample.velocity_candidate_valid for sample in dwell_samples]
            candidate_unsafe = [velocity_evidence(sample) for sample in dwell_samples]
            flags = [velocity_flags[index] for index in indices]
            online_values = [sample.baseline_speed_mps for sample in dwell_samples]
            truth_values = [sample.truth_speed_mps for sample in dwell_samples]
            candidate_values = [
                sample.velocity_candidate_speed_mps for sample in dwell_samples if sample.velocity_candidate_valid
            ]

        history_ages = []
        for sample in dwell_samples:
            feature = features.get(sample.row_index)
            if feature is not None and feature.latest_age_s is not None and math.isfinite(feature.latest_age_s):
                history_ages.append(float(feature.latest_age_s))

        residuals.append({
            "open_time_s": open_time,
            "failure": transition.get("failure"),
            "channel": channel,
            "truth_transition": transition,
            "scoring_sample_count": len(dwell_samples),
            "online_max": max(online_values) if online_values else None,
            "truth_max": max(truth_values) if truth_values else None,
            "candidate_max": max(candidate_values) if candidate_values else None,
            "candidate_available_count": sum(int(value) for value in candidate_available),
            "candidate_availability_fraction": fraction(sum(int(value) for value in candidate_available), len(dwell_samples)),
            "candidate_unsafe_count": sum(int(value) for value in candidate_unsafe),
            "candidate_unsafe_fraction": fraction(sum(int(value) for value in candidate_unsafe), len(dwell_samples)),
            "persistent_flag_count": sum(int(value) for value in flags),
            "persistent_flag_fraction": fraction(sum(int(value) for value in flags), len(flags)),
            "source": residual_source_summary(source_rows, channel),
            "estimator_timing": latest_event_block(events, [sample.time_s for sample in dwell_samples]),
            "fixed_lag_latest_age_median_s": median(history_ages),
            "marker_age_median_s": median([
                sample.marker_age_s for sample in dwell_samples
                if sample.marker_age_s is not None and math.isfinite(sample.marker_age_s)
            ]),
            "analysis_window_sample_count": len(analysis_samples),
            "analysis_window_start_s": open_time - ANALYSIS_PRE_S,
            "analysis_window_end_s": open_time + ANALYSIS_POST_S,
        })

    result = {
        "schema_version": 1,
        "bag": str(args.bag),
        "ground_truth_usage": "offline scoring/source attribution only",
        "frozen": {
            "velocity_dwell_s": VELOCITY_DWELL_S,
            "position_diagnostic_dwell_s": POSITION_DWELL_S,
            "scoring_dwell_s": SCORING_DWELL_S,
            "analysis_pre_s": ANALYSIS_PRE_S,
            "analysis_post_s": ANALYSIS_POST_S,
            "dominance_ratio": DOMINANCE_RATIO,
            "dominance_fraction": DOMINANCE_FRACTION,
            "evidence_dropout_fraction": EVIDENCE_DROPOUT_FRACTION,
        },
        "control_cadence": cadence([sample.time_s for sample in samples]),
        "residuals": residuals,
    }
    result["classification"] = classify(residuals)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["classification"] != UNKNOWN else 2


if __name__ == "__main__":
    raise SystemExit(main())
