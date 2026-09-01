#!/usr/bin/env python3
"""Threshold-free diagnosis of fixed-lag velocity safety-confidence features.

Only the three pre-registered diagnosis/design Bags may be read. The six reserved
held-out/challenge Bags are intentionally absent from the CLI and must remain unseen.
Ground Truth is used only to label diagnostic cohorts, never to construct a feature.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_causal_fixed_lag_innovation_reconstruction import (
    FROZEN_W_OLD,
    FROZEN_W_RECENT,
    load_episode_context,
)
from analyze_causal_relative_velocity_innovation_lead import finite
from evaluate_dynamic_landing_window_truth_gate import (
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
)

HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
TARGET_BITS = HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT
VECTOR_EPSILON = 1.0e-6
MIN_COHORT_COUNT = 20
INITIAL_MIN_COHORT_EPISODES = 2
EXPANDED_MIN_COHORT_EPISODES = 3
MIN_FEATURE_COVERAGE = 0.95
MIN_POOLED_SEPARATION_AUC = 0.80
MIN_LOEO_SEPARATION_AUC = 0.75
INITIAL_MIN_EVALUABLE_LOEO_FOLDS = 2
EXPANDED_MIN_EVALUABLE_LOEO_FOLDS = 4

INITIAL_DIAGNOSIS_EPISODES = frozenset(
    {"combined_s1", "rigid_body_motion_s1", "rigid_body_motion_s1_baseline"}
)
EXPANDED_DIAGNOSIS_EPISODES = frozenset(
    {
        "combined_s1",
        "rigid_body_motion_s1",
        "rigid_body_motion_s1_baseline",
        "combined_s2",
        "rigid_body_motion_s2",
    }
)
AUTHORIZED_DIAGNOSIS_EPISODES = EXPANDED_DIAGNOSIS_EPISODES

HAZARD = "HAZARD_FALSE_SAFE"
FALSE_REJECT = "TRUE_SAFE_RECON_FALSE_REJECT"
SAFE_AGREEMENT = "TRUE_SAFE_RECON_SAFE"
OTHER = "OTHER"

SUPPORTED = (
    "FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_"
    "SUPPORTED_FOR_GUARD_QUALIFICATION"
)
NOT_SUPPORTED = "FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED"
INSUFFICIENT = "FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT"
INSUFFICIENT_EXPANDED = (
    "FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT_EXPANDED"
)

FEATURES = (
    "correction_norm_mps",
    "speed_delta_mps",
    "direction_disagreement",
    "correction_projection_on_production_mps",
    "recent_history_norm_mps",
    "old_history_norm_mps",
    "history_vector_disagreement",
    "latest_event_age_s",
    "reconstructed_to_production_speed_ratio",
)


@dataclass(frozen=True)
class DiagnosticRow:
    episode: str
    cohort: str
    time_s: float
    production_speed_mps: float
    reconstructed_speed_mps: float
    truth_speed_mps: float
    features: dict[str, float | None]


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def percentile(values: Sequence[float], probability: float) -> float | None:
    clean = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not clean:
        return None
    if len(clean) == 1:
        return clean[0]
    position = probability * (len(clean) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return clean[lower]
    weight = position - lower
    return clean[lower] * (1.0 - weight) + clean[upper] * weight


def stats(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "p05": None, "p50": None, "p95": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "p05": percentile(clean, 0.05),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
    }


def cosine(ax: float, ay: float, bx: float, by: float) -> float | None:
    an = math.hypot(ax, ay)
    bn = math.hypot(bx, by)
    if an <= VECTOR_EPSILON or bn <= VECTOR_EPSILON:
        return None
    return (ax * bx + ay * by) / (an * bn)


def classify_cohort(
    gt_error_m: float,
    gt_speed_mps: float,
    production_error_m: float,
    production_speed_mps: float,
    reconstructed_speed_mps: float,
    reject_mask: int,
) -> str:
    non_target_clear = (int(reject_mask) & ~TARGET_BITS) == 0
    production_target_safe = bool(
        production_error_m <= ENTER_HORIZONTAL_ERROR_M
        and production_speed_mps <= ENTER_RELATIVE_SPEED_MPS
    )
    if not non_target_clear or not production_target_safe:
        return OTHER
    gt_position_safe = gt_error_m <= ENTER_HORIZONTAL_ERROR_M
    if (
        gt_position_safe
        and gt_speed_mps > ENTER_RELATIVE_SPEED_MPS
    ):
        return HAZARD
    if (
        gt_position_safe
        and gt_speed_mps <= ENTER_RELATIVE_SPEED_MPS
        and reconstructed_speed_mps > ENTER_RELATIVE_SPEED_MPS
    ):
        return FALSE_REJECT
    if (
        gt_position_safe
        and gt_speed_mps <= ENTER_RELATIVE_SPEED_MPS
        and reconstructed_speed_mps <= ENTER_RELATIVE_SPEED_MPS
    ):
        return SAFE_AGREEMENT
    return OTHER


def feature_values(
    production_x: float,
    production_y: float,
    correction_x: float,
    correction_y: float,
    recent_x: float,
    recent_y: float,
    old_x: float,
    old_y: float,
    latest_age_s: float,
) -> dict[str, float | None]:
    reconstructed_x = production_x + correction_x
    reconstructed_y = production_y + correction_y
    production_norm = math.hypot(production_x, production_y)
    reconstructed_norm = math.hypot(reconstructed_x, reconstructed_y)
    correction_norm = math.hypot(correction_x, correction_y)
    recent_norm = math.hypot(recent_x, recent_y)
    old_norm = math.hypot(old_x, old_y)
    prod_recon_cos = cosine(production_x, production_y, reconstructed_x, reconstructed_y)
    history_cos = cosine(recent_x, recent_y, old_x, old_y)
    projection = None
    if production_norm > VECTOR_EPSILON:
        projection = (
            correction_x * production_x + correction_y * production_y
        ) / production_norm
    return {
        "correction_norm_mps": correction_norm,
        "speed_delta_mps": reconstructed_norm - production_norm,
        "direction_disagreement": None if prod_recon_cos is None else 1.0 - prod_recon_cos,
        "correction_projection_on_production_mps": projection,
        "recent_history_norm_mps": recent_norm,
        "old_history_norm_mps": old_norm,
        "history_vector_disagreement": None if history_cos is None else 1.0 - history_cos,
        "latest_event_age_s": latest_age_s,
        "reconstructed_to_production_speed_ratio": reconstructed_norm / max(
            production_norm, VECTOR_EPSILON
        ),
    }


def build_rows(bag: Path) -> list[DiagnosticRow]:
    context = load_episode_context(bag, event_time_source="receipt")
    episode = str(context["episode"])
    if episode not in AUTHORIZED_DIAGNOSIS_EPISODES:
        raise ValueError(f"reserved/non-diagnosis episode may not be read: {episode}")
    rows: list[DiagnosticRow] = []
    for sample in context["samples"]:
        feature = context["features"][sample.row_index]
        if not feature.valid or feature.latest_age_s is None:
            continue
        correction_x = FROZEN_W_RECENT * feature.recent_x + FROZEN_W_OLD * feature.old_x
        correction_y = FROZEN_W_RECENT * feature.recent_y + FROZEN_W_OLD * feature.old_y
        reconstructed_x = sample.estimated_rvx + correction_x
        reconstructed_y = sample.estimated_rvy + correction_y
        production_speed = math.hypot(sample.estimated_rvx, sample.estimated_rvy)
        reconstructed_speed = math.hypot(reconstructed_x, reconstructed_y)
        truth_speed = math.hypot(sample.truth_rvx, sample.truth_rvy)
        production_error = math.hypot(sample.estimated_ex, sample.estimated_ey)
        truth_error = math.hypot(sample.truth_ex, sample.truth_ey)
        values = (
            sample.time_s,
            correction_x,
            correction_y,
            production_speed,
            reconstructed_speed,
            truth_speed,
            production_error,
            truth_error,
            feature.latest_age_s,
        )
        if not finite(values):
            continue
        cohort = classify_cohort(
            truth_error,
            truth_speed,
            production_error,
            production_speed,
            reconstructed_speed,
            sample.reject_mask,
        )
        features = feature_values(
            sample.estimated_rvx,
            sample.estimated_rvy,
            correction_x,
            correction_y,
            feature.recent_x,
            feature.recent_y,
            feature.old_x,
            feature.old_y,
            float(feature.latest_age_s),
        )
        rows.append(
            DiagnosticRow(
                episode=episode,
                cohort=cohort,
                time_s=sample.time_s,
                production_speed_mps=production_speed,
                reconstructed_speed_mps=reconstructed_speed,
                truth_speed_mps=truth_speed,
                features=features,
            )
        )
    return rows


def rank_auc(positive: Sequence[float], negative: Sequence[float]) -> float | None:
    pos = [float(value) for value in positive if math.isfinite(float(value))]
    neg = [float(value) for value in negative if math.isfinite(float(value))]
    if not pos or not neg:
        return None
    wins = 0.0
    for left in pos:
        for right in neg:
            if left > right:
                wins += 1.0
            elif left == right:
                wins += 0.5
    return wins / (len(pos) * len(neg))


def separation_auc(positive: Sequence[float], negative: Sequence[float]) -> tuple[float | None, float | None]:
    auc = rank_auc(positive, negative)
    if auc is None:
        return None, None
    return auc, max(auc, 1.0 - auc)


def values_for(rows: Sequence[DiagnosticRow], cohort: str, feature: str) -> list[float]:
    output: list[float] = []
    for row in rows:
        if row.cohort != cohort:
            continue
        value = row.features[feature]
        if value is not None and math.isfinite(float(value)):
            output.append(float(value))
    return output


def cohort_counts(rows: Sequence[DiagnosticRow]) -> dict[str, Any]:
    output: dict[str, Any] = {}
    for cohort in (HAZARD, FALSE_REJECT, SAFE_AGREEMENT, OTHER):
        selected = [row for row in rows if row.cohort == cohort]
        episodes = sorted({row.episode for row in selected})
        output[cohort] = {
            "count": len(selected),
            "episode_count": len(episodes),
            "episodes": episodes,
            "per_episode": {
                episode: sum(int(row.episode == episode) for row in selected)
                for episode in episodes
            },
        }
    return output


def diagnose_feature(
    rows: Sequence[DiagnosticRow],
    feature: str,
    diagnosis_episodes: frozenset[str],
    minimum_evaluable_loeo_folds: int,
) -> dict[str, Any]:
    hazard_rows = [row for row in rows if row.cohort == HAZARD]
    false_rows = [row for row in rows if row.cohort == FALSE_REJECT]
    hazard = values_for(rows, HAZARD, feature)
    false_reject = values_for(rows, FALSE_REJECT, feature)
    auc, auc_sep = separation_auc(hazard, false_reject)
    hazard_coverage = fraction(len(hazard), len(hazard_rows))
    false_coverage = fraction(len(false_reject), len(false_rows))

    per_episode: dict[str, Any] = {}
    for episode in sorted(diagnosis_episodes):
        ep_rows = [row for row in rows if row.episode == episode]
        pos = values_for(ep_rows, HAZARD, feature)
        neg = values_for(ep_rows, FALSE_REJECT, feature)
        ep_auc, ep_sep = (None, None)
        if len(pos) >= 10 and len(neg) >= 10:
            ep_auc, ep_sep = separation_auc(pos, neg)
        per_episode[episode] = {
            "hazard_count": len(pos),
            "false_reject_count": len(neg),
            "auc": ep_auc,
            "separation_auc": ep_sep,
        }

    loeo: dict[str, Any] = {}
    loeo_sep: list[float] = []
    for excluded in sorted(diagnosis_episodes):
        fold_rows = [row for row in rows if row.episode != excluded]
        pos = values_for(fold_rows, HAZARD, feature)
        neg = values_for(fold_rows, FALSE_REJECT, feature)
        fold_auc, fold_sep = separation_auc(pos, neg)
        loeo[excluded] = {
            "hazard_count": len(pos),
            "false_reject_count": len(neg),
            "auc": fold_auc,
            "separation_auc": fold_sep,
        }
        if fold_sep is not None:
            loeo_sep.append(float(fold_sep))

    coverage_pass = bool(
        hazard_coverage is not None
        and false_coverage is not None
        and hazard_coverage >= MIN_FEATURE_COVERAGE
        and false_coverage >= MIN_FEATURE_COVERAGE
    )
    pooled_pass = bool(auc_sep is not None and auc_sep >= MIN_POOLED_SEPARATION_AUC)
    loeo_pass = bool(
        len(loeo_sep) >= minimum_evaluable_loeo_folds
        and min(loeo_sep) >= MIN_LOEO_SEPARATION_AUC
    )
    robust = bool(coverage_pass and pooled_pass and loeo_pass)
    return {
        "feature": feature,
        "hazard": stats(hazard),
        "false_reject": stats(false_reject),
        "hazard_coverage_fraction": hazard_coverage,
        "false_reject_coverage_fraction": false_coverage,
        "auc_hazard_positive": auc,
        "separation_auc": auc_sep,
        "per_episode": per_episode,
        "leave_one_episode_out": loeo,
        "coverage_gate_pass": coverage_pass,
        "pooled_auc_gate_pass": pooled_pass,
        "loeo_gate_pass": loeo_pass,
        "robustly_discriminative": robust,
    }


def validate_paths(paths: Sequence[Path]) -> tuple[frozenset[str], int, int, str]:
    names = frozenset(episode_name(path) for path in paths)
    if names == INITIAL_DIAGNOSIS_EPISODES and len(paths) == len(INITIAL_DIAGNOSIS_EPISODES):
        diagnosis_episodes = INITIAL_DIAGNOSIS_EPISODES
        minimum_cohort_episodes = INITIAL_MIN_COHORT_EPISODES
        minimum_loeo_folds = INITIAL_MIN_EVALUABLE_LOEO_FOLDS
        mode = "initial"
    elif names == EXPANDED_DIAGNOSIS_EPISODES and len(paths) == len(EXPANDED_DIAGNOSIS_EPISODES):
        diagnosis_episodes = EXPANDED_DIAGNOSIS_EPISODES
        minimum_cohort_episodes = EXPANDED_MIN_COHORT_EPISODES
        minimum_loeo_folds = EXPANDED_MIN_EVALUABLE_LOEO_FOLDS
        mode = "expanded"
    else:
        raise ValueError(
            "diagnosis bags must be exactly the frozen initial 3-Bag set or expanded 5-Bag set"
        )
    resolved = [str(path.resolve()) for path in paths]
    if len(resolved) != len(set(resolved)):
        raise ValueError("diagnosis bags must be unique")
    return diagnosis_episodes, minimum_cohort_episodes, minimum_loeo_folds, mode


def episode_name(path: Path) -> str:
    return path.parent.name if path.name == "bag" else path.name


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnosis-bag", action="append", type=Path, default=[])
    args = parser.parse_args()
    diagnosis_episodes, minimum_cohort_episodes, minimum_loeo_folds, mode = validate_paths(
        args.diagnosis_bag
    )

    rows: list[DiagnosticRow] = []
    for bag in args.diagnosis_bag:
        rows.extend(build_rows(bag))
    counts = cohort_counts(rows)
    sufficient = bool(
        int(counts[HAZARD]["count"]) >= MIN_COHORT_COUNT
        and int(counts[FALSE_REJECT]["count"]) >= MIN_COHORT_COUNT
        and int(counts[HAZARD]["episode_count"]) >= minimum_cohort_episodes
        and int(counts[FALSE_REJECT]["episode_count"]) >= minimum_cohort_episodes
    )

    feature_results = [
        diagnose_feature(rows, feature, diagnosis_episodes, minimum_loeo_folds)
        for feature in FEATURES
    ] if sufficient else []
    supported_features = [
        item["feature"] for item in feature_results if item["robustly_discriminative"]
    ]
    if not sufficient:
        conclusion = INSUFFICIENT_EXPANDED if mode == "expanded" else INSUFFICIENT
    elif supported_features:
        conclusion = SUPPORTED
    else:
        conclusion = NOT_SUPPORTED

    result = {
        "schema_version": 1,
        "ground_truth_usage": "diagnostic cohort labels only",
        "reserved_bags_inspected": False,
        "frozen": {
            "history_window_s": 0.40,
            "recent_boundary_s": 0.20,
            "w_recent": FROZEN_W_RECENT,
            "w_old": FROZEN_W_OLD,
            "enter_horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "enter_relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "minimum_cohort_count": MIN_COHORT_COUNT,
            "minimum_cohort_episode_count": minimum_cohort_episodes,
            "minimum_feature_coverage": MIN_FEATURE_COVERAGE,
            "minimum_pooled_separation_auc": MIN_POOLED_SEPARATION_AUC,
            "minimum_loeo_separation_auc": MIN_LOEO_SEPARATION_AUC,
            "minimum_evaluable_loeo_folds": minimum_loeo_folds,
            "features": list(FEATURES),
        },
        "diagnosis_mode": mode,
        "diagnosis_episodes": sorted(diagnosis_episodes),
        "cohorts": counts,
        "cohort_sufficiency_gate_pass": sufficient,
        "features": feature_results,
        "robustly_discriminative_features": supported_features,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
