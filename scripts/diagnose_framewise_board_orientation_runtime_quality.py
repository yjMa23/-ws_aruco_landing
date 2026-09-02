#!/usr/bin/env python3
"""Diagnose whether runtime-observable per-frame quality discriminates Board-orientation error tails."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np
from scipy.stats import rankdata

from diagnose_joint_visual_twist_error_source_oracle import camera_relative_init
from evaluate_raw_image_multiframe_planar_board_twist import (
    all_object_points_in_front,
    deck_normal_faces_camera,
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
    reprojection_rmse,
)
import diagnose_historical_raw_board_orientation_temporal_structure as temporal
import evaluate_raw_board_orientation_current_history_oracle_decomposition as current_history
import evaluate_visual_inertial_historical_camera_relative_rotation as vi0
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as parent

FROZEN_ERROR_TAIL_RAD = 0.007280286890194448
FROZEN_HISTORICAL_SAMPLE_COUNT = 3907
FROZEN_UNIQUE_COHORT_TOLERANCE_S = 1.0e-12
FROZEN_REPRODUCTION_TOLERANCE_RAD = 1.0e-10
RELATIVE_INIT_POSITION_TOLERANCE_M = 1.0e-12
RELATIVE_INIT_ROTATION_TOLERANCE_RAD = 1.0e-7
FEATURE_COVERAGE_GATE = 0.99
POOLED_AUC_GATE = 0.80
WORST_BLOCK_AUC_GATE = 0.75
CHRONOLOGICAL_BLOCK_COUNT = 5

FEATURE_PRECEDENCE = (
    "reprojection_rmse_px",
    "fronto_parallel_score",
    "ippe_ambiguity_risk",
    "inverse_corner_spread",
    "marker_scarcity",
)

PROVENANCE_MISMATCH = "FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_PROVENANCE_MISMATCH"
SUPPORTED = "FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_SUPPORTED"
NOT_SUPPORTED = "FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED"


@dataclass(frozen=True)
class RuntimeFeatureRow:
    sample_time_s: float
    features: dict[str, float | None]


def _frames_equal(first: Any, second: Any) -> bool:
    if abs(float(first.sample_time_s) - float(second.sample_time_s)) > FROZEN_UNIQUE_COHORT_TOLERANCE_S:
        return False
    first_pos, first_rot = camera_relative_init(first)
    second_pos, second_rot = camera_relative_init(second)
    return bool(
        np.array_equal(first.camera_matrix, second.camera_matrix)
        and np.array_equal(first.distortion, second.distortion)
        and np.array_equal(first.object_points_deck, second.object_points_deck)
        and np.array_equal(first.image_points_px, second.image_points_px)
        and float(np.linalg.norm(first_pos - second_pos)) <= RELATIVE_INIT_POSITION_TOLERANCE_M
        and parent.rotation_geodesic(first_rot, second_rot) <= RELATIVE_INIT_ROTATION_TOLERANCE_RAD
    )


def collect_unique_historical_frames(families: dict[str, Any]) -> tuple[list[Any], int, int]:
    """De-duplicate repeated historical frames by sample time while enforcing exact raw-frame invariants."""
    occurrences = [
        frame
        for window in families["p0_windows"]
        for frame in window.frames[:-1]
    ]
    occurrences.sort(key=lambda frame: float(frame.sample_time_s))
    unique: list[Any] = []
    duplicate_count = 0
    duplicate_mismatch_count = 0
    for frame in occurrences:
        if unique and abs(float(frame.sample_time_s) - float(unique[-1].sample_time_s)) <= FROZEN_UNIQUE_COHORT_TOLERANCE_S:
            duplicate_count += 1
            if not _frames_equal(unique[-1], frame):
                duplicate_mismatch_count += 1
            continue
        unique.append(frame)
    return unique, duplicate_count, duplicate_mismatch_count


def _reprojection_feature(frame: Any) -> float | None:
    try:
        position_camera_deck, rotation_camera_deck = camera_relative_init(frame)
        rvec, _ = cv2.Rodrigues(np.asarray(rotation_camera_deck, dtype=np.float64).reshape(3, 3))
        value = reprojection_rmse(
            np.asarray(frame.object_points_deck, dtype=np.float64),
            np.asarray(frame.image_points_px, dtype=np.float64),
            rvec,
            np.asarray(position_camera_deck, dtype=np.float64).reshape(3, 1),
            np.asarray(frame.camera_matrix, dtype=np.float64),
            np.asarray(frame.distortion, dtype=np.float64),
        )
    except (ValueError, cv2.error):
        return None
    return float(value) if math.isfinite(value) and value >= 0.0 else None


def _fronto_parallel_feature(frame: Any) -> float | None:
    try:
        _position, rotation = camera_relative_init(frame)
        normal = np.asarray(rotation, dtype=np.float64).reshape(3, 3) @ np.array([0.0, 0.0, 1.0])
    except ValueError:
        return None
    value = -float(normal[2])
    return value if math.isfinite(value) else None


def _ambiguity_risk_from_rmses(rmses: Sequence[float]) -> float | None:
    legal = sorted(float(value) for value in rmses if math.isfinite(float(value)) and float(value) >= 0.0)
    if len(legal) < 2:
        return None
    return -(legal[1] - legal[0])


def _ippe_ambiguity_feature(frame: Any) -> float | None:
    object_points = np.asarray(frame.object_points_deck, dtype=np.float64).reshape(-1, 3)
    image_points = np.asarray(frame.image_points_px, dtype=np.float64).reshape(-1, 2)
    if len(object_points) < 8 or len(object_points) != len(image_points):
        return None
    plane_z = float(np.mean(object_points[:, 2]))
    if not math.isfinite(plane_z) or float(np.max(np.abs(object_points[:, 2] - plane_z))) > 1.0e-6:
        return None
    solver_points = object_points.copy()
    solver_points[:, 2] -= plane_z
    try:
        result = cv2.solvePnPGeneric(
            solver_points,
            image_points,
            np.asarray(frame.camera_matrix, dtype=np.float64),
            np.asarray(frame.distortion, dtype=np.float64),
            flags=cv2.SOLVEPNP_IPPE,
        )
    except cv2.error:
        return None
    if not result or not bool(result[0]):
        return None
    plane_origin = np.array([0.0, 0.0, plane_z], dtype=np.float64)
    rmses: list[float] = []
    for raw_rvec, raw_solver_tvec in zip(result[1], result[2]):
        rvec = np.asarray(raw_rvec, dtype=np.float64).reshape(3, 1)
        solver_tvec = np.asarray(raw_solver_tvec, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(solver_tvec)):
            continue
        rotation, _ = cv2.Rodrigues(rvec)
        tvec = solver_tvec - rotation @ plane_origin
        if not all_object_points_in_front(object_points, rotation, tvec) or not deck_normal_faces_camera(rotation):
            continue
        rmse = reprojection_rmse(
            object_points,
            image_points,
            rvec,
            tvec.reshape(3, 1),
            np.asarray(frame.camera_matrix, dtype=np.float64),
            np.asarray(frame.distortion, dtype=np.float64),
        )
        if math.isfinite(rmse) and rmse >= 0.0:
            rmses.append(float(rmse))
    return _ambiguity_risk_from_rmses(rmses)


def _inverse_corner_spread_feature(frame: Any) -> float | None:
    image_points = np.asarray(frame.image_points_px, dtype=np.float64).reshape(-1, 2)
    if len(image_points) < 2 or not np.all(np.isfinite(image_points)):
        return None
    try:
        normalized = cv2.undistortPoints(
            image_points.reshape(-1, 1, 2),
            np.asarray(frame.camera_matrix, dtype=np.float64),
            np.asarray(frame.distortion, dtype=np.float64),
        ).reshape(-1, 2)
    except cv2.error:
        return None
    centered = normalized - np.mean(normalized, axis=0)
    spread = math.sqrt(float(np.mean(np.sum(centered * centered, axis=1))))
    if not math.isfinite(spread) or spread <= 0.0:
        return None
    return 1.0 / spread


def _marker_scarcity_feature(frame: Any) -> float | None:
    corner_count = int(np.asarray(frame.image_points_px).reshape(-1, 2).shape[0])
    if corner_count < 8 or corner_count % 4 != 0:
        return None
    return -float(corner_count // 4)


def runtime_feature_row(frame: Any) -> RuntimeFeatureRow:
    """Generate all pre-registered same-frame features without Ground Truth."""
    return RuntimeFeatureRow(
        float(frame.sample_time_s),
        {
            "reprojection_rmse_px": _reprojection_feature(frame),
            "fronto_parallel_score": _fronto_parallel_feature(frame),
            "ippe_ambiguity_risk": _ippe_ambiguity_feature(frame),
            "inverse_corner_spread": _inverse_corner_spread_feature(frame),
            "marker_scarcity": _marker_scarcity_feature(frame),
        },
    )


def generate_runtime_feature_rows(frames: Sequence[Any]) -> list[RuntimeFeatureRow]:
    return [runtime_feature_row(frame) for frame in frames]


def _pearson(first: Sequence[float], second: Sequence[float]) -> float | None:
    x = np.asarray(first, dtype=np.float64)
    y = np.asarray(second, dtype=np.float64)
    if x.size < 2 or x.shape != y.shape or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)):
        return None
    x -= np.mean(x)
    y -= np.mean(y)
    denominator = float(np.linalg.norm(x) * np.linalg.norm(y))
    return float(np.dot(x, y) / denominator) if denominator > 0.0 else None


def _spearman(first: Sequence[float], second: Sequence[float]) -> float | None:
    if len(first) < 2 or len(first) != len(second):
        return None
    return _pearson(rankdata(first, method="average"), rankdata(second, method="average"))


def roc_auc(labels: Sequence[bool], risk_scores: Sequence[float]) -> float | None:
    labels_array = np.asarray(labels, dtype=bool)
    scores = np.asarray(risk_scores, dtype=np.float64)
    if labels_array.size < 2 or labels_array.shape != scores.shape or not np.all(np.isfinite(scores)):
        return None
    positives = int(np.count_nonzero(labels_array))
    negatives = int(labels_array.size - positives)
    if positives == 0 or negatives == 0:
        return None
    ranks = rankdata(scores, method="average")
    positive_rank_sum = float(np.sum(ranks[labels_array]))
    return (positive_rank_sum - positives * (positives + 1) / 2.0) / (positives * negatives)


def chronological_blocks(row_count: int) -> list[np.ndarray]:
    return [np.asarray(block, dtype=np.int64) for block in np.array_split(np.arange(row_count), CHRONOLOGICAL_BLOCK_COUNT)]


def discrimination_gate(score: dict[str, Any]) -> bool:
    return bool(
        float(score["coverage"]) >= FEATURE_COVERAGE_GATE - 1.0e-12
        and score["pooled_auc"] is not None
        and float(score["pooled_auc"]) >= POOLED_AUC_GATE - 1.0e-12
        and int(score["evaluable_block_count"]) == CHRONOLOGICAL_BLOCK_COUNT
        and score["worst_block_auc"] is not None
        and float(score["worst_block_auc"]) >= WORST_BLOCK_AUC_GATE - 1.0e-12
    )


def select_supported_feature(feature_scores: dict[str, dict[str, Any]]) -> str | None:
    for name in FEATURE_PRECEDENCE:
        if discrimination_gate(feature_scores[name]):
            return name
    return None


def classify(provenance_pass: bool, selected_feature: str | None) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    return SUPPORTED if selected_feature is not None else NOT_SUPPORTED


def score_features(
    rows: Sequence[RuntimeFeatureRow],
    physical_errors: Sequence[float],
) -> dict[str, Any]:
    errors = np.asarray(physical_errors, dtype=np.float64)
    labels = errors >= FROZEN_ERROR_TAIL_RAD
    blocks = chronological_blocks(len(rows))
    scores: dict[str, Any] = {}
    for name in FEATURE_PRECEDENCE:
        valid_indices = [
            index
            for index, row in enumerate(rows)
            if row.features[name] is not None and math.isfinite(float(row.features[name]))
        ]
        values = [float(rows[index].features[name]) for index in valid_indices]
        feature_errors = [float(errors[index]) for index in valid_indices]
        feature_labels = [bool(labels[index]) for index in valid_indices]
        block_aucs: list[float | None] = []
        for block in blocks:
            block_valid = [
                int(index)
                for index in block
                if rows[int(index)].features[name] is not None
                and math.isfinite(float(rows[int(index)].features[name]))
            ]
            block_aucs.append(
                roc_auc(
                    [bool(labels[index]) for index in block_valid],
                    [float(rows[index].features[name]) for index in block_valid],
                )
            )
        evaluable = [float(value) for value in block_aucs if value is not None]
        entry = {
            "valid_count": len(valid_indices),
            "coverage": len(valid_indices) / len(rows) if rows else 0.0,
            "distribution": numeric_summary(values),
            "pearson_with_error": _pearson(values, feature_errors),
            "spearman_with_error": _spearman(values, feature_errors),
            "pooled_auc": roc_auc(feature_labels, values),
            "chronological_block_aucs": block_aucs,
            "evaluable_block_count": len(evaluable),
            "worst_block_auc": min(evaluable) if evaluable else None,
        }
        entry["supported"] = discrimination_gate(entry)
        scores[name] = entry
    return scores


def _physical_visual_rotation(
    frame: Any,
    deck_truth: Sequence[Any],
    uav_truth: Sequence[Any],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> np.ndarray | None:
    uav_pose = parent.interpolate_ground_truth_pose(uav_truth, float(frame.sample_time_s))
    deck_pose = parent.interpolate_ground_truth_pose(deck_truth, float(frame.sample_time_s))
    if uav_pose is None or deck_pose is None:
        return None
    _camera_position, camera_rotation = parent.ground_truth_camera_pose(
        uav_pose, camera_translation_frd_m, camera_orientation_wxyz
    )
    deck_rotation = quaternion_to_rotation_matrix(deck_pose.orientation_wxyz)
    ideal = camera_rotation.T @ deck_rotation
    return ideal if vi0.is_proper_rotation(ideal) else None


def _physical_orientation_error(
    frame: Any,
    deck_truth: Sequence[Any],
    uav_truth: Sequence[Any],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> float | None:
    ideal = _physical_visual_rotation(
        frame, deck_truth, uav_truth, camera_translation_frd_m, camera_orientation_wxyz
    )
    if ideal is None:
        return None
    try:
        raw = vi0.recover_visual_board_rotation(frame)
    except ValueError:
        return None
    residual = temporal.orientation_residual(ideal, raw)
    return float(np.linalg.norm(residual)) if residual is not None else None


def evaluate(episode_root: Path) -> dict[str, Any]:
    families = vi0.runtime_families(episode_root)
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "history_window_s": 0.15,
            "error_tail_rad": FROZEN_ERROR_TAIL_RAD,
            "feature_coverage_gate": FEATURE_COVERAGE_GATE,
            "pooled_auc_gate": POOLED_AUC_GATE,
            "worst_block_auc_gate": WORST_BLOCK_AUC_GATE,
            "chronological_block_count": CHRONOLOGICAL_BLOCK_COUNT,
            "feature_precedence": list(FEATURE_PRECEDENCE),
        },
        "runtime_source": {
            key: value
            for key, value in families.items()
            if key not in ("p0_windows", "g2_windows", "vi0_windows")
        },
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "production_modified": False,
        "ground_truth_usage": (
            "all unique-frame runtime features are generated before GT load; GT is used only for frozen physical orientation-error labels/scoring"
        ),
    }
    runtime_pass = bool(
        vi0.predecessor_provenance_pass(families)
        and vi0.runtime_support_pass(families)
        and int(families["eligible_runtime_window_count"]) == current_history.FROZEN_ELIGIBLE_WINDOWS
        and int(families["vi0_origin_count"]) == current_history.FROZEN_B0_ORIGINS
    )
    result["runtime_predecessor_pass"] = runtime_pass
    if not runtime_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    unique_frames, duplicate_count, duplicate_mismatch_count = collect_unique_historical_frames(families)
    feature_rows = generate_runtime_feature_rows(unique_frames)
    result["runtime_feature_provenance"] = {
        "historical_occurrence_count": sum(len(window.frames) - 1 for window in families["p0_windows"]),
        "unique_frame_count": len(unique_frames),
        "duplicate_count": duplicate_count,
        "duplicate_mismatch_count": duplicate_mismatch_count,
        "feature_row_count": len(feature_rows),
    }
    if duplicate_mismatch_count != 0 or len(feature_rows) != len(unique_frames) or not unique_frames:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(episode_root)
    deck_truth, uav_truth = parent.load_pose_oracles(episode_root)
    source_score = vi0.score_relative_attitude_source(
        families, uav_truth, camera_translation, camera_orientation
    )
    predecessor_pass = current_history.predecessor_reproduction_pass(families, source_score)
    result["predecessor_source_score"] = source_score
    result["predecessor_reproduction_pass"] = predecessor_pass
    if not predecessor_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    expanded_errors: list[float] = []
    gt_missing_count = 0
    for window in families["p0_windows"]:
        for frame in window.frames[:-1]:
            error = _physical_orientation_error(
                frame, deck_truth, uav_truth, camera_translation, camera_orientation
            )
            if error is None:
                gt_missing_count += 1
            else:
                expanded_errors.append(error)
    expanded_summary = numeric_summary(expanded_errors)
    frozen_tail_reproduction_error = (
        abs(float(expanded_summary["p95"]) - FROZEN_ERROR_TAIL_RAD)
        if expanded_summary["p95"] is not None
        else None
    )
    result["expanded_frozen_target_reproduction"] = {
        "historical_sample_count": len(expanded_errors),
        "gt_missing_count": gt_missing_count,
        "orientation_error_rad": expanded_summary,
        "frozen_p95_reproduction_error_rad": frozen_tail_reproduction_error,
    }
    if (
        len(expanded_errors) != FROZEN_HISTORICAL_SAMPLE_COUNT
        or gt_missing_count != 0
        or frozen_tail_reproduction_error is None
        or frozen_tail_reproduction_error > FROZEN_REPRODUCTION_TOLERANCE_RAD
    ):
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    unique_errors: list[float] = []
    unique_gt_missing = 0
    for frame in unique_frames:
        error = _physical_orientation_error(
            frame, deck_truth, uav_truth, camera_translation, camera_orientation
        )
        if error is None:
            unique_gt_missing += 1
            unique_errors.append(math.nan)
        else:
            unique_errors.append(error)
    if unique_gt_missing != 0 or not np.all(np.isfinite(unique_errors)):
        result["unique_gt_missing_count"] = unique_gt_missing
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    labels = np.asarray(unique_errors) >= FROZEN_ERROR_TAIL_RAD
    result["unique_target"] = {
        "frame_count": len(unique_errors),
        "tail_positive_count": int(np.count_nonzero(labels)),
        "tail_prevalence": float(np.mean(labels)) if len(labels) else None,
        "orientation_error_rad": numeric_summary(unique_errors),
    }
    feature_scores = score_features(feature_rows, unique_errors)
    result["feature_scores"] = feature_scores
    selected = select_supported_feature(feature_scores)
    result["selected_runtime_quality_signal"] = selected
    result["conclusion"] = classify(True, selected)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
