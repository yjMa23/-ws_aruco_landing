#!/usr/bin/env python3
"""Evaluate Reactive/Predictive Landing Window A/B without feeding Ground Truth online."""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    Q_BODY_DECK,
    Q_NED_ENU,
    RigidState,
    finite,
    interpolate_truth,
    load_ros_modules,
    normal_and_yaw,
    normalize_quaternion,
    normalize_quaternion_or_none,
    quaternion_multiply,
    stamp_seconds,
)

DECISION_TOPIC = "/landing/predictive_window/decision"
DEFAULT_TRUSTED_HORIZON_S = 0.70
DEFAULT_SAMPLE_PERIOD_S = 0.05
DEFAULT_TILT_LIMIT_DEG = 5.0
DEFAULT_PREDICTIVE_GUARD_TILT_DEG = 3.0
TIME_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class PredictiveWindowDecision:
    sequence: int
    evaluation_time_s: float
    prediction_age_s: float
    reactive_open: bool
    predictive_open: bool
    reject_reasons: int
    safe_lookahead_s: float
    evaluated_horizon_s: float
    predicted_earliest_unsafe_s: float | None
    max_future_tilt_deg: float
    max_future_vertical_mps: float
    max_future_angular_degps: float


@dataclass(frozen=True)
class GroundTruthWindowLabel:
    future_safe: bool
    earliest_unsafe_s: float | None
    max_tilt_deg: float


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    weight = position - lower
    return float(ordered[lower] * (1.0 - weight) + ordered[upper] * weight)


def scalar_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def parse_decision(values: Sequence[float]) -> PredictiveWindowDecision:
    if len(values) != 12 or not finite(values):
        raise ValueError(f"predictive decision must contain 12 finite values, got {len(values)}")
    sequence_float = float(values[0])
    sequence = int(round(sequence_float))
    if sequence < 0 or abs(sequence_float - sequence) > 1.0e-9:
        raise ValueError("decision sequence must be a non-negative integer")
    reactive_raw = float(values[3])
    predictive_raw = float(values[4])
    if reactive_raw not in (0.0, 1.0) or predictive_raw not in (0.0, 1.0):
        raise ValueError("window-open fields must be encoded as 0 or 1")
    reasons_float = float(values[5])
    reasons = int(round(reasons_float))
    if reasons < 0 or abs(reasons_float - reasons) > 1.0e-9:
        raise ValueError("reject-reason bitmask must be a non-negative integer")
    earliest = float(values[8])
    if earliest < 0.0:
        earliest_value: float | None = None
    else:
        earliest_value = earliest
    return PredictiveWindowDecision(
        sequence=sequence,
        evaluation_time_s=float(values[1]),
        prediction_age_s=float(values[2]),
        reactive_open=bool(reactive_raw),
        predictive_open=bool(predictive_raw),
        reject_reasons=reasons,
        safe_lookahead_s=float(values[6]),
        evaluated_horizon_s=float(values[7]),
        predicted_earliest_unsafe_s=earliest_value,
        max_future_tilt_deg=float(values[9]),
        max_future_vertical_mps=float(values[10]),
        max_future_angular_degps=float(values[11]),
    )


def deck_tilt_deg(orientation_deck_to_ned: Sequence[float]) -> float:
    normal, _ = normal_and_yaw(orientation_deck_to_ned)
    dot = max(-1.0, min(1.0, -normal[2]))
    return math.degrees(math.acos(dot))


def ground_truth_label(
    deck_truth: Sequence[RigidState],
    evaluation_time_s: float,
    trusted_horizon_s: float,
    sample_period_s: float,
    tilt_limit_deg: float,
) -> GroundTruthWindowLabel | None:
    if (
        not finite((evaluation_time_s, trusted_horizon_s, sample_period_s, tilt_limit_deg))
        or trusted_horizon_s <= 0.0
        or sample_period_s <= 0.0
        or tilt_limit_deg <= 0.0
    ):
        raise ValueError("invalid Ground Truth labeling parameters")
    step_count_float = trusted_horizon_s / sample_period_s
    step_count = int(round(step_count_float))
    if abs(step_count_float - step_count) > TIME_TOLERANCE_S:
        raise ValueError("trusted horizon must be an integer multiple of sample period")

    earliest_unsafe_s: float | None = None
    max_tilt_deg = 0.0
    for index in range(step_count + 1):
        relative_time_s = sample_period_s * index
        truth = interpolate_truth(deck_truth, evaluation_time_s + relative_time_s)
        if truth is None:
            return None
        tilt_deg = deck_tilt_deg(truth.orientation)
        max_tilt_deg = max(max_tilt_deg, tilt_deg)
        if earliest_unsafe_s is None and tilt_deg > tilt_limit_deg:
            earliest_unsafe_s = relative_time_s
    return GroundTruthWindowLabel(
        future_safe=earliest_unsafe_s is None,
        earliest_unsafe_s=earliest_unsafe_s,
        max_tilt_deg=max_tilt_deg,
    )


def score_decisions(
    decisions: Sequence[PredictiveWindowDecision],
    deck_truth: Sequence[RigidState],
    trusted_horizon_s: float = DEFAULT_TRUSTED_HORIZON_S,
    sample_period_s: float = DEFAULT_SAMPLE_PERIOD_S,
    tilt_limit_deg: float = DEFAULT_TILT_LIMIT_DEG,
    predictive_guard_tilt_deg: float | None = None,
) -> dict[str, Any]:
    if not decisions:
        raise ValueError("no predictive-window decisions available")
    sequence_gaps = 0
    time_regressions = 0
    startup_zero_time_duplicates = 0
    invalid_time_duplicates = 0
    for previous, current in zip(decisions, decisions[1:]):
        if current.sequence != previous.sequence + 1:
            sequence_gaps += 1
        if current.evaluation_time_s < previous.evaluation_time_s - TIME_TOLERANCE_S:
            time_regressions += 1
        elif current.evaluation_time_s <= previous.evaluation_time_s + TIME_TOLERANCE_S:
            startup_zero = (
                abs(previous.evaluation_time_s) <= TIME_TOLERANCE_S
                and abs(current.evaluation_time_s) <= TIME_TOLERANCE_S
                and not previous.reactive_open
                and not current.reactive_open
                and not previous.predictive_open
                and not current.predictive_open
            )
            if startup_zero:
                startup_zero_time_duplicates += 1
            else:
                invalid_time_duplicates += 1

    if predictive_guard_tilt_deg is not None and (
        not math.isfinite(predictive_guard_tilt_deg)
        or predictive_guard_tilt_deg <= 0.0
        or predictive_guard_tilt_deg > tilt_limit_deg
    ):
        raise ValueError("predictive guard tilt must be finite, positive and no larger than physical limit")

    def effective_predictive_open(decision: PredictiveWindowDecision) -> bool:
        if not decision.predictive_open:
            return False
        if predictive_guard_tilt_deg is None:
            return True
        return decision.max_future_tilt_deg <= predictive_guard_tilt_deg + TIME_TOLERANCE_S

    predictive_precedes_reactive = sum(
        effective_predictive_open(decision) and not decision.reactive_open for decision in decisions
    )
    reactive_open_count = sum(decision.reactive_open for decision in decisions)
    raw_predictive_open_count = sum(decision.predictive_open for decision in decisions)
    predictive_open_count = sum(effective_predictive_open(decision) for decision in decisions)
    disagreement_count = sum(
        decision.reactive_open != effective_predictive_open(decision) for decision in decisions
    )

    labeled_reactive = 0
    gt_out_of_bounds = 0
    true_open = 0
    false_safe = 0
    true_veto = 0
    missed_safe = 0
    veto_lead_s: list[float] = []
    earliest_unsafe_abs_error_s: list[float] = []
    max_tilt_prediction_abs_error_deg: list[float] = []

    for decision in decisions:
        if not decision.reactive_open:
            continue
        label = ground_truth_label(
            deck_truth,
            decision.evaluation_time_s,
            trusted_horizon_s,
            sample_period_s,
            tilt_limit_deg,
        )
        if label is None:
            gt_out_of_bounds += 1
            continue
        labeled_reactive += 1
        max_tilt_prediction_abs_error_deg.append(
            abs(decision.max_future_tilt_deg - label.max_tilt_deg)
        )
        predictive_open = effective_predictive_open(decision)
        if predictive_open and label.future_safe:
            true_open += 1
        elif predictive_open and not label.future_safe:
            false_safe += 1
        elif not predictive_open and not label.future_safe:
            true_veto += 1
            assert label.earliest_unsafe_s is not None
            veto_lead_s.append(label.earliest_unsafe_s)
        else:
            missed_safe += 1

        if (
            decision.predicted_earliest_unsafe_s is not None
            and label.earliest_unsafe_s is not None
        ):
            earliest_unsafe_abs_error_s.append(
                abs(decision.predicted_earliest_unsafe_s - label.earliest_unsafe_s)
            )

    unsafe_truth_count = true_veto + false_safe
    safe_truth_count = true_open + missed_safe
    predictive_positive_count = true_open + false_safe
    confusion_total = true_open + false_safe + true_veto + missed_safe
    result = {
        "schema_version": 1,
        "configuration": {
            "trusted_horizon_s": trusted_horizon_s,
            "sample_period_s": sample_period_s,
            "tilt_limit_deg": tilt_limit_deg,
            "predictive_guard_tilt_deg": predictive_guard_tilt_deg,
            "ground_truth_usage": "offline scoring only",
        },
        "decision_stream": {
            "count": len(decisions),
            "sequence_gaps": sequence_gaps,
            "time_regressions": time_regressions,
            "startup_zero_time_duplicates": startup_zero_time_duplicates,
            "invalid_time_duplicates": invalid_time_duplicates,
            "reactive_open_count": reactive_open_count,
            "raw_predictive_open_count": raw_predictive_open_count,
            "predictive_open_count": predictive_open_count,
            "disagreement_count": disagreement_count,
            "predictive_precedes_reactive_count": predictive_precedes_reactive,
        },
        "ground_truth_labeling": {
            "labeled_reactive_count": labeled_reactive,
            "future_ground_truth_out_of_bounds": gt_out_of_bounds,
        },
        "confusion": {
            "true_open": true_open,
            "false_safe": false_safe,
            "true_veto": true_veto,
            "missed_safe_window": missed_safe,
            "total": confusion_total,
        },
        "rates": {
            "predictive_open_precision": (
                true_open / predictive_positive_count if predictive_positive_count else None
            ),
            "unsafe_window_rejection_rate": (
                true_veto / unsafe_truth_count if unsafe_truth_count else None
            ),
            "safe_window_retention_rate": (
                true_open / safe_truth_count if safe_truth_count else None
            ),
        },
        "timing": {
            "true_veto_ground_truth_lead_s": scalar_summary(veto_lead_s),
            "earliest_unsafe_abs_error_s": scalar_summary(earliest_unsafe_abs_error_s),
        },
        "prediction_error": {
            "future_max_tilt_abs_error_deg": scalar_summary(
                max_tilt_prediction_abs_error_deg
            ),
        },
    }
    result["gates"] = {
        "decision_sequence_contiguous": sequence_gaps == 0,
        "decision_time_valid_after_startup": (
            time_regressions == 0 and invalid_time_duplicates == 0
        ),
        "predictive_never_precedes_reactive": predictive_precedes_reactive == 0,
        "false_safe_zero": false_safe == 0,
        "passed": (
            sequence_gaps == 0
            and time_regressions == 0
            and invalid_time_duplicates == 0
            and predictive_precedes_reactive == 0
            and false_safe == 0
            and labeled_reactive > 0
        ),
    }
    return result


def load_bag(bag_path: Path) -> tuple[list[PredictiveWindowDecision], list[RigidState]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, DECISION_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required predictive-window topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    decisions: list[PredictiveWindowDecision] = []
    deck_truth: list[RigidState] = []
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == DECISION_TOPIC:
            decisions.append(parse_decision(message.data))
            continue

        pose = message.pose.pose
        twist = message.twist.twist
        q_enu_body = normalize_quaternion_or_none(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        )
        values = (
            pose.position.x,
            pose.position.y,
            pose.position.z,
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z,
        )
        if q_enu_body is None or not finite(values):
            continue
        q_ned_body = normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body))
        deck_truth.append(
            RigidState(
                stamp_seconds(message.header.stamp),
                (pose.position.x, pose.position.y, pose.position.z),
                normalize_quaternion(quaternion_multiply(q_ned_body, Q_BODY_DECK)),
                (twist.linear.y, twist.linear.x, -twist.linear.z),
                (twist.angular.x, twist.angular.y, twist.angular.z),
            )
        )

    decisions.sort(key=lambda item: item.sequence)
    deck_truth.sort(key=lambda item: item.time_s)
    if not deck_truth:
        raise RuntimeError("no valid deck Ground Truth for offline scoring")
    return decisions, deck_truth


def evaluate(
    bag_path: Path,
    trusted_horizon_s: float = DEFAULT_TRUSTED_HORIZON_S,
    sample_period_s: float = DEFAULT_SAMPLE_PERIOD_S,
    tilt_limit_deg: float = DEFAULT_TILT_LIMIT_DEG,
    predictive_guard_tilt_deg: float | None = None,
) -> dict[str, Any]:
    decisions, deck_truth = load_bag(bag_path)
    result = score_decisions(
        decisions,
        deck_truth,
        trusted_horizon_s=trusted_horizon_s,
        sample_period_s=sample_period_s,
        tilt_limit_deg=tilt_limit_deg,
        predictive_guard_tilt_deg=predictive_guard_tilt_deg,
    )
    result["bag"] = str(bag_path)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--trusted-horizon-s", type=float, default=DEFAULT_TRUSTED_HORIZON_S)
    parser.add_argument("--sample-period-s", type=float, default=DEFAULT_SAMPLE_PERIOD_S)
    parser.add_argument("--tilt-limit-deg", type=float, default=DEFAULT_TILT_LIMIT_DEG)
    parser.add_argument(
        "--predictive-guard-tilt-deg",
        type=float,
        default=None,
        help="offline counterfactual guard applied in addition to recorded predictive-open",
    )
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    result = evaluate(
        args.bag,
        trusted_horizon_s=args.trusted_horizon_s,
        sample_period_s=args.sample_period_s,
        tilt_limit_deg=args.tilt_limit_deg,
        predictive_guard_tilt_deg=args.predictive_guard_tilt_deg,
    )
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if result["gates"]["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
