#!/usr/bin/env python3
"""Diagnose old/new rigid-body Landing Window false-open reproducibility.

Ground Truth is offline-only.  This script compares exactly two frozen episode
folders and never changes controller thresholds or generates new SITL data.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import statistics
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import yaml

from analyze_causal_relative_velocity_innovation_lead import load_replay_events
from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, load_episode
from dynamic_physical_truth import load_physical_truth, physical_relative_truth
from evaluate_deck_motion_shadow import load_ros_modules

OPEN_TOPIC = "/landing/window_open"
REJECT_TOPIC = "/landing/window_reject_reasons"
DURATION_TOPIC = "/landing/window_satisfied_duration"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
DECK_ODOMETRY_TOPIC = "/landing/estimated_deck_odometry"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"

HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
REQUIRED_DWELL_S = 1.0
PAIR_TOLERANCE_S = 0.03

CLASS_CONFIG = "CONFIG_PROVENANCE_DIFFERENCE_EXPLAINS_FALSE_OPEN"
CLASS_PHASE = "STATE_PHASE_NONDETERMINISM_EXPLAINS_FALSE_OPEN"
CLASS_SPEED = "ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE"
CLASS_POSITION = "ONLINE_HORIZONTAL_POSITION_ESTIMATION_FALSE_SAFE"
CLASS_TIMING = "TIMING_ALIGNMENT_SEMANTICS_EXPLAINS_FALSE_OPEN"
CLASS_MULTI = "MULTI_FACTOR_FALSE_OPEN"
CLASS_UNKNOWN = "ROOT_CAUSE_NOT_IDENTIFIED"


@dataclass(frozen=True)
class ScalarSample:
    time_s: float
    value: float


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class MpcSample:
    receipt_time_s: float
    sim_time_s: float
    online_error_n: float
    online_error_e: float
    online_rel_v_n: float
    online_rel_v_e: float
    gt_error_n: float
    gt_error_e: float
    gt_rel_v_n: float
    gt_rel_v_e: float

    @property
    def online_error_m(self) -> float:
        return math.hypot(self.online_error_n, self.online_error_e)

    @property
    def online_speed_mps(self) -> float:
        return math.hypot(self.online_rel_v_n, self.online_rel_v_e)

    @property
    def gt_error_m(self) -> float:
        return math.hypot(self.gt_error_n, self.gt_error_e)

    @property
    def gt_speed_mps(self) -> float:
        return math.hypot(self.gt_rel_v_n, self.gt_rel_v_e)

    @property
    def position_vector_error_m(self) -> float:
        return math.hypot(
            self.online_error_n - self.gt_error_n,
            self.online_error_e - self.gt_error_e,
        )

    @property
    def velocity_vector_error_mps(self) -> float:
        return math.hypot(
            self.online_rel_v_n - self.gt_rel_v_n,
            self.online_rel_v_e - self.gt_rel_v_e,
        )

    @property
    def relative_velocity_cosine(self) -> float | None:
        online_norm = self.online_speed_mps
        gt_norm = self.gt_speed_mps
        if online_norm <= 1.0e-9 or gt_norm <= 1.0e-9:
            return None
        return (
            self.online_rel_v_n * self.gt_rel_v_n
            + self.online_rel_v_e * self.gt_rel_v_e
        ) / (online_norm * gt_norm)


def percentile(values: Sequence[float], q: float) -> float | None:
    clean = sorted(float(v) for v in values if math.isfinite(float(v)))
    if not clean:
        return None
    position = (len(clean) - 1) * q
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return clean[lower]
    ratio = position - lower
    return clean[lower] * (1.0 - ratio) + clean[upper] * ratio


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(v) for v in values if math.isfinite(float(v))]
    if not clean:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    return {
        "count": len(clean),
        "mean": statistics.fmean(clean),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "min": min(clean),
        "max": max(clean),
    }


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    digest.update(path.read_bytes())
    return digest.hexdigest()


def flatten_yaml(value: Any, prefix: str = "") -> dict[str, Any]:
    if isinstance(value, dict):
        result: dict[str, Any] = {}
        for key in sorted(value):
            child = f"{prefix}.{key}" if prefix else str(key)
            result.update(flatten_yaml(value[key], child))
        return result
    if isinstance(value, list):
        return {prefix: value}
    return {prefix: value}


def config_comparison(old_episode: Path, new_episode: Path) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for filename in ("controller_config.yaml", "detector_config.yaml", "scenario_config.yaml"):
        old_path = old_episode / filename
        new_path = new_episode / filename
        old_flat = flatten_yaml(yaml.safe_load(old_path.read_text(encoding="utf-8")))
        new_flat = flatten_yaml(yaml.safe_load(new_path.read_text(encoding="utf-8")))
        keys = sorted(set(old_flat) | set(new_flat))
        semantic = [
            {
                "key": key,
                "old": old_flat.get(key, "<MISSING>"),
                "new": new_flat.get(key, "<MISSING>"),
            }
            for key in keys
            if old_flat.get(key, "<MISSING>") != new_flat.get(key, "<MISSING>")
        ]
        result[filename] = {
            "old_sha256": sha256(old_path),
            "new_sha256": sha256(new_path),
            "byte_identical": sha256(old_path) == sha256(new_path),
            "semantic_difference_count": len(semantic),
            "semantic_differences": semantic,
        }
    return result


def nearest_vector(samples: Sequence[TimedVector2], time_s: float) -> TimedVector2 | None:
    if not samples:
        return None
    sample = min(samples, key=lambda item: abs(item.time_s - time_s))
    return sample if abs(sample.time_s - time_s) <= PAIR_TOLERANCE_S else None


def nearest_scalar(samples: Sequence[ScalarSample], time_s: float) -> ScalarSample | None:
    if not samples:
        return None
    sample = min(samples, key=lambda item: abs(item.time_s - time_s))
    return sample if abs(sample.time_s - time_s) <= PAIR_TOLERANCE_S else None


def nearest_deck_sim_time(deck: Sequence[Any], receipt_time_s: float) -> float:
    sample = min(deck, key=lambda item: abs(item.receipt_time_s - receipt_time_s))
    return float(sample.header_time_s)


def load_episode_trace(bag: Path) -> dict[str, Any]:
    _, _, states = load_episode(bag)
    deck, uav = load_physical_truth(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        OPEN_TOPIC,
        REJECT_TOPIC,
        DURATION_TOPIC,
        MPC_STATE_TOPIC,
        DECK_ODOMETRY_TOPIC,
        LOCAL_POSITION_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    types = {topic: get_message(topic_types[topic]) for topic in required}

    opens: list[ScalarSample] = []
    rejects: list[ScalarSample] = []
    durations: list[ScalarSample] = []
    raw_mpc: list[tuple[float, Any]] = []
    deck_velocity_estimates: list[TimedVector2] = []
    uav_velocity_estimates: list[TimedVector2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in types:
            continue
        receipt_time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, types[topic])
        if topic == OPEN_TOPIC:
            opens.append(ScalarSample(receipt_time_s, 1.0 if bool(message.data) else 0.0))
        elif topic == REJECT_TOPIC:
            rejects.append(ScalarSample(receipt_time_s, float(message.data)))
        elif topic == DURATION_TOPIC:
            durations.append(ScalarSample(receipt_time_s, float(message.data)))
        elif topic == MPC_STATE_TOPIC:
            raw_mpc.append((receipt_time_s, message))
        elif topic == DECK_ODOMETRY_TOPIC:
            deck_velocity_estimates.append(
                TimedVector2(
                    receipt_time_s,
                    float(message.twist.twist.linear.x),
                    float(message.twist.twist.linear.y),
                )
            )
        else:
            if bool(message.v_xy_valid):
                uav_velocity_estimates.append(
                    TimedVector2(receipt_time_s, float(message.vx), float(message.vy))
                )

    wait_open = [sample for sample in opens if latest_state(states, sample.time_s) == WAIT_STATE]
    wait_reject = [sample for sample in rejects if latest_state(states, sample.time_s) == WAIT_STATE]
    wait_duration = [sample for sample in durations if latest_state(states, sample.time_s) == WAIT_STATE]

    mpc: list[MpcSample] = []
    for receipt_time_s, message in raw_mpc:
        if latest_state(states, receipt_time_s) != WAIT_STATE:
            continue
        truth = physical_relative_truth(deck, uav, receipt_time_s)
        if truth is None:
            continue
        mpc.append(
            MpcSample(
                receipt_time_s=receipt_time_s,
                sim_time_s=nearest_deck_sim_time(deck, receipt_time_s),
                online_error_n=float(message.pose.pose.position.x),
                online_error_e=float(message.pose.pose.position.y),
                online_rel_v_n=float(message.twist.twist.linear.x),
                online_rel_v_e=float(message.twist.twist.linear.y),
                gt_error_n=float(truth.relative_north_m),
                gt_error_e=float(truth.relative_east_m),
                gt_rel_v_n=float(truth.relative_velocity_north_mps),
                gt_rel_v_e=float(truth.relative_velocity_east_mps),
            )
        )

    open_transitions: list[float] = []
    previous = False
    for sample in wait_open:
        current = bool(round(sample.value))
        if current and not previous:
            open_transitions.append(sample.time_s)
        previous = current

    zero_streaks: list[tuple[float, float, float]] = []
    start: float | None = None
    last: float | None = None
    for sample in wait_reject:
        if int(round(sample.value)) == 0:
            if start is None:
                start = sample.time_s
            last = sample.time_s
        elif start is not None and last is not None:
            zero_streaks.append((last - start, start, last))
            start = None
            last = None
    if start is not None and last is not None:
        zero_streaks.append((last - start, start, last))
    zero_streaks.sort(reverse=True)

    first_wait = next((time_s for time_s, state in states if state == WAIT_STATE), None)
    estimator = load_replay_events(bag)
    velocity_source_rows: list[dict[str, float]] = []
    for sample in mpc:
        deck_est = nearest_vector(deck_velocity_estimates, sample.receipt_time_s)
        uav_est = nearest_vector(uav_velocity_estimates, sample.receipt_time_s)
        if deck_est is None or uav_est is None:
            continue
        truth = physical_relative_truth(deck, uav, sample.receipt_time_s)
        if truth is None:
            continue
        deck_truth = min(deck, key=lambda item: abs(item.receipt_time_s - sample.receipt_time_s))
        uav_truth = min(uav, key=lambda item: abs(item.receipt_time_s - sample.receipt_time_s))
        reconstructed_x = deck_est.x - uav_est.x
        reconstructed_y = deck_est.y - uav_est.y
        velocity_source_rows.append(
            {
                "time_s": sample.receipt_time_s,
                "sim_time_s": sample.sim_time_s,
                "deck_est_error_mps": math.hypot(
                    deck_est.x - deck_truth.velocity_north_mps,
                    deck_est.y - deck_truth.velocity_east_mps,
                ),
                "uav_est_error_mps": math.hypot(
                    uav_est.x - uav_truth.velocity_north_mps,
                    uav_est.y - uav_truth.velocity_east_mps,
                ),
                "relative_reconstruction_error_mps": math.hypot(
                    reconstructed_x - sample.online_rel_v_n,
                    reconstructed_y - sample.online_rel_v_e,
                ),
                "deck_speed_norm_bias_mps": (
                    math.hypot(deck_est.x, deck_est.y)
                    - math.hypot(deck_truth.velocity_north_mps, deck_truth.velocity_east_mps)
                ),
                "uav_speed_norm_bias_mps": (
                    math.hypot(uav_est.x, uav_est.y)
                    - math.hypot(uav_truth.velocity_north_mps, uav_truth.velocity_east_mps)
                ),
            }
        )
    ages = [event.receipt_time_s - event.sample_time_s for event in estimator]
    status_counts = Counter(int(event.status) for event in estimator)

    return {
        "bag": bag,
        "states": states,
        "deck": deck,
        "uav": uav,
        "opens": wait_open,
        "rejects": wait_reject,
        "durations": wait_duration,
        "mpc": mpc,
        "open_transitions": open_transitions,
        "zero_streaks": zero_streaks,
        "first_wait_receipt_time_s": first_wait,
        "first_wait_sim_time_s": nearest_deck_sim_time(deck, first_wait) if first_wait is not None else None,
        "velocity_source_rows": velocity_source_rows,
        "estimator_status_counts": {str(key): value for key, value in sorted(status_counts.items())},
        "estimator_event_count": len(estimator),
        "estimator_receipt_minus_sample_age_s": summary(ages),
    }


def samples_in_receipt_window(samples: Sequence[MpcSample], start_s: float, end_s: float) -> list[MpcSample]:
    return [sample for sample in samples if start_s <= sample.receipt_time_s <= end_s]


def samples_in_sim_window(samples: Sequence[MpcSample], start_s: float, end_s: float) -> list[MpcSample]:
    return [sample for sample in samples if start_s <= sample.sim_time_s <= end_s]


def metric_block(samples: Sequence[MpcSample]) -> dict[str, Any]:
    return {
        "sample_count": len(samples),
        "online_horizontal_error_m": summary([sample.online_error_m for sample in samples]),
        "gt_horizontal_error_m": summary([sample.gt_error_m for sample in samples]),
        "online_relative_speed_mps": summary([sample.online_speed_mps for sample in samples]),
        "gt_relative_speed_mps": summary([sample.gt_speed_mps for sample in samples]),
        "position_vector_error_m": summary([sample.position_vector_error_m for sample in samples]),
        "relative_velocity_vector_error_mps": summary(
            [sample.velocity_vector_error_mps for sample in samples]
        ),
        "relative_speed_norm_bias_mps": summary(
            [sample.online_speed_mps - sample.gt_speed_mps for sample in samples]
        ),
        "relative_velocity_direction_cosine": summary(
            [
                sample.relative_velocity_cosine
                for sample in samples
                if sample.relative_velocity_cosine is not None
            ]
        ),
    }


def reject_summary(samples: Sequence[ScalarSample]) -> dict[str, Any]:
    counts = Counter(int(round(sample.value)) for sample in samples)
    return {
        "sample_count": len(samples),
        "zero_reject_count": counts.get(0, 0),
        "horizontal_error_bit_count": sum(count for mask, count in counts.items() if mask & HORIZONTAL_ERROR_BIT),
        "relative_speed_bit_count": sum(count for mask, count in counts.items() if mask & RELATIVE_SPEED_BIT),
        "mask_counts": {str(mask): count for mask, count in sorted(counts.items())},
    }


def velocity_source_block(rows: Sequence[dict[str, float]]) -> dict[str, Any]:
    return {
        "sample_count": len(rows),
        "deck_velocity_vector_error_mps": summary([row["deck_est_error_mps"] for row in rows]),
        "uav_velocity_vector_error_mps": summary([row["uav_est_error_mps"] for row in rows]),
        "relative_state_reconstruction_error_mps": summary(
            [row["relative_reconstruction_error_mps"] for row in rows]
        ),
        "deck_speed_norm_bias_mps": summary([row["deck_speed_norm_bias_mps"] for row in rows]),
        "uav_speed_norm_bias_mps": summary([row["uav_speed_norm_bias_mps"] for row in rows]),
    }


def episode_summary(trace: dict[str, Any]) -> dict[str, Any]:
    mpc: list[MpcSample] = trace["mpc"]
    return {
        "bag": str(trace["bag"]),
        "first_wait_receipt_time_s": trace["first_wait_receipt_time_s"],
        "first_wait_sim_time_s": trace["first_wait_sim_time_s"],
        "open_transition_count": len(trace["open_transitions"]),
        "open_transition_receipt_times_s": trace["open_transitions"],
        "longest_zero_reject_streak_s": trace["zero_streaks"][0][0] if trace["zero_streaks"] else 0.0,
        "rejects": reject_summary(trace["rejects"]),
        "wait_online_vs_gt": metric_block(mpc),
        "wait_velocity_source_attribution": velocity_source_block(trace["velocity_source_rows"]),
        "estimator_event_count": trace["estimator_event_count"],
        "estimator_status_counts": trace["estimator_status_counts"],
        "estimator_receipt_minus_sample_age_s": trace["estimator_receipt_minus_sample_age_s"],
    }


def classification(new_false_dwell: dict[str, Any]) -> str:
    online_error_max = new_false_dwell["online_horizontal_error_m"]["max"]
    gt_error_max = new_false_dwell["gt_horizontal_error_m"]["max"]
    online_speed_max = new_false_dwell["online_relative_speed_mps"]["max"]
    gt_speed_max = new_false_dwell["gt_relative_speed_mps"]["max"]
    if None in (online_error_max, gt_error_max, online_speed_max, gt_speed_max):
        return CLASS_UNKNOWN
    speed_false_safe = (
        online_speed_max <= ENTER_RELATIVE_SPEED_MPS
        and gt_speed_max > ENTER_RELATIVE_SPEED_MPS
    )
    position_false_safe = (
        online_error_max <= ENTER_HORIZONTAL_ERROR_M
        and gt_error_max > ENTER_HORIZONTAL_ERROR_M
    )
    if speed_false_safe and position_false_safe:
        return CLASS_MULTI
    if speed_false_safe:
        return CLASS_SPEED
    if position_false_safe:
        return CLASS_POSITION
    return CLASS_UNKNOWN


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old_episode", type=Path)
    parser.add_argument("new_episode", type=Path)
    args = parser.parse_args()

    old_bag = args.old_episode / "bag"
    new_bag = args.new_episode / "bag"
    old = load_episode_trace(old_bag)
    new = load_episode_trace(new_bag)
    if not new["open_transitions"]:
        raise RuntimeError("new episode has no online Landing Window open transition")

    new_open_time = float(new["open_transitions"][0])
    new_open_sim_time = nearest_deck_sim_time(new["deck"], new_open_time)
    new_dwell_samples = samples_in_receipt_window(
        new["mpc"], new_open_time - REQUIRED_DWELL_S, new_open_time
    )
    old_phase_samples = samples_in_sim_window(
        old["mpc"], new_open_sim_time - REQUIRED_DWELL_S, new_open_sim_time
    )
    new_phase_samples = samples_in_sim_window(
        new["mpc"], new_open_sim_time - REQUIRED_DWELL_S, new_open_sim_time
    )
    new_dwell_source = [
        row for row in new["velocity_source_rows"]
        if new_open_time - REQUIRED_DWELL_S <= row["time_s"] <= new_open_time
    ]
    old_phase_source = [
        row for row in old["velocity_source_rows"]
        if new_open_sim_time - REQUIRED_DWELL_S <= row["sim_time_s"] <= new_open_sim_time
    ]
    new_phase_source = [
        row for row in new["velocity_source_rows"]
        if new_open_sim_time - REQUIRED_DWELL_S <= row["sim_time_s"] <= new_open_sim_time
    ]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnosis only; never used by production controller",
        "frozen_thresholds": {
            "horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "required_dwell_s": REQUIRED_DWELL_S,
        },
        "config": config_comparison(args.old_episode, args.new_episode),
        "old": episode_summary(old),
        "new": episode_summary(new),
        "new_first_false_open": {
            "receipt_time_s": new_open_time,
            "simulation_time_s": new_open_sim_time,
            "preceding_1s_online_vs_gt": metric_block(new_dwell_samples),
            "preceding_1s_velocity_source_attribution": velocity_source_block(new_dwell_source),
        },
        "same_simulation_phase_comparison": {
            "window_start_s": new_open_sim_time - REQUIRED_DWELL_S,
            "window_end_s": new_open_sim_time,
            "old": metric_block(old_phase_samples),
            "new": metric_block(new_phase_samples),
            "old_velocity_source_attribution": velocity_source_block(old_phase_source),
            "new_velocity_source_attribution": velocity_source_block(new_phase_source),
        },
        "first_wait_sim_time_delta_s": (
            float(new["first_wait_sim_time_s"]) - float(old["first_wait_sim_time_s"])
            if old["first_wait_sim_time_s"] is not None and new["first_wait_sim_time_s"] is not None
            else None
        ),
    }
    result["classification"] = classification(
        result["new_first_false_open"]["preceding_1s_online_vs_gt"]
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["classification"] != CLASS_UNKNOWN else 2


if __name__ == "__main__":
    raise SystemExit(main())
