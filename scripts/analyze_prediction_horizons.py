#!/usr/bin/env python3
"""在 frozen Marine 4×3 prediction trajectory 上做 quantity-specific trusted-horizon 分析。"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

from evaluate_deck_motion_shadow import (
    DEFAULT_UAV_MODEL_NAME,
    GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    Q_BODY_DECK,
    Q_NED_ENU,
    TRAJECTORY_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    WORLD_ORIGIN,
    GeodeticPosition,
    RigidState,
    duration_seconds,
    finite,
    interpolate_truth,
    load_ros_modules,
    normalize_quaternion,
    normalize_quaternion_or_none,
    prediction_truth,
    quaternion_multiply,
    quaternion_rotate,
    stamp_seconds,
    state_errors,
    with_finite_difference_velocity,
    world_enu_to_local_ned,
)


ERROR_BUDGETS = {
    "horizontal_position_m": 0.15,
    "vertical_position_m": 0.10,
    "normal_deg": 2.0,
    "horizontal_velocity_mps": 0.15,
    "vertical_velocity_mps": 0.10,
    "angular_velocity_degps": 2.0,
}
MIN_VALID_COVERAGE = 0.95
HORIZON_TOLERANCE_S = 1.0e-6
ROTATION_MODELS = ("production_caa", "constant_angular_velocity")


def rotation_exp_quaternion(rotation_vector: Sequence[float]) -> tuple[float, ...]:
    """Return Exp(rotation_vector) as a (w, x, y, z) quaternion."""
    angle = math.sqrt(sum(value * value for value in rotation_vector))
    if angle <= 1.0e-12:
        half_scale = 0.5
    else:
        half_scale = math.sin(0.5 * angle) / angle
    return normalize_quaternion(
        (
            math.cos(0.5 * angle),
            half_scale * rotation_vector[0],
            half_scale * rotation_vector[1],
            half_scale * rotation_vector[2],
        )
    )


@dataclass(frozen=True)
class HorizonErrorSample:
    episode: str
    scenario: str
    seed: int
    publish_time_s: float
    relative_time_s: float
    errors: dict[str, float]


def scenario_seed(episode: str) -> tuple[str, int]:
    scenario, seed_text = episode.rsplit("_s", 1)
    return scenario, int(seed_text)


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


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "p90": None, "p95": None, "p100": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "p90": percentile(values, 0.90),
        "p95": percentile(values, 0.95),
        "p100": max(values),
    }


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def discover_episodes(matrix_dir: Path) -> list[Path]:
    episodes = [
        path for path in matrix_dir.iterdir()
        if path.is_dir() and (path / "bag" / "metadata.yaml").exists() and "_s" in path.name
    ]
    episodes.sort(key=lambda path: (scenario_seed(path.name)[0], scenario_seed(path.name)[1]))
    if len(episodes) != 12:
        raise RuntimeError(f"expected 12 frozen episodes, got {len(episodes)}")
    return episodes


def load_episode(
    episode_dir: Path,
    uav_model_name: str,
    rotation_model: str,
) -> tuple[list[HorizonErrorSample], dict[float, int], dict[float, int], dict[str, int]]:
    if rotation_model not in ROTATION_MODELS:
        raise ValueError(f"unsupported rotation model: {rotation_model}")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    bag_path = episode_dir / "bag"
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC, TRAJECTORY_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{episode_dir.name}: missing topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    deck_world: list[RigidState] = []
    uav_world: list[RigidState] = []
    local_positions: list[Any] = []
    trajectories: list[tuple[float, Any]] = []
    counts = {
        "invalid_ground_truth": 0,
        "invalid_trajectory": 0,
        "future_ground_truth_out_of_bounds": 0,
        "ground_truth_interpolation_unavailable": 0,
    }

    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == GROUND_TRUTH_TOPIC:
            pose = message.pose.pose
            twist = message.twist.twist
            q_enu_body = normalize_quaternion_or_none(
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
            )
            values = (
                pose.position.x, pose.position.y, pose.position.z,
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z,
            )
            if q_enu_body is None or not finite(values):
                counts["invalid_ground_truth"] += 1
                continue
            q_ned_body = normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body))
            deck_world.append(
                RigidState(
                    stamp_seconds(message.header.stamp),
                    (pose.position.x, pose.position.y, pose.position.z),
                    normalize_quaternion(quaternion_multiply(q_ned_body, Q_BODY_DECK)),
                    (twist.linear.y, twist.linear.x, -twist.linear.z),
                    quaternion_rotate(
                        q_ned_body,
                        (twist.angular.x, twist.angular.y, twist.angular.z),
                    ),
                )
            )
        elif topic == UAV_GROUND_TRUTH_TOPIC:
            if message.child_frame_id != uav_model_name + "/base_link":
                continue
            pose = message.pose.pose
            q_enu_body = normalize_quaternion_or_none(
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
            )
            values = (pose.position.x, pose.position.y, pose.position.z)
            if q_enu_body is None or not finite(values):
                counts["invalid_ground_truth"] += 1
                continue
            uav_world.append(
                RigidState(
                    stamp_seconds(message.header.stamp),
                    values,
                    normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body)),
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                )
            )
        elif topic == LOCAL_POSITION_TOPIC:
            local_positions.append(message)
        elif topic == TRAJECTORY_TOPIC:
            if message.header.frame_id != "uav_origin_ned" or message.joint_names != ["deck_landing_up"]:
                counts["invalid_trajectory"] += 1
                continue
            trajectories.append((stamp_seconds(message.header.stamp), message))

    reference = next(
        (
            message for message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
            and finite((message.ref_lat, message.ref_lon, message.ref_alt))
        ),
        None,
    )
    if reference is None:
        raise RuntimeError(f"{episode_dir.name}: no valid PX4 local geodetic reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )

    def to_local_ned(sample: RigidState) -> RigidState:
        return RigidState(
            sample.time_s,
            world_enu_to_local_ned(sample.position, WORLD_ORIGIN, local_origin),
            sample.orientation,
            sample.linear_velocity,
            sample.angular_velocity,
        )

    deck_truth = sorted((to_local_ned(sample) for sample in deck_world), key=lambda item: item.time_s)
    uav_truth = with_finite_difference_velocity([to_local_ned(sample) for sample in uav_world])
    scenario, seed = scenario_seed(episode_dir.name)
    attempted: dict[float, int] = defaultdict(int)
    valid: dict[float, int] = defaultdict(int)
    samples: list[HorizonErrorSample] = []

    for publish_time_s, trajectory in trajectories:
        uav_origin = interpolate_truth(uav_truth, publish_time_s)
        cav_origin_orientation: tuple[float, ...] | None = None
        cav_origin_angular_velocity: tuple[float, ...] | None = None
        if rotation_model == "constant_angular_velocity":
            if not trajectory.points:
                counts["invalid_trajectory"] += 1
                continue
            origin_point = trajectory.points[0]
            if len(origin_point.transforms) != 1 or len(origin_point.velocities) != 1:
                counts["invalid_trajectory"] += 1
                continue
            origin_transform = origin_point.transforms[0]
            origin_velocity = origin_point.velocities[0]
            cav_origin_orientation = normalize_quaternion_or_none(
                (
                    origin_transform.rotation.w,
                    origin_transform.rotation.x,
                    origin_transform.rotation.y,
                    origin_transform.rotation.z,
                )
            )
            cav_origin_angular_velocity = (
                origin_velocity.angular.x,
                origin_velocity.angular.y,
                origin_velocity.angular.z,
            )
            if cav_origin_orientation is None or not finite(cav_origin_angular_velocity):
                counts["invalid_trajectory"] += 1
                continue

        for point in trajectory.points:
            relative_time_s = round(duration_seconds(point.time_from_start), 6)
            attempted[relative_time_s] += 1
            if (
                relative_time_s < -HORIZON_TOLERANCE_S
                or len(point.transforms) != 1
                or len(point.velocities) != 1
                or len(point.accelerations) != 1
            ):
                counts["invalid_trajectory"] += 1
                continue
            transform = point.transforms[0]
            velocity = point.velocities[0]
            values = (
                transform.translation.x, transform.translation.y, transform.translation.z,
                transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z,
                velocity.linear.x, velocity.linear.y, velocity.linear.z,
                velocity.angular.x, velocity.angular.y, velocity.angular.z,
            )
            orientation = normalize_quaternion_or_none(values[3:7])
            if orientation is None or not finite(values):
                counts["invalid_trajectory"] += 1
                continue
            predicted_angular_velocity = tuple(values[10:13])
            if rotation_model == "constant_angular_velocity":
                assert cav_origin_orientation is not None
                assert cav_origin_angular_velocity is not None
                delta = rotation_exp_quaternion(
                    tuple(value * relative_time_s for value in cav_origin_angular_velocity)
                )
                orientation = normalize_quaternion(
                    quaternion_multiply(delta, cav_origin_orientation)
                )
                predicted_angular_velocity = cav_origin_angular_velocity
            target_time_s = publish_time_s + relative_time_s
            deck_future = interpolate_truth(deck_truth, target_time_s)
            if deck_future is None:
                if deck_truth and target_time_s > deck_truth[-1].time_s:
                    counts["future_ground_truth_out_of_bounds"] += 1
                else:
                    counts["ground_truth_interpolation_unavailable"] += 1
                continue
            if uav_origin is None:
                counts["ground_truth_interpolation_unavailable"] += 1
                continue
            predicted = RigidState(
                target_time_s,
                tuple(values[0:3]),  # type: ignore[arg-type]
                orientation,
                tuple(values[7:10]),  # type: ignore[arg-type]
                predicted_angular_velocity,
            )
            truth = prediction_truth(deck_future, uav_origin)
            errors = state_errors(predicted, truth)
            samples.append(
                HorizonErrorSample(
                    episode=episode_dir.name,
                    scenario=scenario,
                    seed=seed,
                    publish_time_s=publish_time_s,
                    relative_time_s=relative_time_s,
                    errors={key: float(errors[key]) for key in ERROR_BUDGETS},
                )
            )
            valid[relative_time_s] += 1
    return samples, dict(attempted), dict(valid), counts


def grouped_summaries(
    samples: Sequence[HorizonErrorSample],
    attempted_by_episode: dict[str, dict[float, int]],
    valid_by_episode: dict[str, dict[float, int]],
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    grouped: dict[tuple[str, str, float, str], list[float]] = defaultdict(list)
    scenario_attempted: dict[tuple[str, float], int] = defaultdict(int)
    scenario_valid: dict[tuple[str, float], int] = defaultdict(int)
    matrix_attempted: dict[float, int] = defaultdict(int)
    matrix_valid: dict[float, int] = defaultdict(int)

    for episode, attempted in attempted_by_episode.items():
        scenario, _ = scenario_seed(episode)
        for horizon, count in attempted.items():
            scenario_attempted[(scenario, horizon)] += count
            matrix_attempted[horizon] += count
        for horizon, count in valid_by_episode[episode].items():
            scenario_valid[(scenario, horizon)] += count
            matrix_valid[horizon] += count

    for sample in samples:
        for quantity, value in sample.errors.items():
            grouped[("episode", sample.episode, sample.relative_time_s, quantity)].append(value)
            grouped[("scenario", sample.scenario, sample.relative_time_s, quantity)].append(value)
            grouped[("matrix", "all", sample.relative_time_s, quantity)].append(value)

    rows: list[dict[str, Any]] = []
    hierarchy: dict[str, Any] = {"episodes": {}, "scenarios": {}, "matrix": {}}
    for (level, group, horizon, quantity), values in sorted(grouped.items()):
        stats = summary(values)
        if level == "episode":
            attempted = attempted_by_episode[group].get(horizon, 0)
            valid = valid_by_episode[group].get(horizon, 0)
        elif level == "scenario":
            attempted = scenario_attempted[(group, horizon)]
            valid = scenario_valid[(group, horizon)]
        else:
            attempted = matrix_attempted[horizon]
            valid = matrix_valid[horizon]
        coverage = valid / attempted if attempted else 0.0
        row = {
            "level": level,
            "group": group,
            "horizon_s": horizon,
            "quantity": quantity,
            "attempted": attempted,
            "valid": valid,
            "valid_coverage": coverage,
            **stats,
            "budget": ERROR_BUDGETS[quantity],
        }
        rows.append(row)
        if level == "episode":
            target = hierarchy["episodes"].setdefault(group, {})
        elif level == "scenario":
            target = hierarchy["scenarios"].setdefault(group, {})
        else:
            target = hierarchy["matrix"]
        target.setdefault(f"{horizon:.6f}", {})[quantity] = {
            key: row[key]
            for key in ("attempted", "valid", "valid_coverage", "count", "rmse", "p90", "p95", "p100", "budget")
        }
    return rows, hierarchy


def trusted_horizons(rows: Sequence[dict[str, Any]]) -> dict[str, Any]:
    episode_rows: dict[tuple[str, float, str], dict[str, Any]] = {}
    scenario_rows: dict[tuple[str, float, str], dict[str, Any]] = {}
    matrix_rows: dict[tuple[float, str], dict[str, Any]] = {}
    horizons = sorted({float(row["horizon_s"]) for row in rows if row["level"] == "matrix"})
    episodes = sorted({str(row["group"]) for row in rows if row["level"] == "episode"})
    scenarios = sorted({str(row["group"]) for row in rows if row["level"] == "scenario"})
    for row in rows:
        horizon = float(row["horizon_s"])
        quantity = str(row["quantity"])
        if row["level"] == "episode":
            episode_rows[(str(row["group"]), horizon, quantity)] = row
        elif row["level"] == "scenario":
            scenario_rows[(str(row["group"]), horizon, quantity)] = row
        elif row["level"] == "matrix":
            matrix_rows[(horizon, quantity)] = row

    output: dict[str, Any] = {}
    for quantity, budget in ERROR_BUDGETS.items():
        horizon_results: dict[str, Any] = {}
        contiguous_trusted: float | None = None
        still_contiguous = True
        for horizon in horizons:
            episode_passes = []
            for episode in episodes:
                row = episode_rows.get((episode, horizon, quantity))
                episode_passes.append(
                    row is not None
                    and float(row["valid_coverage"]) >= MIN_VALID_COVERAGE
                    and row["p95"] is not None
                    and float(row["p95"]) <= budget
                )
            scenario_passes = []
            for scenario in scenarios:
                row = scenario_rows.get((scenario, horizon, quantity))
                scenario_passes.append(
                    row is not None
                    and float(row["valid_coverage"]) >= MIN_VALID_COVERAGE
                    and row["p95"] is not None
                    and float(row["p95"]) <= budget
                )
            matrix = matrix_rows.get((horizon, quantity))
            matrix_pass = (
                matrix is not None
                and float(matrix["valid_coverage"]) >= MIN_VALID_COVERAGE
                and matrix["p95"] is not None
                and float(matrix["p95"]) <= budget
            )
            passed = all(episode_passes) and all(scenario_passes) and matrix_pass
            horizon_results[f"{horizon:.6f}"] = {
                "passed": passed,
                "episode_pass_count": sum(episode_passes),
                "episode_count": len(episode_passes),
                "scenario_pass_count": sum(scenario_passes),
                "scenario_count": len(scenario_passes),
                "matrix_pass": matrix_pass,
            }
            if still_contiguous and passed:
                contiguous_trusted = horizon
            else:
                still_contiguous = False
        output[quantity] = {
            "budget": budget,
            "trusted_horizon_s": contiguous_trusted,
            "status": "FROZEN" if contiguous_trusted is not None else "NOT_FROZEN",
            "horizon_results": horizon_results,
        }
    return output


def write_outputs(
    output_dir: Path,
    matrix_dir: Path,
    generation_commit: str,
    freeze_commit: str,
    rows: Sequence[dict[str, Any]],
    hierarchy: dict[str, Any],
    trusted: dict[str, Any],
    counts_by_episode: dict[str, dict[str, int]],
    rotation_model: str,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=False)
    result = {
        "schema_version": 1,
        "dataset": str(matrix_dir),
        "dataset_generation_commit": generation_commit,
        "dataset_freeze_commit": freeze_commit,
        "rotation_prediction_model": rotation_model,
        "acceptance_rule": {
            "minimum_valid_coverage": MIN_VALID_COVERAGE,
            "budgets": ERROR_BUDGETS,
            "episode_p95_must_pass": True,
            "scenario_p95_must_pass": True,
            "matrix_p95_must_pass": True,
            "p100_reported_not_gated": True,
            "trusted_horizon_definition": "largest contiguous production-sampled horizon from zero passing all preregistered gates",
        },
        "quantities": trusted,
        "statistics": hierarchy,
        "exclusions": counts_by_episode,
    }
    json_path = output_dir / "prediction_horizon_validation.json"
    json_path.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")

    csv_path = output_dir / "prediction_horizon_samples.csv"
    fieldnames = [
        "level", "group", "horizon_s", "quantity", "attempted", "valid", "valid_coverage",
        "count", "rmse", "p90", "p95", "p100", "budget",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    evidence_path = output_dir / "prediction_horizon_evidence.sha256"
    evidence_entries = [json_path, csv_path]
    frozen_inputs = [
        matrix_dir / "formal_manifest.json",
        matrix_dir / "formal_replay_summary.json",
        matrix_dir / "future_twist_estimator_replay.json",
        matrix_dir / "formal_evidence.sha256",
    ]
    lines = [f"{sha256_file(path)}  {path.relative_to(output_dir.parent) if path.is_relative_to(output_dir.parent) else path}" for path in evidence_entries]
    lines += [f"{sha256_file(path)}  {path}" for path in frozen_inputs]
    evidence_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--matrix-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--dataset-generation-commit", required=True)
    parser.add_argument("--dataset-freeze-commit", required=True)
    parser.add_argument("--uav-model-name", default=DEFAULT_UAV_MODEL_NAME)
    parser.add_argument("--rotation-model", choices=ROTATION_MODELS, default="production_caa")
    args = parser.parse_args()

    matrix_dir = args.matrix_dir.resolve()
    episodes = discover_episodes(matrix_dir)
    all_samples: list[HorizonErrorSample] = []
    attempted_by_episode: dict[str, dict[float, int]] = {}
    valid_by_episode: dict[str, dict[float, int]] = {}
    counts_by_episode: dict[str, dict[str, int]] = {}
    for episode in episodes:
        samples, attempted, valid, counts = load_episode(
            episode, args.uav_model_name, args.rotation_model
        )
        all_samples.extend(samples)
        attempted_by_episode[episode.name] = attempted
        valid_by_episode[episode.name] = valid
        counts_by_episode[episode.name] = counts

    rows, hierarchy = grouped_summaries(all_samples, attempted_by_episode, valid_by_episode)
    trusted = trusted_horizons(rows)
    write_outputs(
        args.output_dir,
        matrix_dir,
        args.dataset_generation_commit,
        args.dataset_freeze_commit,
        rows,
        hierarchy,
        trusted,
        counts_by_episode,
        args.rotation_model,
    )
    print(json.dumps({key: value["trusted_horizon_s"] for key, value in trusted.items()}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
