#!/usr/bin/env python3
"""在 frozen Marine 4x3 上诊断 estimator confidence 的 source/age/channel 语义。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import subprocess
from typing import Any, Optional, Sequence

from analyze_estimator_confidence import (
    ConfidenceSample,
    DYNAMIC_SCENARIOS,
    EXPECTED_SCENARIOS,
    ROTATION_ERROR_KEYS,
    TRANSLATION_ERROR_KEYS,
    grouped_correlations,
    pearson,
    quintile_assignments,
    quintile_metrics,
    score_episode,
    spearman,
    tail_capture_metrics,
    value_summary,
)
from replay_deck_motion_estimator import (
    build_replay_input,
    compare_replay,
    compare_timing_provenance,
    load_episode_inputs,
    parse_replay_output,
)

PAIR_TOLERANCE_S = 1.0e-6
MIN_STABLE_GROUP_SAMPLES = 50

TRANSLATION_AXIS_KEYS = (
    ("x", "translation_std_x_mps2", "acceleration_error_x_mps2_abs"),
    ("y", "translation_std_y_mps2", "acceleration_error_y_mps2_abs"),
    ("z", "translation_std_z_mps2", "acceleration_error_z_mps2_abs"),
)
ROTATION_AXIS_KEYS = (
    ("x", "rotation_std_x_radps2", "angular_acceleration_error_x_radps2_abs"),
    ("y", "rotation_std_y_radps2", "angular_acceleration_error_y_radps2_abs"),
    ("z", "rotation_std_z_radps2", "angular_acceleration_error_z_radps2_abs"),
)


@dataclass(frozen=True)
class RegimeRecord:
    index: int
    valid: bool
    sample_time_s: Optional[float]
    translation_fit_valid: Optional[bool]
    covariance_source: Optional[str]


@dataclass(frozen=True)
class RegimeSample:
    base: ConfidenceSample
    observation_age_s: float
    translation_fit_valid: bool
    translation_covariance_source: str
    acceleration_error_x_mps2_abs: float
    acceleration_error_y_mps2_abs: float
    acceleration_error_z_mps2_abs: float
    angular_acceleration_error_x_radps2_abs: float
    angular_acceleration_error_y_radps2_abs: float
    angular_acceleration_error_z_radps2_abs: float

    def __getattr__(self, name: str) -> Any:
        return getattr(self.base, name)


def inject_regime_queries(replay_input: str) -> str:
    lines: list[str] = []
    for line in replay_input.splitlines():
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            lines.append(f"REGIME {fields[1]}")
    return "\n".join(lines) + "\n"


def parse_regime_output(text: str) -> dict[int, RegimeRecord]:
    records: dict[int, RegimeRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "G":
            continue
        if len(fields) < 3:
            raise RuntimeError(f"malformed regime line: {line}")
        index = int(fields[1])
        valid = fields[2] == "1"
        if not valid:
            records[index] = RegimeRecord(index, False, None, None, None)
            continue
        if len(fields) != 6:
            raise RuntimeError(f"unexpected regime field count for {index}: {len(fields)}")
        source = fields[5]
        fit_valid = fields[4] == "1"
        expected_source = "QUADRATIC_FIT" if fit_valid else "KALMAN"
        if source != expected_source:
            raise RuntimeError(
                f"inconsistent fit/source classification for {index}: {fit_valid} vs {source}"
            )
        records[index] = RegimeRecord(index, True, float(fields[3]), fit_valid, source)
    return records


def run_regime_replay(
    episode_dir: Path, executable: Path
) -> tuple[dict[int, RegimeRecord], dict[str, Any]]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    completed = subprocess.run(
        [str(executable)],
        input=inject_regime_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"regime replay failed for {episode_dir.name}: {completed.stderr.strip()}"
        )
    predictions, _updates, timings = parse_replay_output(completed.stdout)
    equivalence, _frames = compare_replay(inputs["trajectories"], predictions)
    timing_metrics = compare_timing_provenance(inputs["odometry_timing"], timings)
    ordering_metrics = inputs.get("estimator_event_ordering")
    equivalence["timing_provenance_pass"] = bool(timing_metrics["pass"])
    equivalence["estimator_event_ordering_pass"] = bool(
        ordering_metrics is not None and ordering_metrics["pass"]
    )
    equivalence["strict_equivalence_pass"] = bool(
        equivalence["strict_equivalence_pass"]
        and equivalence["timing_provenance_pass"]
        and equivalence["estimator_event_ordering_pass"]
    )
    if not equivalence["strict_equivalence_pass"]:
        raise RuntimeError(f"strict replay regression in {episode_dir.name}")
    return parse_regime_output(completed.stdout), equivalence


def augment_episode(
    episode_dir: Path, executable: Path
) -> tuple[list[RegimeSample], dict[str, int], dict[str, Any]]:
    base_samples, exclusions, base_equivalence = score_episode(episode_dir, executable)
    regimes, regime_equivalence = run_regime_replay(episode_dir, executable)
    if base_equivalence["paired_origin_count"] != regime_equivalence["paired_origin_count"]:
        raise RuntimeError(f"replay origin count changed in {episode_dir.name}")

    augmented: list[RegimeSample] = []
    regime_pairing_missing = 0
    for sample in base_samples:
        regime = regimes.get(sample.trajectory_index)
        if (
            regime is None
            or not regime.valid
            or regime.sample_time_s is None
            or regime.translation_fit_valid is None
            or regime.covariance_source is None
            or abs(regime.sample_time_s - sample.estimator_sample_time_s) > PAIR_TOLERANCE_S
        ):
            regime_pairing_missing += 1
            continue
        observation_age_s = sample.publish_time_s - sample.estimator_sample_time_s
        if not math.isfinite(observation_age_s) or observation_age_s < -PAIR_TOLERANCE_S:
            regime_pairing_missing += 1
            continue
        augmented.append(
            RegimeSample(
                base=sample,
                observation_age_s=max(0.0, observation_age_s),
                translation_fit_valid=regime.translation_fit_valid,
                translation_covariance_source=regime.covariance_source,
                acceleration_error_x_mps2_abs=abs(
                    sample.estimated_acceleration_x_mps2 - sample.truth_acceleration_x_mps2
                ),
                acceleration_error_y_mps2_abs=abs(
                    sample.estimated_acceleration_y_mps2 - sample.truth_acceleration_y_mps2
                ),
                acceleration_error_z_mps2_abs=abs(
                    sample.estimated_acceleration_z_mps2 - sample.truth_acceleration_z_mps2
                ),
                angular_acceleration_error_x_radps2_abs=abs(
                    sample.estimated_angular_acceleration_x_radps2
                    - sample.truth_angular_acceleration_x_radps2
                ),
                angular_acceleration_error_y_radps2_abs=abs(
                    sample.estimated_angular_acceleration_y_radps2
                    - sample.truth_angular_acceleration_y_radps2
                ),
                angular_acceleration_error_z_radps2_abs=abs(
                    sample.estimated_angular_acceleration_z_radps2
                    - sample.truth_angular_acceleration_z_radps2
                ),
            )
        )
    exclusions = dict(exclusions)
    exclusions["regime_pairing_missing"] = regime_pairing_missing
    return augmented, exclusions, regime_equivalence


def group_statistics(
    samples: Sequence[RegimeSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    return {
        "sample_count": len(samples),
        "correlations": grouped_correlations(samples, uncertainty_key, error_keys),
        "quintiles": quintile_metrics(samples, uncertainty_key, error_keys),
        "tail_capture": tail_capture_metrics(samples, uncertainty_key, error_keys),
    }


def grouped_statistics(
    samples: Sequence[RegimeSample],
    group_key: str,
    uncertainty_key: str,
    error_keys: Sequence[str],
) -> dict[str, Any]:
    values = sorted({str(getattr(sample, group_key)) for sample in samples})
    return {
        value: group_statistics(
            [sample for sample in samples if str(getattr(sample, group_key)) == value],
            uncertainty_key,
            error_keys,
        )
        for value in values
    }


def age_quintile_groups(
    samples: Sequence[RegimeSample],
) -> tuple[dict[str, list[RegimeSample]], list[dict[str, Any]]]:
    assignments, thresholds = quintile_assignments(samples, "observation_age_s")
    groups = {
        f"A{quintile}": [
            sample for sample, assignment in zip(samples, assignments) if assignment == quintile
        ]
        for quintile in range(1, 6)
    }
    age_thresholds = [
        {
            "age_quintile": f"A{item['quintile'][1:]}",
            "sample_count": item["sample_count"],
            "min_s": item["min"],
            "max_s": item["max"],
        }
        for item in thresholds
    ]
    return groups, age_thresholds


def age_statistics(
    samples: Sequence[RegimeSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    groups, thresholds = age_quintile_groups(samples)
    return {
        "thresholds": thresholds,
        "groups": {
            name: group_statistics(group, uncertainty_key, error_keys)
            for name, group in groups.items()
        },
    }


def source_x_age_statistics(
    samples: Sequence[RegimeSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    age_groups, _ = age_quintile_groups(samples)
    result: dict[str, Any] = {}
    for source in ("KALMAN", "QUADRATIC_FIT"):
        result[source] = {}
        for age_name, age_group in age_groups.items():
            subset = [
                sample for sample in age_group if sample.translation_covariance_source == source
            ]
            result[source][age_name] = group_statistics(
                subset, uncertainty_key, error_keys
            )
    return result


def q5_source_composition(samples: Sequence[RegimeSample]) -> dict[str, Any]:
    assignments, _ = quintile_assignments(samples, "translation_uncertainty_mps2")
    q5 = [sample for sample, assignment in zip(samples, assignments) if assignment == 5]
    counts = {
        source: sum(sample.translation_covariance_source == source for sample in q5)
        for source in ("KALMAN", "QUADRATIC_FIT")
    }
    total = len(q5)
    return {
        "sample_count": total,
        "counts": counts,
        "fractions": {
            source: counts[source] / total if total else None for source in counts
        },
    }


def uncertainty_age_relationship(samples: Sequence[RegimeSample]) -> dict[str, Any]:
    uncertainty = [sample.translation_uncertainty_mps2 for sample in samples]
    age = [sample.observation_age_s for sample in samples]
    age_groups, _ = age_quintile_groups(samples)
    medians = [
        value_summary(
            [sample.translation_uncertainty_mps2 for sample in age_groups[f"A{index}"]]
        )["median"]
        for index in range(1, 6)
    ]
    monotonic = all(
        medians[index] is not None
        and medians[index + 1] is not None
        and float(medians[index + 1]) >= float(medians[index])
        for index in range(4)
    )
    return {
        "pearson": pearson(age, uncertainty),
        "spearman": spearman(age, uncertainty),
        "age_quintile_uncertainty_medians": medians,
        "nondecreasing_age_quintile_medians": monotonic,
    }


def per_axis_statistics(
    samples: Sequence[RegimeSample], axis_keys: Sequence[tuple[str, str, str]]
) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for axis, uncertainty_key, error_key in axis_keys:
        pooled = group_statistics(samples, uncertainty_key, (error_key,))
        per_scenario = {
            scenario: group_statistics(
                [sample for sample in samples if sample.scenario == scenario],
                uncertainty_key,
                (error_key,),
            )
            for scenario in EXPECTED_SCENARIOS
        }
        dynamic_stable = 0
        for scenario in DYNAMIC_SCENARIOS:
            group = per_scenario[scenario]
            corr = group["correlations"][error_key]["spearman"]
            lift = group["tail_capture"][error_key]["p90"]["capture_lift"]
            if (
                group["sample_count"] >= MIN_STABLE_GROUP_SAMPLES
                and corr is not None and float(corr) >= 0.10
                and lift is not None and float(lift) >= 1.10
            ):
                dynamic_stable += 1
        pooled_corr = pooled["correlations"][error_key]["spearman"]
        pooled_lift = pooled["tail_capture"][error_key]["p90"]["capture_lift"]
        result[axis] = {
            "pooled": pooled,
            "per_scenario": per_scenario,
            "stable_secondary": bool(
                pooled_corr is not None and float(pooled_corr) >= 0.10
                and pooled_lift is not None and float(pooled_lift) >= 1.10
                and dynamic_stable >= 2
            ),
            "dynamic_scenarios_meeting_secondary_gate": dynamic_stable,
        }
    return result


def source_stability(
    source_stats: dict[str, Any], source_per_scenario: dict[str, Any], direct_key: str
) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for source in ("KALMAN", "QUADRATIC_FIT"):
        pooled = source_stats[source]
        corr = pooled["correlations"][direct_key]["spearman"]
        p90 = pooled["tail_capture"][direct_key]["p90"]["capture_lift"]
        p95 = pooled["tail_capture"][direct_key]["p95"]["capture_lift"]
        dynamic_stable = 0
        for scenario in DYNAMIC_SCENARIOS:
            group = source_per_scenario[source][scenario]
            scenario_corr = group["correlations"][direct_key]["spearman"]
            scenario_lift = group["tail_capture"][direct_key]["p90"]["capture_lift"]
            if (
                group["sample_count"] >= MIN_STABLE_GROUP_SAMPLES
                and scenario_corr is not None and float(scenario_corr) >= 0.10
                and scenario_lift is not None and float(scenario_lift) >= 1.10
            ):
                dynamic_stable += 1
        result[source] = {
            "sample_count": pooled["sample_count"],
            "dynamic_scenarios_meeting_gate": dynamic_stable,
            "stable_source_conditional_confidence": bool(
                pooled["sample_count"] >= MIN_STABLE_GROUP_SAMPLES
                and corr is not None and float(corr) >= 0.10
                and p90 is not None and float(p90) >= 1.10
                and p95 is not None and float(p95) >= 1.10
                and dynamic_stable >= 2
            ),
        }
    return result


def tail_channel_supported(
    pooled: dict[str, Any], per_scenario: dict[str, Any], error_key: str
) -> dict[str, Any]:
    p90 = pooled["tail_capture"][error_key]["p90"]["capture_lift"]
    p95 = pooled["tail_capture"][error_key]["p95"]["capture_lift"]
    stable_dynamic = 0
    for scenario in DYNAMIC_SCENARIOS:
        group = per_scenario[scenario]
        scenario_p90 = group["tail_capture"][error_key]["p90"]["capture_lift"]
        scenario_p95 = group["tail_capture"][error_key]["p95"]["capture_lift"]
        if (
            group["sample_count"] >= MIN_STABLE_GROUP_SAMPLES
            and scenario_p90 is not None and float(scenario_p90) >= 1.10
            and scenario_p95 is not None and float(scenario_p95) >= 1.10
        ):
            stable_dynamic += 1
    return {
        "pooled_p90_lift": p90,
        "pooled_p95_lift": p95,
        "dynamic_scenarios_meeting_tail_gate": stable_dynamic,
        "supported": bool(
            p90 is not None and float(p90) >= 1.20
            and p95 is not None and float(p95) >= 1.20
            and stable_dynamic >= 2
        ),
    }


def source_distribution(samples: Sequence[RegimeSample]) -> dict[str, Any]:
    total = len(samples)
    counts = {
        source: sum(sample.translation_covariance_source == source for sample in samples)
        for source in ("KALMAN", "QUADRATIC_FIT")
    }
    return {
        "counts": counts,
        "fractions": {
            source: counts[source] / total if total else None for source in counts
        },
    }


def build_translation_result(samples: Sequence[RegimeSample]) -> dict[str, Any]:
    pooled = group_statistics(samples, "translation_uncertainty_mps2", TRANSLATION_ERROR_KEYS)
    by_source = {
        source: group_statistics(
            [sample for sample in samples if sample.translation_covariance_source == source],
            "translation_uncertainty_mps2",
            TRANSLATION_ERROR_KEYS,
        )
        for source in ("KALMAN", "QUADRATIC_FIT")
    }
    source_per_scenario = {
        source: {
            scenario: group_statistics(
                [
                    sample for sample in samples
                    if sample.translation_covariance_source == source and sample.scenario == scenario
                ],
                "translation_uncertainty_mps2",
                TRANSLATION_ERROR_KEYS,
            )
            for scenario in EXPECTED_SCENARIOS
        }
        for source in ("KALMAN", "QUADRATIC_FIT")
    }
    per_scenario = {
        scenario: group_statistics(
            [sample for sample in samples if sample.scenario == scenario],
            "translation_uncertainty_mps2",
            TRANSLATION_ERROR_KEYS,
        )
        for scenario in EXPECTED_SCENARIOS
    }
    per_episode = {
        episode: group_statistics(
            [sample for sample in samples if sample.episode == episode],
            "translation_uncertainty_mps2",
            TRANSLATION_ERROR_KEYS,
        )
        for episode in sorted({sample.episode for sample in samples})
    }
    axis = per_axis_statistics(samples, TRANSLATION_AXIS_KEYS)
    source_gate = source_stability(
        by_source, source_per_scenario, "acceleration_error_mps2"
    )
    stable_sources = [
        source for source, evidence in source_gate.items()
        if evidence["stable_source_conditional_confidence"]
    ]
    age_relation = uncertainty_age_relationship(samples)
    stable_axes = [name for name, evidence in axis.items() if evidence["stable_secondary"]]
    age_proxy = bool(
        age_relation["spearman"] is not None
        and abs(float(age_relation["spearman"])) >= 0.30
        and age_relation["nondecreasing_age_quintile_medians"]
    )
    if stable_sources:
        decision = "A_SOURCE_CONDITIONAL_CONFIDENCE"
        semantics = "SOURCE_CONDITIONAL"
    elif age_proxy:
        decision = "B_OBSERVATION_AGE_OR_SOURCE_PROXY"
        semantics = "DIAGNOSTIC_ONLY"
    elif stable_axes:
        decision = "C_SECONDARY_AXIS_DIAGNOSTIC_VALUE_ONLY"
        semantics = "DIAGNOSTIC_ONLY"
    else:
        decision = "D_COVARIANCE_DIAGNOSTIC_ONLY"
        semantics = "DIAGNOSTIC_ONLY"
    return {
        "primary_uncertainty": "sqrt(trace(P_a))",
        "source_distribution": source_distribution(samples),
        "q5_source_composition": q5_source_composition(samples),
        "pooled": pooled,
        "by_covariance_source": by_source,
        "source_per_scenario": source_per_scenario,
        "by_observation_age": age_statistics(
            samples, "translation_uncertainty_mps2", TRANSLATION_ERROR_KEYS
        ),
        "source_x_age": source_x_age_statistics(
            samples, "translation_uncertainty_mps2", TRANSLATION_ERROR_KEYS
        ),
        "uncertainty_vs_observation_age": age_relation,
        "per_axis_secondary": axis,
        "per_scenario": per_scenario,
        "per_episode": per_episode,
        "conclusion": {
            "decision": decision,
            "production_semantics": semantics,
            "stable_sources": stable_sources,
            "stable_secondary_axes": stable_axes,
            "source_gate": source_gate,
            "age_proxy_gate": age_proxy,
            "shared_confidence_law_supported": False,
        },
    }


def build_rotation_result(samples: Sequence[RegimeSample]) -> dict[str, Any]:
    pooled = group_statistics(samples, "rotation_uncertainty_radps2", ROTATION_ERROR_KEYS)
    per_scenario = {
        scenario: group_statistics(
            [sample for sample in samples if sample.scenario == scenario],
            "rotation_uncertainty_radps2",
            ROTATION_ERROR_KEYS,
        )
        for scenario in EXPECTED_SCENARIOS
    }
    per_episode = {
        episode: group_statistics(
            [sample for sample in samples if sample.episode == episode],
            "rotation_uncertainty_radps2",
            ROTATION_ERROR_KEYS,
        )
        for episode in sorted({sample.episode for sample in samples})
    }
    channels = {
        "angular_acceleration": tail_channel_supported(
            pooled, per_scenario, "angular_acceleration_error_radps2"
        ),
        "angular_velocity": tail_channel_supported(
            pooled, per_scenario, "future_angular_velocity_vector_error_radps"
        ),
        "normal": tail_channel_supported(
            pooled, per_scenario, "future_normal_error_deg"
        ),
        "yaw": tail_channel_supported(
            pooled, per_scenario, "future_yaw_error_deg"
        ),
    }
    axis = per_axis_statistics(samples, ROTATION_AXIS_KEYS)
    supported = {name for name, evidence in channels.items() if evidence["supported"]}
    full_rank_supported = all(
        pooled["correlations"][key]["spearman"] is not None
        and float(pooled["correlations"][key]["spearman"]) >= 0.15
        for key in ROTATION_ERROR_KEYS
    )
    if supported == {"angular_acceleration", "angular_velocity", "normal", "yaw"} and full_rank_supported:
        semantics = "FULL_ROTATION_CONFIDENCE"
    elif (
        "angular_acceleration" in supported
        and "angular_velocity" in supported
        and "yaw" not in supported
    ):
        semantics = "ANGULAR_MOTION_TAIL_ALARM_ONLY"
    elif supported:
        semantics = "CHANNEL_CONDITIONAL"
    else:
        semantics = "DIAGNOSTIC_ONLY"
    return {
        "primary_uncertainty": "sqrt(trace(P_alpha))",
        "pooled": pooled,
        "angular_acceleration": {
            "metrics": group_statistics(
                samples, "rotation_uncertainty_radps2", ("angular_acceleration_error_radps2",)
            ),
            "tail_semantics": channels["angular_acceleration"],
        },
        "angular_velocity": {
            "metrics": group_statistics(
                samples,
                "rotation_uncertainty_radps2",
                ("future_angular_velocity_vector_error_radps",),
            ),
            "tail_semantics": channels["angular_velocity"],
        },
        "normal": {
            "metrics": group_statistics(
                samples, "rotation_uncertainty_radps2", ("future_normal_error_deg",)
            ),
            "tail_semantics": channels["normal"],
        },
        "yaw": {
            "metrics": group_statistics(
                samples, "rotation_uncertainty_radps2", ("future_yaw_error_deg",)
            ),
            "tail_semantics": channels["yaw"],
        },
        "per_axis_secondary": axis,
        "per_scenario": per_scenario,
        "per_episode": per_episode,
        "conclusion": {
            "production_semantics": semantics,
            "supported_tail_channels": sorted(supported),
            "full_rank_confidence_gate": full_rank_supported,
            "shared_confidence_law_supported": False,
        },
    }


def aggregate_counts(per_episode: dict[str, dict[str, int]]) -> dict[str, int]:
    keys = sorted({key for counts in per_episode.values() for key in counts})
    return {key: sum(counts.get(key, 0) for counts in per_episode.values()) for key in keys}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sample_row(sample: RegimeSample) -> dict[str, Any]:
    row = asdict(sample.base)
    row.update(
        {
            "observation_age_s": sample.observation_age_s,
            "translation_fit_valid": sample.translation_fit_valid,
            "translation_covariance_source": sample.translation_covariance_source,
            "acceleration_error_x_mps2_abs": sample.acceleration_error_x_mps2_abs,
            "acceleration_error_y_mps2_abs": sample.acceleration_error_y_mps2_abs,
            "acceleration_error_z_mps2_abs": sample.acceleration_error_z_mps2_abs,
            "angular_acceleration_error_x_radps2_abs": sample.angular_acceleration_error_x_radps2_abs,
            "angular_acceleration_error_y_radps2_abs": sample.angular_acceleration_error_y_radps2_abs,
            "angular_acceleration_error_z_radps2_abs": sample.angular_acceleration_error_z_radps2_abs,
        }
    )
    return row


def serialize_result(result: dict[str, Any]) -> str:
    return json.dumps(result, indent=2, sort_keys=True) + "\n"


def write_outputs(
    output_dir: Path,
    dataset_dir: Path,
    samples: Sequence[RegimeSample],
    exclusions: dict[str, int],
    per_episode_exclusions: dict[str, dict[str, int]],
    replay_equivalence: dict[str, Any],
    generation_commit: str,
    freeze_commit: str,
) -> dict[str, Any]:
    if output_dir.exists():
        raise FileExistsError(f"refusing to overwrite existing regime output: {output_dir}")
    output_dir.mkdir(parents=True)

    translation = build_translation_result(samples)
    rotation = build_rotation_result(samples)
    rotation_semantics = rotation["conclusion"]["production_semantics"]
    translation_semantics = translation["conclusion"]["production_semantics"]
    eligible_horizon_quantities: list[str] = []
    if translation_semantics == "SOURCE_CONDITIONAL":
        eligible_horizon_quantities.extend(
            [
                "future horizontal/vertical position error under supported translation source",
                "future horizontal/vertical/vector linear velocity error under supported translation source",
            ]
        )
    if rotation_semantics in ("ANGULAR_MOTION_TAIL_ALARM_ONLY", "CHANNEL_CONDITIONAL"):
        if rotation["angular_velocity"]["tail_semantics"]["supported"]:
            eligible_horizon_quantities.append("future angular-velocity vector tail alarm")

    result: dict[str, Any] = {
        "dataset": str(dataset_dir),
        "generation_commit": generation_commit,
        "freeze_commit": freeze_commit,
        "analysis_commit_if_available": None,
        "sample_counts": {
            "total_origins": sum(
                int(item["production_origin_count"]) for item in replay_equivalence.values()
            ),
            "valid": len(samples),
            "per_episode": {
                episode: sum(sample.episode == episode for sample in samples)
                for episode in sorted(per_episode_exclusions)
            },
        },
        "exclusion_counts": exclusions,
        "per_episode_exclusion_counts": per_episode_exclusions,
        "strict_replay_equivalence": replay_equivalence,
        "translation": translation,
        "rotation": rotation,
        "production_semantics": {
            "translation": translation_semantics,
            "rotation": rotation_semantics,
            "shared_confidence_law": "NOT_SUPPORTED",
            "trusted_horizon_status": {
                "translation": "NOT_FROZEN",
                "rotation": "NOT_FROZEN",
            },
            "eligible_for_future_horizon_analysis": eligible_horizon_quantities,
            "diagnostic_only_quantities": [
                "translation covariance channels not explicitly supported by source-conditional gate",
                "rotation normal confidence unless its channel gate is supported",
                "rotation yaw confidence unless its channel gate is supported",
                "all per-axis covariance scalars (secondary diagnostic only)",
            ],
        },
        "decision_rules": {
            "minimum_group_samples": MIN_STABLE_GROUP_SAMPLES,
            "translation_source_gate": "pooled direct Spearman>=0.10, pooled P90/P95 lift>=1.10, and >=2 dynamic scenarios with >=50 samples, direct Spearman>=0.10 and P90 lift>=1.10",
            "translation_age_proxy_gate": "|Spearman(uncertainty, observation_age)|>=0.30 and A1..A5 uncertainty medians nondecreasing",
            "secondary_axis_gate": "pooled axis Spearman>=0.10, pooled P90 lift>=1.10, and >=2 dynamic scenarios with same direction/tail gate; never replaces trace primary",
            "rotation_tail_gate": "pooled P90/P95 lift>=1.20 and >=2 dynamic scenarios with P90/P95 lift>=1.10",
            "full_rotation_gate": "all four rotation channels pass tail gate and pooled Spearman>=0.15 for all four",
        },
    }

    csv_path = output_dir / "confidence_regime_samples.csv"
    rows = [sample_row(sample) for sample in samples]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        fieldnames = list(rows[0].keys()) if rows else []
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        if rows:
            writer.writeheader()
            writer.writerows(rows)

    json_path = output_dir / "confidence_regime_validation.json"
    json_path.write_text(serialize_result(result), encoding="utf-8")
    evidence_path = output_dir / "confidence_regime_evidence.sha256"
    evidence_path.write_text(
        f"{sha256_file(json_path)}  {json_path.name}\n"
        f"{sha256_file(csv_path)}  {csv_path.name}\n",
        encoding="utf-8",
    )
    result["evidence_sha256"] = {
        json_path.name: sha256_file(json_path),
        csv_path.name: sha256_file(csv_path),
        evidence_path.name: sha256_file(evidence_path),
    }
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrix-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--replay-executable",
        type=Path,
        default=Path(
            "install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/"
            "deck_motion_estimator_replay"
        ),
    )
    parser.add_argument("--dataset-generation-commit", required=True)
    parser.add_argument("--dataset-freeze-commit", required=True)
    args = parser.parse_args()
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    expected = [
        f"{scenario}_s{seed}" for scenario in EXPECTED_SCENARIOS for seed in (1, 2, 3)
    ]
    missing = [episode for episode in expected if not (args.matrix_dir / episode / "bag").is_dir()]
    if missing:
        raise SystemExit("frozen matrix incomplete: " + ", ".join(missing))

    samples: list[RegimeSample] = []
    per_episode_exclusions: dict[str, dict[str, int]] = {}
    replay_equivalence: dict[str, Any] = {}
    for episode in expected:
        episode_samples, exclusions, equivalence = augment_episode(
            args.matrix_dir / episode, args.replay_executable
        )
        samples.extend(episode_samples)
        per_episode_exclusions[episode] = exclusions
        replay_equivalence[episode] = {
            "paired_origin_count": equivalence["paired_origin_count"],
            "production_origin_count": equivalence["production_origin_count"],
            "timing_provenance_pass": equivalence["timing_provenance_pass"],
            "estimator_event_ordering_pass": equivalence["estimator_event_ordering_pass"],
            "strict_equivalence_pass": equivalence["strict_equivalence_pass"],
        }

    exclusions = aggregate_counts(per_episode_exclusions)
    result = write_outputs(
        args.output_dir,
        args.matrix_dir,
        samples,
        exclusions,
        per_episode_exclusions,
        replay_equivalence,
        args.dataset_generation_commit,
        args.dataset_freeze_commit,
    )
    print(
        json.dumps(
            {
                "valid_samples": result["sample_counts"]["valid"],
                "exclusions": result["exclusion_counts"],
                "translation_semantics": result["translation"]["conclusion"],
                "rotation_semantics": result["rotation"]["conclusion"],
                "evidence_sha256": result["evidence_sha256"],
            },
            indent=2,
            sort_keys=True,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
