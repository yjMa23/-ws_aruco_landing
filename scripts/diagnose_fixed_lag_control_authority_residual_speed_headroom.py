#!/usr/bin/env python3
"""Offline residual-speed headroom diagnosis for fixed-lag MPC control authority.

Only the two frozen seed1 active-control bags are accepted. Ground Truth enters oracle
variants and one-step physical scoring only; it never enters production control. The
current horizontal position, previous actual control, MPC cost/horizon/limits and Landing
Window remain frozen. Variants replace current relative velocity and/or deck-acceleration
disturbance to classify the remaining speed bottleneck without tuning.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_acceleration_direction_governor import (
    MAX_ACCELERATION_MPS2,
    MAX_INCREMENT_MPS2,
    episode_name,
    summary,
)
from analyze_readiness_relative_mpc_oracle_decomposition import (
    SampleInput,
    finite,
    load_samples,
    one_step_true_speed,
)
from analyze_relative_mpc_oracle_state_gap import helper_solve
from diagnose_fixed_lag_control_authority_residual_readiness import (
    ResidualEvent,
    nearest_authority_record,
    residual_events,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import (
    ControlAuthorityRecord,
    load_records,
)

PROVENANCE_P95_LIMIT_MPS2 = 0.03
MATERIAL_SPEED_THRESHOLD_MPS = 0.005
MIN_IMPROVING_FRACTION = 0.70
MAX_WORSENING_FRACTION = 0.15
MIN_MEAN_REDUCTION_MPS = 0.005
MIN_POSITIVE_EPISODE_COUNT = 2
MIN_COHORT_SAMPLES = 20
MIN_COHORT_EPISODES = 2
EXPLANATION_RATIO = 0.80
BINDING_FRACTION = 0.50
LIMIT_TOLERANCE = 1.0e-6

EXPECTED_EPISODES = frozenset({"combined_s1_control", "rigid_body_motion_s1_control"})

V0 = "V0_RUNTIME_FIXED_LAG_VELOCITY"
O1 = "O1_ORACLE_CURRENT_RELATIVE_VELOCITY"
O2 = "O2_ORACLE_DECK_ACCELERATION"
O3 = "O3_ORACLE_VELOCITY_AND_DECK_ACCELERATION"
VARIANTS = (O1, O2, O3)

INSUFFICIENT = "INSUFFICIENT_RESIDUAL_SPEED_COHORT"
PROVENANCE_FAILED = "RESIDUAL_SPEED_HEADROOM_PROVENANCE_FAILED"
RECONSTRUCTION_LIMITED = "RESIDUAL_SPEED_RECONSTRUCTION_LIMITED"
DISTURBANCE_LIMITED = "RESIDUAL_SPEED_DISTURBANCE_MODEL_LIMITED"
MIXED_LIMITED = "RESIDUAL_SPEED_MIXED_STATE_DISTURBANCE_LIMITED"
CONTROL_AUTHORITY_LIMITED = "RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED"
NO_ACTIONABLE = "RESIDUAL_SPEED_NO_ACTIONABLE_CURRENT_INPUT_HEADROOM"


@dataclass(frozen=True)
class VariantPoint:
    sample: SampleInput
    record: ControlAuthorityRecord
    variant: str
    solved: bool
    control_x: float
    control_y: float
    contract_valid: bool
    acceleration_binding: bool
    increment_binding: bool
    reduction_mps: float | None


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def percentile(values: Sequence[float], probability: float) -> float | None:
    clean = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not clean:
        return None
    position = probability * (len(clean) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return clean[lower]
    weight = position - lower
    return clean[lower] * (1.0 - weight) + clean[upper] * weight


def command_contract(
    control_x: float,
    control_y: float,
    previous_x: float,
    previous_y: float,
) -> bool:
    return bool(
        finite((control_x, control_y, previous_x, previous_y))
        and abs(control_x) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
        and abs(control_y) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
        and abs(control_x - previous_x) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
        and abs(control_y - previous_y) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
    )


def helper_row(
    sample: SampleInput,
    rvx: float,
    rvy: float,
    deck_ax: float,
    deck_ay: float,
    previous_x: float,
    previous_y: float,
) -> tuple[float, ...]:
    values = (
        sample.time_s,
        sample.estimated_ex,
        sample.estimated_ey,
        rvx,
        rvy,
        sample.estimated_deck_vx,
        sample.estimated_deck_vy,
        1.0,
        deck_ax,
        deck_ay,
        previous_x,
        previous_y,
        0.0,
        0.0,
    )
    if not finite(values):
        raise ValueError("residual-speed helper row must be finite")
    return values


def tail_samples(samples: Sequence[SampleInput], events: Sequence[ResidualEvent]) -> list[SampleInput]:
    by_row = {sample.row_index: sample for sample in samples}
    rows = sorted({row for event in events for row in event.tail_row_indices})
    return [by_row[row] for row in rows if row in by_row]


def evaluate_variant(
    samples: Sequence[SampleInput],
    records: Sequence[ControlAuthorityRecord],
    helper: Path,
    variant: str,
) -> list[VariantPoint]:
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant: {variant}")
    rows: list[tuple[float, ...]] = []
    paired: list[tuple[SampleInput, ControlAuthorityRecord]] = []
    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        rvx = record.value("candidate_vrel_n_mps")
        rvy = record.value("candidate_vrel_e_mps")
        deck_ax = sample.estimated_deck_ax
        deck_ay = sample.estimated_deck_ay
        if variant in (O1, O3):
            rvx = sample.truth_rvx
            rvy = sample.truth_rvy
        if variant in (O2, O3):
            deck_ax = sample.truth_deck_ax
            deck_ay = sample.truth_deck_ay
        previous_x = record.value("previous_actual_control_n_mps2")
        previous_y = record.value("previous_actual_control_e_mps2")
        rows.append(helper_row(sample, rvx, rvy, deck_ax, deck_ay, previous_x, previous_y))
        paired.append((sample, record))

    solves = helper_solve(helper, rows) if rows else []
    points: list[VariantPoint] = []
    for (sample, record), solve in zip(paired, solves):
        solved, control_x, control_y = solve
        previous_x = record.value("previous_actual_control_n_mps2")
        previous_y = record.value("previous_actual_control_e_mps2")
        valid = bool(solved and command_contract(control_x, control_y, previous_x, previous_y))
        selected_x = record.value("selected_control_n_mps2")
        selected_y = record.value("selected_control_e_mps2")
        if variant == O1:
            # V0 provenance is evaluated separately; O1 has no replay target.
            pass
        acceleration_binding = bool(
            solved
            and max(abs(control_x), abs(control_y)) >= MAX_ACCELERATION_MPS2 - 1.0e-6
        )
        increment_binding = bool(
            solved
            and max(abs(control_x - previous_x), abs(control_y - previous_y))
            >= MAX_INCREMENT_MPS2 - 1.0e-6
        )
        reduction = None
        if valid:
            baseline_speed = one_step_true_speed(sample, selected_x, selected_y)
            oracle_speed = one_step_true_speed(sample, control_x, control_y)
            reduction = baseline_speed - oracle_speed
        points.append(
            VariantPoint(
                sample=sample,
                record=record,
                variant=variant,
                solved=solved,
                control_x=control_x,
                control_y=control_y,
                contract_valid=valid,
                acceleration_binding=acceleration_binding,
                increment_binding=increment_binding,
                reduction_mps=reduction,
            )
        )
    return points


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    events = residual_events(samples)
    tails = tail_samples(samples, events)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)

    v0_rows: list[tuple[float, ...]] = []
    v0_pairs: list[tuple[SampleInput, ControlAuthorityRecord]] = []
    candidate_velocity_errors: list[float] = []
    for sample in tails:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        rvx = record.value("candidate_vrel_n_mps")
        rvy = record.value("candidate_vrel_e_mps")
        previous_x = record.value("previous_actual_control_n_mps2")
        previous_y = record.value("previous_actual_control_e_mps2")
        v0_rows.append(helper_row(
            sample,
            rvx,
            rvy,
            sample.estimated_deck_ax,
            sample.estimated_deck_ay,
            previous_x,
            previous_y,
        ))
        v0_pairs.append((sample, record))
        candidate_velocity_errors.append(math.hypot(rvx - sample.truth_rvx, rvy - sample.truth_rvy))

    v0_solves = helper_solve(helper, v0_rows) if v0_rows else []
    v0_replay_errors: list[float] = []
    v0_solve_failure = 0
    v0_contract_failure = 0
    for (_sample, record), solve in zip(v0_pairs, v0_solves):
        solved, control_x, control_y = solve
        if not solved:
            v0_solve_failure += 1
            continue
        previous_x = record.value("previous_actual_control_n_mps2")
        previous_y = record.value("previous_actual_control_e_mps2")
        if not command_contract(control_x, control_y, previous_x, previous_y):
            v0_contract_failure += 1
        v0_replay_errors.append(math.hypot(
            control_x - record.value("selected_control_n_mps2"),
            control_y - record.value("selected_control_e_mps2"),
        ))

    variant_results: dict[str, Any] = {}
    raw_points: dict[str, list[VariantPoint]] = {}
    for variant in VARIANTS:
        points = evaluate_variant(tails, records, helper, variant)
        raw_points[variant] = points
        reductions = [
            float(point.reduction_mps)
            for point in points
            if point.reduction_mps is not None and math.isfinite(float(point.reduction_mps))
        ]
        improving = sum(value > MATERIAL_SPEED_THRESHOLD_MPS for value in reductions)
        worsening = sum(value < -MATERIAL_SPEED_THRESHOLD_MPS for value in reductions)
        solve_failure = sum(not point.solved for point in points)
        contract_failure = sum(point.solved and not point.contract_valid for point in points)
        acceleration_binding = sum(point.acceleration_binding for point in points)
        increment_binding = sum(point.increment_binding for point in points)
        command_delta = [
            math.hypot(
                point.control_x - point.record.value("selected_control_n_mps2"),
                point.control_y - point.record.value("selected_control_e_mps2"),
            )
            for point in points
            if point.solved and finite((point.control_x, point.control_y))
        ]
        variant_results[variant] = {
            "paired_sample_count": len(points),
            "scored_sample_count": len(reductions),
            "solve_failure_count": solve_failure,
            "command_contract_failure_count": contract_failure,
            "acceleration_binding_count": acceleration_binding,
            "increment_binding_count": increment_binding,
            "binding_fraction": fraction(
                sum(point.acceleration_binding or point.increment_binding for point in points),
                len(points),
            ),
            "command_delta_from_v0_mps2": summary(command_delta),
            "v0_minus_variant_one_step_true_speed_reduction_mps": summary(reductions),
            "improving_fraction": fraction(improving, len(reductions)),
            "worsening_fraction": fraction(worsening, len(reductions)),
        }

    counts: dict[str, int] = {}
    for event in events:
        counts[event.break_type] = counts.get(event.break_type, 0) + 1
    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "residual_event_count": len(events),
        "residual_event_count_by_type": counts,
        "tail_sample_count": len(tails),
        "paired_v0_sample_count": len(v0_pairs),
        "candidate_relative_velocity_error_mps": summary(candidate_velocity_errors),
        "v0_selected_control_replay_error_mps2": summary(v0_replay_errors),
        "v0_solve_failure_count": v0_solve_failure,
        "v0_command_contract_failure_count": v0_contract_failure,
        "variants": variant_results,
    }


def material_gate(episodes: Sequence[dict[str, Any]], variant: str) -> dict[str, Any]:
    scored_total = 0
    improving_total = 0
    worsening_total = 0
    weighted_sum = 0.0
    positive_episode_count = 0
    solve_failures = 0
    contract_failures = 0
    binding_count = 0
    paired_count = 0
    episode_means: dict[str, float | None] = {}
    for episode in episodes:
        result = episode["variants"][variant]
        scored = int(result["scored_sample_count"])
        scored_total += scored
        paired_count += int(result["paired_sample_count"])
        solve_failures += int(result["solve_failure_count"])
        contract_failures += int(result["command_contract_failure_count"])
        binding_fraction = result["binding_fraction"]
        if binding_fraction is not None:
            binding_count += round(float(binding_fraction) * int(result["paired_sample_count"]))
        improving_fraction = result["improving_fraction"]
        worsening_fraction = result["worsening_fraction"]
        if improving_fraction is not None:
            improving_total += round(float(improving_fraction) * scored)
        if worsening_fraction is not None:
            worsening_total += round(float(worsening_fraction) * scored)
        mean = result["v0_minus_variant_one_step_true_speed_reduction_mps"]["mean"]
        episode_means[str(episode["episode"])] = mean
        if mean is not None:
            weighted_sum += float(mean) * scored
            positive_episode_count += int(float(mean) > 0.0)
    improving_fraction = fraction(improving_total, scored_total)
    worsening_fraction = fraction(worsening_total, scored_total)
    mean_reduction = weighted_sum / scored_total if scored_total else None
    binding_fraction = fraction(binding_count, paired_count)
    passed = bool(
        solve_failures == 0
        and contract_failures == 0
        and improving_fraction is not None
        and improving_fraction >= MIN_IMPROVING_FRACTION
        and worsening_fraction is not None
        and worsening_fraction <= MAX_WORSENING_FRACTION
        and mean_reduction is not None
        and mean_reduction >= MIN_MEAN_REDUCTION_MPS
        and positive_episode_count >= MIN_POSITIVE_EPISODE_COUNT
    )
    return {
        "scored_sample_count": scored_total,
        "solve_failure_count": solve_failures,
        "command_contract_failure_count": contract_failures,
        "improving_fraction": improving_fraction,
        "worsening_fraction": worsening_fraction,
        "mean_one_step_true_speed_reduction_mps": mean_reduction,
        "positive_episode_count": positive_episode_count,
        "episode_mean_reduction_mps": episode_means,
        "binding_fraction": binding_fraction,
        "material_gate_pass": passed,
    }


def classify(
    episodes: Sequence[dict[str, Any]],
) -> tuple[str, dict[str, Any]]:
    total_tail = sum(int(episode["tail_sample_count"]) for episode in episodes)
    represented = sum(int(episode["tail_sample_count"]) > 0 for episode in episodes)
    if total_tail < MIN_COHORT_SAMPLES or represented < MIN_COHORT_EPISODES:
        return INSUFFICIENT, {
            "tail_sample_count": total_tail,
            "tail_episode_count": represented,
            "cohort_sufficient": False,
        }

    provenance_pass = all(
        episode["v0_selected_control_replay_error_mps2"]["p95"] is not None
        and float(episode["v0_selected_control_replay_error_mps2"]["p95"])
        <= PROVENANCE_P95_LIMIT_MPS2
        and int(episode["v0_solve_failure_count"]) == 0
        and int(episode["v0_command_contract_failure_count"]) == 0
        for episode in episodes
    )
    gates = {variant: material_gate(episodes, variant) for variant in VARIANTS}
    if not provenance_pass:
        return PROVENANCE_FAILED, {
            "tail_sample_count": total_tail,
            "tail_episode_count": represented,
            "cohort_sufficient": True,
            "provenance_gate_pass": False,
            "variants": gates,
        }

    o1 = gates[O1]
    o2 = gates[O2]
    o3 = gates[O3]
    o3_mean = o3["mean_one_step_true_speed_reduction_mps"]
    o1_share = None
    o2_share = None
    if o3_mean is not None and float(o3_mean) > 1.0e-12:
        if o1["mean_one_step_true_speed_reduction_mps"] is not None:
            o1_share = float(o1["mean_one_step_true_speed_reduction_mps"]) / float(o3_mean)
        if o2["mean_one_step_true_speed_reduction_mps"] is not None:
            o2_share = float(o2["mean_one_step_true_speed_reduction_mps"]) / float(o3_mean)

    if bool(o1["material_gate_pass"]) and o1_share is not None and o1_share >= EXPLANATION_RATIO:
        conclusion = RECONSTRUCTION_LIMITED
    elif bool(o2["material_gate_pass"]) and o2_share is not None and o2_share >= EXPLANATION_RATIO:
        conclusion = DISTURBANCE_LIMITED
    elif bool(o3["material_gate_pass"]):
        conclusion = MIXED_LIMITED
    elif o3["binding_fraction"] is not None and float(o3["binding_fraction"]) >= BINDING_FRACTION:
        conclusion = CONTROL_AUTHORITY_LIMITED
    else:
        conclusion = NO_ACTIONABLE

    return conclusion, {
        "tail_sample_count": total_tail,
        "tail_episode_count": represented,
        "cohort_sufficient": True,
        "provenance_gate_pass": True,
        "o1_fraction_of_o3_mean_effect": o1_share,
        "o2_fraction_of_o3_mean_effect": o2_share,
        "variants": gates,
        "classification": conclusion,
    }


def validate_paths(paths: Sequence[Path]) -> None:
    names = frozenset(episode_name(path) for path in paths)
    if len(paths) != len(EXPECTED_EPISODES) or names != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    resolved = [str(path.resolve()) for path in paths]
    if len(resolved) != len(set(resolved)):
        raise ValueError("bags must be unique")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual"),
    )
    args = parser.parse_args()
    validate_paths(args.bags)
    helper = args.helper.resolve()
    if not helper.exists():
        raise FileNotFoundError(f"Relative-MPC helper not found: {helper}")

    episodes = [evaluate_episode(bag, helper) for bag in args.bags]
    conclusion, gate = classify(episodes)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline oracle current-input variants and one-step physical scoring only",
        "new_sitl_run": False,
        "frozen_contract": {
            "position_state": "production estimated relative position",
            "previous_control": "recorded previous actual acceleration",
            "maximum_acceleration_mps2": MAX_ACCELERATION_MPS2,
            "maximum_increment_mps2": MAX_INCREMENT_MPS2,
            "landing_window_modified": False,
        },
        "episodes": episodes,
        "gate": gate,
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion in {
        RECONSTRUCTION_LIMITED,
        DISTURBANCE_LIMITED,
        MIXED_LIMITED,
        CONTROL_AUTHORITY_LIMITED,
        NO_ACTIONABLE,
    } else 2


if __name__ == "__main__":
    raise SystemExit(main())
