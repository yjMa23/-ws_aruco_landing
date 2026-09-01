#!/usr/bin/env python3
"""Diagnose residual readiness after velocity-only fixed-lag MPC control authority.

This stage is offline-only and reads exactly the four frozen seed1 design Bags. Ground
Truth is used only for residual-break classification and one-step physical scoring. The
only counterfactual changes the current Relative-MPC horizontal position state with the
previously frozen fixed-lag position reconstruction; velocity, reference, disturbance,
constraints and the recorded previous actual acceleration remain unchanged.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_causal_fixed_lag_innovation_reconstruction import FixedLagFit
from analyze_readiness_acceleration_direction_governor import (
    MAX_ACCELERATION_MPS2,
    MAX_INCREMENT_MPS2,
    episode_name,
    summary,
)
from analyze_readiness_relative_mpc_oracle_decomposition import (
    DT_S,
    SampleInput,
    command_contract_valid,
    finite,
    load_samples,
    one_step_true_speed,
)
from analyze_relative_mpc_oracle_state_gap import helper_solve
from diagnose_landing_window_multi_channel_false_safe import (
    load_source_states,
    nearest_by_time,
    physical_local_xy,
)
from dynamic_physical_truth import load_physical_truth
from evaluate_fixed_lag_innovation_mpc_control_authority import (
    ControlAuthorityRecord,
    load_records,
)
from evaluate_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction import (
    build_context,
    position_correction,
)

ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
TARGET_BITS = HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT
MAX_CONTROL_GAP_S = 0.10
MIN_RESIDUAL_STREAK_S = 0.20
REQUIRED_DWELL_S = 1.00
TAIL_S = 0.20
PAIR_TOLERANCE_S = 0.03
LIMIT_TOLERANCE = 1.0e-6
PROVENANCE_P95_LIMIT_MPS2 = 0.03
FROZEN_POSITION_W_RECENT = 0.2412413368420786
FROZEN_POSITION_W_OLD = -0.09532652847865214
MIN_POSITION_AVAILABILITY = 0.95
MIN_TAIL_SAMPLE_COUNT = 20
MIN_TAIL_EPISODE_COUNT = 2
POSITION_EFFECT_THRESHOLD_M = 0.005
MIN_POSITION_IMPROVING_FRACTION = 0.70
MAX_POSITION_WORSENING_FRACTION = 0.15
MIN_MEAN_POSITION_REDUCTION_M = 0.005
MAX_EPISODE_SPEED_REGRESSION_MPS = 0.005

EXPECTED_EPISODES = frozenset(
    {
        "combined_s1_baseline",
        "combined_s1_control",
        "rigid_body_motion_s1_baseline",
        "rigid_body_motion_s1_control",
    }
)
CONTROL_EPISODES = frozenset({"combined_s1_control", "rigid_body_motion_s1_control"})

INSUFFICIENT = "FIXED_LAG_CONTROL_AUTHORITY_RESIDUAL_READINESS_INSUFFICIENT_RESIDUAL_COHORT"
SUPPORTED = "FIXED_LAG_POSITION_CONTROL_INCREMENT_SUPPORTED_FOR_LATER_JOINT_CONTROL_STATE_DESIGN"
NOT_SUPPORTED = "FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED"


@dataclass(frozen=True)
class ResidualEvent:
    start_time_s: float
    end_time_s: float
    duration_s: float
    break_time_s: float
    break_type: str
    tail_row_indices: tuple[int, ...]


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


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def formal_gt_safe(sample: SampleInput) -> bool:
    return bool(
        (sample.reject_mask & ~TARGET_BITS) == 0
        and math.hypot(sample.truth_ex, sample.truth_ey) <= ENTER_HORIZONTAL_ERROR_M
        and math.hypot(sample.truth_rvx, sample.truth_rvy) <= ENTER_RELATIVE_SPEED_MPS
    )


def break_type(sample: SampleInput) -> str:
    if sample.reject_mask & ~TARGET_BITS:
        return "NON_TARGET_ONLINE_GATE"
    position_bad = math.hypot(sample.truth_ex, sample.truth_ey) > ENTER_HORIZONTAL_ERROR_M
    speed_bad = math.hypot(sample.truth_rvx, sample.truth_rvy) > ENTER_RELATIVE_SPEED_MPS
    if position_bad and speed_bad:
        return "POSITION_AND_SPEED"
    if position_bad:
        return "POSITION_ONLY"
    if speed_bad:
        return "SPEED_ONLY"
    return "UNCLASSIFIED"


def residual_events(samples: Sequence[SampleInput]) -> list[ResidualEvent]:
    """Return >=0.20 s formal-safe streaks that break before the frozen 1.00 s dwell."""
    events: list[ResidualEvent] = []
    start: int | None = None
    last: int | None = None
    for index, sample in enumerate(samples):
        safe = formal_gt_safe(sample)
        if safe:
            if (
                start is None
                or last is None
                or sample.time_s - samples[last].time_s > MAX_CONTROL_GAP_S + 1.0e-9
            ):
                start = index
            last = index
            continue

        if start is not None and last is not None:
            start_time = samples[start].time_s
            end_time = samples[last].time_s
            duration = max(0.0, end_time - start_time)
            contiguous_break = sample.time_s - end_time <= MAX_CONTROL_GAP_S + 1.0e-9
            if (
                contiguous_break
                and duration + 1.0e-9 >= MIN_RESIDUAL_STREAK_S
                and duration + 1.0e-9 < REQUIRED_DWELL_S
            ):
                tail_start = end_time - TAIL_S
                tail = tuple(
                    samples[item].row_index
                    for item in range(start, last + 1)
                    if samples[item].time_s + 1.0e-9 >= tail_start
                )
                events.append(
                    ResidualEvent(
                        start_time,
                        end_time,
                        duration,
                        sample.time_s,
                        break_type(sample),
                        tail,
                    )
                )
        start = None
        last = None
    return events


def helper_row(
    sample: SampleInput,
    ex: float,
    ey: float,
    rvx: float,
    rvy: float,
    previous_x: float,
    previous_y: float,
) -> tuple[float, ...]:
    values = (
        sample.time_s,
        ex,
        ey,
        rvx,
        rvy,
        sample.estimated_deck_vx,
        sample.estimated_deck_vy,
        1.0,
        sample.estimated_deck_ax,
        sample.estimated_deck_ay,
        previous_x,
        previous_y,
        0.0,
        0.0,
    )
    if not finite(values):
        raise ValueError("Residual position counterfactual helper row must be finite")
    return values


def one_step_true_error(sample: SampleInput, control_x: float, control_y: float) -> float:
    ax = sample.truth_deck_ax - control_x
    ay = sample.truth_deck_ay - control_y
    next_ex = sample.truth_ex + DT_S * sample.truth_rvx + 0.5 * DT_S * DT_S * ax
    next_ey = sample.truth_ey + DT_S * sample.truth_rvy + 0.5 * DT_S * DT_S * ay
    return math.hypot(next_ex, next_ey)


def nearest_authority_record(
    records: Sequence[ControlAuthorityRecord], time_s: float
) -> ControlAuthorityRecord | None:
    """Pair a control sample to telemetry in the common rosbag receipt-time domain."""
    if not records:
        return None
    bag_times = [record.bag_time_s for record in records]
    index = bisect.bisect_left(bag_times, time_s)
    candidates: list[int] = []
    if index < len(records):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(bag_times[item] - time_s))
    return records[best] if abs(bag_times[best] - time_s) <= PAIR_TOLERANCE_S else None


def frozen_position_fit() -> FixedLagFit:
    return FixedLagFit(
        identifiable=True,
        row_count=0,
        rank=2,
        singular_values=(),
        condition_number=None,
        w_recent=FROZEN_POSITION_W_RECENT,
        w_old=FROZEN_POSITION_W_OLD,
        residual_rmse_mps=None,
        residual_p95_mps=None,
    )


def source_tail_summary(bag: Path, samples: Sequence[SampleInput]) -> dict[str, Any]:
    deck_states, uav_states, local_origin = load_source_states(bag)
    physical_deck, physical_uav = load_physical_truth(bag)
    deck_pos: list[float] = []
    deck_vel: list[float] = []
    uav_pos: list[float] = []
    uav_vel: list[float] = []
    for sample in samples:
        deck_est = nearest_by_time(deck_states, sample.time_s)
        uav_est = nearest_by_time(uav_states, sample.time_s)
        deck_truth = min(physical_deck, key=lambda item: abs(item.receipt_time_s - sample.time_s))
        uav_truth = min(physical_uav, key=lambda item: abs(item.receipt_time_s - sample.time_s))
        if deck_est is None or uav_est is None:
            continue
        if (
            abs(deck_truth.receipt_time_s - sample.time_s) > PAIR_TOLERANCE_S
            or abs(uav_truth.receipt_time_s - sample.time_s) > PAIR_TOLERANCE_S
        ):
            continue
        deck_truth_n, deck_truth_e = physical_local_xy(deck_truth, local_origin)
        uav_truth_n, uav_truth_e = physical_local_xy(uav_truth, local_origin)
        deck_pos.append(math.hypot(deck_est.position_n - deck_truth_n, deck_est.position_e - deck_truth_e))
        deck_vel.append(math.hypot(
            deck_est.velocity_n - deck_truth.velocity_north_mps,
            deck_est.velocity_e - deck_truth.velocity_east_mps,
        ))
        uav_pos.append(math.hypot(uav_est.position_n - uav_truth_n, uav_est.position_e - uav_truth_e))
        uav_vel.append(math.hypot(
            uav_est.velocity_n - uav_truth.velocity_north_mps,
            uav_est.velocity_e - uav_truth.velocity_east_mps,
        ))
    return {
        "deck_position_error_m": summary(deck_pos),
        "deck_velocity_error_mps": summary(deck_vel),
        "uav_position_error_m": summary(uav_pos),
        "uav_velocity_error_mps": summary(uav_vel),
    }


def evaluate_control_episode(bag: Path, helper: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    by_row = {sample.row_index: sample for sample in samples}
    events = residual_events(samples)
    tail_rows = sorted({row for event in events for row in event.tail_row_indices})
    tail_samples = [by_row[row] for row in tail_rows if row in by_row]

    context = build_context(bag)
    position_fit = frozen_position_fit()
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)

    v0_rows: list[tuple[float, ...]] = []
    p0_rows: list[tuple[float, ...]] = []
    p1_rows: list[tuple[float, ...]] = []
    scored_samples: list[SampleInput] = []
    scored_records: list[ControlAuthorityRecord] = []
    position_available: list[bool] = []
    position_corrections: list[tuple[float, float]] = []
    state_pair_errors: list[float] = []

    for sample in tail_samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        feature = context["position_features"].get(sample.row_index)
        p_valid, p_n, p_e = position_correction(feature, position_fit) if feature is not None else (False, 0.0, 0.0)
        position_available.append(p_valid)
        if not p_valid:
            continue
        candidate_rvx = record.value("candidate_vrel_n_mps")
        candidate_rvy = record.value("candidate_vrel_e_mps")
        production_rvx = record.value("production_vrel_n_mps")
        production_rvy = record.value("production_vrel_e_mps")
        previous_x = record.value("previous_actual_control_n_mps2")
        previous_y = record.value("previous_actual_control_e_mps2")
        state_pair_errors.append(math.hypot(sample.estimated_rvx - candidate_rvx, sample.estimated_rvy - candidate_rvy))
        v0_rows.append(helper_row(
            sample, sample.estimated_ex, sample.estimated_ey,
            candidate_rvx, candidate_rvy, previous_x, previous_y,
        ))
        p0_rows.append(helper_row(
            sample, sample.estimated_ex, sample.estimated_ey,
            production_rvx, production_rvy, previous_x, previous_y,
        ))
        p1_rows.append(helper_row(
            sample, sample.estimated_ex + p_n, sample.estimated_ey + p_e,
            candidate_rvx, candidate_rvy, previous_x, previous_y,
        ))
        scored_samples.append(sample)
        scored_records.append(record)
        position_corrections.append((p_n, p_e))

    v0_solves = helper_solve(helper, v0_rows) if v0_rows else []
    p0_solves = helper_solve(helper, p0_rows) if p0_rows else []
    p1_solves = helper_solve(helper, p1_rows) if p1_rows else []

    v0_replay_errors: list[float] = []
    p0_replay_errors: list[float] = []
    position_reductions: list[float] = []
    speed_reductions: list[float] = []
    command_position_projections: list[float] = []
    p1_contract_violations = 0
    p1_solve_failures = 0
    acceleration_binding = 0
    increment_binding = 0

    for sample, record, _correction, v0, p0, p1 in zip(
        scored_samples, scored_records, position_corrections, v0_solves, p0_solves, p1_solves
    ):
        selected_x = record.value("selected_control_n_mps2")
        selected_y = record.value("selected_control_e_mps2")
        production_x = record.value("production_control_n_mps2")
        production_y = record.value("production_control_e_mps2")
        previous_x = record.value("previous_actual_control_n_mps2")
        previous_y = record.value("previous_actual_control_e_mps2")

        if v0[0]:
            v0_replay_errors.append(math.hypot(v0[1] - selected_x, v0[2] - selected_y))
        if p0[0]:
            p0_replay_errors.append(math.hypot(p0[1] - production_x, p0[2] - production_y))
        if not p1[0] or not finite((p1[1], p1[2])):
            p1_solve_failures += 1
            continue
        if not command_contract_valid(sample, p1[1], p1[2]):
            # command_contract_valid uses sample.previous_{x,y}; require telemetry previous actual as well.
            p1_contract_violations += 1
            continue
        if (
            abs(p1[1] - previous_x) > MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
            or abs(p1[2] - previous_y) > MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
        ):
            p1_contract_violations += 1
            continue
        acceleration_binding += int(
            max(abs(p1[1]), abs(p1[2])) >= MAX_ACCELERATION_MPS2 - 1.0e-6
        )
        increment_binding += int(
            max(abs(p1[1] - previous_x), abs(p1[2] - previous_y))
            >= MAX_INCREMENT_MPS2 - 1.0e-6
        )
        baseline_error = one_step_true_error(sample, selected_x, selected_y)
        candidate_error = one_step_true_error(sample, p1[1], p1[2])
        position_reductions.append(baseline_error - candidate_error)
        baseline_speed = one_step_true_speed(sample, selected_x, selected_y)
        candidate_speed = one_step_true_speed(sample, p1[1], p1[2])
        speed_reductions.append(baseline_speed - candidate_speed)
        error_norm = math.hypot(sample.truth_ex, sample.truth_ey)
        if error_norm > 1.0e-9:
            command_position_projections.append(
                ((p1[1] - selected_x) * sample.truth_ex + (p1[2] - selected_y) * sample.truth_ey)
                / error_norm
            )

    improving = sum(value > POSITION_EFFECT_THRESHOLD_M for value in position_reductions)
    worsening = sum(value < -POSITION_EFFECT_THRESHOLD_M for value in position_reductions)
    event_counts: dict[str, int] = {}
    for event in events:
        event_counts[event.break_type] = event_counts.get(event.break_type, 0) + 1

    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "residual_events": [
            {
                "start_time_s": event.start_time_s,
                "end_time_s": event.end_time_s,
                "duration_s": event.duration_s,
                "break_time_s": event.break_time_s,
                "break_type": event.break_type,
                "tail_sample_count": len(event.tail_row_indices),
            }
            for event in events
        ],
        "residual_event_count_by_type": event_counts,
        "tail_sample_count": len(tail_samples),
        "position_reconstruction_available_count": sum(position_available),
        "position_reconstruction_availability_fraction": fraction(sum(position_available), len(position_available)),
        "scored_sample_count": len(position_reductions),
        "v0_candidate_state_pair_error_mps": summary(state_pair_errors),
        "v0_selected_control_replay_error_mps2": summary(v0_replay_errors),
        "p0_production_control_replay_error_mps2": summary(p0_replay_errors),
        "p1_solve_failure_count": p1_solve_failures,
        "p1_command_contract_violation_count": p1_contract_violations,
        "p1_acceleration_binding_count": acceleration_binding,
        "p1_increment_binding_count": increment_binding,
        "p1_minus_v0_one_step_horizontal_error_reduction_m": summary(position_reductions),
        "p1_minus_v0_one_step_relative_speed_reduction_mps": summary(speed_reductions),
        "p1_minus_v0_command_projection_on_gt_position_error_mps2": summary(command_position_projections),
        "position_improving_fraction": fraction(improving, len(position_reductions)),
        "position_worsening_fraction": fraction(worsening, len(position_reductions)),
        "source_error_tail": source_tail_summary(bag, tail_samples),
    }


def validate_paths(paths: Sequence[Path]) -> None:
    names = frozenset(episode_name(path) for path in paths)
    if len(paths) != len(EXPECTED_EPISODES) or names != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    resolved = [str(path.resolve()) for path in paths]
    if len(resolved) != len(set(resolved)):
        raise ValueError("bags must be unique")


def gate(control_results: Sequence[dict[str, Any]]) -> tuple[str, dict[str, Any]]:
    total_samples = sum(int(item["tail_sample_count"]) for item in control_results)
    represented = sum(int(item["tail_sample_count"]) > 0 for item in control_results)
    if total_samples < MIN_TAIL_SAMPLE_COUNT or represented < MIN_TAIL_EPISODE_COUNT:
        return INSUFFICIENT, {
            "tail_sample_count": total_samples,
            "tail_episode_count": represented,
            "cohort_sufficient": False,
        }

    availability_pass = all(
        item["position_reconstruction_availability_fraction"] is not None
        and float(item["position_reconstruction_availability_fraction"]) >= MIN_POSITION_AVAILABILITY
        for item in control_results
    )
    solve_pass = all(int(item["p1_solve_failure_count"]) == 0 for item in control_results)
    contract_pass = all(int(item["p1_command_contract_violation_count"]) == 0 for item in control_results)
    reductions = [
        value
        for item in control_results
        for value in item.get("_position_reductions", [])
    ]
    # Public results do not carry raw arrays; reconstruct aggregate from per-episode summaries/counts below.
    scored_total = sum(int(item["scored_sample_count"]) for item in control_results)
    improving_total = sum(
        round(float(item["position_improving_fraction"]) * int(item["scored_sample_count"]))
        if item["position_improving_fraction"] is not None else 0
        for item in control_results
    )
    worsening_total = sum(
        round(float(item["position_worsening_fraction"]) * int(item["scored_sample_count"]))
        if item["position_worsening_fraction"] is not None else 0
        for item in control_results
    )
    weighted_position_sum = sum(
        float(item["p1_minus_v0_one_step_horizontal_error_reduction_m"]["mean"])
        * int(item["scored_sample_count"])
        for item in control_results
        if item["p1_minus_v0_one_step_horizontal_error_reduction_m"]["mean"] is not None
    )
    aggregate_mean = weighted_position_sum / scored_total if scored_total else None
    improving_fraction = fraction(improving_total, scored_total)
    worsening_fraction = fraction(worsening_total, scored_total)
    effect_pass = bool(
        improving_fraction is not None
        and improving_fraction >= MIN_POSITION_IMPROVING_FRACTION
        and worsening_fraction is not None
        and worsening_fraction <= MAX_POSITION_WORSENING_FRACTION
        and aggregate_mean is not None
        and aggregate_mean >= MIN_MEAN_POSITION_REDUCTION_M
    )
    episode_position_pass = all(
        item["p1_minus_v0_one_step_horizontal_error_reduction_m"]["mean"] is not None
        and float(item["p1_minus_v0_one_step_horizontal_error_reduction_m"]["mean"]) > 0.0
        for item in control_results
    )
    speed_pass = all(
        item["p1_minus_v0_one_step_relative_speed_reduction_mps"]["mean"] is not None
        and float(item["p1_minus_v0_one_step_relative_speed_reduction_mps"]["mean"])
        >= -MAX_EPISODE_SPEED_REGRESSION_MPS
        for item in control_results
    )
    provenance_pass = all(
        item["v0_selected_control_replay_error_mps2"]["p95"] is not None
        and float(item["v0_selected_control_replay_error_mps2"]["p95"])
        <= PROVENANCE_P95_LIMIT_MPS2
        and item["p0_production_control_replay_error_mps2"]["p95"] is not None
        and float(item["p0_production_control_replay_error_mps2"]["p95"])
        <= PROVENANCE_P95_LIMIT_MPS2
        for item in control_results
    )
    passed = bool(
        availability_pass
        and solve_pass
        and contract_pass
        and provenance_pass
        and effect_pass
        and episode_position_pass
        and speed_pass
    )
    return (SUPPORTED if passed else NOT_SUPPORTED), {
        "tail_sample_count": total_samples,
        "tail_episode_count": represented,
        "cohort_sufficient": True,
        "position_availability_gate_pass": availability_pass,
        "solve_gate_pass": solve_pass,
        "command_contract_gate_pass": contract_pass,
        "helper_provenance_gate_pass": provenance_pass,
        "aggregate_position_improving_fraction": improving_fraction,
        "aggregate_position_worsening_fraction": worsening_fraction,
        "aggregate_mean_one_step_horizontal_error_reduction_m": aggregate_mean,
        "position_effect_gate_pass": effect_pass,
        "positive_mean_effect_both_episodes": episode_position_pass,
        "relative_speed_non_regression_gate_pass": speed_pass,
        "promotion_gate_pass": passed,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=4, type=Path)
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

    baseline_results = []
    control_results = []
    for bag in args.bags:
        name = episode_name(bag)
        samples = load_samples(bag)
        events = residual_events(samples)
        if name in CONTROL_EPISODES:
            result = evaluate_control_episode(bag, helper)
            control_results.append(result)
        else:
            result = {
                "bag": str(bag),
                "episode": name,
                "residual_event_count": len(events),
                "residual_events": [
                    {
                        "start_time_s": event.start_time_s,
                        "end_time_s": event.end_time_s,
                        "duration_s": event.duration_s,
                        "break_time_s": event.break_time_s,
                        "break_type": event.break_type,
                        "tail_sample_count": len(event.tail_row_indices),
                    }
                    for event in events
                ],
            }
            baseline_results.append(result)

    conclusion, gate_result = gate(control_results)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline residual-break classification and one-step physical scoring only",
        "new_sitl_run": False,
        "frozen_position_reconstruction": {
            "history_window_s": 0.40,
            "recent_boundary_s": 0.20,
            "w_p_recent": FROZEN_POSITION_W_RECENT,
            "w_p_old": FROZEN_POSITION_W_OLD,
        },
        "baseline_episodes": baseline_results,
        "control_episodes": control_results,
        "gate": gate_result,
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
