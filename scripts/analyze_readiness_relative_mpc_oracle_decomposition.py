#!/usr/bin/env python3
"""Readiness-local oracle decomposition of current Relative-MPC input channels.

This frozen-bag diagnostic asks which *current* Relative-MPC input channel has enough
causal leverage near dynamic Landing-Window speed breaks to justify a later online fix.
It reuses the production ROS-free RelativeMpcController helper and the recorded previous
control, horizon, cost, constraints, and zero relative-position reference.

Six fixed variants are compared at exactly the same recorded control times:

E0  estimated replay
O1  oracle current relative velocity only
O2  oracle current horizontal position error only
O3  oracle current deck acceleration only
O4  oracle current relative position + velocity
O5  oracle current relative position + velocity + deck acceleration

Ground Truth is allowed only in O1..O5 and offline scoring.  No oracle quantity enters
production control.  The primary cohort is the final 0.20 s of online zero-reject streaks
>=0.20 s that are then broken by the RelativeSpeed reject bit.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_mpc_reference_counterfactual import (
    TimedMpcState,
    TimedVector2,
    load_inputs,
    nearest_index,
)
from analyze_readiness_acceleration_direction_governor import (
    MAX_ACCELERATION_MPS2,
    MAX_CONTROL_GAP_S,
    MAX_INCREMENT_MPS2,
    PAIR_TOLERANCE_S,
    RELATIVE_SPEED_BIT,
    ControlRow,
    episode_name,
    load_rows,
    percentile,
    scenario_name,
)
from analyze_relative_mpc_oracle_state_gap import helper_solve
from analyze_readiness_break_local_dynamics import physical_acceleration
from dynamic_physical_truth import load_physical_truth, physical_relative_truth

DT_S = 0.05
BREAK_TAIL_S = 0.20
LONG_STREAK_S = 0.20
IMPROVEMENT_THRESHOLD_MPS = 0.005
BASELINE_REPLAY_P95_LIMIT_MPS2 = 0.03
MIN_IMPROVING_FRACTION = 0.70
MAX_WORSENING_FRACTION = 0.15
MIN_MEAN_REDUCTION_MPS = 0.005
MIN_POSITIVE_EPISODE_COUNT = 5
LIMIT_TOLERANCE = 1.0e-6
VECTOR_EPSILON = 1.0e-9

E0 = "E0_ESTIMATED_REPLAY"
O1 = "O1_ORACLE_RELATIVE_VELOCITY_ONLY"
O2 = "O2_ORACLE_POSITION_ONLY"
O3 = "O3_ORACLE_DECK_ACCELERATION_ONLY"
O4 = "O4_ORACLE_RELATIVE_STATE"
O5 = "O5_FULL_CURRENT_ORACLE_UPPER_BOUND"
VARIANTS = (E0, O1, O2, O3, O4, O5)
SINGLE_CHANNEL_VARIANTS = (O1, O2, O3)


@dataclass(frozen=True)
class SampleInput:
    row_index: int
    time_s: float
    reject_mask: int
    baseline_x: float
    baseline_y: float
    previous_x: float
    previous_y: float
    estimated_ex: float
    estimated_ey: float
    estimated_rvx: float
    estimated_rvy: float
    estimated_deck_vx: float
    estimated_deck_vy: float
    estimated_deck_ax: float
    estimated_deck_ay: float
    truth_ex: float
    truth_ey: float
    truth_rvx: float
    truth_rvy: float
    truth_deck_ax: float
    truth_deck_ay: float
    in_long_zero_streak: bool
    in_long_speed_break_tail: bool
    is_long_speed_break_endpoint: bool


def finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "min": min(clean),
        "max": max(clean),
    }


def long_streak_cohorts(rows: Sequence[ControlRow]) -> tuple[set[int], set[int], set[int]]:
    """Return long-zero samples, speed-break tail samples, and speed-break endpoints."""
    long_zero: set[int] = set()
    speed_tail: set[int] = set()
    speed_endpoints: set[int] = set()
    start: int | None = None
    previous: int | None = None
    for index, row in enumerate(rows):
        if row.reject_mask == 0:
            if (
                start is None
                or previous is None
                or row.time_s - rows[previous].time_s > MAX_CONTROL_GAP_S + PAIR_TOLERANCE_S
            ):
                start = index
            previous = index
            continue
        if start is not None and previous is not None:
            duration = rows[previous].time_s - rows[start].time_s
            if duration >= LONG_STREAK_S:
                long_zero.update(range(start, previous + 1))
                if bool(row.reject_mask & RELATIVE_SPEED_BIT):
                    endpoint_time = rows[previous].time_s
                    speed_endpoints.add(previous)
                    for item in range(start, previous + 1):
                        if rows[item].time_s >= endpoint_time - BREAK_TAIL_S - 1.0e-9:
                            speed_tail.add(item)
        start = None
        previous = None
    return long_zero, speed_tail, speed_endpoints


def helper_input_row(sample: SampleInput, variant: str) -> tuple[float, ...]:
    if variant not in VARIANTS:
        raise ValueError(f"unknown oracle variant: {variant}")
    ex = sample.estimated_ex
    ey = sample.estimated_ey
    rvx = sample.estimated_rvx
    rvy = sample.estimated_rvy
    deck_ax = sample.estimated_deck_ax
    deck_ay = sample.estimated_deck_ay
    if variant in (O2, O4, O5):
        ex = sample.truth_ex
        ey = sample.truth_ey
    if variant in (O1, O4, O5):
        rvx = sample.truth_rvx
        rvy = sample.truth_rvy
    if variant in (O3, O5):
        deck_ax = sample.truth_deck_ax
        deck_ay = sample.truth_deck_ay
    values = (
        sample.time_s,
        ex,
        ey,
        rvx,
        rvy,
        sample.estimated_deck_vx,
        sample.estimated_deck_vy,
        1.0,
        deck_ax,
        deck_ay,
        sample.previous_x,
        sample.previous_y,
        0.0,
        0.0,
    )
    if not finite(values):
        raise ValueError("oracle helper row must be finite")
    return values


def projection_along_true_vrel(dx: float, dy: float, rvx: float, rvy: float) -> float | None:
    norm = math.hypot(rvx, rvy)
    if norm <= VECTOR_EPSILON:
        return None
    return (dx * rvx + dy * rvy) / norm


def one_step_true_speed(
    sample: SampleInput, control_x: float, control_y: float
) -> float:
    next_rvx = sample.truth_rvx + DT_S * (sample.truth_deck_ax - control_x)
    next_rvy = sample.truth_rvy + DT_S * (sample.truth_deck_ay - control_y)
    return math.hypot(next_rvx, next_rvy)


def command_contract_valid(sample: SampleInput, control_x: float, control_y: float) -> bool:
    return (
        finite((control_x, control_y))
        and abs(control_x) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
        and abs(control_y) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
        and abs(control_x - sample.previous_x) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
        and abs(control_y - sample.previous_y) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
    )


def load_samples(bag: Path) -> list[SampleInput]:
    rows = load_rows(bag)
    long_zero, speed_tail, speed_endpoints = long_streak_cohorts(rows)
    _, states, _, deck_velocities, deck_accelerations = load_inputs(bag)
    state_times = [item.time_s for item in states]
    velocity_times = [item.time_s for item in deck_velocities]
    acceleration_times = [item.time_s for item in deck_accelerations]
    physical_deck, physical_uav = load_physical_truth(bag)

    samples: list[SampleInput] = []
    for index in range(1, len(rows)):
        row = rows[index]
        previous = rows[index - 1]
        if row.time_s - previous.time_s > MAX_CONTROL_GAP_S:
            continue
        state_index = nearest_index(state_times, row.time_s)
        velocity_index = nearest_index(velocity_times, row.time_s)
        acceleration_index = nearest_index(acceleration_times, row.time_s)
        if None in (state_index, velocity_index, acceleration_index):
            continue
        assert state_index is not None and velocity_index is not None and acceleration_index is not None
        state: TimedMpcState = states[state_index]
        deck_velocity: TimedVector2 = deck_velocities[velocity_index]
        deck_acceleration: TimedVector2 = deck_accelerations[acceleration_index]
        truth = physical_relative_truth(physical_deck, physical_uav, row.time_s)
        truth_acceleration = physical_acceleration(physical_deck, row.time_s)
        if truth is None or truth_acceleration is None:
            continue
        values = (
            row.baseline_x, row.baseline_y, previous.baseline_x, previous.baseline_y,
            state.ex, state.ey, state.vx, state.vy,
            deck_velocity.x, deck_velocity.y,
            deck_acceleration.x, deck_acceleration.y,
            truth.relative_north_m, truth.relative_east_m,
            truth.relative_velocity_north_mps, truth.relative_velocity_east_mps,
            truth_acceleration[0], truth_acceleration[1],
        )
        if not finite(values):
            continue
        samples.append(SampleInput(
            row_index=index,
            time_s=row.time_s,
            reject_mask=row.reject_mask,
            baseline_x=row.baseline_x,
            baseline_y=row.baseline_y,
            previous_x=previous.baseline_x,
            previous_y=previous.baseline_y,
            estimated_ex=state.ex,
            estimated_ey=state.ey,
            estimated_rvx=state.vx,
            estimated_rvy=state.vy,
            estimated_deck_vx=deck_velocity.x,
            estimated_deck_vy=deck_velocity.y,
            estimated_deck_ax=deck_acceleration.x,
            estimated_deck_ay=deck_acceleration.y,
            truth_ex=truth.relative_north_m,
            truth_ey=truth.relative_east_m,
            truth_rvx=truth.relative_velocity_north_mps,
            truth_rvy=truth.relative_velocity_east_mps,
            truth_deck_ax=truth_acceleration[0],
            truth_deck_ay=truth_acceleration[1],
            in_long_zero_streak=index in long_zero,
            in_long_speed_break_tail=index in speed_tail,
            is_long_speed_break_endpoint=index in speed_endpoints,
        ))
    if not samples:
        raise RuntimeError(f"{bag}: no oracle-decomposition samples")
    return samples


def cohort_filter(sample: SampleInput, cohort: str) -> bool:
    if cohort == "all_wait":
        return True
    if cohort == "long_zero_reject_streak_ge_0p20s":
        return sample.in_long_zero_streak
    if cohort == "long_speed_break_tail_0p20s":
        return sample.in_long_speed_break_tail
    if cohort == "long_speed_break_endpoint":
        return sample.is_long_speed_break_endpoint
    raise ValueError(f"unknown cohort: {cohort}")


def summarize_variant(
    samples: Sequence[SampleInput],
    outputs: Sequence[tuple[bool, float, float]],
    cohort: str,
) -> dict[str, Any]:
    reductions: list[float] = []
    projections: list[float] = []
    delta_norms: list[float] = []
    replay_errors: list[float] = []
    solve_failures = 0
    contract_violations = 0
    selected = 0
    improving = worsening = neutral = 0
    for sample, output in zip(samples, outputs):
        if not cohort_filter(sample, cohort):
            continue
        selected += 1
        solved, control_x, control_y = output
        if not solved or not finite((control_x, control_y)):
            solve_failures += 1
            continue
        if not command_contract_valid(sample, control_x, control_y):
            contract_violations += 1
        replay_errors.append(math.hypot(control_x - sample.baseline_x, control_y - sample.baseline_y))
        projection = projection_along_true_vrel(
            control_x - sample.baseline_x,
            control_y - sample.baseline_y,
            sample.truth_rvx,
            sample.truth_rvy,
        )
        if projection is not None:
            projections.append(projection)
        delta_norms.append(math.hypot(control_x - sample.baseline_x, control_y - sample.baseline_y))
        baseline_next = one_step_true_speed(sample, sample.baseline_x, sample.baseline_y)
        candidate_next = one_step_true_speed(sample, control_x, control_y)
        reduction = baseline_next - candidate_next
        reductions.append(reduction)
        if reduction > IMPROVEMENT_THRESHOLD_MPS:
            improving += 1
        elif reduction < -IMPROVEMENT_THRESHOLD_MPS:
            worsening += 1
        else:
            neutral += 1
    scored = improving + worsening + neutral
    return {
        "selected_sample_count": selected,
        "scored_sample_count": scored,
        "solve_failure_count": solve_failures,
        "command_contract_violation_count": contract_violations,
        "first_control_delta_norm_mps2": summary(delta_norms),
        "first_control_delta_projection_along_true_vrel_mps2": summary(projections),
        "baseline_minus_candidate_one_step_true_speed_mps": summary(reductions),
        "improving_fraction_gt_0p005": fraction(improving, scored),
        "worsening_fraction_gt_0p005": fraction(worsening, scored),
        "neutral_fraction": fraction(neutral, scored),
        "recorded_first_control_replay_error_mps2": summary(replay_errors),
    }


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    outputs: dict[str, list[tuple[bool, float, float]]] = {}
    for variant in VARIANTS:
        outputs[variant] = helper_solve(helper, [helper_input_row(sample, variant) for sample in samples])

    cohorts = (
        "all_wait",
        "long_zero_reject_streak_ge_0p20s",
        "long_speed_break_tail_0p20s",
        "long_speed_break_endpoint",
    )
    variant_results = {
        variant: {
            cohort: summarize_variant(samples, outputs[variant], cohort)
            for cohort in cohorts
        }
        for variant in VARIANTS
    }
    provenance_p95 = variant_results[E0]["all_wait"]["recorded_first_control_replay_error_mps2"]["p95"]
    provenance_pass = provenance_p95 is not None and float(provenance_p95) <= BASELINE_REPLAY_P95_LIMIT_MPS2
    tail_effect_means = {
        variant: variant_results[variant]["long_speed_break_tail_0p20s"][
            "baseline_minus_candidate_one_step_true_speed_mps"
        ]["mean"]
        for variant in VARIANTS
    }
    return {
        "bag": str(bag),
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "long_zero_reject_sample_count": sum(sample.in_long_zero_streak for sample in samples),
        "long_speed_break_tail_sample_count": sum(sample.in_long_speed_break_tail for sample in samples),
        "long_speed_break_endpoint_count": sum(sample.is_long_speed_break_endpoint for sample in samples),
        "estimated_replay_provenance_pass": provenance_pass,
        "estimated_replay_p95_mps2": provenance_p95,
        "tail_effect_mean_one_step_reduction_mps": tail_effect_means,
        "variants": variant_results,
    }


def aggregate_variant(episodes: Sequence[dict[str, Any]], variant: str) -> dict[str, Any]:
    cohort = "long_speed_break_tail_0p20s"
    selected = scored = failures = violations = 0
    improving_weighted = worsening_weighted = 0.0
    weighted_reduction_sum = 0.0
    positive_episode_count = 0
    episode_effects: dict[str, float | None] = {}
    for episode in episodes:
        result = episode["variants"][variant][cohort]
        selected += int(result["selected_sample_count"])
        count = int(result["scored_sample_count"])
        scored += count
        failures += int(result["solve_failure_count"])
        violations += int(result["command_contract_violation_count"])
        improving_fraction = result["improving_fraction_gt_0p005"]
        worsening_fraction = result["worsening_fraction_gt_0p005"]
        mean_reduction = result["baseline_minus_candidate_one_step_true_speed_mps"]["mean"]
        if count and improving_fraction is not None:
            improving_weighted += count * float(improving_fraction)
        if count and worsening_fraction is not None:
            worsening_weighted += count * float(worsening_fraction)
        if count and mean_reduction is not None:
            weighted_reduction_sum += count * float(mean_reduction)
            if float(mean_reduction) > 0.0:
                positive_episode_count += 1
        episode_effects[episode["episode"]] = mean_reduction
    improving_fraction = improving_weighted / scored if scored else None
    worsening_fraction = worsening_weighted / scored if scored else None
    mean_reduction = weighted_reduction_sum / scored if scored else None
    gate_pass = bool(
        scored > 0
        and failures == 0
        and violations == 0
        and improving_fraction is not None
        and improving_fraction >= MIN_IMPROVING_FRACTION
        and worsening_fraction is not None
        and worsening_fraction <= MAX_WORSENING_FRACTION
        and mean_reduction is not None
        and mean_reduction >= MIN_MEAN_REDUCTION_MPS
        and positive_episode_count >= MIN_POSITIVE_EPISODE_COUNT
    )
    return {
        "selected_sample_count": selected,
        "scored_sample_count": scored,
        "solve_failure_count": failures,
        "command_contract_violation_count": violations,
        "improving_fraction_gt_0p005": improving_fraction,
        "worsening_fraction_gt_0p005": worsening_fraction,
        "mean_one_step_true_speed_reduction_mps": mean_reduction,
        "positive_effect_episode_count": positive_episode_count,
        "episode_mean_effects_mps": episode_effects,
        "pre_registered_gate_pass": gate_pass,
    }


def choose_conclusion(
    provenance_pass: bool,
    aggregate: dict[str, dict[str, Any]],
) -> tuple[str, str | None]:
    if not provenance_pass:
        return "ESTIMATED_REPLAY_PROVENANCE_FAILED", None
    passing_single = [variant for variant in SINGLE_CHANNEL_VARIANTS if aggregate[variant]["pre_registered_gate_pass"]]
    if len(passing_single) == 1:
        winner = passing_single[0]
        if winner == O1:
            return "CURRENT_RELATIVE_VELOCITY_IS_PRIMARY_READINESS_LOCAL_INPUT_GAP", winner
        if winner == O2:
            return "CURRENT_POSITION_ERROR_IS_PRIMARY_READINESS_LOCAL_INPUT_GAP", winner
        return "CURRENT_DECK_ACCELERATION_IS_PRIMARY_READINESS_LOCAL_INPUT_GAP", winner
    if len(passing_single) > 1:
        return "READINESS_LOCAL_CURRENT_INPUT_CAUSAL_CHANNEL_NOT_UNIQUE", None
    if aggregate[O4]["pre_registered_gate_pass"] or aggregate[O5]["pre_registered_gate_pass"]:
        return "READINESS_LOCAL_CURRENT_INPUT_GAP_IS_COUPLED", None
    return "RELATIVE_MPC_CURRENT_INPUT_ORACLE_DOES_NOT_EXPLAIN_READINESS_BREAK", None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual"),
    )
    args = parser.parse_args()
    helper = args.helper.resolve()
    if not helper.exists():
        parser.error(f"counterfactual helper not found: {helper}")

    episodes = [evaluate_episode(bag, helper) for bag in args.bags]
    provenance_pass = all(bool(item["estimated_replay_provenance_pass"]) for item in episodes)
    aggregate = {variant: aggregate_variant(episodes, variant) for variant in VARIANTS}
    conclusion, selected_channel = choose_conclusion(provenance_pass, aggregate)
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline oracle input substitution and physical scoring only; never production input",
        "future_horizontal_twist_usage": "none",
        "helper": str(helper),
        "variants": list(VARIANTS),
        "pre_registered_gate": {
            "estimated_replay_p95_mps2_maximum": BASELINE_REPLAY_P95_LIMIT_MPS2,
            "tail_improving_fraction_minimum": MIN_IMPROVING_FRACTION,
            "tail_worsening_fraction_maximum": MAX_WORSENING_FRACTION,
            "tail_mean_one_step_reduction_mps_minimum": MIN_MEAN_REDUCTION_MPS,
            "positive_effect_episode_count_minimum": MIN_POSITIVE_EPISODE_COUNT,
            "strict_solve_and_command_contract_required": True,
        },
        "episodes": episodes,
        "aggregate_tail": aggregate,
        "estimated_replay_provenance_pass": provenance_pass,
        "selected_single_channel": selected_channel,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if provenance_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
