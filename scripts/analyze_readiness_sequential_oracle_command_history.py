#!/usr/bin/env python3
"""Sequential oracle upper bound for Relative-MPC command-history slew effects.

The one-cycle oracle decomposition keeps the recorded previous control at every sample.
This frozen-bag diagnostic releases only that one piece of history: within each fixed
pre-break window, a variant's solved first control becomes its own previous control for
the next cycle.  Recorded state/reference trajectories remain frozen and are never
re-simulated, so this is a command-history causal upper bound, not a closed-loop result.

Variants:
S0 sequential estimated replay
S1 sequential oracle current relative velocity
S5 sequential full current oracle

Every long zero-reject streak >=0.20 s broken by RelativeSpeed is replayed independently
for globally fixed 0.20/0.40/0.60 s windows.  Ground Truth is used only in S1/S5 oracle
inputs and offline physical scoring; it never enters production control.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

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
from analyze_readiness_relative_mpc_oracle_decomposition import (
    E0,
    O1,
    O5,
    IMPROVEMENT_THRESHOLD_MPS,
    SampleInput,
    command_contract_valid,
    helper_input_row,
    load_samples,
    one_step_true_speed,
    projection_along_true_vrel,
)
from analyze_relative_mpc_oracle_state_gap import helper_solve

S0 = "S0_SEQUENTIAL_ESTIMATED_REPLAY"
S1 = "S1_SEQUENTIAL_ORACLE_RELATIVE_VELOCITY"
S5 = "S5_SEQUENTIAL_FULL_CURRENT_ORACLE"
SEQUENTIAL_VARIANTS = (S0, S1, S5)
VARIANT_TO_ORACLE = {S0: E0, S1: O1, S5: O5}
ANTICIPATION_WINDOWS_S = (0.20, 0.40, 0.60)
TAIL_S = 0.20
LONG_STREAK_S = 0.20
BASELINE_ENDPOINT_REPLAY_P95_LIMIT_MPS2 = 0.03
MIN_IMPROVING_FRACTION = 0.70
MAX_WORSENING_FRACTION = 0.15
MIN_MEAN_REDUCTION_MPS = 0.005
MIN_POSITIVE_EPISODE_COUNT = 4
MIN_IMPROVEMENT_COVERAGE_GAIN = 0.15
ONE_CYCLE_O1_IMPROVING_FRACTION = 21.0 / 46.0
ONE_CYCLE_O5_IMPROVING_FRACTION = 22.0 / 46.0
LIMIT_TOLERANCE = 1.0e-6


@dataclass(frozen=True)
class SpeedBreakEvent:
    zero_start_index: int
    endpoint_index: int
    breaker_index: int
    endpoint_time_s: float


@dataclass(frozen=True)
class SequentialPoint:
    sample: SampleInput
    solved: bool
    control_x: float
    control_y: float
    previous_x: float
    previous_y: float
    contract_valid: bool
    recorded_control_error_mps2: float
    one_step_reduction_mps: float
    delta_projection_along_true_vrel_mps2: float | None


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


def speed_break_events(rows: Sequence[ControlRow]) -> list[SpeedBreakEvent]:
    events: list[SpeedBreakEvent] = []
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
            if (
                rows[previous].time_s - rows[start].time_s >= LONG_STREAK_S
                and bool(row.reject_mask & RELATIVE_SPEED_BIT)
            ):
                events.append(SpeedBreakEvent(start, previous, index, rows[previous].time_s))
        start = None
        previous = None
    return events


def helper_row_with_previous(
    sample: SampleInput, oracle_variant: str, previous_x: float, previous_y: float
) -> tuple[float, ...]:
    values = list(helper_input_row(sample, oracle_variant))
    values[10] = previous_x
    values[11] = previous_y
    return tuple(values)


def single_helper_solver(helper: Path) -> Callable[[tuple[float, ...]], tuple[bool, float, float]]:
    def solve(row: tuple[float, ...]) -> tuple[bool, float, float]:
        return helper_solve(helper, [row])[0]
    return solve


def run_sequence(
    samples: Sequence[SampleInput],
    sequential_variant: str,
    initial_previous_x: float,
    initial_previous_y: float,
    solver: Callable[[tuple[float, ...]], tuple[bool, float, float]],
) -> list[SequentialPoint]:
    if sequential_variant not in SEQUENTIAL_VARIANTS:
        raise ValueError(f"unknown sequential variant: {sequential_variant}")
    oracle_variant = VARIANT_TO_ORACLE[sequential_variant]
    previous_x = float(initial_previous_x)
    previous_y = float(initial_previous_y)
    output: list[SequentialPoint] = []
    for sample in samples:
        row = helper_row_with_previous(sample, oracle_variant, previous_x, previous_y)
        solved, control_x, control_y = solver(row)
        valid = bool(
            solved
            and finite((control_x, control_y))
            and abs(control_x) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
            and abs(control_y) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
            and abs(control_x - previous_x) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
            and abs(control_y - previous_y) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
        )
        if solved and finite((control_x, control_y)):
            baseline_next = one_step_true_speed(sample, sample.baseline_x, sample.baseline_y)
            candidate_next = one_step_true_speed(sample, control_x, control_y)
            reduction = baseline_next - candidate_next
            projection = projection_along_true_vrel(
                control_x - sample.baseline_x,
                control_y - sample.baseline_y,
                sample.truth_rvx,
                sample.truth_rvy,
            )
            replay_error = math.hypot(
                control_x - sample.baseline_x, control_y - sample.baseline_y
            )
        else:
            reduction = math.nan
            projection = None
            replay_error = math.nan
        output.append(SequentialPoint(
            sample=sample,
            solved=bool(solved),
            control_x=float(control_x),
            control_y=float(control_y),
            previous_x=previous_x,
            previous_y=previous_y,
            contract_valid=valid,
            recorded_control_error_mps2=replay_error,
            one_step_reduction_mps=reduction,
            delta_projection_along_true_vrel_mps2=projection,
        ))
        if not solved or not finite((control_x, control_y)):
            break
        previous_x = float(control_x)
        previous_y = float(control_y)
    return output


def event_window_samples(
    rows: Sequence[ControlRow],
    sample_map: dict[int, SampleInput],
    event: SpeedBreakEvent,
    window_s: float,
) -> tuple[list[SampleInput], int] | None:
    times = [row.time_s for row in rows]
    start_time = event.endpoint_time_s - window_s
    start_index = bisect.bisect_left(times, start_time - 1.0e-9)
    if start_index <= 0:
        return None
    expected = list(range(start_index, event.endpoint_index + 1))
    if not expected or any(index not in sample_map for index in expected):
        return None
    for before, after in zip(expected, expected[1:]):
        if rows[after].time_s - rows[before].time_s > MAX_CONTROL_GAP_S + PAIR_TOLERANCE_S:
            return None
    return [sample_map[index] for index in expected], start_index


def point_outcome(point: SequentialPoint) -> str:
    if not point.solved or not math.isfinite(point.one_step_reduction_mps):
        return "invalid"
    if point.one_step_reduction_mps > IMPROVEMENT_THRESHOLD_MPS:
        return "improving"
    if point.one_step_reduction_mps < -IMPROVEMENT_THRESHOLD_MPS:
        return "worsening"
    return "neutral"


def summarize_points(points: Sequence[SequentialPoint]) -> dict[str, Any]:
    solve_failures = sum(not point.solved for point in points)
    contract_violations = sum(point.solved and not point.contract_valid for point in points)
    scored = [point for point in points if point.solved and math.isfinite(point.one_step_reduction_mps)]
    improving = sum(point_outcome(point) == "improving" for point in scored)
    worsening = sum(point_outcome(point) == "worsening" for point in scored)
    neutral = sum(point_outcome(point) == "neutral" for point in scored)
    return {
        "sample_count": len(points),
        "scored_sample_count": len(scored),
        "solve_failure_count": solve_failures,
        "command_contract_violation_count": contract_violations,
        "recorded_control_error_mps2": summary([
            point.recorded_control_error_mps2 for point in scored
        ]),
        "one_step_true_speed_reduction_mps": summary([
            point.one_step_reduction_mps for point in scored
        ]),
        "delta_projection_along_true_vrel_mps2": summary([
            point.delta_projection_along_true_vrel_mps2
            for point in scored
            if point.delta_projection_along_true_vrel_mps2 is not None
        ]),
        "improving_fraction_gt_0p005": fraction(improving, len(scored)),
        "worsening_fraction_gt_0p005": fraction(worsening, len(scored)),
        "neutral_fraction": fraction(neutral, len(scored)),
    }


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    rows = load_rows(bag)
    samples = load_samples(bag)
    sample_map = {sample.row_index: sample for sample in samples}
    events = speed_break_events(rows)
    solve = single_helper_solver(helper)
    windows: dict[str, Any] = {}
    for window_s in ANTICIPATION_WINDOWS_S:
        key = f"{window_s:.2f}s"
        event_results: list[dict[str, Any]] = []
        for event_index, event in enumerate(events):
            selected = event_window_samples(rows, sample_map, event, window_s)
            if selected is None:
                event_results.append({
                    "event_index": event_index,
                    "available": False,
                    "endpoint_time_s": event.endpoint_time_s,
                })
                continue
            sequence_samples, start_index = selected
            initial_previous = rows[start_index - 1]
            variants: dict[str, Any] = {}
            for variant in SEQUENTIAL_VARIANTS:
                points = run_sequence(
                    sequence_samples,
                    variant,
                    initial_previous.baseline_x,
                    initial_previous.baseline_y,
                    solve,
                )
                endpoint_points = points[-1:] if len(points) == len(sequence_samples) else []
                tail_points = [
                    point for point in points
                    if point.sample.time_s >= event.endpoint_time_s - TAIL_S - 1.0e-9
                ]
                variants[variant] = {
                    "sequence": summarize_points(points),
                    "last_0p20s": summarize_points(tail_points),
                    "endpoint": summarize_points(endpoint_points),
                }
            event_results.append({
                "event_index": event_index,
                "available": True,
                "zero_start_time_s": rows[event.zero_start_index].time_s,
                "window_start_time_s": rows[start_index].time_s,
                "endpoint_time_s": event.endpoint_time_s,
                "sequence_sample_count": len(sequence_samples),
                "variants": variants,
            })
        windows[key] = {
            "window_s": window_s,
            "event_count": len(events),
            "available_event_count": sum(bool(item["available"]) for item in event_results),
            "events": event_results,
        }
    return {
        "bag": str(bag),
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        "long_speed_break_event_count": len(events),
        "windows": windows,
    }


def aggregate_window(episodes: Sequence[dict[str, Any]], window_s: float, variant: str) -> dict[str, Any]:
    key = f"{window_s:.2f}s"
    tail_reductions: list[float] = []
    tail_projections: list[float] = []
    endpoint_replay_errors: list[float] = []
    solve_failures = 0
    contract_violations = 0
    total_tail_scored = 0
    improving = worsening = neutral = 0
    available_events = total_events = 0
    episode_reductions: dict[str, list[float]] = defaultdict(list)

    for episode in episodes:
        window = episode["windows"][key]
        total_events += int(window["event_count"])
        available_events += int(window["available_event_count"])
        for event in window["events"]:
            if not event["available"]:
                continue
            tail = event["variants"][variant]["last_0p20s"]
            endpoint = event["variants"][variant]["endpoint"]
            sequence = event["variants"][variant]["sequence"]
            solve_failures += int(sequence["solve_failure_count"])
            contract_violations += int(sequence["command_contract_violation_count"])
            endpoint_error = endpoint["recorded_control_error_mps2"]["mean"]
            if endpoint_error is not None:
                endpoint_replay_errors.append(float(endpoint_error))
            count = int(tail["scored_sample_count"])
            total_tail_scored += count
            reduction_mean = tail["one_step_true_speed_reduction_mps"]["mean"]
            if reduction_mean is not None:
                episode_reductions[episode["episode"]].append(float(reduction_mean))
            improving_fraction = tail["improving_fraction_gt_0p005"]
            worsening_fraction = tail["worsening_fraction_gt_0p005"]
            neutral_fraction = tail["neutral_fraction"]
            if count and improving_fraction is not None:
                improving += round(count * float(improving_fraction))
            if count and worsening_fraction is not None:
                worsening += round(count * float(worsening_fraction))
            if count and neutral_fraction is not None:
                neutral += round(count * float(neutral_fraction))
            # Event summaries retain means only, so aggregate effect is sample-count weighted.
            if count and reduction_mean is not None:
                tail_reductions.extend([float(reduction_mean)] * count)
            projection_mean = tail["delta_projection_along_true_vrel_mps2"]["mean"]
            if count and projection_mean is not None:
                tail_projections.extend([float(projection_mean)] * count)

    scored_outcomes = improving + worsening + neutral
    positive_episode_count = sum(
        values and sum(values) / len(values) > 0.0
        for values in episode_reductions.values()
    )
    improving_fraction = fraction(improving, scored_outcomes)
    worsening_fraction = fraction(worsening, scored_outcomes)
    mean_reduction = sum(tail_reductions) / len(tail_reductions) if tail_reductions else None
    baseline_one_cycle = (
        ONE_CYCLE_O1_IMPROVING_FRACTION if variant == S1
        else ONE_CYCLE_O5_IMPROVING_FRACTION if variant == S5
        else 0.0
    )
    coverage_gain = (
        improving_fraction - baseline_one_cycle if improving_fraction is not None else None
    )
    provenance_pass = True
    if variant == S0:
        p95 = percentile(endpoint_replay_errors, 0.95)
        provenance_pass = bool(
            p95 is not None and p95 <= BASELINE_ENDPOINT_REPLAY_P95_LIMIT_MPS2
        )
    gate_pass = bool(
        variant != S0
        and available_events == total_events
        and solve_failures == 0
        and contract_violations == 0
        and improving_fraction is not None
        and improving_fraction >= MIN_IMPROVING_FRACTION
        and worsening_fraction is not None
        and worsening_fraction <= MAX_WORSENING_FRACTION
        and mean_reduction is not None
        and mean_reduction >= MIN_MEAN_REDUCTION_MPS
        and positive_episode_count >= MIN_POSITIVE_EPISODE_COUNT
        and coverage_gain is not None
        and coverage_gain >= MIN_IMPROVEMENT_COVERAGE_GAIN
    )
    return {
        "window_s": window_s,
        "variant": variant,
        "event_count": total_events,
        "available_event_count": available_events,
        "tail_scored_sample_count": total_tail_scored,
        "solve_failure_count": solve_failures,
        "command_contract_violation_count": contract_violations,
        "endpoint_recorded_control_error_mps2": summary(endpoint_replay_errors),
        "tail_improving_fraction_gt_0p005": improving_fraction,
        "tail_worsening_fraction_gt_0p005": worsening_fraction,
        "tail_mean_one_step_true_speed_reduction_mps": mean_reduction,
        "tail_mean_delta_projection_along_true_vrel_mps2": (
            sum(tail_projections) / len(tail_projections) if tail_projections else None
        ),
        "positive_effect_episode_count": positive_episode_count,
        "episode_mean_effects_mps": {
            episode: sum(values) / len(values) for episode, values in episode_reductions.items()
        },
        "one_cycle_improving_fraction_reference": baseline_one_cycle,
        "improving_fraction_gain_vs_one_cycle": coverage_gain,
        "s0_endpoint_provenance_pass": provenance_pass if variant == S0 else None,
        "pre_registered_gate_pass": gate_pass,
    }


def choose_conclusion(aggregates: dict[str, dict[str, dict[str, Any]]]) -> tuple[str, float | None]:
    for window_s in ANTICIPATION_WINDOWS_S:
        key = f"{window_s:.2f}s"
        if aggregates[key][S1]["pre_registered_gate_pass"]:
            return "RELATIVE_VELOCITY_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION", window_s
    for window_s in ANTICIPATION_WINDOWS_S:
        key = f"{window_s:.2f}s"
        if aggregates[key][S5]["pre_registered_gate_pass"]:
            return "COUPLED_CURRENT_INPUT_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION", window_s
    return "SEQUENTIAL_CURRENT_INPUT_ORACLE_DOES_NOT_CLOSE_READINESS_GAP", None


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
    aggregates: dict[str, dict[str, dict[str, Any]]] = {}
    s0_all_pass = True
    for window_s in ANTICIPATION_WINDOWS_S:
        key = f"{window_s:.2f}s"
        aggregates[key] = {
            variant: aggregate_window(episodes, window_s, variant)
            for variant in SEQUENTIAL_VARIANTS
        }
        s0 = aggregates[key][S0]
        s0_all_pass = s0_all_pass and bool(
            s0["s0_endpoint_provenance_pass"]
            and s0["solve_failure_count"] == 0
            and s0["command_contract_violation_count"] == 0
            and s0["available_event_count"] == s0["event_count"]
        )

    if s0_all_pass:
        conclusion, selected_window = choose_conclusion(aggregates)
    else:
        conclusion, selected_window = "SEQUENTIAL_ESTIMATED_REPLAY_PROVENANCE_FAILED", None
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline oracle input substitution and physical scoring only; recorded states remain frozen",
        "closed_loop_claim": False,
        "future_horizontal_twist_usage": "none",
        "anticipation_windows_s": list(ANTICIPATION_WINDOWS_S),
        "variants": list(SEQUENTIAL_VARIANTS),
        "pre_registered_gate": {
            "s0_endpoint_replay_p95_mps2_maximum": BASELINE_ENDPOINT_REPLAY_P95_LIMIT_MPS2,
            "tail_improving_fraction_minimum": MIN_IMPROVING_FRACTION,
            "tail_worsening_fraction_maximum": MAX_WORSENING_FRACTION,
            "tail_mean_one_step_reduction_mps_minimum": MIN_MEAN_REDUCTION_MPS,
            "positive_effect_episode_count_minimum": MIN_POSITIVE_EPISODE_COUNT,
            "improving_fraction_gain_vs_one_cycle_minimum": MIN_IMPROVEMENT_COVERAGE_GAIN,
            "strict_solve_and_command_contract_required": True,
        },
        "episodes": episodes,
        "aggregate": aggregates,
        "s0_provenance_all_windows_pass": s0_all_pass,
        "selected_global_window_s": selected_window,
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if s0_all_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
