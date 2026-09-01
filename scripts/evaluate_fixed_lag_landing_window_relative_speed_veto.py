#!/usr/bin/env python3
"""Offline qualification of a frozen fixed-lag relative-speed Landing Window veto.

The candidate is veto-only: it can add a RelativeSpeed rejection but can never remove
any recorded non-speed rejection. Ground Truth is used only for offline scoring.
No production code, parameter, threshold, coefficient, or SITL run is modified here.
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
    FixedLagFit,
    load_episode_context,
    reconstruction_candidate,
)
from analyze_readiness_acceleration_direction_governor import RELATIVE_SPEED_BIT, episode_name
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_landing_window_truth_gate import (
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
    REQUIRED_DWELL_S,
    evaluate_episode as evaluate_original_truth_gate,
    make_truth_history,
    truth_history_passes,
)

EXIT_RELATIVE_SPEED_MPS = 0.25
MIN_CANDIDATE_AVAILABILITY = 0.95
MAX_AGGREGATE_FALSE_VETO_FRACTION = 0.15
MAX_EPISODE_FALSE_VETO_FRACTION = 0.25
MAX_P95_ERROR_RATIO = 1.10
MIN_TRUE_OPEN_RETENTION = 0.90
TIME_TOLERANCE_S = 1.0e-9

SUPPORTED = "FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_SUPPORTED_FOR_DEFAULT_OFF_SHADOW_DESIGN"
NOT_SUPPORTED = "FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED"

HELD_OUT_EPISODES = frozenset(
    {"combined_s2", "combined_s3", "rigid_body_motion_s2", "rigid_body_motion_s3"}
)
DESIGN_EPISODES = frozenset({"combined_s1", "rigid_body_motion_s1"})


@dataclass(frozen=True)
class CandidateSample:
    row_index: int
    time_s: float
    original_reject_mask: int
    candidate_valid: bool
    baseline_speed_mps: float
    candidate_speed_mps: float
    truth_horizontal_error_m: float
    truth_speed_mps: float


@dataclass(frozen=True)
class ReplayResult:
    open_transition_times_s: tuple[float, ...]
    longest_zero_reject_dwell_s: float
    candidate_unavailable_veto_count: int
    candidate_speed_veto_count: int


def frozen_fit() -> FixedLagFit:
    """Return the already-approved coefficients without fitting any current input."""
    return FixedLagFit(
        identifiable=True,
        row_count=0,
        rank=2,
        singular_values=(),
        condition_number=1.0,
        w_recent=FROZEN_W_RECENT,
        w_old=FROZEN_W_OLD,
        residual_rmse_mps=None,
        residual_p95_mps=None,
    )


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def percentile(values: Sequence[float], q: float) -> float | None:
    clean = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not clean:
        return None
    if len(clean) == 1:
        return clean[0]
    position = q * (len(clean) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return clean[lower]
    ratio = position - lower
    return (1.0 - ratio) * clean[lower] + ratio * clean[upper]


def rmse(values: Sequence[float]) -> float | None:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return None
    return math.sqrt(sum(value * value for value in clean) / len(clean))


def build_candidate_samples(bag: Path) -> list[CandidateSample]:
    context = load_episode_context(bag, event_time_source="receipt")
    fit = frozen_fit()
    output: list[CandidateSample] = []
    for sample in context["samples"]:
        assert isinstance(sample, SampleInput)
        candidate = reconstruction_candidate(
            sample, context["features"][sample.row_index], fit
        )
        baseline_speed = math.hypot(sample.estimated_rvx, sample.estimated_rvy)
        candidate_speed = math.hypot(
            candidate.relative_velocity_x, candidate.relative_velocity_y
        )
        truth_error = math.hypot(sample.truth_ex, sample.truth_ey)
        truth_speed = math.hypot(sample.truth_rvx, sample.truth_rvy)
        values = (sample.time_s, baseline_speed, candidate_speed, truth_error, truth_speed)
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"{bag}: nonfinite veto qualification sample")
        output.append(
            CandidateSample(
                row_index=sample.row_index,
                time_s=sample.time_s,
                original_reject_mask=sample.reject_mask,
                candidate_valid=candidate.valid,
                baseline_speed_mps=baseline_speed,
                candidate_speed_mps=candidate_speed,
                truth_horizontal_error_m=truth_error,
                truth_speed_mps=truth_speed,
            )
        )
    if not output:
        raise RuntimeError(f"{bag}: no fixed-lag veto samples")
    return output


def replay_augmented_window(samples: Sequence[CandidateSample]) -> ReplayResult:
    """Replay recorded non-speed rejects plus the new candidate-speed veto.

    Candidate unavailability is fail-closed for this qualification. The threshold uses the
    original LandingWindow enter/exit hysteresis according to the augmented replay state.
    """
    window_open = False
    satisfied_since_s: float | None = None
    longest_dwell_s = 0.0
    transitions: list[float] = []
    unavailable_veto_count = 0
    speed_veto_count = 0
    previous_time_s: float | None = None

    for sample in samples:
        if previous_time_s is not None and sample.time_s < previous_time_s - TIME_TOLERANCE_S:
            raise ValueError("candidate samples must be monotonic")
        previous_time_s = sample.time_s
        non_speed_reject = bool(sample.original_reject_mask & ~RELATIVE_SPEED_BIT)
        threshold = EXIT_RELATIVE_SPEED_MPS if window_open else ENTER_RELATIVE_SPEED_MPS
        if not sample.candidate_valid:
            candidate_reject = True
            unavailable_veto_count += 1
        else:
            candidate_reject = sample.candidate_speed_mps > threshold
            speed_veto_count += int(candidate_reject)
        rejected = non_speed_reject or candidate_reject

        if rejected:
            window_open = False
            satisfied_since_s = None
            continue
        if satisfied_since_s is None:
            satisfied_since_s = sample.time_s
        dwell_s = max(0.0, sample.time_s - satisfied_since_s)
        longest_dwell_s = max(longest_dwell_s, dwell_s)
        if not window_open and dwell_s + TIME_TOLERANCE_S >= REQUIRED_DWELL_S:
            window_open = True
            transitions.append(sample.time_s)

    return ReplayResult(
        open_transition_times_s=tuple(transitions),
        longest_zero_reject_dwell_s=longest_dwell_s,
        candidate_unavailable_veto_count=unavailable_veto_count,
        candidate_speed_veto_count=speed_veto_count,
    )


def score_transition_truth(
    bag: Path, transition_times_s: Sequence[float]
) -> tuple[int, int, list[dict[str, Any]]]:
    deck, uav = load_physical_truth(bag)
    true_count = 0
    false_count = 0
    details: list[dict[str, Any]] = []
    for time_s in transition_times_s:
        history = make_truth_history(deck, uav, time_s)
        passed, metrics = truth_history_passes(history)
        true_count += int(passed)
        false_count += int(not passed)
        details.append({"open_time_s": time_s, "truth_dwell_passed": passed, **metrics})
    return true_count, false_count, details


def longest_original_zero_reject_dwell(samples: Sequence[CandidateSample]) -> float:
    longest = 0.0
    start_s: float | None = None
    previous_s: float | None = None
    for sample in samples:
        if sample.original_reject_mask == 0:
            if start_s is None:
                start_s = sample.time_s
            previous_s = sample.time_s
            longest = max(longest, previous_s - start_s)
        else:
            start_s = None
            previous_s = None
    return longest


def evaluate_bag(bag: Path) -> dict[str, Any]:
    samples = build_candidate_samples(bag)
    replay = replay_augmented_window(samples)
    original = evaluate_original_truth_gate(bag)
    original_open_count = int(original["online_open_transition_count"])
    original_false_count = int(original["false_open_transition_count"])
    original_true_count = original_open_count - original_false_count
    augmented_true_count, augmented_false_count, augmented_details = score_transition_truth(
        bag, replay.open_transition_times_s
    )

    valid_count = sum(int(sample.candidate_valid) for sample in samples)
    baseline_errors: list[float] = []
    candidate_errors: list[float] = []
    true_safe_evaluable = 0
    true_safe_false_veto = 0
    for sample in samples:
        baseline_errors.append(abs(sample.baseline_speed_mps - sample.truth_speed_mps))
        if sample.candidate_valid:
            candidate_errors.append(abs(sample.candidate_speed_mps - sample.truth_speed_mps))
        non_speed_clear = (sample.original_reject_mask & ~RELATIVE_SPEED_BIT) == 0
        truth_safe = (
            sample.truth_horizontal_error_m <= ENTER_HORIZONTAL_ERROR_M
            and sample.truth_speed_mps <= ENTER_RELATIVE_SPEED_MPS
        )
        if non_speed_clear and truth_safe and sample.candidate_valid:
            true_safe_evaluable += 1
            true_safe_false_veto += int(
                sample.candidate_speed_mps > ENTER_RELATIVE_SPEED_MPS
            )

    baseline_p95 = percentile(baseline_errors, 0.95)
    candidate_p95 = percentile(candidate_errors, 0.95)
    p95_ratio = None
    if baseline_p95 is not None and candidate_p95 is not None and baseline_p95 > 0.0:
        p95_ratio = candidate_p95 / baseline_p95
    retention = None
    if original_true_count:
        retention = min(augmented_true_count, original_true_count) / original_true_count

    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "candidate_valid_count": valid_count,
        "candidate_availability_fraction": fraction(valid_count, len(samples)),
        "original_open_transition_count": original_open_count,
        "augmented_open_transition_count": len(replay.open_transition_times_s),
        "original_false_open_transition_count": original_false_count,
        "augmented_false_open_transition_count": augmented_false_count,
        "false_open_transitions_prevented": max(0, original_false_count - augmented_false_count),
        "original_true_open_transition_count": original_true_count,
        "augmented_true_open_transition_count": augmented_true_count,
        "true_open_transitions_retained": min(augmented_true_count, original_true_count),
        "true_open_transition_retention_fraction": retention,
        "original_longest_zero_reject_dwell_s": longest_original_zero_reject_dwell(samples),
        "augmented_longest_zero_reject_dwell_s": replay.longest_zero_reject_dwell_s,
        "candidate_unavailable_veto_count": replay.candidate_unavailable_veto_count,
        "candidate_speed_veto_count": replay.candidate_speed_veto_count,
        "baseline_speed_rmse_vs_gt_mps": rmse(baseline_errors),
        "baseline_speed_p95_abs_error_vs_gt_mps": baseline_p95,
        "candidate_speed_rmse_vs_gt_mps": rmse(candidate_errors),
        "candidate_speed_p95_abs_error_vs_gt_mps": candidate_p95,
        "candidate_speed_p95_abs_error_ratio_vs_baseline": p95_ratio,
        "candidate_true_safe_false_veto_count": true_safe_false_veto,
        "candidate_true_safe_evaluable_count": true_safe_evaluable,
        "candidate_true_safe_false_veto_fraction": fraction(
            true_safe_false_veto, true_safe_evaluable
        ),
        "augmented_transitions": augmented_details,
        "ground_truth_runtime_usage": "none",
        "future_horizontal_twist_usage": "none",
    }


def false_open_dwell_detail(bag_result: dict[str, Any], bag: Path) -> dict[str, Any]:
    original = evaluate_original_truth_gate(bag)
    transitions = list(original["transitions"])
    if not transitions:
        return {"available": False, "failure": "no original open transition"}
    open_time_s = float(transitions[0]["open_time_s"])
    samples = build_candidate_samples(bag)
    dwell = [
        sample for sample in samples
        if open_time_s - REQUIRED_DWELL_S - TIME_TOLERANCE_S
        <= sample.time_s
        <= open_time_s + TIME_TOLERANCE_S
    ]
    valid = [sample for sample in dwell if sample.candidate_valid]
    veto_count = sum(
        int(sample.candidate_valid and sample.candidate_speed_mps > ENTER_RELATIVE_SPEED_MPS)
        for sample in dwell
    )
    return {
        "available": True,
        "open_time_s": open_time_s,
        "sample_count": len(dwell),
        "candidate_valid_count": len(valid),
        "candidate_availability_fraction": fraction(len(valid), len(dwell)),
        "baseline_online_speed_max_mps": max(
            (sample.baseline_speed_mps for sample in dwell), default=None
        ),
        "candidate_speed_max_mps": max(
            (sample.candidate_speed_mps for sample in valid), default=None
        ),
        "gt_speed_max_mps": max((sample.truth_speed_mps for sample in dwell), default=None),
        "candidate_relative_speed_veto_sample_count": veto_count,
        "original_false_open_transition_count": bag_result[
            "original_false_open_transition_count"
        ],
        "augmented_false_open_transition_count": bag_result[
            "augmented_false_open_transition_count"
        ],
        "original_false_open_dwell_broken": bool(veto_count > 0),
    }


def validate_formal_roles(paths: Sequence[Path]) -> dict[str, Path]:
    mapping = {episode_name(path): path for path in paths}
    expected = DESIGN_EPISODES | HELD_OUT_EPISODES
    if set(mapping) != expected or len(paths) != len(expected):
        raise ValueError(
            f"formal dynamic bags must be exactly {sorted(expected)}, got {sorted(mapping)}"
        )
    return mapping


def promotion_summary(
    false_open: dict[str, Any],
    retention: Sequence[dict[str, Any]],
    formal: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    false_detail = false_open["first_false_open_dwell"]
    mandatory_pass = bool(
        false_detail.get("original_false_open_dwell_broken") is True
        and false_open["augmented_false_open_transition_count"] == 0
        and false_detail.get("candidate_availability_fraction") == 1.0
    )

    retention_checks: list[bool] = []
    for item in retention:
        availability = item["candidate_availability_fraction"]
        check = bool(
            availability is not None
            and float(availability) >= MIN_CANDIDATE_AVAILABILITY
            and item["augmented_false_open_transition_count"]
            <= item["original_false_open_transition_count"]
        )
        true_retention = item["true_open_transition_retention_fraction"]
        if true_retention is not None:
            check = check and float(true_retention) >= MIN_TRUE_OPEN_RETENTION
        retention_checks.append(check)
    retention_pass = all(retention_checks)

    held = [formal[name] for name in sorted(HELD_OUT_EPISODES)]
    held_availability_pass = all(
        item["candidate_availability_fraction"] is not None
        and float(item["candidate_availability_fraction"]) >= MIN_CANDIDATE_AVAILABILITY
        for item in held
    )
    held_false_veto_numerator = sum(
        int(item["candidate_true_safe_false_veto_count"]) for item in held
    )
    held_false_veto_denominator = sum(
        int(item["candidate_true_safe_evaluable_count"]) for item in held
    )
    aggregate_false_veto_fraction = fraction(
        held_false_veto_numerator, held_false_veto_denominator
    )
    per_episode_false_veto_pass = all(
        item["candidate_true_safe_false_veto_fraction"] is None
        or float(item["candidate_true_safe_false_veto_fraction"])
        <= MAX_EPISODE_FALSE_VETO_FRACTION
        for item in held
    )
    aggregate_false_veto_pass = bool(
        aggregate_false_veto_fraction is not None
        and aggregate_false_veto_fraction <= MAX_AGGREGATE_FALSE_VETO_FRACTION
    )
    ratios = [
        float(item["candidate_speed_p95_abs_error_ratio_vs_baseline"])
        for item in held
        if item["candidate_speed_p95_abs_error_ratio_vs_baseline"] is not None
    ]
    worst_ratio = max(ratios) if len(ratios) == len(held) else None
    p95_guard_pass = bool(worst_ratio is not None and worst_ratio <= MAX_P95_ERROR_RATIO)

    supported = bool(
        mandatory_pass
        and retention_pass
        and held_availability_pass
        and per_episode_false_veto_pass
        and aggregate_false_veto_pass
        and p95_guard_pass
    )
    return {
        "mandatory_new_rigid_false_open_gate_pass": mandatory_pass,
        "static_rollpitch_retention_gate_pass": retention_pass,
        "held_out_candidate_availability_gate_pass": held_availability_pass,
        "held_out_true_safe_false_veto_count": held_false_veto_numerator,
        "held_out_true_safe_evaluable_count": held_false_veto_denominator,
        "held_out_true_safe_false_veto_fraction": aggregate_false_veto_fraction,
        "held_out_aggregate_false_veto_gate_pass": aggregate_false_veto_pass,
        "held_out_per_episode_false_veto_gate_pass": per_episode_false_veto_pass,
        "held_out_worst_p95_abs_error_ratio_vs_baseline": worst_ratio,
        "held_out_p95_material_regression_gate_pass": p95_guard_pass,
        "supported": supported,
        "conclusion": SUPPORTED if supported else NOT_SUPPORTED,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--false-open-bag", type=Path, required=True)
    parser.add_argument("--retention-bag", type=Path, action="append", default=[])
    parser.add_argument("--formal-dynamic-bag", type=Path, action="append", default=[])
    args = parser.parse_args()
    if len(args.retention_bag) != 2:
        parser.error("exactly two --retention-bag values are required")
    formal_paths = validate_formal_roles(args.formal_dynamic_bag)

    false_open = evaluate_bag(args.false_open_bag)
    false_open["first_false_open_dwell"] = false_open_dwell_detail(
        false_open, args.false_open_bag
    )
    retention = [evaluate_bag(path) for path in args.retention_bag]
    formal = {name: evaluate_bag(path) for name, path in sorted(formal_paths.items())}
    promotion = promotion_summary(false_open, retention, formal)
    result = {
        "schema_version": 1,
        "candidate": {
            "history_window_s": 0.40,
            "recent_boundary_s": 0.20,
            "w_recent": FROZEN_W_RECENT,
            "w_old": FROZEN_W_OLD,
            "event_time_source": "receipt",
            "enter_relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "exit_relative_speed_mps": EXIT_RELATIVE_SPEED_MPS,
            "required_dwell_s": REQUIRED_DWELL_S,
            "candidate_unavailable_semantics": "additional_veto_fail_closed",
        },
        "false_open_reproduction": false_open,
        "retention": retention,
        "formal_dynamic": formal,
        "promotion": promotion,
        "ground_truth_usage": "offline scoring only",
        "ground_truth_runtime_usage": "none",
        "future_horizontal_twist_usage": "none",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if promotion["supported"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
