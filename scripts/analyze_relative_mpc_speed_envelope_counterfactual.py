#!/usr/bin/env python3
"""ROS-free frozen-bag counterfactual for the Relative MPC landing-speed envelope.

The script reconstructs the recorded WAIT_LANDING_WINDOW Relative MPC inputs and solves
both the historical QP and the explicitly enabled soft relative-speed-envelope QP on the
same state/input stream. Ground Truth is not used. No result from this script authorizes
online control or dynamic descent.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from pathlib import Path
from typing import Any

from analyze_prediction_informed_mpc_reference_counterfactual import (
    BASELINE_REPLAY_MAX_LIMIT_MPS2,
    BASELINE_REPLAY_P95_LIMIT_MPS2,
    load_inputs,
    nearest_index,
    summary,
)

RELATIVE_SPEED_THRESHOLD_MPS = 0.15
DIRECTION_PROJECTION_DEADBAND_MPS2 = 0.01
MAXIMUM_ACCELERATION_MPS2 = 1.5
MAXIMUM_ACCELERATION_INCREMENT_MPS2 = 0.25
MAXIMUM_ENVELOPE_SLACK_MPS = 2.0
LIMIT_TOLERANCE = 1.0e-5


def run_counterfactual(bag_path: Path, helper: Path, polygon_sides: int) -> dict[str, Any]:
    _, states, controls, deck_velocities, deck_accelerations = load_inputs(bag_path)
    control_times = [sample.time_s for sample in controls]
    deck_velocity_times = [sample.time_s for sample in deck_velocities]
    deck_acceleration_times = [sample.time_s for sample in deck_accelerations]

    rows: list[dict[str, float]] = []
    stdin_lines: list[str] = []
    for state in states:
        control_index = nearest_index(control_times, state.time_s)
        deck_velocity_index = nearest_index(deck_velocity_times, state.time_s)
        deck_acceleration_index = nearest_index(deck_acceleration_times, state.time_s)
        if None in (control_index, deck_velocity_index, deck_acceleration_index):
            continue
        assert control_index is not None
        assert deck_velocity_index is not None
        assert deck_acceleration_index is not None
        if control_index == 0:
            continue
        control = controls[control_index]
        previous_control = controls[control_index - 1]
        deck_velocity = deck_velocities[deck_velocity_index]
        deck_acceleration = deck_accelerations[deck_acceleration_index]
        stdin_lines.append(
            " ".join(
                str(value)
                for value in (
                    state.time_s,
                    state.ex,
                    state.ey,
                    state.vx,
                    state.vy,
                    deck_velocity.x,
                    deck_velocity.y,
                    1,
                    deck_acceleration.x,
                    deck_acceleration.y,
                    previous_control.x,
                    previous_control.y,
                )
            )
        )
        rows.append(
            {
                "time_s": state.time_s,
                "relative_vx": state.vx,
                "relative_vy": state.vy,
                "recorded_control_x": control.x,
                "recorded_control_y": control.y,
                "previous_control_x": previous_control.x,
                "previous_control_y": previous_control.y,
            }
        )

    if not rows:
        raise RuntimeError("no paired WAIT_LANDING_WINDOW MPC samples")
    completed = subprocess.run(
        [str(helper), str(polygon_sides)],
        input="\n".join(stdin_lines) + "\n",
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"counterfactual helper failed with {completed.returncode}: {completed.stderr.strip()}"
        )
    output_lines = [line for line in completed.stdout.splitlines() if line.strip()]
    if len(output_lines) != len(rows):
        raise RuntimeError(
            f"counterfactual output row mismatch: expected {len(rows)}, got {len(output_lines)}"
        )

    replay_errors: list[float] = []
    delta_projections: list[float] = []
    control_deltas: list[float] = []
    baseline_solve_times: list[float] = []
    envelope_solve_times: list[float] = []
    envelope_max_slacks: list[float] = []
    baseline_success_count = 0
    envelope_success_count = 0
    eligible_count = 0
    damping_count = 0
    opposing_count = 0
    neutral_count = 0
    acceleration_limit_violation_count = 0
    increment_limit_violation_count = 0

    for row, line in zip(rows, output_lines, strict=True):
        values = line.split()
        if len(values) != 12:
            raise RuntimeError(f"invalid helper output schema: {line}")
        (
            _,
            baseline_success,
            baseline_x,
            baseline_y,
            baseline_solve_ms,
            _,
            envelope_success,
            envelope_x,
            envelope_y,
            envelope_solve_ms,
            _,
            envelope_max_slack,
        ) = (float(value) for value in values)
        baseline_success_count += int(baseline_success > 0.5)
        envelope_success_count += int(envelope_success > 0.5)
        if baseline_success <= 0.5 or envelope_success <= 0.5:
            continue

        replay_errors.append(
            math.hypot(
                baseline_x - row["recorded_control_x"],
                baseline_y - row["recorded_control_y"],
            )
        )
        baseline_solve_times.append(baseline_solve_ms)
        envelope_solve_times.append(envelope_solve_ms)
        envelope_max_slacks.append(envelope_max_slack)
        control_deltas.append(math.hypot(envelope_x - baseline_x, envelope_y - baseline_y))

        if (
            max(abs(envelope_x), abs(envelope_y))
            > MAXIMUM_ACCELERATION_MPS2 + LIMIT_TOLERANCE
        ):
            acceleration_limit_violation_count += 1
        if (
            max(
                abs(envelope_x - row["previous_control_x"]),
                abs(envelope_y - row["previous_control_y"]),
            )
            > MAXIMUM_ACCELERATION_INCREMENT_MPS2 + LIMIT_TOLERANCE
        ):
            increment_limit_violation_count += 1

        relative_speed = math.hypot(row["relative_vx"], row["relative_vy"])
        if relative_speed <= RELATIVE_SPEED_THRESHOLD_MPS:
            continue
        eligible_count += 1
        unit_x = row["relative_vx"] / relative_speed
        unit_y = row["relative_vy"] / relative_speed
        projection = (
            (envelope_x - baseline_x) * unit_x
            + (envelope_y - baseline_y) * unit_y
        )
        delta_projections.append(projection)
        if projection > DIRECTION_PROJECTION_DEADBAND_MPS2:
            damping_count += 1
        elif projection < -DIRECTION_PROJECTION_DEADBAND_MPS2:
            opposing_count += 1
        else:
            neutral_count += 1

    replay = summary(replay_errors)
    projection_summary = summary(delta_projections)
    damping_fraction = damping_count / eligible_count if eligible_count else None
    opposing_fraction = opposing_count / eligible_count if eligible_count else None
    gates = {
        "all_baseline_solves_succeeded": baseline_success_count == len(rows),
        "all_envelope_solves_succeeded": envelope_success_count == len(rows),
        "baseline_replay_p95_le_0p03_mps2": (
            replay["p95"] is not None
            and float(replay["p95"]) <= BASELINE_REPLAY_P95_LIMIT_MPS2
        ),
        "baseline_replay_max_le_0p10_mps2": (
            replay["max"] is not None
            and float(replay["max"]) <= BASELINE_REPLAY_MAX_LIMIT_MPS2
        ),
        "estimated_unsafe_samples_exist": eligible_count > 0,
        "envelope_delta_damping_fraction_exceeds_opposing_fraction": (
            damping_fraction is not None
            and opposing_fraction is not None
            and damping_fraction > opposing_fraction
        ),
        "envelope_delta_mean_projection_is_damping": (
            projection_summary["mean"] is not None
            and float(projection_summary["mean"]) > 0.0
        ),
        "acceleration_limits_preserved": acceleration_limit_violation_count == 0,
        "increment_limits_preserved": increment_limit_violation_count == 0,
        "envelope_slack_within_configured_limit": (
            bool(envelope_max_slacks)
            and max(envelope_max_slacks) <= MAXIMUM_ENVELOPE_SLACK_MPS + 3.0e-3
        ),
    }
    return {
        "bag": str(bag_path),
        "paired_sample_count": len(rows),
        "baseline_success_count": baseline_success_count,
        "envelope_success_count": envelope_success_count,
        "baseline_replay_error_mps2": replay,
        "estimated_relative_speed_above_0p15_sample_count": eligible_count,
        "envelope_minus_baseline_projection_along_estimated_vrel_mps2": projection_summary,
        "damping_count": damping_count,
        "opposing_count": opposing_count,
        "neutral_count": neutral_count,
        "damping_fraction": damping_fraction,
        "opposing_fraction": opposing_fraction,
        "control_change_norm_mps2": summary(control_deltas),
        "baseline_solve_time_ms": summary(baseline_solve_times),
        "envelope_solve_time_ms": summary(envelope_solve_times),
        "envelope_max_slack_mps": summary(envelope_max_slacks),
        "acceleration_limit_violation_count": acceleration_limit_violation_count,
        "increment_limit_violation_count": increment_limit_violation_count,
        "gates": gates,
        "passed": all(gates.values()),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_speed_envelope_counterfactual"),
    )
    parser.add_argument("--polygon-sides", type=int, choices=(8, 16), default=16)
    args = parser.parse_args()
    if not args.helper.is_file():
        parser.error(f"counterfactual helper not found: {args.helper}")

    episodes = [
        run_counterfactual(path, args.helper.resolve(), args.polygon_sides)
        for path in args.bags
    ]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "none",
        "candidate": {
            "relative_speed_envelope_enabled": True,
            "maximum_relative_speed_mps": RELATIVE_SPEED_THRESHOLD_MPS,
            "slack_weight": 1000.0,
            "maximum_slack_mps": MAXIMUM_ENVELOPE_SLACK_MPS,
            "polygon_sides": args.polygon_sides,
        },
        "episodes": episodes,
        "supported": all(episode["passed"] for episode in episodes),
    }
    result["conclusion"] = (
        "LANDING_WINDOW_AWARE_RELATIVE_MPC_COUNTERFACTUAL_SUPPORTED"
        if result["supported"]
        else "LANDING_WINDOW_AWARE_RELATIVE_MPC_COUNTERFACTUAL_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
