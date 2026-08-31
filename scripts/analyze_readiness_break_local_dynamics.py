#!/usr/bin/env python3
"""Diagnose local closed-loop dynamics around dynamic landing-readiness breaks.

This is an offline-only diagnostic for the frozen Marine dynamic six-seed bags.  It
keeps the production Landing Window thresholds unchanged and uses Gazebo Ground
Truth only for physical scoring/decomposition.  No value computed here is an input
to the landing controller.

The analysis has three complementary streak definitions:
- online zero-reject streak: `/landing/window_reject_reasons == 0`;
- formal GT counterfactual readiness: replace only the online horizontal-error and
  relative-speed bits with Ground Truth criteria, preserving every other online gate;
- physical horizontal-envelope streak: Ground Truth horizontal error <= 0.15 m and
  Ground Truth horizontal relative speed <= 0.15 m/s, used only as an upper-bound
  decomposition diagnostic.

The formal GT-counterfactual speed-break cohort is compared with conditionally
matched near-ready samples that remain counterfactually safe for a longer following
interval.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import io
import json
import math
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence, TypeVar

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, load_episode
from dynamic_physical_truth import (
    PhysicalDeckTruth,
    PhysicalUavTruth,
    load_physical_truth,
    physical_relative_truth,
)
from evaluate_deck_motion_shadow import load_ros_modules
from evaluate_prediction_informed_reference_shadow import ReferenceDecision, parse_decision

REJECT_TOPIC = "/landing/window_reject_reasons"
DURATION_TOPIC = "/landing/window_satisfied_duration"
DECISION_TOPIC = "/landing/prediction_informed_reference/decision"
ESTIMATED_DECK_TOPIC = "/landing/estimated_deck_odometry"
TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
TRACKING_VELOCITY_TOPIC = "/landing/tracking_velocity_setpoint"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
MPC_ACTIVE_CONSTRAINTS_TOPIC = "/landing/relative_mpc/active_constraints"

HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
REQUIRED_DWELL_S = 1.00
MAX_CONTINUITY_GAP_S = 0.15
PAIR_TOLERANCE_S = 0.035
ACCEL_HALF_WINDOW_S = 0.05
PX4_XY_POSITION_P = 0.95
MAX_MPC_ACCELERATION_MPS2 = 1.5
MAX_MPC_INCREMENT_MPS2 = 0.25
BINDING_TOLERANCE_MPS2 = 0.01
MATCH_FUTURE_SAFE_S = 0.30
MATCH_ERROR_BIN_M = 0.05
MATCH_SPEED_BIN_MPS = 0.05
MATCH_ACCEL_BIN_MPS2 = 0.25
EVENT_PRE_S = 0.50
EVENT_POST_S = 0.30


@dataclass(frozen=True)
class TimedScalar:
    time_s: float
    value: float


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedMpcState:
    time_s: float
    ex: float
    ey: float
    rvx: float
    rvy: float


@dataclass(frozen=True)
class TimedTrajectorySetpoint:
    time_s: float
    px: float
    py: float
    vx: float
    vy: float
    ax: float | None
    ay: float | None


@dataclass(frozen=True)
class TimedDecision:
    time_s: float
    decision: ReferenceDecision


@dataclass(frozen=True)
class Sample:
    time_s: float
    reject_mask: int
    online_streak_duration_s: float
    gt_error_m: float
    gt_speed_mps: float
    gt_ex_m: float
    gt_ey_m: float
    gt_vrel_x_mps: float
    gt_vrel_y_mps: float
    deck_vx_mps: float
    deck_vy_mps: float
    uav_vx_mps: float
    uav_vy_mps: float
    px4_uav_vx_mps: float
    px4_uav_vy_mps: float
    deck_ax_mps2: float | None
    deck_ay_mps2: float | None
    uav_ax_mps2: float | None
    uav_ay_mps2: float | None
    est_deck_vx_mps: float | None
    est_deck_vy_mps: float | None
    prediction_age_s: float | None
    prediction_horizon_s: float | None
    candidate_x_m: float | None
    candidate_y_m: float | None
    target_x_m: float | None
    target_y_m: float | None
    velocity_ff_x_mps: float | None
    velocity_ff_y_mps: float | None
    mpc_ax_mps2: float | None
    mpc_ay_mps2: float | None
    accel_ff_x_mps2: float | None
    accel_ff_y_mps2: float | None
    est_error_m: float | None
    est_speed_mps: float | None
    est_ex_m: float | None
    est_ey_m: float | None
    est_vrel_x_mps: float | None
    est_vrel_y_mps: float | None
    position_loop_vx_mps: float | None
    position_loop_vy_mps: float | None
    effective_velocity_ref_x_mps: float | None
    effective_velocity_ref_y_mps: float | None
    active_constraints: int | None
    acceleration_binding: bool | None
    increment_binding: bool | None


T = TypeVar("T")


def finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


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
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "max": max(clean),
    }


def mean(values: Sequence[float]) -> float | None:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    return sum(clean) / len(clean) if clean else None


def cohen_d(first: Sequence[float], second: Sequence[float]) -> float | None:
    a = [float(value) for value in first if math.isfinite(float(value))]
    b = [float(value) for value in second if math.isfinite(float(value))]
    if len(a) < 2 or len(b) < 2:
        return None
    mean_a = sum(a) / len(a)
    mean_b = sum(b) / len(b)
    var_a = sum((value - mean_a) ** 2 for value in a) / (len(a) - 1)
    var_b = sum((value - mean_b) ** 2 for value in b) / (len(b) - 1)
    pooled_denominator = len(a) + len(b) - 2
    if pooled_denominator <= 0:
        return None
    pooled = math.sqrt(((len(a) - 1) * var_a + (len(b) - 1) * var_b) / pooled_denominator)
    if pooled <= 1.0e-12:
        return 0.0 if abs(mean_a - mean_b) <= 1.0e-12 else None
    return (mean_a - mean_b) / pooled


def nearest(samples: Sequence[T], times: Sequence[float], time_s: float) -> T | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def interpolate_physical(samples: Sequence[Any], time_s: float) -> Any | None:
    if not samples or time_s < samples[0].receipt_time_s or time_s > samples[-1].receipt_time_s:
        return None
    times = [sample.receipt_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].receipt_time_s - time_s) <= 1.0e-9:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    dt = after.receipt_time_s - before.receipt_time_s
    if dt <= 0.0:
        return None
    ratio = (time_s - before.receipt_time_s) / dt

    def mix(a: float, b: float) -> float:
        return a + ratio * (b - a)

    if isinstance(before, PhysicalDeckTruth):
        return PhysicalDeckTruth(
            time_s,
            mix(before.header_time_s, after.header_time_s),
            mix(before.east_m, after.east_m),
            mix(before.north_m, after.north_m),
            mix(before.velocity_north_mps, after.velocity_north_mps),
            mix(before.velocity_east_mps, after.velocity_east_mps),
        )
    return PhysicalUavTruth(
        time_s,
        mix(before.header_time_s, after.header_time_s),
        mix(before.east_m, after.east_m),
        mix(before.north_m, after.north_m),
        mix(before.velocity_north_mps, after.velocity_north_mps),
        mix(before.velocity_east_mps, after.velocity_east_mps),
    )


def physical_acceleration(samples: Sequence[Any], time_s: float) -> tuple[float, float] | None:
    before = interpolate_physical(samples, time_s - ACCEL_HALF_WINDOW_S)
    after = interpolate_physical(samples, time_s + ACCEL_HALF_WINDOW_S)
    if before is None or after is None:
        return None
    dt = 2.0 * ACCEL_HALF_WINDOW_S
    return (
        (after.velocity_north_mps - before.velocity_north_mps) / dt,
        (after.velocity_east_mps - before.velocity_east_mps) / dt,
    )


def projection(x: float | None, y: float | None, ux: float, uy: float) -> float | None:
    if x is None or y is None:
        return None
    norm = math.hypot(ux, uy)
    if norm <= 1.0e-9:
        return None
    return (x * ux + y * uy) / norm


def vector_norm(x: float | None, y: float | None) -> float | None:
    if x is None or y is None:
        return None
    return math.hypot(x, y)


def scenario_name(bag: Path) -> str:
    text = str(bag)
    return "rigid" if "rigid_body_motion" in text else "combined"


def episode_name(bag: Path) -> str:
    return bag.parent.name if bag.name == "bag" else bag.name


def load_online_samples(
    bag: Path,
    states: Sequence[tuple[float, str]],
) -> dict[str, list[Any]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        REJECT_TOPIC,
        DURATION_TOPIC,
        DECISION_TOPIC,
        ESTIMATED_DECK_TOPIC,
        TRAJECTORY_SETPOINT_TOPIC,
        TRACKING_VELOCITY_TOPIC,
        MPC_CONTROL_TOPIC,
        MPC_STATE_TOPIC,
        MPC_ACTIVE_CONSTRAINTS_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required local-dynamics topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    output: dict[str, list[Any]] = {topic: [] for topic in required}
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == REJECT_TOPIC:
            output[topic].append((time_s, int(message.data)))
        elif topic == DURATION_TOPIC:
            value = float(message.data)
            if math.isfinite(value):
                output[topic].append(TimedScalar(time_s, value))
        elif topic == DECISION_TOPIC:
            try:
                decision = parse_decision(message.data)
            except ValueError:
                continue
            output[topic].append(TimedDecision(time_s, decision))
        elif topic == ESTIMATED_DECK_TOPIC:
            vx = float(message.twist.twist.linear.x)
            vy = float(message.twist.twist.linear.y)
            if finite((vx, vy)):
                output[topic].append(TimedVector2(time_s, vx, vy))
        elif topic == TRAJECTORY_SETPOINT_TOPIC:
            px = float(message.position[0])
            py = float(message.position[1])
            vx = float(message.velocity[0])
            vy = float(message.velocity[1])
            ax_raw = float(message.acceleration[0])
            ay_raw = float(message.acceleration[1])
            ax = ax_raw if math.isfinite(ax_raw) else None
            ay = ay_raw if math.isfinite(ay_raw) else None
            if finite((px, py, vx, vy)):
                output[topic].append(TimedTrajectorySetpoint(time_s, px, py, vx, vy, ax, ay))
        elif topic == TRACKING_VELOCITY_TOPIC:
            vx = float(message.twist.linear.x)
            vy = float(message.twist.linear.y)
            if finite((vx, vy)):
                output[topic].append(TimedVector2(time_s, vx, vy))
        elif topic == MPC_CONTROL_TOPIC:
            x = float(message.vector.x)
            y = float(message.vector.y)
            if finite((x, y)):
                output[topic].append(TimedVector2(time_s, x, y))
        elif topic == MPC_STATE_TOPIC:
            ex = float(message.pose.pose.position.x)
            ey = float(message.pose.pose.position.y)
            rvx = float(message.twist.twist.linear.x)
            rvy = float(message.twist.twist.linear.y)
            if finite((ex, ey, rvx, rvy)):
                output[topic].append(TimedMpcState(time_s, ex, ey, rvx, rvy))
        else:
            output[topic].append((time_s, int(message.data)))
    for values in output.values():
        values.sort(key=lambda item: item[0] if isinstance(item, tuple) else item.time_s)
    return output


def interpolate_local_uav(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float, float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [sample[0] for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper][0] - time_s) <= 1.0e-9:
        return samples[upper][1], samples[upper][2], samples[upper][3], samples[upper][4]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    dt = after[0] - before[0]
    if dt <= 0.0:
        return None
    ratio = (time_s - before[0]) / dt
    return tuple(
        before[index] + ratio * (after[index] - before[index]) for index in range(1, 5)
    )  # type: ignore[return-value]


def build_samples(bag: Path) -> list[Sample]:
    _, local_uav, states = load_episode(bag)
    deck_truth, uav_truth = load_physical_truth(bag)
    online = load_online_samples(bag, states)
    rejects: list[tuple[float, int]] = online[REJECT_TOPIC]
    durations: list[TimedScalar] = online[DURATION_TOPIC]
    decisions: list[TimedDecision] = online[DECISION_TOPIC]
    est_deck: list[TimedVector2] = online[ESTIMATED_DECK_TOPIC]
    setpoints: list[TimedTrajectorySetpoint] = online[TRAJECTORY_SETPOINT_TOPIC]
    velocity_ff: list[TimedVector2] = online[TRACKING_VELOCITY_TOPIC]
    mpc_controls: list[TimedVector2] = online[MPC_CONTROL_TOPIC]
    mpc_states: list[TimedMpcState] = online[MPC_STATE_TOPIC]
    constraints: list[tuple[float, int]] = online[MPC_ACTIVE_CONSTRAINTS_TOPIC]

    duration_times = [item.time_s for item in durations]
    decision_times = [item.time_s for item in decisions]
    est_times = [item.time_s for item in est_deck]
    setpoint_times = [item.time_s for item in setpoints]
    velocity_times = [item.time_s for item in velocity_ff]
    mpc_times = [item.time_s for item in mpc_controls]
    state_times = [item.time_s for item in mpc_states]
    constraint_times = [item[0] for item in constraints]
    local_times = [item[0] for item in local_uav]

    output: list[Sample] = []
    previous_control: TimedVector2 | None = None
    for time_s, reject_mask in rejects:
        truth = physical_relative_truth(deck_truth, uav_truth, time_s)
        deck = interpolate_physical(deck_truth, time_s)
        uav = interpolate_physical(uav_truth, time_s)
        local = interpolate_local_uav(local_uav, time_s)
        if truth is None or deck is None or uav is None or local is None:
            continue
        deck_acc = physical_acceleration(deck_truth, time_s)
        uav_acc = physical_acceleration(uav_truth, time_s)
        duration = nearest(durations, duration_times, time_s)
        decision = nearest(decisions, decision_times, time_s)
        est = nearest(est_deck, est_times, time_s)
        sp = nearest(setpoints, setpoint_times, time_s)
        ff = nearest(velocity_ff, velocity_times, time_s)
        control = nearest(mpc_controls, mpc_times, time_s)
        mpc_state = nearest(mpc_states, state_times, time_s)
        active = nearest(constraints, constraint_times, time_s)

        position_loop_x = position_loop_y = None
        effective_x = effective_y = None
        if sp is not None:
            position_loop_x = PX4_XY_POSITION_P * (sp.px - local[0])
            position_loop_y = PX4_XY_POSITION_P * (sp.py - local[1])
            effective_x = position_loop_x + sp.vx
            effective_y = position_loop_y + sp.vy

        acceleration_binding: bool | None = None
        increment_binding: bool | None = None
        if control is not None:
            acceleration_binding = (
                abs(control.x) >= MAX_MPC_ACCELERATION_MPS2 - BINDING_TOLERANCE_MPS2
                or abs(control.y) >= MAX_MPC_ACCELERATION_MPS2 - BINDING_TOLERANCE_MPS2
            )
            if previous_control is not None and 0.0 < control.time_s - previous_control.time_s <= 0.10:
                increment_binding = max(
                    abs(control.x - previous_control.x), abs(control.y - previous_control.y)
                ) >= MAX_MPC_INCREMENT_MPS2 - BINDING_TOLERANCE_MPS2
            previous_control = control

        output.append(Sample(
            time_s=time_s,
            reject_mask=reject_mask,
            online_streak_duration_s=duration.value if duration is not None else 0.0,
            gt_error_m=truth.horizontal_error_m,
            gt_speed_mps=truth.relative_speed_mps,
            gt_ex_m=truth.relative_north_m,
            gt_ey_m=truth.relative_east_m,
            gt_vrel_x_mps=truth.relative_velocity_north_mps,
            gt_vrel_y_mps=truth.relative_velocity_east_mps,
            deck_vx_mps=deck.velocity_north_mps,
            deck_vy_mps=deck.velocity_east_mps,
            uav_vx_mps=uav.velocity_north_mps,
            uav_vy_mps=uav.velocity_east_mps,
            px4_uav_vx_mps=local[2],
            px4_uav_vy_mps=local[3],
            deck_ax_mps2=deck_acc[0] if deck_acc else None,
            deck_ay_mps2=deck_acc[1] if deck_acc else None,
            uav_ax_mps2=uav_acc[0] if uav_acc else None,
            uav_ay_mps2=uav_acc[1] if uav_acc else None,
            est_deck_vx_mps=est.x if est else None,
            est_deck_vy_mps=est.y if est else None,
            prediction_age_s=decision.decision.prediction_age_s if decision else None,
            prediction_horizon_s=decision.decision.selected_relative_time_s if decision else None,
            candidate_x_m=decision.decision.candidate_x if decision and decision.decision.candidate_valid else None,
            candidate_y_m=decision.decision.candidate_y if decision and decision.decision.candidate_valid else None,
            target_x_m=sp.px if sp else None,
            target_y_m=sp.py if sp else None,
            velocity_ff_x_mps=ff.x if ff else (sp.vx if sp else None),
            velocity_ff_y_mps=ff.y if ff else (sp.vy if sp else None),
            mpc_ax_mps2=control.x if control else None,
            mpc_ay_mps2=control.y if control else None,
            accel_ff_x_mps2=sp.ax if sp else None,
            accel_ff_y_mps2=sp.ay if sp else None,
            est_error_m=math.hypot(mpc_state.ex, mpc_state.ey) if mpc_state else None,
            est_speed_mps=math.hypot(mpc_state.rvx, mpc_state.rvy) if mpc_state else None,
            est_ex_m=mpc_state.ex if mpc_state else None,
            est_ey_m=mpc_state.ey if mpc_state else None,
            est_vrel_x_mps=mpc_state.rvx if mpc_state else None,
            est_vrel_y_mps=mpc_state.rvy if mpc_state else None,
            position_loop_vx_mps=position_loop_x,
            position_loop_vy_mps=position_loop_y,
            effective_velocity_ref_x_mps=effective_x,
            effective_velocity_ref_y_mps=effective_y,
            active_constraints=active[1] if active else None,
            acceleration_binding=acceleration_binding,
            increment_binding=increment_binding,
        ))
    return output


def safe_horizontal_envelope(sample: Sample) -> bool:
    return sample.gt_error_m <= ENTER_HORIZONTAL_ERROR_M and sample.gt_speed_mps <= ENTER_RELATIVE_SPEED_MPS


def gt_counterfactual_mask(sample: Sample) -> int:
    """Replace only position/speed reject bits with offline Ground Truth criteria."""
    mask = sample.reject_mask & ~(HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT)
    if sample.gt_error_m > ENTER_HORIZONTAL_ERROR_M:
        mask |= HORIZONTAL_ERROR_BIT
    if sample.gt_speed_mps > ENTER_RELATIVE_SPEED_MPS:
        mask |= RELATIVE_SPEED_BIT
    return mask


def safe_gt_counterfactual(sample: Sample) -> bool:
    return gt_counterfactual_mask(sample) == 0


def streaks_from_predicate(samples: Sequence[Sample], predicate: Any) -> list[dict[str, Any]]:
    streaks: list[dict[str, Any]] = []
    start: int | None = None
    previous: int | None = None
    for index, sample in enumerate(samples):
        if predicate(sample):
            if start is None or previous is None or sample.time_s - samples[previous].time_s > MAX_CONTINUITY_GAP_S:
                start = index
            previous = index
            continue
        if start is not None and previous is not None:
            streaks.append({
                "start_index": start,
                "end_index": previous,
                "break_index": index,
                "start_time_s": samples[start].time_s,
                "end_time_s": samples[previous].time_s,
                "break_time_s": sample.time_s,
                "duration_s": samples[previous].time_s - samples[start].time_s,
            })
        start = None
        previous = None
    return streaks


def horizontal_envelope_break_reason(sample: Sample) -> str:
    position = sample.gt_error_m > ENTER_HORIZONTAL_ERROR_M
    speed = sample.gt_speed_mps > ENTER_RELATIVE_SPEED_MPS
    if position and speed:
        return "position_and_speed"
    if speed:
        return "relative_speed"
    if position:
        return "horizontal_error"
    return "other"


def gt_counterfactual_break_reason(sample: Sample) -> str:
    mask = gt_counterfactual_mask(sample)
    position = bool(mask & HORIZONTAL_ERROR_BIT)
    speed = bool(mask & RELATIVE_SPEED_BIT)
    if position and speed:
        return "position_and_speed"
    if speed:
        return "relative_speed"
    if position:
        return "horizontal_error"
    return "other_online_gate" if mask else "other"


def online_break_reason(mask: int) -> str:
    position = bool(mask & HORIZONTAL_ERROR_BIT)
    speed = bool(mask & RELATIVE_SPEED_BIT)
    if position and speed:
        return "position_and_speed"
    if speed:
        return "relative_speed"
    if position:
        return "horizontal_error"
    return "other"


def derived_metrics(sample: Sample) -> dict[str, float | bool | None]:
    vrel_x = sample.gt_vrel_x_mps
    vrel_y = sample.gt_vrel_y_mps
    deck_accel_along = projection(sample.deck_ax_mps2, sample.deck_ay_mps2, vrel_x, vrel_y)
    uav_accel_along = projection(sample.uav_ax_mps2, sample.uav_ay_mps2, vrel_x, vrel_y)
    relative_accel_along = (
        deck_accel_along - uav_accel_along
        if deck_accel_along is not None and uav_accel_along is not None else None
    )
    mpc_along = projection(sample.mpc_ax_mps2, sample.mpc_ay_mps2, vrel_x, vrel_y)
    accel_ff_along = projection(sample.accel_ff_x_mps2, sample.accel_ff_y_mps2, vrel_x, vrel_y)
    position_loop_along = projection(
        sample.position_loop_vx_mps, sample.position_loop_vy_mps, vrel_x, vrel_y
    )
    velocity_ff_along = projection(sample.velocity_ff_x_mps, sample.velocity_ff_y_mps, vrel_x, vrel_y)
    target_mismatch_x = (
        sample.effective_velocity_ref_x_mps - sample.deck_vx_mps
        if sample.effective_velocity_ref_x_mps is not None else None
    )
    target_mismatch_y = (
        sample.effective_velocity_ref_y_mps - sample.deck_vy_mps
        if sample.effective_velocity_ref_y_mps is not None else None
    )
    effective_target_minus_deck_along = projection(
        target_mismatch_x, target_mismatch_y, vrel_x, vrel_y
    )
    candidate_target_delta = (
        math.hypot(sample.candidate_x_m - sample.target_x_m, sample.candidate_y_m - sample.target_y_m)
        if None not in (sample.candidate_x_m, sample.candidate_y_m, sample.target_x_m, sample.target_y_m)
        else None
    )
    est_speed_error = (
        sample.est_speed_mps - sample.gt_speed_mps if sample.est_speed_mps is not None else None
    )
    est_position_error = (
        sample.est_error_m - sample.gt_error_m if sample.est_error_m is not None else None
    )
    position_velocity_conflict_cosine = None
    position_norm = math.hypot(sample.gt_ex_m, sample.gt_ey_m)
    speed_norm = math.hypot(vrel_x, vrel_y)
    if position_norm > 1.0e-9 and speed_norm > 1.0e-9:
        position_velocity_conflict_cosine = (
            sample.gt_ex_m * vrel_x + sample.gt_ey_m * vrel_y
        ) / (position_norm * speed_norm)
    estimated_velocity_direction_cosine = None
    if sample.est_vrel_x_mps is not None and sample.est_vrel_y_mps is not None:
        est_speed_norm = math.hypot(sample.est_vrel_x_mps, sample.est_vrel_y_mps)
        if est_speed_norm > 1.0e-9 and speed_norm > 1.0e-9:
            estimated_velocity_direction_cosine = (
                sample.est_vrel_x_mps * vrel_x + sample.est_vrel_y_mps * vrel_y
            ) / (est_speed_norm * speed_norm)
    mpc_along_position_error = projection(
        sample.mpc_ax_mps2, sample.mpc_ay_mps2, sample.gt_ex_m, sample.gt_ey_m
    )
    estimated_vrel_along_gt = projection(
        sample.est_vrel_x_mps, sample.est_vrel_y_mps, vrel_x, vrel_y
    )
    estimated_vrel_vector_error = (
        math.hypot(sample.est_vrel_x_mps - vrel_x, sample.est_vrel_y_mps - vrel_y)
        if sample.est_vrel_x_mps is not None and sample.est_vrel_y_mps is not None else None
    )
    estimated_deck_velocity_error = (
        math.hypot(
            sample.est_deck_vx_mps - sample.deck_vx_mps,
            sample.est_deck_vy_mps - sample.deck_vy_mps,
        )
        if sample.est_deck_vx_mps is not None and sample.est_deck_vy_mps is not None else None
    )
    estimated_deck_velocity_error_along_vrel = projection(
        sample.est_deck_vx_mps - sample.deck_vx_mps
        if sample.est_deck_vx_mps is not None else None,
        sample.est_deck_vy_mps - sample.deck_vy_mps
        if sample.est_deck_vy_mps is not None else None,
        vrel_x,
        vrel_y,
    )
    px4_uav_velocity_error = math.hypot(
        sample.px4_uav_vx_mps - sample.uav_vx_mps,
        sample.px4_uav_vy_mps - sample.uav_vy_mps,
    )
    px4_uav_velocity_error_along_vrel = projection(
        sample.px4_uav_vx_mps - sample.uav_vx_mps,
        sample.px4_uav_vy_mps - sample.uav_vy_mps,
        vrel_x,
        vrel_y,
    )
    estimated_deck_velocity_error_along_deck_accel = projection(
        sample.est_deck_vx_mps - sample.deck_vx_mps
        if sample.est_deck_vx_mps is not None else None,
        sample.est_deck_vy_mps - sample.deck_vy_mps
        if sample.est_deck_vy_mps is not None else None,
        sample.deck_ax_mps2 if sample.deck_ax_mps2 is not None else 0.0,
        sample.deck_ay_mps2 if sample.deck_ay_mps2 is not None else 0.0,
    )
    deck_accel_norm = vector_norm(sample.deck_ax_mps2, sample.deck_ay_mps2)
    equivalent_estimator_lag_s = None
    if (
        estimated_deck_velocity_error_along_deck_accel is not None
        and deck_accel_norm is not None and deck_accel_norm >= 0.10
    ):
        equivalent_estimator_lag_s = -estimated_deck_velocity_error_along_deck_accel / deck_accel_norm
    return {
        "deck_accel_norm_mps2": vector_norm(sample.deck_ax_mps2, sample.deck_ay_mps2),
        "uav_accel_norm_mps2": vector_norm(sample.uav_ax_mps2, sample.uav_ay_mps2),
        "deck_accel_along_vrel_mps2": deck_accel_along,
        "uav_accel_along_vrel_mps2": uav_accel_along,
        "relative_accel_along_vrel_mps2": relative_accel_along,
        "mpc_accel_along_vrel_mps2": mpc_along,
        "accel_ff_along_vrel_mps2": accel_ff_along,
        "position_loop_velocity_along_vrel_mps": position_loop_along,
        "velocity_ff_along_vrel_mps": velocity_ff_along,
        "effective_velocity_target_minus_deck_along_vrel_mps": effective_target_minus_deck_along,
        "candidate_target_delta_m": candidate_target_delta,
        "estimated_speed_minus_gt_mps": est_speed_error,
        "estimated_error_minus_gt_m": est_position_error,
        "position_velocity_direction_cosine": position_velocity_conflict_cosine,
        "estimated_vrel_direction_cosine_to_gt": estimated_velocity_direction_cosine,
        "estimated_vrel_along_gt_mps": estimated_vrel_along_gt,
        "estimated_vrel_vector_error_mps": estimated_vrel_vector_error,
        "estimated_deck_velocity_error_mps": estimated_deck_velocity_error,
        "estimated_deck_velocity_error_along_vrel_mps": estimated_deck_velocity_error_along_vrel,
        "estimated_deck_velocity_error_along_deck_accel_mps": estimated_deck_velocity_error_along_deck_accel,
        "equivalent_estimator_velocity_lag_s": equivalent_estimator_lag_s,
        "px4_uav_velocity_error_mps": px4_uav_velocity_error,
        "px4_uav_velocity_error_along_vrel_mps": px4_uav_velocity_error_along_vrel,
        "mpc_accel_along_position_error_mps2": mpc_along_position_error,
        "prediction_age_s": sample.prediction_age_s,
        "prediction_horizon_s": sample.prediction_horizon_s,
        "acceleration_binding": sample.acceleration_binding,
        "increment_binding": sample.increment_binding,
        "active_constraints": float(sample.active_constraints) if sample.active_constraints is not None else None,
    }


def physical_phase(sample: Sample) -> str:
    speed = math.hypot(sample.deck_vx_mps, sample.deck_vy_mps)
    accel = vector_norm(sample.deck_ax_mps2, sample.deck_ay_mps2)
    if accel is None or accel < 0.10:
        return "low_acceleration"
    if speed < 0.05:
        return "velocity_reversal"
    along = projection(sample.deck_ax_mps2, sample.deck_ay_mps2, sample.deck_vx_mps, sample.deck_vy_mps)
    if along is None:
        return "other"
    return "accelerating" if along >= 0.0 else "decelerating"


def event_record(
    samples: Sequence[Sample], streak: dict[str, Any], source: str, bag: Path
) -> dict[str, Any]:
    end_sample = samples[int(streak["end_index"])]
    break_sample = samples[int(streak["break_index"])]
    metrics = derived_metrics(end_sample)
    false_online_speed_reject = bool(
        break_sample.reject_mask & RELATIVE_SPEED_BIT
        and break_sample.gt_speed_mps <= ENTER_RELATIVE_SPEED_MPS
    )
    false_online_position_reject = bool(
        break_sample.reject_mask & HORIZONTAL_ERROR_BIT
        and break_sample.gt_error_m <= ENTER_HORIZONTAL_ERROR_M
    )
    rows = [
        sample for sample in samples
        if break_sample.time_s - EVENT_PRE_S <= sample.time_s <= break_sample.time_s + EVENT_POST_S
    ]
    aligned = []
    for sample in rows:
        row_metrics = derived_metrics(sample)
        aligned.append({
            "dt_s": sample.time_s - break_sample.time_s,
            "reject_mask": sample.reject_mask,
            "online_horizontal_reject": bool(sample.reject_mask & HORIZONTAL_ERROR_BIT),
            "online_relative_speed_reject": bool(sample.reject_mask & RELATIVE_SPEED_BIT),
            "online_zero_reject_streak_duration_s": sample.online_streak_duration_s,
            "gt_horizontal_error_m": sample.gt_error_m,
            "gt_relative_speed_mps": sample.gt_speed_mps,
            "gt_ex_m": sample.gt_ex_m,
            "gt_ey_m": sample.gt_ey_m,
            "gt_vrel_x_mps": sample.gt_vrel_x_mps,
            "gt_vrel_y_mps": sample.gt_vrel_y_mps,
            "deck_vx_mps": sample.deck_vx_mps,
            "deck_vy_mps": sample.deck_vy_mps,
            "uav_vx_mps": sample.uav_vx_mps,
            "uav_vy_mps": sample.uav_vy_mps,
            **row_metrics,
        })
    return {
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        "source": source,
        "start_time_s": streak["start_time_s"],
        "end_time_s": streak["end_time_s"],
        "break_time_s": streak["break_time_s"],
        "duration_s": streak["duration_s"],
        "break_reason": (
            gt_counterfactual_break_reason(break_sample)
            if source == "gt_counterfactual_readiness"
            else horizontal_envelope_break_reason(break_sample)
            if source == "gt_horizontal_envelope"
            else online_break_reason(break_sample.reject_mask)
        ),
        "break_reject_mask": break_sample.reject_mask,
        "break_gt_horizontal_error_m": break_sample.gt_error_m,
        "break_gt_relative_speed_mps": break_sample.gt_speed_mps,
        "false_online_speed_reject": false_online_speed_reject,
        "false_online_position_reject": false_online_position_reject,
        "end_physical_phase": physical_phase(end_sample),
        "end_gt_horizontal_error_m": end_sample.gt_error_m,
        "end_gt_relative_speed_mps": end_sample.gt_speed_mps,
        "end_gt_ex_m": end_sample.gt_ex_m,
        "end_gt_ey_m": end_sample.gt_ey_m,
        "end_gt_vrel_x_mps": end_sample.gt_vrel_x_mps,
        "end_gt_vrel_y_mps": end_sample.gt_vrel_y_mps,
        **metrics,
        "aligned_window": aligned,
    }


def future_safe_duration(samples: Sequence[Sample]) -> list[float]:
    durations = [0.0] * len(samples)
    end_index = len(samples) - 1
    index = end_index
    while index >= 0:
        if not safe_gt_counterfactual(samples[index]):
            index -= 1
            continue
        run_end = index
        run_start = index
        while run_start > 0 and safe_gt_counterfactual(samples[run_start - 1]) and (
            samples[run_start].time_s - samples[run_start - 1].time_s <= MAX_CONTINUITY_GAP_S
        ):
            run_start -= 1
        for item in range(run_start, run_end + 1):
            durations[item] = samples[run_end].time_s - samples[item].time_s
        index = run_start - 1
    return durations


def bin_index(value: float, width: float) -> int:
    return int(math.floor(value / width + 1.0e-12))


def match_key(sample: Sample) -> tuple[int, int, int, str] | None:
    accel = vector_norm(sample.deck_ax_mps2, sample.deck_ay_mps2)
    if accel is None:
        return None
    return (
        bin_index(sample.gt_error_m, MATCH_ERROR_BIN_M),
        bin_index(sample.gt_speed_mps, MATCH_SPEED_BIN_MPS),
        bin_index(accel, MATCH_ACCEL_BIN_MPS2),
        physical_phase(sample),
    )


def metric_value(sample: Sample, key: str) -> float | None:
    value = derived_metrics(sample).get(key)
    if isinstance(value, bool) or value is None:
        return float(value) if isinstance(value, bool) else None
    return float(value)


def matched_comparison(
    episodes: Sequence[tuple[Path, list[Sample], list[dict[str, Any]]]]
) -> dict[str, Any]:
    metric_keys = [
        "relative_accel_along_vrel_mps2",
        "uav_accel_along_vrel_mps2",
        "deck_accel_along_vrel_mps2",
        "mpc_accel_along_vrel_mps2",
        "accel_ff_along_vrel_mps2",
        "effective_velocity_target_minus_deck_along_vrel_mps",
        "position_loop_velocity_along_vrel_mps",
        "velocity_ff_along_vrel_mps",
        "candidate_target_delta_m",
        "estimated_speed_minus_gt_mps",
        "position_velocity_direction_cosine",
        "estimated_vrel_direction_cosine_to_gt",
        "estimated_vrel_along_gt_mps",
        "estimated_vrel_vector_error_mps",
        "estimated_deck_velocity_error_mps",
        "estimated_deck_velocity_error_along_vrel_mps",
        "estimated_deck_velocity_error_along_deck_accel_mps",
        "equivalent_estimator_velocity_lag_s",
        "px4_uav_velocity_error_mps",
        "px4_uav_velocity_error_along_vrel_mps",
        "mpc_accel_along_position_error_mps2",
        "prediction_age_s",
        "increment_binding",
        "acceleration_binding",
    ]
    per_scenario: dict[str, Any] = {}
    for scenario in ("combined", "rigid"):
        break_rows: dict[str, list[float]] = defaultdict(list)
        stable_rows: dict[str, list[float]] = defaultdict(list)
        episode_differences: dict[str, dict[str, float]] = defaultdict(dict)
        matched_breaks = 0
        total_breaks = 0
        stable_sample_count = 0
        for bag, samples, true_streaks in episodes:
            if scenario_name(bag) != scenario:
                continue
            future = future_safe_duration(samples)
            candidates_by_key: dict[tuple[int, int, int, str], list[int]] = defaultdict(list)
            for index, sample in enumerate(samples):
                key = match_key(sample)
                if key is None or not safe_gt_counterfactual(sample) or future[index] < MATCH_FUTURE_SAFE_S:
                    continue
                candidates_by_key[key].append(index)
            episode_break: dict[str, list[float]] = defaultdict(list)
            episode_stable: dict[str, list[float]] = defaultdict(list)
            for streak in true_streaks:
                if float(streak["duration_s"]) < 0.20:
                    continue
                breaker = samples[int(streak["break_index"])]
                if gt_counterfactual_break_reason(breaker) not in ("relative_speed", "position_and_speed"):
                    continue
                total_breaks += 1
                end_index = int(streak["end_index"])
                end_sample = samples[end_index]
                key = match_key(end_sample)
                if key is None:
                    continue
                candidates = [
                    index for index in candidates_by_key.get(key, [])
                    if abs(samples[index].time_s - breaker.time_s) > 1.0
                ]
                if not candidates:
                    continue
                matched_breaks += 1
                for metric in metric_keys:
                    value = metric_value(end_sample, metric)
                    if value is not None:
                        break_rows[metric].append(value)
                        episode_break[metric].append(value)
                    values = [metric_value(samples[index], metric) for index in candidates]
                    clean = [value for value in values if value is not None]
                    if clean:
                        stable_mean = sum(clean) / len(clean)
                        stable_rows[metric].append(stable_mean)
                        episode_stable[metric].append(stable_mean)
                stable_sample_count += len(candidates)
            for metric in metric_keys:
                break_mean = mean(episode_break[metric])
                stable_mean = mean(episode_stable[metric])
                if break_mean is not None and stable_mean is not None:
                    episode_differences[episode_name(bag)][metric] = break_mean - stable_mean

        metrics: dict[str, Any] = {}
        for metric in metric_keys:
            breaks = break_rows[metric]
            stable = stable_rows[metric]
            signs = [
                values[metric] for values in episode_differences.values()
                if metric in values and abs(values[metric]) > 1.0e-12
            ]
            metrics[metric] = {
                "break": summary(breaks),
                "matched_stable": summary(stable),
                "break_minus_stable_mean": (
                    mean(breaks) - mean(stable)
                    if mean(breaks) is not None and mean(stable) is not None else None
                ),
                "cohen_d_break_vs_matched_stable": cohen_d(breaks, stable),
                "episode_positive_difference_count": sum(value > 0.0 for value in signs),
                "episode_negative_difference_count": sum(value < 0.0 for value in signs),
                "episode_nonzero_difference_count": len(signs),
            }
        per_scenario[scenario] = {
            "total_counterfactual_speed_breaks_ge_0p20s": total_breaks,
            "matched_counterfactual_speed_breaks": matched_breaks,
            "matched_break_fraction": matched_breaks / total_breaks if total_breaks else None,
            "stable_candidate_sample_reuses": stable_sample_count,
            "fixed_match_bins": {
                "horizontal_error_m": MATCH_ERROR_BIN_M,
                "relative_speed_mps": MATCH_SPEED_BIN_MPS,
                "deck_acceleration_mps2": MATCH_ACCEL_BIN_MPS2,
                "physical_phase": "exact",
                "minimum_following_counterfactual_safe_s": MATCH_FUTURE_SAFE_S,
            },
            "metrics": metrics,
            "episode_differences": episode_differences,
        }
    return per_scenario


def episode_summary(
    bag: Path, samples: Sequence[Sample], online_streaks: Sequence[dict[str, Any]],
    counterfactual_streaks: Sequence[dict[str, Any]],
    physical_streaks: Sequence[dict[str, Any]], events: Sequence[dict[str, Any]],
) -> dict[str, Any]:
    def count_ge(streaks: Sequence[dict[str, Any]], threshold: float) -> int:
        return sum(float(streak["duration_s"]) >= threshold for streak in streaks)

    def longest(streaks: Sequence[dict[str, Any]]) -> float:
        return max((float(streak["duration_s"]) for streak in streaks), default=0.0)

    online_reasons = Counter()
    counterfactual_reasons = Counter()
    physical_reasons = Counter()
    for streak in online_streaks:
        online_reasons[online_break_reason(samples[int(streak["break_index"])].reject_mask)] += 1
    for streak in counterfactual_streaks:
        counterfactual_reasons[
            gt_counterfactual_break_reason(samples[int(streak["break_index"])])
        ] += 1
    for streak in physical_streaks:
        physical_reasons[
            horizontal_envelope_break_reason(samples[int(streak["break_index"])])
        ] += 1

    speed_false_rejects = sum(
        bool(sample.reject_mask & RELATIVE_SPEED_BIT) and sample.gt_speed_mps <= ENTER_RELATIVE_SPEED_MPS
        for sample in samples
    )
    position_false_rejects = sum(
        bool(sample.reject_mask & HORIZONTAL_ERROR_BIT) and sample.gt_error_m <= ENTER_HORIZONTAL_ERROR_M
        for sample in samples
    )
    acceleration_bind = [float(sample.acceleration_binding) for sample in samples if sample.acceleration_binding is not None]
    increment_bind = [float(sample.increment_binding) for sample in samples if sample.increment_binding is not None]
    est_speed_bias = [
        sample.est_speed_mps - sample.gt_speed_mps for sample in samples if sample.est_speed_mps is not None
    ]
    candidate_deltas = [
        float(value) for sample in samples
        if (value := derived_metrics(sample)["candidate_target_delta_m"]) is not None
    ]
    prediction_ages = [sample.prediction_age_s for sample in samples if sample.prediction_age_s is not None]
    return {
        "bag": str(bag),
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        "wait_sample_count": len(samples),
        "online_zero_reject_streak_count": len(online_streaks),
        "online_zero_reject_streak_count_ge_0p20s": count_ge(online_streaks, 0.20),
        "online_zero_reject_streak_count_ge_0p40s": count_ge(online_streaks, 0.40),
        "online_zero_reject_longest_s": longest(online_streaks),
        "online_break_reasons": dict(online_reasons),
        "gt_counterfactual_readiness_streak_count": len(counterfactual_streaks),
        "gt_counterfactual_readiness_streak_count_ge_0p20s": count_ge(counterfactual_streaks, 0.20),
        "gt_counterfactual_readiness_streak_count_ge_0p40s": count_ge(counterfactual_streaks, 0.40),
        "gt_counterfactual_readiness_longest_s": longest(counterfactual_streaks),
        "gt_counterfactual_break_reasons": dict(counterfactual_reasons),
        "gt_horizontal_envelope_streak_count": len(physical_streaks),
        "gt_horizontal_envelope_streak_count_ge_0p20s": count_ge(physical_streaks, 0.20),
        "gt_horizontal_envelope_streak_count_ge_0p40s": count_ge(physical_streaks, 0.40),
        "gt_horizontal_envelope_longest_s": longest(physical_streaks),
        "gt_horizontal_envelope_break_reasons": dict(physical_reasons),
        "online_relative_speed_false_reject_samples": speed_false_rejects,
        "online_horizontal_error_false_reject_samples": position_false_rejects,
        "estimated_speed_minus_gt_mps": summary(est_speed_bias),
        "candidate_to_actual_target_delta_m": summary(candidate_deltas),
        "prediction_age_s": summary([float(value) for value in prediction_ages]),
        "acceleration_binding_fraction": mean(acceleration_bind),
        "increment_binding_fraction": mean(increment_bind),
        "event_count_ge_0p20s": len(events),
    }


def analyze(bags: Sequence[Path]) -> tuple[dict[str, Any], str]:
    episode_payloads: list[dict[str, Any]] = []
    event_payloads: list[dict[str, Any]] = []
    episode_internal: list[tuple[Path, list[Sample], list[dict[str, Any]]]] = []
    for bag in bags:
        samples = build_samples(bag)
        online_streaks = streaks_from_predicate(samples, lambda sample: sample.reject_mask == 0)
        counterfactual_streaks = streaks_from_predicate(samples, safe_gt_counterfactual)
        physical_streaks = streaks_from_predicate(samples, safe_horizontal_envelope)
        events: list[dict[str, Any]] = []
        for streak in online_streaks:
            if float(streak["duration_s"]) >= 0.20:
                events.append(event_record(samples, streak, "online_zero_reject", bag))
        for streak in counterfactual_streaks:
            if float(streak["duration_s"]) >= 0.20:
                events.append(event_record(samples, streak, "gt_counterfactual_readiness", bag))
        for streak in physical_streaks:
            if float(streak["duration_s"]) >= 0.40:
                events.append(event_record(samples, streak, "gt_horizontal_envelope", bag))
        episode_payloads.append(episode_summary(
            bag, samples, online_streaks, counterfactual_streaks, physical_streaks, events
        ))
        event_payloads.extend(events)
        episode_internal.append((bag, samples, counterfactual_streaks))

    matched = matched_comparison(episode_internal)
    scenario_consistency: dict[str, Any] = {}
    for scenario in ("combined", "rigid"):
        rows = [item for item in episode_payloads if item["scenario"] == scenario]
        scenario_consistency[scenario] = {
            "episode_count": len(rows),
            "episodes_with_gt_counterfactual_readiness_ge_0p20s": sum(
                int(row["gt_counterfactual_readiness_streak_count_ge_0p20s"]) > 0 for row in rows
            ),
            "episodes_with_gt_counterfactual_readiness_ge_0p40s": sum(
                int(row["gt_counterfactual_readiness_streak_count_ge_0p40s"]) > 0 for row in rows
            ),
            "episodes_with_online_zero_reject_ge_0p20s": sum(
                int(row["online_zero_reject_streak_count_ge_0p20s"]) > 0 for row in rows
            ),
            "longest_gt_counterfactual_readiness_s": max(
                (float(row["gt_counterfactual_readiness_longest_s"]) for row in rows), default=0.0
            ),
            "longest_gt_horizontal_envelope_s": max(
                (float(row["gt_horizontal_envelope_longest_s"]) for row in rows), default=0.0
            ),
        }

    result = {
        "schema_version": 2,
        "ground_truth_usage": "offline physical scoring/decomposition only; never controller input",
        "readiness_semantics": (
            "formal GT counterfactual replaces only horizontal-error/relative-speed reject bits; "
            "all other online Landing Window reject bits remain unchanged"
        ),
        "timing_basis": "rosbag receipt time; physical UAV velocity uses simulation-header finite difference in dynamic_physical_truth",
        "frozen_thresholds": {
            "horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "required_dwell_s": REQUIRED_DWELL_S,
        },
        "event_window_s": {"before": EVENT_PRE_S, "after": EVENT_POST_S},
        "episodes": episode_payloads,
        "scenario_consistency": scenario_consistency,
        "matched_near_ready_comparison": matched,
        "events_ge_0p20s": event_payloads,
    }

    csv_buffer = io.StringIO()
    fieldnames = [
        "scenario", "episode", "source", "duration_s", "break_reason",
        "false_online_speed_reject", "false_online_position_reject", "end_physical_phase",
        "end_gt_horizontal_error_m", "end_gt_relative_speed_mps",
        "relative_accel_along_vrel_mps2", "deck_accel_along_vrel_mps2",
        "uav_accel_along_vrel_mps2", "mpc_accel_along_vrel_mps2",
        "accel_ff_along_vrel_mps2", "effective_velocity_target_minus_deck_along_vrel_mps",
        "position_loop_velocity_along_vrel_mps", "velocity_ff_along_vrel_mps",
        "candidate_target_delta_m", "estimated_speed_minus_gt_mps",
        "position_velocity_direction_cosine", "estimated_vrel_direction_cosine_to_gt",
        "estimated_vrel_along_gt_mps", "estimated_vrel_vector_error_mps",
        "estimated_deck_velocity_error_mps", "estimated_deck_velocity_error_along_vrel_mps",
        "estimated_deck_velocity_error_along_deck_accel_mps",
        "equivalent_estimator_velocity_lag_s",
        "px4_uav_velocity_error_mps", "px4_uav_velocity_error_along_vrel_mps",
        "mpc_accel_along_position_error_mps2", "prediction_age_s",
        "acceleration_binding", "increment_binding",
    ]
    writer = csv.DictWriter(csv_buffer, fieldnames=fieldnames)
    writer.writeheader()
    for event in event_payloads:
        writer.writerow({name: event.get(name) for name in fieldnames})
    return result, csv_buffer.getvalue()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--format", choices=("json", "csv"), default="json")
    parser.add_argument("--compact", action="store_true")
    args = parser.parse_args()
    result, csv_payload = analyze(args.bags)
    if args.format == "csv":
        print(csv_payload, end="")
    else:
        print(json.dumps(
            result,
            indent=None if args.compact else 2,
            separators=(",", ":") if args.compact else None,
            ensure_ascii=False,
            allow_nan=False,
        ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
