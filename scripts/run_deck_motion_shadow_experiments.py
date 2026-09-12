#!/usr/bin/env python3
"""顺序运行冻结的 4 场景 × 3 seed 甲板 6-DoF shadow SITL 矩阵。"""

from __future__ import annotations

import argparse
import json
import queue
import shutil
import subprocess
import sys
import time
from pathlib import Path

from evaluate_deck_motion_shadow import evaluate
from evaluate_dynamic_landing_window_truth_gate import evaluate_episode as evaluate_dynamic_truth_gate
from run_single_experiment import (
    RosStateMonitor,
    cleanup_stale_processes,
    stale_processes,
    terminate_process_group,
)

SCENARIOS = ("static", "rollpitch", "combined", "rigid_body_motion")
SEEDS = (1, 2, 3)
UINT32_MAX = 2**32 - 1
TRACKING_MODES = (
    "PREDICTED_POSITION_VELOCITY_FF",
    "PREDICTION_INFORMED_REFERENCE_FF",
    "RELATIVE_MPC",
    "RELATIVE_MPC_ACCELERATION_ONLY_XY",
    "PREDICTION_INFORMED_REFERENCE_MPC",
    "GNSS_VISUAL_RELATIVE_VELOCITY",
)


def parse_uint32_seed(value: str) -> int:
    """Parse a deterministic simulator seed without restricting formal namespaces."""

    try:
        seed = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("seed must be an integer") from error
    if seed < 0 or seed > UINT32_MAX:
        raise argparse.ArgumentTypeError("seed must fit in uint32")
    return seed


def episode_id(scenario: str, seed: int, suffix: str | None = None) -> str:
    base = f"{scenario}_s{seed}"
    return f"{base}_{suffix}" if suffix else base


def git_provenance(workspace: Path) -> tuple[str, bool]:
    commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=workspace, text=True
    ).strip()
    dirty = bool(
        subprocess.check_output(
            ["git", "status", "--porcelain"], cwd=workspace, text=True
        ).strip()
    )
    return commit, dirty


def start_command(
    workspace: Path,
    scenario: str,
    seed: int,
    bag: Path,
    environment: str = "legacy",
    tracking_mode: str = "PREDICTED_POSITION_VELOCITY_FF",
    gnss_profile: str = "ideal",
    velocity_ff_gain: float | None = None,
    gnss_visual_position_gain: float | None = None,
    gnss_capture_damping_enabled: bool = False,
    prediction_reference_lookahead_s: float | None = None,
    relative_mpc_horizon_steps: int | None = None,
    relative_mpc_accel_increment_mps2: float | None = None,
    relative_mpc_position_weight_scale: float | None = None,
    relative_mpc_velocity_weight_scale: float | None = None,
    relative_mpc_accel_ff_scale: float | None = None,
    relative_mpc_deck_accel_disturbance_scale: float | None = None,
    px4_mpc_xy_vel_p_acc: float | None = None,
    relative_mpc_use_deck_accel_disturbance: bool = True,
    rate_equivalent_40hz: bool = False,
    fixed_lag_innovation_mpc_shadow_enabled: bool = False,
    fixed_lag_innovation_mpc_control_authority_enabled: bool = False,
    record_camera_debug: bool = False,
    record_uav_gt_velocity: bool = False,
) -> list[str]:
    if environment not in {"legacy", "marine"}:
        raise ValueError(f"unsupported environment: {environment}")
    if tracking_mode not in TRACKING_MODES:
        raise ValueError(f"unsupported tracking mode: {tracking_mode}")
    if gnss_profile not in {"ideal", "noisy"}:
        raise ValueError(f"unsupported GNSS profile: {gnss_profile}")
    command = [
        str(workspace / "scripts" / "start_sitl.sh"),
        "--environment", environment,
        "--scenario", scenario,
        "--seed", str(seed),
        "--headless",
        "--auto-confirm-controller",
        "--gnss-profile", gnss_profile,
        "--tracking-mode", tracking_mode,
        "--rendezvous-altitude", "7.0",
        "--bag-output", str(bag),
        "--record",
    ]
    if fixed_lag_innovation_mpc_shadow_enabled:
        command.append("--enable-fixed-lag-innovation-mpc-shadow")
    if fixed_lag_innovation_mpc_control_authority_enabled:
        command.append("--enable-fixed-lag-innovation-mpc-control-authority")
    if record_camera_debug:
        command.append("--record-camera-debug")
    if record_uav_gt_velocity:
        command.append("--record-uav-gt-velocity")
    if rate_equivalent_40hz:
        command.extend([
            "--control-rate-hz", "40.0",
            "--relative-mpc-sample-period", "0.025",
            "--relative-mpc-horizon-steps", "40",
            "--relative-mpc-accel-increment", "0.125",
        ])
    if velocity_ff_gain is not None:
        command.extend(["--velocity-ff-gain", str(velocity_ff_gain)])
    if gnss_visual_position_gain is not None:
        command.extend(["--gnss-visual-position-gain", str(gnss_visual_position_gain)])
    if gnss_capture_damping_enabled:
        command.append("--enable-gnss-capture-damping")
    if prediction_reference_lookahead_s is not None:
        command.extend([
            "--prediction-reference-lookahead",
            str(prediction_reference_lookahead_s),
        ])
    if relative_mpc_horizon_steps is not None:
        command.extend(["--relative-mpc-horizon-steps", str(relative_mpc_horizon_steps)])
    if relative_mpc_accel_increment_mps2 is not None:
        command.extend([
            "--relative-mpc-accel-increment",
            str(relative_mpc_accel_increment_mps2),
        ])
    if relative_mpc_position_weight_scale is not None:
        command.extend([
            "--relative-mpc-position-weight-scale",
            str(relative_mpc_position_weight_scale),
        ])
    if relative_mpc_velocity_weight_scale is not None:
        command.extend([
            "--relative-mpc-velocity-weight-scale",
            str(relative_mpc_velocity_weight_scale),
        ])
    if relative_mpc_accel_ff_scale is not None:
        command.extend([
            "--relative-mpc-accel-ff-scale",
            str(relative_mpc_accel_ff_scale),
        ])
    if relative_mpc_deck_accel_disturbance_scale is not None:
        command.extend([
            "--relative-mpc-deck-accel-disturbance-scale",
            str(relative_mpc_deck_accel_disturbance_scale),
        ])
    if px4_mpc_xy_vel_p_acc is not None:
        command.extend([
            "--px4-mpc-xy-vel-p-acc",
            str(px4_mpc_xy_vel_p_acc),
        ])
    if not relative_mpc_use_deck_accel_disturbance:
        command.append("--disable-relative-mpc-deck-accel-disturbance")
    return command


def run_episode(
    workspace: Path,
    output: Path,
    scenario: str,
    seed: int,
    environment: str,
    tracking_mode: str,
    gnss_profile: str,
    velocity_ff_gain: float | None,
    gnss_visual_position_gain: float | None,
    gnss_capture_damping_enabled: bool,
    prediction_reference_lookahead_s: float | None,
    relative_mpc_horizon_steps: int | None,
    relative_mpc_accel_increment_mps2: float | None,
    relative_mpc_position_weight_scale: float | None,
    relative_mpc_velocity_weight_scale: float | None,
    relative_mpc_accel_ff_scale: float | None,
    relative_mpc_deck_accel_disturbance_scale: float | None,
    px4_mpc_xy_vel_p_acc: float | None,
    relative_mpc_use_deck_accel_disturbance: bool,
    rate_equivalent_40hz: bool,
    fixed_lag_innovation_mpc_shadow_enabled: bool,
    fixed_lag_innovation_mpc_control_authority_enabled: bool,
    record_camera_debug: bool,
    record_uav_gt_velocity: bool,
    episode_suffix: str | None,
    git_commit: str,
    git_dirty: bool,
    startup_timeout_s: float,
    record_duration_s: float,
) -> dict[str, object]:
    current_episode_id = episode_id(scenario, seed, episode_suffix)
    episode_dir = output / current_episode_id
    if episode_dir.exists():
        raise FileExistsError(f"episode already exists: {episode_dir}")
    episode_dir.mkdir(parents=True)
    scenario_file = {
        "static": "static.yaml",
        "rollpitch": "roll_pitch.yaml",
        "combined": "combined.yaml",
        "rigid_body_motion": "rigid_body_motion.yaml",
    }[scenario]
    shutil.copyfile(
        workspace / "src" / "aruco_precision_landing_cpp" / "config" / "px4_aruco_landing.yaml",
        episode_dir / "controller_config.yaml",
    )
    shutil.copyfile(
        workspace / "src" / "moving_deck_sim" / "config" / scenario_file,
        episode_dir / "scenario_config.yaml",
    )
    if environment == "marine":
        shutil.copyfile(
            workspace / "src" / "aruco_detector" / "config"
            / "aruco_detector_marine.yaml",
            episode_dir / "detector_config.yaml",
        )
    bag = episode_dir / "bag"
    command = start_command(
        workspace,
        scenario,
        seed,
        bag,
        environment,
        tracking_mode,
        gnss_profile,
        velocity_ff_gain,
        gnss_visual_position_gain,
        gnss_capture_damping_enabled,
        prediction_reference_lookahead_s,
        relative_mpc_horizon_steps,
        relative_mpc_accel_increment_mps2,
        relative_mpc_position_weight_scale,
        relative_mpc_velocity_weight_scale,
        relative_mpc_accel_ff_scale,
        relative_mpc_deck_accel_disturbance_scale,
        px4_mpc_xy_vel_p_acc,
        relative_mpc_use_deck_accel_disturbance,
        rate_equivalent_40hz,
        fixed_lag_innovation_mpc_shadow_enabled,
        fixed_lag_innovation_mpc_control_authority_enabled,
        record_camera_debug,
        record_uav_gt_velocity,
    )
    manifest: dict[str, object] = {
        "episode_id": current_episode_id,
        "scenario": scenario,
        "seed": seed,
        "environment": environment,
        "tracking_mode": tracking_mode,
        "gnss_profile": gnss_profile,
        "velocity_ff_gain": velocity_ff_gain,
        "gnss_visual_position_gain": gnss_visual_position_gain,
        "gnss_capture_damping_enabled": gnss_capture_damping_enabled,
        "prediction_reference_lookahead_s": prediction_reference_lookahead_s,
        "relative_mpc_horizon_steps": relative_mpc_horizon_steps,
        "relative_mpc_accel_increment_mps2": relative_mpc_accel_increment_mps2,
        "relative_mpc_position_weight_scale": relative_mpc_position_weight_scale,
        "relative_mpc_velocity_weight_scale": relative_mpc_velocity_weight_scale,
        "relative_mpc_accel_ff_scale": relative_mpc_accel_ff_scale,
        "relative_mpc_deck_accel_disturbance_scale": relative_mpc_deck_accel_disturbance_scale,
        "px4_mpc_xy_vel_p_acc": px4_mpc_xy_vel_p_acc,
        "relative_mpc_use_deck_accel_disturbance": relative_mpc_use_deck_accel_disturbance,
        "rate_equivalent_40hz": rate_equivalent_40hz,
        "fixed_lag_innovation_mpc_shadow_enabled": fixed_lag_innovation_mpc_shadow_enabled,
        "fixed_lag_innovation_mpc_control_authority_enabled": fixed_lag_innovation_mpc_control_authority_enabled,
        "record_camera_debug": record_camera_debug,
        "record_uav_gt_velocity": record_uav_gt_velocity,
        "git_commit": git_commit,
        "git_dirty": git_dirty,
        "command": command,
        "success": False,
    }
    events: queue.Queue[tuple[str, str]] = queue.Queue()
    with (episode_dir / "run.log").open("w", encoding="utf-8") as log:
        monitor = RosStateMonitor(events, log)
        monitor.start()
        process = subprocess.Popen(
            command,
            cwd=workspace,
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        tracking_start: float | None = None
        deadline = time.monotonic() + startup_timeout_s
        failure = ""
        try:
            while True:
                now = time.monotonic()
                if process.poll() is not None:
                    failure = f"SITL exited with status {process.returncode}"
                    break
                if tracking_start is None and now > deadline:
                    failure = "startup timeout before safe-altitude tracking"
                    break
                try:
                    kind, value = events.get(timeout=0.2)
                except queue.Empty:
                    kind, value = "", ""
                if kind == "monitor_error":
                    failure = value
                    break
                if kind == "state":
                    if value in {"DESCEND", "TEST_HEIGHT_HOLD", "FINAL_DESCENT", "TOUCHDOWN_CANDIDATE_HOLD", "TOUCHDOWN_HOLD"}:
                        failure = f"unsafe state entered: {value}"
                        break
                    if value == "ABORT":
                        failure = "controller entered ABORT"
                        break
                    if value in {"TRACK_TARGET", "WAIT_LANDING_WINDOW"} and tracking_start is None:
                        tracking_start = now
                if tracking_start is not None and now - tracking_start >= record_duration_s:
                    break
        finally:
            terminate_process_group(process)
            monitor.stop()

    residuals = cleanup_stale_processes()
    if residuals:
        failure = failure or "residual SITL processes remain"
        manifest["residual_processes"] = residuals
    if failure:
        manifest["failure"] = failure
        if failure.startswith("unsafe state entered"):
            manifest["safety_passed"] = False
    elif not bag.exists():
        manifest["failure"] = "rosbag was not created"
    else:
        try:
            evaluation = evaluate(bag, planar_board=environment == "marine")
            (episode_dir / "evaluation.json").write_text(
                json.dumps(evaluation, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                encoding="utf-8",
            )
            if environment == "legacy":
                manifest["evaluation_passed"] = evaluation["passed"]
                manifest["success"] = bool(evaluation["passed"])
                if not evaluation["passed"]:
                    manifest["failure"] = "one or more frozen hard gates failed"
            else:
                metrics = evaluation["planar_board_metrics"]
                manifest["shadow_full_hard_gates_passed"] = evaluation["passed"]
                manifest["safety_passed"] = evaluation["safety_passed"]
                manifest["planar_board_passed"] = evaluation["planar_board_passed"]
                manifest["observed_multi_marker_counts"] = metrics[
                    "observed_multi_marker_counts"
                ]
                manifest["single_marker_frame_count"] = metrics[
                    "single_marker_frame_count"
                ]
                manifest["far_single_frame_count"] = metrics[
                    "far_single_frame_count"
                ]
                dynamic_truth_gate_passed = True
                if scenario in {"combined", "rigid_body_motion"}:
                    dynamic_truth_gate = evaluate_dynamic_truth_gate(bag)
                    (episode_dir / "dynamic_landing_window_truth_gate.json").write_text(
                        json.dumps(
                            dynamic_truth_gate, indent=2, ensure_ascii=False, allow_nan=False
                        ) + "\n",
                        encoding="utf-8",
                    )
                    dynamic_truth_gate_passed = bool(
                        dynamic_truth_gate["false_open_gate_passed"]
                    )
                    manifest["dynamic_landing_window_truth_gate"] = dynamic_truth_gate
                    manifest["dynamic_landing_window_truth_gate_passed"] = dynamic_truth_gate_passed
                manifest["evaluation_passed"] = bool(
                    evaluation["safety_passed"]
                    and evaluation["planar_board_passed"]
                    and dynamic_truth_gate_passed
                )
                manifest["success"] = manifest["evaluation_passed"]
                if not evaluation["safety_passed"]:
                    manifest["failure"] = "one or more safety gates failed"
                elif not dynamic_truth_gate_passed:
                    manifest["failure"] = "dynamic Landing Window Ground-Truth false-open gate failed"
                elif not evaluation["planar_board_passed"]:
                    manifest["failure"] = "one or more planar-board gates failed"
        except Exception as error:  # noqa: BLE001 - persist evaluator failures per seed
            manifest["failure"] = f"evaluation error: {error!r}"
    (episode_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--environment", choices=("legacy", "marine"), default="legacy")
    parser.add_argument(
        "--tracking-mode", choices=TRACKING_MODES,
        default="PREDICTED_POSITION_VELOCITY_FF",
    )
    parser.add_argument(
        "--gnss-profile", choices=("ideal", "noisy"), default="ideal",
        help="deck GNSS sensor profile; default ideal preserves historical runs",
    )
    parser.add_argument(
        "--rate-equivalent-40hz", action="store_true",
        help="run the pre-registered 40 Hz rate-equivalent MPC discretization (0.025 s, 40 steps, 0.125 m/s^2 per-cycle increment)",
    )
    parser.add_argument(
        "--enable-fixed-lag-innovation-mpc-shadow", action="store_true",
        help="enable the default-off fixed-lag innovation Relative-MPC production shadow",
    )
    parser.add_argument(
        "--enable-fixed-lag-innovation-mpc-control-authority", action="store_true",
        help="enable fixed-lag innovation Relative-MPC safe-altitude control authority",
    )
    parser.add_argument(
        "--record-camera-debug", action="store_true",
        help="record raw camera image, camera_info, and ArUco debug image via the existing start_sitl switch",
    )
    parser.add_argument(
        "--record-uav-gt-velocity", action="store_true",
        help="record simulator-native UAV Ground-Truth odometry for offline validation only",
    )
    parser.add_argument(
        "--episode-suffix", choices=("baseline", "shadow", "control"), default=None,
        help="append a frozen validation suffix to each scenario/seed episode directory",
    )
    parser.add_argument(
        "--require-clean-git", action="store_true",
        help="refuse formal execution when the workspace has uncommitted changes",
    )
    parser.add_argument(
        "--velocity-ff-gain", type=float, default=None,
        help="optional single-variable deck velocity-feedforward gain override",
    )
    parser.add_argument(
        "--gnss-visual-position-gain", type=float, default=None,
        help="optional outer position-error gain for GNSS_VISUAL_RELATIVE_VELOCITY",
    )
    parser.add_argument(
        "--enable-gnss-capture-damping", action="store_true",
        help="enable frozen GNSS-assisted capture damping for PREDICTION_INFORMED_REFERENCE_MPC",
    )
    parser.add_argument(
        "--prediction-reference-lookahead", type=float, default=None,
        help="optional prediction-informed horizontal reference lookahead; max frozen trusted horizon is 0.55 s",
    )
    parser.add_argument(
        "--relative-mpc-horizon-steps", type=int, default=None,
        help="optional Relative MPC horizon step override; sample period is unchanged unless separately requested",
    )
    parser.add_argument(
        "--relative-mpc-accel-increment", type=float, default=None,
        help="optional single-variable Relative MPC acceleration-increment override",
    )
    parser.add_argument(
        "--relative-mpc-position-weight-scale", type=float, default=None,
        help="optional single-variable scale for Relative MPC position-state weights",
    )
    parser.add_argument(
        "--relative-mpc-velocity-weight-scale", type=float, default=None,
        help="optional single-variable scale for Relative MPC velocity-state weights",
    )
    parser.add_argument(
        "--relative-mpc-accel-ff-scale", type=float, default=None,
        help="optional scale applied only to Relative MPC acceleration feedforward sent to PX4",
    )
    parser.add_argument(
        "--relative-mpc-deck-accel-disturbance-scale", type=float, default=None,
        help="optional scale for estimated deck acceleration entering Relative MPC; frozen candidate range 0.25..1.0",
    )
    parser.add_argument(
        "--px4-mpc-xy-vel-p-acc", type=float, default=None,
        help="temporary verified PX4 MPC_XY_VEL_P_ACC SITL override; official range 1.2..5.0",
    )
    parser.add_argument(
        "--disable-relative-mpc-deck-accel-disturbance", action="store_true",
        help="disable estimated deck-acceleration disturbance inside Relative MPC",
    )
    parser.add_argument(
        "--scenarios", nargs="+", choices=SCENARIOS, default=list(SCENARIOS),
        help="run only the selected frozen scenarios; default is the full four-scenario matrix",
    )
    parser.add_argument(
        "--seeds", nargs="+", type=parse_uint32_seed, default=list(SEEDS),
        help=(
            "run selected deterministic uint32 seeds; default remains historical 1 2 3; "
            "Phase-B formal 30000+/40000+ namespaces are passed through unchanged"
        ),
    )
    parser.add_argument("--startup-timeout", type=float, default=180.0)
    parser.add_argument("--record-duration", type=float, default=30.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument(
        "--workspace", type=Path, default=Path(__file__).resolve().parent.parent
    )
    args = parser.parse_args()
    if args.startup_timeout <= 0.0 or args.record_duration <= 0.0:
        parser.error("timeouts must be positive")
    if args.velocity_ff_gain is not None and not (0.0 <= args.velocity_ff_gain <= 5.0):
        parser.error("--velocity-ff-gain must satisfy 0 <= value <= 5.0")
    if args.gnss_visual_position_gain is not None and not (
        0.0 <= args.gnss_visual_position_gain <= 5.0
    ):
        parser.error("--gnss-visual-position-gain must satisfy 0 <= value <= 5.0")
    if args.prediction_reference_lookahead is not None and not (
        0.0 < args.prediction_reference_lookahead <= 0.55
    ):
        parser.error("--prediction-reference-lookahead must satisfy 0 < value <= 0.55")
    if args.relative_mpc_accel_increment is not None and not (
        0.0 < args.relative_mpc_accel_increment <= 1.5
    ):
        parser.error("--relative-mpc-accel-increment must satisfy 0 < value <= 1.5")
    if args.relative_mpc_position_weight_scale is not None and not (
        0.25 <= args.relative_mpc_position_weight_scale <= 8.0
    ):
        parser.error("--relative-mpc-position-weight-scale must satisfy 0.25 <= value <= 8.0")
    if args.relative_mpc_velocity_weight_scale is not None and not (
        0.25 <= args.relative_mpc_velocity_weight_scale <= 8.0
    ):
        parser.error("--relative-mpc-velocity-weight-scale must satisfy 0.25 <= value <= 8.0")
    if args.relative_mpc_accel_ff_scale is not None and not (
        0.0 <= args.relative_mpc_accel_ff_scale <= 1.0
    ):
        parser.error("--relative-mpc-accel-ff-scale must satisfy 0 <= value <= 1.0")
    if args.relative_mpc_deck_accel_disturbance_scale is not None and not (
        0.25 <= args.relative_mpc_deck_accel_disturbance_scale <= 1.0
    ):
        parser.error("--relative-mpc-deck-accel-disturbance-scale must satisfy 0.25 <= value <= 1.0")
    if args.px4_mpc_xy_vel_p_acc is not None and not (
        1.2 <= args.px4_mpc_xy_vel_p_acc <= 5.0
    ):
        parser.error("--px4-mpc-xy-vel-p-acc must satisfy official PX4 range 1.2 <= value <= 5.0")
    git_commit, git_dirty = git_provenance(args.workspace)
    if args.require_clean_git and git_dirty and not args.dry_run:
        parser.error("--require-clean-git refuses a dirty workspace")
    matrix = [
        {
            "scenario": scenario,
            "seed": seed,
            "episode_id": episode_id(scenario, seed, args.episode_suffix),
            "command": start_command(
                args.workspace,
                scenario,
                seed,
                args.output / episode_id(scenario, seed, args.episode_suffix) / "bag",
                args.environment,
                args.tracking_mode,
                args.gnss_profile,
                args.velocity_ff_gain,
                args.gnss_visual_position_gain,
                args.enable_gnss_capture_damping,
                args.prediction_reference_lookahead,
                args.relative_mpc_horizon_steps,
                args.relative_mpc_accel_increment,
                args.relative_mpc_position_weight_scale,
                args.relative_mpc_velocity_weight_scale,
                args.relative_mpc_accel_ff_scale,
                args.relative_mpc_deck_accel_disturbance_scale,
                args.px4_mpc_xy_vel_p_acc,
                not args.disable_relative_mpc_deck_accel_disturbance,
                args.rate_equivalent_40hz,
                args.enable_fixed_lag_innovation_mpc_shadow,
                args.enable_fixed_lag_innovation_mpc_control_authority,
                args.record_camera_debug,
                args.record_uav_gt_velocity,
            ),
        }
        for scenario in args.scenarios
        for seed in args.seeds
    ]
    if args.dry_run:
        dry_run: dict[str, object] = {
            "git_commit": git_commit,
            "git_dirty": git_dirty,
            "episodes": matrix,
        }
        if args.environment == "marine":
            dry_run.update({
                "environment": args.environment,
                "evaluation_mode": "planar_board",
            })
        print(json.dumps(dry_run, indent=2, ensure_ascii=False))
        return 0
    if stale_processes():
        raise RuntimeError("refusing to start while matching PX4/Gazebo/landing processes exist")
    args.output.mkdir(parents=True, exist_ok=args.episode_suffix is not None)
    results = []
    for item in matrix:
        result = run_episode(
            args.workspace,
            args.output,
            item["scenario"],
            item["seed"],
            args.environment,
            args.tracking_mode,
            args.gnss_profile,
            args.velocity_ff_gain,
            args.gnss_visual_position_gain,
            args.enable_gnss_capture_damping,
            args.prediction_reference_lookahead,
            args.relative_mpc_horizon_steps,
            args.relative_mpc_accel_increment,
            args.relative_mpc_position_weight_scale,
            args.relative_mpc_velocity_weight_scale,
            args.relative_mpc_accel_ff_scale,
            args.relative_mpc_deck_accel_disturbance_scale,
            args.px4_mpc_xy_vel_p_acc,
            not args.disable_relative_mpc_deck_accel_disturbance,
            args.rate_equivalent_40hz,
            args.enable_fixed_lag_innovation_mpc_shadow,
            args.enable_fixed_lag_innovation_mpc_control_authority,
            args.record_camera_debug,
            args.record_uav_gt_velocity,
            args.episode_suffix,
            git_commit,
            git_dirty,
            args.startup_timeout,
            args.record_duration,
        )
        results.append(result)
        if args.environment == "marine" and result.get("safety_passed") is False:
            break
    aggregate = {
        "environment": args.environment,
        "tracking_mode": args.tracking_mode,
        "gnss_profile": args.gnss_profile,
        "velocity_ff_gain": args.velocity_ff_gain,
        "gnss_visual_position_gain": args.gnss_visual_position_gain,
        "gnss_capture_damping_enabled": args.enable_gnss_capture_damping,
        "prediction_reference_lookahead_s": args.prediction_reference_lookahead,
        "relative_mpc_horizon_steps": args.relative_mpc_horizon_steps,
        "relative_mpc_accel_increment_mps2": args.relative_mpc_accel_increment,
        "relative_mpc_position_weight_scale": args.relative_mpc_position_weight_scale,
        "relative_mpc_velocity_weight_scale": args.relative_mpc_velocity_weight_scale,
        "relative_mpc_accel_ff_scale": args.relative_mpc_accel_ff_scale,
        "relative_mpc_deck_accel_disturbance_scale": args.relative_mpc_deck_accel_disturbance_scale,
        "px4_mpc_xy_vel_p_acc": args.px4_mpc_xy_vel_p_acc,
        "relative_mpc_use_deck_accel_disturbance": not args.disable_relative_mpc_deck_accel_disturbance,
        "rate_equivalent_40hz": args.rate_equivalent_40hz,
        "fixed_lag_innovation_mpc_shadow_enabled": args.enable_fixed_lag_innovation_mpc_shadow,
        "fixed_lag_innovation_mpc_control_authority_enabled": args.enable_fixed_lag_innovation_mpc_control_authority,
        "record_camera_debug": args.record_camera_debug,
        "record_uav_gt_velocity": args.record_uav_gt_velocity,
        "episode_suffix": args.episode_suffix,
        "git_commit": git_commit,
        "git_dirty": git_dirty,
        "scenarios": list(args.scenarios),
        "seeds": list(args.seeds),
        "episodes": results,
    }
    if args.environment == "legacy":
        aggregate["passed"] = len(results) == len(matrix) and all(
            result["success"] for result in results
        )
    else:
        observed_multi_marker_counts = sorted({
            marker_count
            for result in results
            for marker_count in result.get("observed_multi_marker_counts", [])
        })
        single_marker_frame_count = sum(
            int(result.get("single_marker_frame_count", 0)) for result in results
        )
        far_single_frame_count = sum(
            int(result.get("far_single_frame_count", 0)) for result in results
        )
        dynamic_results = [
            result for result in results
            if result.get("scenario") in {"combined", "rigid_body_motion"}
        ]
        matrix_gates = {
            "all_requested_episodes_completed": len(results) == len(matrix),
            "all_episode_safety_gates_passed": (
                len(results) == len(matrix)
                and all(result.get("safety_passed") is True for result in results)
            ),
            "all_episode_planar_board_gates_passed": (
                len(results) == len(matrix)
                and all(result.get("planar_board_passed") is True for result in results)
            ),
            "observed_multi_marker_counts_2_3_4": (
                {2, 3, 4} <= set(observed_multi_marker_counts)
            ),
            "single_marker_frames_routed_to_far_single": (
                single_marker_frame_count == far_single_frame_count
            ),
            "all_dynamic_false_open_truth_gates_passed": all(
                result.get("dynamic_landing_window_truth_gate_passed") is True
                for result in dynamic_results
            ),
        }
        aggregate.update(
            {
                "safety_passed_count": sum(
                    result.get("safety_passed") is True for result in results
                ),
                "planar_board_passed_count": sum(
                    result.get("planar_board_passed") is True for result in results
                ),
                "shadow_full_hard_gates_passed_count": sum(
                    result.get("shadow_full_hard_gates_passed") is True
                    for result in results
                ),
                "matrix_planar_board_metrics": {
                    "observed_multi_marker_counts": observed_multi_marker_counts,
                    "single_marker_frame_count": single_marker_frame_count,
                    "far_single_frame_count": far_single_frame_count,
                },
                "matrix_planar_board_gates": matrix_gates,
                "full_shadow_passed": (
                    len(results) == len(matrix)
                    and all(
                        result.get("shadow_full_hard_gates_passed") is True
                        for result in results
                    )
                ),
                "passed": all(matrix_gates.values()),
            }
        )
    if args.episode_suffix:
        scenario_tag = "-".join(args.scenarios)
        seed_tag = "-".join(str(seed) for seed in args.seeds)
        manifest_name = f"manifest_{args.episode_suffix}_{scenario_tag}_s{seed_tag}.json"
    else:
        manifest_name = "manifest.json"
    (args.output / manifest_name).write_text(
        json.dumps(aggregate, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(aggregate, indent=2, ensure_ascii=False))
    return 0 if aggregate["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
