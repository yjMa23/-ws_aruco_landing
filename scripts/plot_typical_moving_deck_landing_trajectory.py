#!/usr/bin/env python3
"""从冻结 rosbag 自动选择典型水平匀速移动甲板触地回合并离线绘图。

本脚本只读取冻结实验结果，不启动 ROS 控制节点、PX4 SITL 或 Gazebo，也不修改
实验数据。`/simulation/deck/ground_truth` 仅用于离线评测/绘图和坐标对齐，绝不作为
控制器输入。
"""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Sequence

from evaluate_horizontal_tracking import (
    GeodeticPosition,
    TimedVector,
    finite_values,
    interpolate,
    world_enu_to_local_ned,
)


VEHICLE_ODOMETRY_TOPIC = "/fmu/out/vehicle_odometry"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
GROUND_TRUTH_TOPIC = "/simulation/deck/ground_truth"
TARGET_TOPIC = "/landing/target_pose"
TANGENTIAL_ERROR_TOPIC = "/landing/deck_plane/tangential_position_error"
RELATIVE_HEIGHT_TOPIC = "/landing/relative_height"
FINAL_PHASE_TOPIC = "/landing/final_descent_phase"
TOUCHDOWN_CONFIRMED_TOPIC = "/landing/touchdown_confirmed"
STATE_TOPIC = "/landing/state"

REQUIRED_TOPICS = {
    VEHICLE_ODOMETRY_TOPIC,
    LOCAL_POSITION_TOPIC,
    GROUND_TRUTH_TOPIC,
    TARGET_TOPIC,
    TANGENTIAL_ERROR_TOPIC,
    RELATIVE_HEIGHT_TOPIC,
    FINAL_PHASE_TOPIC,
    TOUCHDOWN_CONFIRMED_TOPIC,
    STATE_TOPIC,
}

EPISODE_PATTERN = re.compile(
    r".*_B0_constant02_touchdown_r(?P<run>\d+)_s(?P<seed>\d+)$"
)


@dataclass(frozen=True)
class Episode:
    path: Path
    evaluation_path: Path
    run_index: int
    seed: int
    horizontal_rmse_m: float


@dataclass(frozen=True)
class TimedText:
    time_s: float
    value: str


def load_ros_modules() -> tuple[Any, Any, Any, Any, Any]:
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        from rosbag2_py import ConverterOptions, StorageOptions
    except ImportError as error:
        raise RuntimeError(
            "ROS 2 Python modules are unavailable. Source /opt/ros/humble/setup.bash "
            "and this workspace install/setup.bash before running."
        ) from error
    return rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions


def find_successful_episodes(baseline_root: Path) -> list[Episode]:
    episodes: list[Episode] = []
    for evaluation_path in baseline_root.glob(
        "*_B0_constant02_touchdown_r*_s*/evaluation.json"
    ):
        match = EPISODE_PATTERN.fullmatch(evaluation_path.parent.name)
        if match is None:
            continue
        evaluation = json.loads(evaluation_path.read_text(encoding="utf-8"))
        if evaluation.get("positive_touchdown_passed") is not True:
            continue
        horizontal_rmse = evaluation.get("horizontal_error_rmse_m")
        if not isinstance(horizontal_rmse, (int, float)) or not math.isfinite(horizontal_rmse):
            raise RuntimeError(f"invalid horizontal_error_rmse_m: {evaluation_path}")
        episodes.append(
            Episode(
                path=evaluation_path.parent,
                evaluation_path=evaluation_path,
                run_index=int(match.group("run")),
                seed=int(match.group("seed")),
                horizontal_rmse_m=float(horizontal_rmse),
            )
        )
    episodes.sort(key=lambda episode: episode.run_index)
    if len(episodes) != 20:
        raise RuntimeError(
            f"expected 20 successful B0/constant02/touchdown episodes, found {len(episodes)}"
        )
    return episodes


def select_typical_episode(episodes: Sequence[Episode]) -> tuple[Episode, float]:
    median_rmse = statistics.median(episode.horizontal_rmse_m for episode in episodes)
    selected = min(
        episodes,
        key=lambda episode: (
            abs(episode.horizontal_rmse_m - median_rmse),
            episode.run_index,
        ),
    )
    return selected, float(median_rmse)


def first_text_time(samples: Sequence[TimedText], value: str) -> Optional[float]:
    return next((sample.time_s for sample in samples if sample.value == value), None)


def first_true_time(samples: Sequence[TimedVector]) -> Optional[float]:
    return next((sample.time_s for sample in samples if sample.values[0] > 0.5), None)


def uniform_downsample(samples: Sequence[TimedVector], maximum_points: int) -> list[TimedVector]:
    if len(samples) <= maximum_points:
        return list(samples)
    indices = [
        round(index * (len(samples) - 1) / (maximum_points - 1))
        for index in range(maximum_points)
    ]
    return [samples[index] for index in indices]


def deck_motion_basis(deck_ned: Sequence[TimedVector]) -> tuple[tuple[float, float], tuple[float, float]]:
    """由冻结 constant02 甲板真实位移确定纵向/横向水平基向量。"""
    delta_north = deck_ned[-1].values[0] - deck_ned[0].values[0]
    delta_east = deck_ned[-1].values[1] - deck_ned[0].values[1]
    norm = math.hypot(delta_north, delta_east)
    if norm <= 1.0e-6:
        raise RuntimeError("deck horizontal displacement is too small to define relative frame")
    longitudinal = (delta_north / norm, delta_east / norm)
    lateral = (-longitudinal[1], longitudinal[0])
    return longitudinal, lateral


def relative_position_in_deck_frame(
    vehicle_ned: Sequence[TimedVector],
    deck_ned: Sequence[TimedVector],
    time_s: float,
    longitudinal: tuple[float, float],
    lateral: tuple[float, float],
) -> Optional[tuple[float, float, float]]:
    vehicle = interpolate(vehicle_ned, time_s)
    deck = interpolate(deck_ned, time_s)
    if vehicle is None or deck is None:
        return None
    relative_north = vehicle[0] - deck[0]
    relative_east = vehicle[1] - deck[1]
    relative_longitudinal = (
        relative_north * longitudinal[0] + relative_east * longitudinal[1]
    )
    relative_lateral = relative_north * lateral[0] + relative_east * lateral[1]
    relative_height = deck[2] - vehicle[2]
    return relative_longitudinal, relative_lateral, relative_height


def load_episode_series(
    episode: Episode,
    world_origin: GeodeticPosition,
) -> dict[str, Any]:
    rosbag2_py, deserialize_message, get_message, storage_type, converter_type = (
        load_ros_modules()
    )
    bag_dir = episode.path / "bag"
    reader = rosbag2_py.SequentialReader()
    reader.open(
        storage_type(uri=str(bag_dir), storage_id="sqlite3"),
        converter_type(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    missing = REQUIRED_TOPICS - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing required topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in REQUIRED_TOPICS}

    vehicle_ned: list[TimedVector] = []
    local_references: list[tuple[float, tuple[float, float, float], bool, bool]] = []
    deck_world_enu: list[TimedVector] = []
    target_ned: list[TimedVector] = []
    tangential_error: list[TimedVector] = []
    relative_height: list[TimedVector] = []
    final_phase: list[TimedText] = []
    touchdown_confirmed: list[TimedVector] = []
    states: list[TimedText] = []

    pose_frame_ned = None
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == VEHICLE_ODOMETRY_TOPIC:
            if pose_frame_ned is None:
                pose_frame_ned = int(message.POSE_FRAME_NED)
            if int(message.pose_frame) != pose_frame_ned:
                raise RuntimeError(
                    f"VehicleOdometry pose_frame is not NED at t={time_s:.6f}: "
                    f"{message.pose_frame} != {pose_frame_ned}"
                )
            position = tuple(float(value) for value in message.position)
            if finite_values(position):
                vehicle_ned.append(TimedVector(time_s, position))
        elif topic == LOCAL_POSITION_TOPIC:
            reference = (float(message.ref_lat), float(message.ref_lon), float(message.ref_alt))
            local_references.append(
                (time_s, reference, bool(message.xy_global), bool(message.z_global))
            )
        elif topic == GROUND_TRUTH_TOPIC:
            position = message.pose.pose.position
            values = (float(position.x), float(position.y), float(position.z))
            if finite_values(values):
                deck_world_enu.append(TimedVector(time_s, values))
        elif topic == TARGET_TOPIC:
            position = message.pose.position
            values = (float(position.x), float(position.y), float(position.z))
            if finite_values(values):
                target_ned.append(TimedVector(time_s, values))
        elif topic == TANGENTIAL_ERROR_TOPIC:
            vector = message.vector
            values = (float(vector.x), float(vector.y), float(vector.z))
            if finite_values(values):
                tangential_error.append(TimedVector(time_s, values))
        elif topic == RELATIVE_HEIGHT_TOPIC:
            value = float(message.data)
            if math.isfinite(value):
                relative_height.append(TimedVector(time_s, (value,)))
        elif topic == FINAL_PHASE_TOPIC:
            final_phase.append(TimedText(time_s, str(message.data)))
        elif topic == TOUCHDOWN_CONFIRMED_TOPIC:
            touchdown_confirmed.append(
                TimedVector(time_s, (1.0 if bool(message.data) else 0.0,))
            )
        elif topic == STATE_TOPIC:
            states.append(TimedText(time_s, str(message.data)))

    if not vehicle_ned or not deck_world_enu or not tangential_error or not relative_height:
        raise RuntimeError("selected bag does not contain enough finite plotting data")

    track_start_s = first_text_time(states, "TRACK_TARGET")
    if track_start_s is None:
        first_target_s = target_ned[0].time_s if target_ned else math.inf
        track_start_s = max(vehicle_ned[0].time_s, first_target_s)
        time_zero_rule = (
            "fallback: first time with both finite VehicleOdometry and finite target_pose"
        )
    else:
        time_zero_rule = "first /landing/state == TRACK_TARGET (existing tracking evaluator contract)"

    local_reference = next(
        (
            reference
            for time_s, reference, xy_global, z_global in local_references
            if time_s >= track_start_s
            and xy_global
            and z_global
            and finite_values(reference)
        ),
        None,
    )
    if local_reference is None:
        raise RuntimeError("no valid PX4 local geodetic reference after tracking start")
    local_origin = GeodeticPosition(*local_reference)
    deck_ned = [
        TimedVector(
            sample.time_s,
            world_enu_to_local_ned(sample.values, world_origin, local_origin),
        )
        for sample in deck_world_enu
    ]

    descend_start_s = first_text_time(states, "DESCEND")
    final_descent_start_s = first_text_time(states, "FINAL_DESCENT")
    touchdown_s = first_true_time(touchdown_confirmed)
    if descend_start_s is None or final_descent_start_s is None or touchdown_s is None:
        raise RuntimeError(
            "selected episode is missing DESCEND, FINAL_DESCENT, or touchdown confirmation"
        )
    if not (track_start_s <= descend_start_s <= final_descent_start_s <= touchdown_s):
        raise RuntimeError("landing event order is inconsistent")

    plot_end_s = touchdown_s
    vehicle_window = [s for s in vehicle_ned if track_start_s <= s.time_s <= plot_end_s]
    deck_window = [s for s in deck_ned if track_start_s <= s.time_s <= plot_end_s]
    error_window = [s for s in tangential_error if track_start_s <= s.time_s <= plot_end_s]
    height_window = [s for s in relative_height if track_start_s <= s.time_s <= plot_end_s]
    phase_window = [s for s in final_phase if track_start_s <= s.time_s <= plot_end_s]
    if min(len(vehicle_window), len(deck_window), len(error_window), len(height_window)) < 2:
        raise RuntimeError("insufficient samples in autonomous landing window")

    return {
        "track_start_s": track_start_s,
        "descend_start_s": descend_start_s,
        "final_descent_start_s": final_descent_start_s,
        "touchdown_s": touchdown_s,
        "time_zero_rule": time_zero_rule,
        "vehicle_ned": vehicle_window,
        "deck_ned": deck_window,
        "target_ned": [s for s in target_ned if track_start_s <= s.time_s <= plot_end_s],
        "tangential_error": error_window,
        "relative_height": height_window,
        "final_phase": phase_window,
        "local_origin": local_origin,
    }


def plot_result(series: dict[str, Any], output_svg: Path, output_png: Path) -> None:
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    cjk_path = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if cjk_path.exists():
        font_manager.fontManager.addfont(str(cjk_path))
        chinese_font = font_manager.FontProperties(fname=str(cjk_path)).get_name()
    else:
        chinese_font = "DejaVu Sans"
    available_fonts = {font.name for font in font_manager.fontManager.ttflist}
    latin_font = (
        "Arial"
        if "Arial" in available_fonts
        else "Liberation Sans"
        if "Liberation Sans" in available_fonts
        else "DejaVu Sans"
    )
    plt.rcParams.update(
        {
            "font.family": chinese_font,
            "font.size": 8.4,
            "axes.labelsize": 8.6,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "legend.fontsize": 7.2,
            "axes.linewidth": 0.8,
            "lines.linewidth": 1.2,
            "axes.unicode_minus": False,
            "svg.fonttype": "none",
        }
    )

    t0 = float(series["track_start_s"])
    descend_t = float(series["descend_start_s"] - t0)
    final_t = float(series["final_descent_start_s"] - t0)
    touchdown_t = float(series["touchdown_s"] - t0)

    vehicle = uniform_downsample(series["vehicle_ned"], 1200)
    errors = series["tangential_error"]
    heights = series["relative_height"]
    longitudinal, lateral = deck_motion_basis(series["deck_ned"])
    relative_trajectory = [
        point
        for sample in vehicle
        if (
            point := relative_position_in_deck_frame(
                series["vehicle_ned"],
                series["deck_ned"],
                sample.time_s,
                longitudinal,
                lateral,
            )
        )
        is not None
    ]
    if len(relative_trajectory) < 2:
        raise RuntimeError("insufficient deck-relative UAV trajectory samples")

    fig = plt.figure(figsize=(7.09, 3.65), facecolor="white")
    grid = fig.add_gridspec(
        2,
        2,
        width_ratios=(1.52, 1.0),
        height_ratios=(1.0, 1.0),
        left=0.065,
        right=0.985,
        bottom=0.14,
        top=0.94,
        wspace=0.30,
        hspace=0.38,
    )
    ax3d = fig.add_subplot(grid[:, 0], projection="3d")
    ax_err = fig.add_subplot(grid[0, 1])
    ax_h = fig.add_subplot(grid[1, 1])

    relative_longitudinal = [point[0] for point in relative_trajectory]
    relative_lateral = [point[1] for point in relative_trajectory]
    relative_height_3d = [point[2] for point in relative_trajectory]
    ax3d.plot(
        relative_longitudinal,
        relative_lateral,
        relative_height_3d,
        color="black",
        linestyle="-",
        label="UAV 相对轨迹",
    )

    # 左图采用随甲板平移的局部坐标系，目标中心始终固定在原点。底部矩形仅作为
    # 甲板局部平面的视觉参照，其范围随本回合相对轨迹自适应，不表示完整 5 m × 5 m 甲板尺寸。
    x_min = min(relative_longitudinal)
    x_max = max(relative_longitudinal)
    x_margin = max(0.04, 0.12 * max(0.1, x_max - x_min))
    y_extent = max(0.07, 1.8 * max(abs(value) for value in relative_lateral))
    plane_x0 = min(x_min - x_margin, -0.08)
    plane_x1 = max(x_max + x_margin, 0.08)
    plane_x = [plane_x0, plane_x1, plane_x1, plane_x0, plane_x0]
    plane_y = [-y_extent, -y_extent, y_extent, y_extent, -y_extent]
    ax3d.plot(plane_x, plane_y, [0.0] * len(plane_x), color="0.62", linewidth=0.9)
    ax3d.scatter(
        0.0,
        0.0,
        0.0,
        marker="x",
        s=34,
        color="black",
        linewidth=1.1,
        label="甲板目标中心",
        zorder=6,
    )

    def vehicle_event_point(event_s: float) -> tuple[float, float, float]:
        point = relative_position_in_deck_frame(
            series["vehicle_ned"],
            series["deck_ned"],
            event_s,
            longitudinal,
            lateral,
        )
        if point is None:
            for nearest in sorted(
                series["vehicle_ned"], key=lambda sample: abs(sample.time_s - event_s)
            ):
                if abs(nearest.time_s - event_s) > 0.10:
                    break
                point = relative_position_in_deck_frame(
                    series["vehicle_ned"],
                    series["deck_ned"],
                    nearest.time_s,
                    longitudinal,
                    lateral,
                )
                if point is not None:
                    break
        if point is None:
            raise RuntimeError(f"cannot align deck-relative trajectory with event {event_s}")
        return point

    event_specs = [
        (series["track_start_s"], "起点", "o"),
        (series["descend_start_s"], "开始下降", "s"),
        (series["final_descent_start_s"], "最终下降", "^"),
        (series["touchdown_s"], "触地确认", "D"),
    ]
    for event_s, label, marker in event_specs:
        point = vehicle_event_point(float(event_s))
        ax3d.scatter(*point, marker=marker, s=22, facecolors="white", edgecolors="black", zorder=5)
        ax3d.text(point[0], point[1], point[2], f"  {label}", fontsize=7.0)

    ax3d.set_xlabel("甲板纵向相对位置 / m", labelpad=5)
    ax3d.set_ylabel("甲板横向相对位置 / m", labelpad=8)
    ax3d.set_zlabel("相对高度 / m", labelpad=4)
    # 横向误差只有厘米量级；3D 透视下密集的 0.02 m 刻度会相互遮挡，
    # 固定为三个代表性刻度以保留量级信息并提高论文缩放后的可读性。
    ax3d.set_ylim(-0.075, 0.075)
    ax3d.set_yticks([-0.06, 0.0, 0.06])
    ax3d.set_yticklabels(["-0.06", "0", "0.06"])
    ax3d.set_zlim(bottom=0.0)
    ax3d.view_init(elev=23, azim=-56)
    ax3d.set_box_aspect((1.35, 0.72, 1.25))
    ax3d.grid(True, linewidth=0.45, alpha=0.45)
    ax3d.legend(loc="upper left", frameon=False)
    ax3d.text2D(0.00, 1.02, "(a)", transform=ax3d.transAxes, fontweight="bold")

    error_t = [sample.time_s - t0 for sample in errors]
    horizontal_error = [math.hypot(sample.values[0], sample.values[1]) for sample in errors]
    ax_err.plot(error_t, horizontal_error, color="black")
    ax_err.axvline(descend_t, color="0.45", linestyle="--", linewidth=0.9)
    ax_err.axvline(touchdown_t, color="0.25", linestyle=":", linewidth=0.9)
    ax_err.set_ylabel("水平相对误差 / m")
    ax_err.set_xlim(0.0, touchdown_t)
    ax_err.grid(True, axis="y", linewidth=0.45, alpha=0.35)
    ax_err.text(0.00, 1.03, "(b)", transform=ax_err.transAxes, fontweight="bold")
    ax_err.text(descend_t, ax_err.get_ylim()[1] * 0.92, "开始下降", rotation=90, va="top", ha="right", fontsize=6.8)
    ax_err.text(touchdown_t, ax_err.get_ylim()[1] * 0.92, "触地确认", rotation=90, va="top", ha="right", fontsize=6.8)

    height_t = [sample.time_s - t0 for sample in heights]
    height_values = [sample.values[0] for sample in heights]
    ax_h.plot(height_t, height_values, color="black")
    ax_h.axvline(descend_t, color="0.45", linestyle="--", linewidth=0.9)
    ax_h.axvline(final_t, color="0.35", linestyle="-.", linewidth=0.9)
    ax_h.axvline(touchdown_t, color="0.25", linestyle=":", linewidth=0.9)
    ax_h.set_xlabel("时间 / s")
    ax_h.set_ylabel("相对高度 / m")
    ax_h.set_xlim(0.0, touchdown_t)
    ax_h.grid(True, axis="y", linewidth=0.45, alpha=0.35)
    ax_h.text(0.00, 1.03, "(c)", transform=ax_h.transAxes, fontweight="bold")
    ymax = ax_h.get_ylim()[1]
    for event_t, label, style in [
        (descend_t, "开始下降", "--"),
        (final_t, "最终下降", "-."),
        (touchdown_t, "触地确认", ":"),
    ]:
        del style
        ax_h.text(event_t, ymax * 0.96, label, rotation=90, va="top", ha="right", fontsize=6.6)

    for axis in (ax3d, ax_err, ax_h):
        for tick_label in axis.get_xticklabels() + axis.get_yticklabels():
            tick_label.set_fontfamily(latin_font)
    for tick_label in ax3d.get_zticklabels():
        tick_label.set_fontfamily(latin_font)

    output_svg.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_svg, format="svg", facecolor="white")
    fig.savefig(output_png, format="png", dpi=600, facecolor="white")
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--baseline-root",
        type=Path,
        default=Path("results/paper_baseline_20x20_20260804_71af1cc"),
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results/paper_results_v0.1/plots"),
    )
    parser.add_argument(
        "--output-prefix",
        default="typical_moving_deck_landing_trajectory",
    )
    parser.add_argument("--world-origin-latitude", type=float, default=47.397971057728974)
    parser.add_argument("--world-origin-longitude", type=float, default=8.546163739800146)
    parser.add_argument("--world-origin-altitude", type=float, default=0.0)
    args = parser.parse_args()

    episodes = find_successful_episodes(args.baseline_root)
    selected, median_rmse = select_typical_episode(episodes)
    world_origin = GeodeticPosition(
        args.world_origin_latitude,
        args.world_origin_longitude,
        args.world_origin_altitude,
    )
    series = load_episode_series(selected, world_origin)

    output_svg = args.output_dir / f"{args.output_prefix}.svg"
    output_png = args.output_dir / f"{args.output_prefix}.png"
    output_json = args.output_dir / f"{args.output_prefix}_metadata.json"
    plot_result(series, output_svg, output_png)

    metadata = {
        "selection_rule": (
            "Among the 20 successful B0/constant02/touchdown frozen episodes, "
            "select the episode minimizing abs(horizontal RMSE - group median); "
            "ties are broken by smaller run index."
        ),
        "baseline_root": str(args.baseline_root),
        "episode_path": str(selected.path),
        "evaluation_json": str(selected.evaluation_path),
        "run_index": selected.run_index,
        "seed": selected.seed,
        "horizontal_rmse_m": selected.horizontal_rmse_m,
        "group_median_horizontal_rmse_m": median_rmse,
        "time_zero_s": series["track_start_s"],
        "time_zero_rule": series["time_zero_rule"],
        "event_times_relative_s": {
            "start_descent": series["descend_start_s"] - series["track_start_s"],
            "final_descent": series["final_descent_start_s"] - series["track_start_s"],
            "touchdown_confirmed": series["touchdown_s"] - series["track_start_s"],
        },
        "topics": sorted(REQUIRED_TOPICS),
        "coordinate_contract": (
            "VehicleOdometry.pose_frame is verified at runtime as POSE_FRAME_NED. "
            "Gazebo world ENU deck Ground Truth is converted with the existing "
            "world_enu_to_local_ned evaluator function. The 3D panel uses p_uav - p_deck "
            "projected onto the frozen constant02 deck motion direction and its horizontal "
            "normal; relative height is deck_down - uav_down, so the deck target center is "
            "fixed at (0, 0, 0)."
        ),
        "relative_frame_rule": (
            "For constant02 the deck has fixed attitude and translates along its local X/motion "
            "direction. Longitudinal direction is inferred from the first-to-last converted deck "
            "Ground Truth displacement; lateral direction is the in-plane perpendicular."
        ),
        "ground_truth_usage": (
            "/simulation/deck/ground_truth is used only for offline evaluation/plotting "
            "and never as controller input."
        ),
        "display_downsampling": (
            "Only 3D trajectory display may be uniformly downsampled to at most 1200 points; "
            "time-series curves and event times are not smoothed or altered."
        ),
        "outputs": {"svg": str(output_svg), "png": str(output_png)},
    }
    output_json.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(metadata, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
