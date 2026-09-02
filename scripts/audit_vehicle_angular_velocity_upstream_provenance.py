#!/usr/bin/env python3
"""Read-only PX4 source audit for VehicleAngularVelocity information independence."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
from typing import Any

UNRESOLVED = "VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_UNRESOLVED"
NO_NEW = "VEHICLE_ANGULAR_VELOCITY_NO_NEW_ROTATIONAL_INFORMATION"
EXPORT_BLOCKED = "VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_EXPORT_BLOCKED"
SUPPORTED = "VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN"

FILES = {
    "vav_cpp": "src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp",
    "vav_hpp": "src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.hpp",
    "vehicle_imu": "src/modules/sensors/vehicle_imu/VehicleIMU.cpp",
    "voted": "src/modules/sensors/voted_sensors_update.cpp",
    "ekf2": "src/modules/ekf2/EKF2.cpp",
    "predictor": "src/modules/ekf2/EKF/output_predictor/output_predictor.cpp",
    "msg": "msg/versioned/VehicleAngularVelocity.msg",
    "dds": "src/modules/uxrce_dds_client/dds_topics.yaml",
}


def git_output(root: Path, *args: str) -> str:
    proc = subprocess.run(
        ["git", "-C", str(root), *args], check=False, text=True, capture_output=True
    )
    return proc.stdout.strip()


def read_sources(root: Path) -> dict[str, str]:
    texts: dict[str, str] = {}
    for key, rel in FILES.items():
        path = root / rel
        texts[key] = path.read_text(encoding="utf-8", errors="replace") if path.is_file() else ""
    return texts


def evidence(rel: str, text: str, needles: list[str]) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line_no, line in enumerate(text.splitlines(), 1):
        if any(needle in line for needle in needles):
            rows.append({"path": rel, "line": line_no, "snippet": line.strip()[:240]})
    return rows


def classify(texts: dict[str, str]) -> tuple[str, dict[str, Any]]:
    vav = texts["vav_cpp"] + "\n" + texts["vav_hpp"]
    sensor = texts["vehicle_imu"] + "\n" + texts["voted"]
    odom = texts["ekf2"] + "\n" + texts["predictor"]
    msg = texts["msg"]
    dds = texts["dds"]

    resolved = all(
        [
            "vehicle_angular_velocity" in vav,
            "sensor_gyro" in vav,
            "sensor_combined" in sensor or "raw.gyro_rad" in sensor,
            "getAngularVelocityAndResetAccumulator" in odom,
            "delta_angle - delta_angle_bias_scaled" in texts["predictor"],
            "Bias corrected angular velocity" in msg or "Bias corrected" in msg,
            vav.count("_vehicle_angular_velocity_pub.publish") == 1,
            odom.count("copyTo(odom.angular_velocity)") == 1,
        ]
    )

    bias_correction = "estimator_sensor_bias" in vav and "- _bias" in vav
    filtering = "FilterAngularVelocity" in vav and (
        "_lp_filter_velocity" in vav or "_notch_filter" in vav
    )
    direct_sensor_source = "ORB_ID(sensor_gyro)" in vav or "ORB_ID(sensor_gyro_fifo)" in vav
    distinct_timestamp = "angular_velocity.timestamp_sample = timestamp_sample" in vav
    sensor_combined_from_vehicle_imu = "vehicle_imu_s imu_report" in sensor and "raw.gyro_rad" in sensor
    odom_bias_corrected_accumulator = (
        "getAngularVelocityAndResetAccumulator().copyTo(odom.angular_velocity)" in odom
        and "delta_angle - delta_angle_bias_scaled" in odom
    )

    independent = resolved and direct_sensor_source and distinct_timestamp and (bias_correction or filtering)
    dds_has_entry = "/fmu/out/vehicle_angular_velocity" in dds
    minimal_export_feasible = bool(dds.strip()) and dds_has_entry

    if not resolved:
        conclusion = UNRESOLVED
    elif not independent:
        conclusion = NO_NEW
    elif not minimal_export_feasible:
        conclusion = EXPORT_BLOCKED
    else:
        conclusion = SUPPORTED

    return conclusion, {
        "provenance_resolved": resolved,
        "bias_correction": bias_correction,
        "filtering": filtering,
        "direct_sensor_source": direct_sensor_source,
        "distinct_sample_timestamp": distinct_timestamp,
        "sensor_combined_from_vehicle_imu": sensor_combined_from_vehicle_imu,
        "vehicle_odometry_bias_corrected_accumulator": odom_bias_corrected_accumulator,
        "information_independent": independent,
        "dds_vehicle_angular_velocity_entry_present": dds_has_entry,
        "export_feasible_with_minimal_topic_change": minimal_export_feasible,
    }


def audit(px4_root: Path) -> dict[str, Any]:
    root = px4_root.resolve()
    if not (root / ".git").exists():
        raise ValueError(f"not a PX4 git checkout: {root}")
    texts = read_sources(root)
    conclusion, gates = classify(texts)
    status = git_output(root, "status", "--short")

    decisive = {
        key: evidence(FILES[key], texts[key], needles)
        for key, needles in {
            "vav_cpp": ["SensorBiasUpdate", "FilterAngularVelocity", "- _bias", "timestamp_sample = timestamp_sample"],
            "vav_hpp": ["ORB_ID(sensor_gyro)", "ORB_ID(sensor_gyro_fifo)", "estimator_sensor_bias"],
            "vehicle_imu": ["_gyro_calibration.Correct", "imu.delta_angle", "imu.timestamp_sample"],
            "voted": ["vehicle_imu_s imu_report", "raw.gyro_rad", "gyro_integral_dt"],
            "ekf2": ["getAngularVelocityAndResetAccumulator().copyTo(odom.angular_velocity)"],
            "predictor": ["delta_angle - delta_angle_bias_scaled", "_delta_angle_sum *=", "AxisAnglef(_delta_angle_sum)"],
            "msg": ["Bias corrected angular velocity", "timestamp_sample"],
            "dds": ["/fmu/out/vehicle_angular_velocity", "/fmu/out/vehicle_odometry", "/fmu/out/sensor_combined"],
        }.items()
    }

    return {
        "px4_repo": str(root),
        "px4_head": git_output(root, "rev-parse", "HEAD"),
        "px4_branch": git_output(root, "branch", "--show-current"),
        "px4_dirty_before": bool(status),
        "px4_status_before": status.splitlines(),
        "gates": gates,
        "evidence": decisive,
        "ground_truth_accessed": False,
        "held_out_accessed": False,
        "px4_modified": False,
        "new_capture_run": False,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--px4-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = args.px4_root.resolve()
    output = args.output.resolve()
    if output == root or root in output.parents:
        raise ValueError("output must not be written inside the PX4 checkout")
    result = audit(root)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
