#!/usr/bin/env python3
"""Independently compare the selected development forecast and dense Singer flow."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import lzma
import math
import struct
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.linalg import expm


FROZEN_G005_SHA256 = "47071c5d57b66dcf1906cc2780d26ad718988498f84728bf0e9d85395f1a407c"
STATE_MATRIX = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -4.0]])


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def quaternion_exp(vector: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(vector))
    if angle < 1e-10:
        result = np.r_[1.0, 0.5 * vector]
    else:
        result = np.r_[math.cos(angle / 2.0), vector * (math.sin(angle / 2.0) / angle)]
    return result / np.linalg.norm(result)


def quaternion_multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    return np.r_[
        left[0] * right[0] - left[1:] @ right[1:],
        left[0] * right[1:] + right[0] * left[1:] + np.cross(left[1:], right[1:]),
    ]


@lru_cache(maxsize=16)
def transition(interval_s: float) -> np.ndarray:
    return expm(STATE_MATRIX * interval_s)


def flow(left: np.ndarray, interval_s: float) -> np.ndarray:
    result = left.copy()
    result[0] += interval_s
    matrix = transition(interval_s)
    for axis in range(3):
        state = matrix @ left[[1 + axis, 4 + axis, 7 + axis]]
        result[[1 + axis, 4 + axis, 7 + axis]] = state
    rotation = quaternion_exp(left[14:17] * interval_s + 0.5 * left[17:20] * interval_s**2)
    result[10:14] = quaternion_multiply(rotation, left[10:14])
    result[10:14] /= np.linalg.norm(result[10:14])
    result[14:17] += left[17:20] * interval_s
    return result


def read_records(path: Path, magic: bytes) -> list[tuple[int, np.ndarray]]:
    records = []
    with path.open("rb") as source:
        if source.readline() != magic:
            raise ValueError(f"unexpected binary header in {path}")
        while True:
            header = source.read(8)
            if not header:
                break
            if len(header) != 8:
                raise ValueError(f"truncated record header in {path}")
            tick, count = struct.unpack("<II", header)
            payload = source.read(count * 20 * 8)
            if len(payload) != count * 20 * 8:
                raise ValueError(f"truncated record payload in {path}")
            values = np.frombuffer(payload, dtype="<f8").reshape(count, 20).copy()
            if not np.isfinite(values).all():
                raise ValueError(f"nonfinite values in {path}")
            records.append((tick, values))
    return records


def run(parent_predictions: Path, exported: Path, output: Path) -> dict:
    if output.exists():
        raise FileExistsError(f"refuse existing replay result: {output}")
    parent_sha = sha256(parent_predictions)
    if parent_sha != FROZEN_G005_SHA256:
        raise ValueError(f"frozen selected development output SHA mismatch: {parent_sha}")

    prior: dict[tuple[str, int], list[list[str]]] = {}
    with lzma.open(parent_predictions, "rt", newline="") as source:
        header = next(csv.reader(source), None)
        if header != [
            "episode", "split", "scene", "seed", "tick", "origin_time_s", "valid", "update_status",
            "observation_age_s", "legacy_trusted_horizon_s", "tau_s", "legacy_trusted", "px", "py", "pz",
            "vx", "vy", "vz", "ax", "ay", "az", "qw", "qx", "qy", "qz", "wx", "wy", "wz",
            "alphax", "alphay", "alphaz",
        ]:
            raise ValueError("frozen selected forecast header mismatch")
        for row in csv.reader(source):
            if len(row) != 31:
                raise ValueError("frozen selected forecast schema mismatch")
            prior.setdefault((row[0], int(row[4])), []).append(row)

    metadata = list(csv.DictReader((exported / "frame_meta.csv").open(newline="")))
    coarse_records = read_records(exported / "coarse.bin", b"SINGER_COARSE_V1\n")
    dense_records = read_records(exported / "dense.bin", b"SINGER_DENSE_V1\n")
    if not (len(metadata) == len(coarse_records) == len(dense_records) == 3005):
        raise ValueError("development export must contain all 3005 source frames")

    exact_coarse_values = 0
    compared_coarse_values = 0
    max_coarse_difference = 0.0
    max_dense_difference = 0.0
    valid_origins = coarse_points = dense_points = 0
    seen = set()
    for meta, coarse_record, dense_record in zip(metadata, coarse_records, dense_records):
        coarse_tick, coarse = coarse_record
        dense_tick, dense = dense_record
        key = (meta["episode"], int(meta["tick"]))
        if key in seen or coarse_tick != key[1] or dense_tick != key[1]:
            raise ValueError("duplicate or misaligned frame identity")
        seen.add(key)
        if meta["split"] != "development" or meta["H"] != "0" or meta["scope"] != "NOT_CALIBRATED":
            raise ValueError("development-only H0 metadata contract changed")
        rows = prior.pop(key)
        old_valid = bool(int(rows[0][6]))
        new_valid = bool(int(meta["valid"]))
        if old_valid != new_valid or int(rows[0][7]) != int(meta["status"]):
            raise ValueError("selected source status/valid set differs")
        if not old_valid:
            if len(rows) != 1 or len(coarse) or len(dense):
                raise ValueError("invalid-origin output was synthesized")
            continue
        if len(rows) != 21 or coarse.shape != (21, 20) or dense.shape != (201, 20):
            raise ValueError("valid origin lacks its full coarse/dense forecast")
        valid_origins += 1
        prior_values = np.array([[float(row[10]), *(float(value) for value in row[12:31])] for row in rows])
        delta = np.abs(prior_values - coarse)
        compared_coarse_values += int(delta.size)
        exact_coarse_values += int(np.count_nonzero(delta == 0.0))
        max_coarse_difference = max(max_coarse_difference, float(delta.max()))
        if max_coarse_difference > 2e-9:
            raise ValueError("selected development means exceed the frozen replay tolerance")
        if not np.array_equal(dense[::10], coarse):
            raise ValueError("dense anchors differ from the exported coarse means")
        expected_dense = np.vstack([
            coarse[index // 10] if index % 10 == 0 else flow(coarse[index // 10], (index % 10) * 0.005)
            for index in range(201)
        ])
        max_dense_difference = max(max_dense_difference, float(np.abs(expected_dense - dense).max()))
        if max_dense_difference > 2e-9:
            raise ValueError("Singer/SO(3) dense flow exceeds independent SciPy reconstruction tolerance")
        coarse_points += len(coarse)
        dense_points += len(dense)

    if prior:
        raise ValueError("frozen selected output contains unmatched frames")
    if (len(seen), valid_origins, coarse_points, dense_points) != (3005, 2727, 57267, 548127):
        raise ValueError("development replay cardinality mismatch")
    result = {
        "pass": True,
        "episodes": 5,
        "frames": len(seen),
        "valid_origins": valid_origins,
        "coarse_points": coarse_points,
        "dense_points": dense_points,
        "coarse_values_exact_to_frozen_selection": exact_coarse_values,
        "coarse_values_compared": compared_coarse_values,
        "maximum_coarse_difference": max_coarse_difference,
        "maximum_independent_dense_difference": max_dense_difference,
        "frozen_selection_sha256": parent_sha,
        "export_sha256": {name: sha256(exported / name) for name in ("frame_meta.csv", "coarse.bin", "dense.bin")},
        "producer_H_s": 0,
        "scope": "DEVELOPMENT_ONLY_NOT_CALIBRATED",
        "calibration_or_test_generated": False,
        "controller_or_plant_run": False,
    }
    output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--frozen-predictions", type=Path, required=True)
    parser.add_argument("--export", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(run(args.frozen_predictions, args.export, args.output), indent=2))


if __name__ == "__main__":
    main()
