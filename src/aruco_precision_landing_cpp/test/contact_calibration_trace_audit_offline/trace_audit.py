#!/usr/bin/env python3
"""Independent statistics from immutable error bytes; no estimator or original statistic imports."""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.util
import io
import json
import math
import os
import struct
import tarfile
import traceback
from pathlib import Path

SCENES = ("static", "constant", "heave", "rollpitch", "combined")
TICKS, GRID, CHANNELS = 601, 201, 4
MAGIC = b"PROCESS_NOISE_ERRORS_V1\n"
EXPECTED_PROTOCOL_SHA = "a513534ec76f673410b599828853cc51c3f14bc510e091bb075f178ad505cd4d"


def sha(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def save(path: Path, value: dict) -> None:
    with path.open("x") as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())


def positive_table(table: list) -> list[float]:
    if len(table) != GRID or any(len(row) != CHANNELS for row in table):
        raise ValueError("full 201x4 table required")
    values = [float(value) for row in table for value in row]
    if any(not math.isfinite(value) or value <= 0.0 for value in values):
        raise ValueError("finite positive table required")
    return values


def audit_trace(payload: bytes, metadata: list[dict], scales: list, bounds: list | None = None) -> dict:
    scale = positive_table(scales)
    bound = positive_table(bounds) if bounds is not None else None
    if len(metadata) != TICKS:
        raise ValueError("exactly 601 metadata frames required")
    source = io.BytesIO(payload)
    if source.readline() != MAGIC:
        raise ValueError("error trace magic mismatch")
    maximum = [-math.inf] * (GRID * CHANNELS)
    accepted = supported_count = valid_count = 0
    initialized = False
    for tick, row in enumerate(metadata):
        if (int(row["tick"]) != tick or int(row["epoch"]) != 1
                or float(row["time"]) != 1000.0 + 0.05 * tick
                or row["valid"] not in ("0", "1") or row["supported"] not in ("0", "1")):
            raise ValueError("error metadata tick/time/boolean identity mismatch")
        status = int(row["status"])
        if status not in (-1, 0, 1, 2, 3, 4, 5):
            raise ValueError("unknown estimator status in error metadata")
        if status in (0, 2):
            accepted = 1
            initialized = True
        elif status == 1:
            if not initialized:
                raise ValueError("UPDATED metadata precedes initialization")
            accepted += 1
        elif status >= 3:
            accepted = 0
        valid = row["valid"] == "1"
        if valid and not initialized:
            raise ValueError("valid prediction metadata precedes initialization")
        age = float(row["age"])
        if not math.isfinite(age) or (valid and age < 0.0) or (not valid and age != -1.0):
            raise ValueError("invalid observation age in error metadata")
        supported = valid and status == 1 and age <= 1e-9 and accepted >= 20
        if int(row["accepted_count"]) != accepted or (row["supported"] == "1") != supported:
            raise ValueError("accepted count or supported set differs from original contract")
        header = source.read(8)
        if len(header) != 8:
            raise ValueError("missing error frame header")
        record_tick, count = struct.unpack("<II", header)
        if record_tick != tick or count != (GRID if valid else 0):
            raise ValueError("error frame tick/count differs from valid metadata")
        raw = source.read(count * CHANNELS * 8)
        if len(raw) != count * CHANNELS * 8:
            raise ValueError("truncated error payload")
        values = struct.unpack(f"<{count * CHANNELS}d", raw)
        if any(not math.isfinite(value) or value < 0.0 for value in values):
            raise ValueError("negative or nonfinite error")
        valid_count += int(valid)
        if supported:
            supported_count += 1
            for index, value in enumerate(values):
                if value > maximum[index]:
                    maximum[index] = value
    if source.read(1):
        raise ValueError("trailing error bytes")
    if supported_count == 0:
        raise ValueError("no supported origin; no synthetic zero score")
    score = max(value / divisor for value, divisor in zip(maximum, scale))
    violations = [] if bound is None else [index for index, (value, limit) in enumerate(zip(maximum, bound)) if value > limit]
    return {
        "maxima": [maximum[index:index + CHANNELS] for index in range(0, len(maximum), CHANNELS)],
        "score": score, "supported_origins": supported_count,
        "supported_fraction": supported_count / TICKS, "support_gate_pass": supported_count / TICKS >= 0.5,
        "valid_origins": valid_count, "unsupported_valid_origins": valid_count - supported_count,
        "error_trace_sha256": hashlib.sha256(payload).hexdigest(),
        "joint_inside": None if bound is None else not violations,
        "violating_coordinates": [[index // CHANNELS, index % CHANNELS] for index in violations],
    }


def validate_seed_set(rows: list[dict], protocol: dict, role: str) -> None:
    per_scene = 99 if role == "calibration" else 100
    if len(rows) != len(SCENES) * per_scene:
        raise ValueError("full 495/500 cohort required")
    domain = protocol["seed_domains"][role]
    if (domain["replica_min"], domain["replica_max"], domain["per_scene"]) != (1, per_scene, per_scene):
        raise ValueError("registered role replica domain changed")
    for scene_index, scene in enumerate(SCENES):
        selected = [row for row in rows if row["scene"] == scene]
        expected = {domain["base"] + scene_index * 100000 + replica for replica in range(1, per_scene + 1)}
        if (len(selected) != per_scene or {int(row["seed"]) for row in selected} != expected
                or any(row["role"] != role for row in selected)):
            raise ValueError("cohort role/scene/seed set mismatch")


def test_counts(rows: list[dict]) -> dict:
    scenes = {}
    for scene in SCENES:
        selected = [row for row in rows if row["scene"] == scene]
        if len(selected) != 100:
            raise ValueError("exactly 100 test episodes per scene required")
        count = sum(bool(row["joint_inside"]) for row in selected)
        all_supported = all(row["support_gate_pass"] for row in selected)
        scenes[scene] = dict(joint_inside=count, total=100, all_support_gates_pass=all_supported,
                             pass_=all_supported and count >= 95)
    return dict(pass_=all(row["pass_"] for row in scenes.values()), scenes=scenes)


def confirm_test_verdict(audited: dict, original: dict) -> None:
    if (audited["joint_inside"] != original["joint_inside"]
            or audited["support_gate_pass"] != original["support_gate_pass"]
            or audited["violating_coordinates"] != original["violating_indices"]):
        raise ValueError("independent raw-error joint verdict differs from original classification")


def load_codec():
    path = Path(__file__).resolve().parents[1] / "contact_singer_calibration_offline/literal_codec.py"
    spec = importlib.util.spec_from_file_location("trace_audit_literal_codec", path)
    codec = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(codec)
    return codec, path


def literal_payloads(receipt: dict, codec) -> dict[str, bytes]:
    archive = receipt["archive"]
    path = Path(archive["path"])
    if sha(path) != archive["sha256"]:
        raise ValueError("literal archive SHA changed")
    raw = codec.decode_bytes(path.read_bytes())
    if hashlib.sha256(raw).hexdigest() != archive["raw_tar_sha256"]:
        raise ValueError("raw literal tar SHA changed")
    manifest = {row["name"]: row for row in archive["rows"]}
    if len(manifest) != len(archive["rows"]):
        raise ValueError("duplicate literal manifest members")
    result = {}
    with tarfile.open(fileobj=io.BytesIO(raw), mode="r:") as tar:
        members = tar.getmembers()
        if (len(members) != len(manifest) or {member.name for member in members} != set(manifest)
                or any(not member.isfile() or Path(member.name).is_absolute() or ".." in Path(member.name).parts
                       for member in members)):
            raise ValueError("literal member identity mismatch")
        for name in ("errors.bin", "primary/frame_meta.csv", "evaluation.json"):
            value = tar.extractfile(name).read()
            expected = manifest[name]
            if len(value) != expected["bytes"] or hashlib.sha256(value).hexdigest() != expected["sha256"]:
                raise ValueError("selected literal error/metadata member differs")
            result[name] = value
    return result


def audit_cohort(args) -> dict:
    protocol_sha = sha(args.protocol)
    if protocol_sha != EXPECTED_PROTOCOL_SHA:
        raise ValueError("unexpected frozen protocol SHA")
    protocol = json.loads(args.protocol.read_text())
    artifact_sha = sha(args.artifact)
    artifact = json.loads(args.artifact.read_text())
    artifact_receipt = json.loads(args.artifact_receipt.read_text())
    complete = json.loads(args.cohort_receipt.read_text())
    expected_count = 495 if args.role == "calibration" else 500
    if (artifact["protocol_sha256"] != protocol_sha or not artifact_receipt["pass"]
            or artifact_receipt["artifact_sha256"] != artifact_sha
            or not artifact_receipt["actual_restore"]["all_full_files_actually_written_fsynced_reread"]
            or complete["role"] != args.role or complete["episodes"] != expected_count
            or complete["protocol_sha256"] != protocol_sha
            or complete["case_index_sha256"] != sha(args.case_index)):
        raise ValueError("complete cohort/artifact seal identity mismatch")
    if args.role == "calibration" and artifact["calibration_index_sha256"] != sha(args.case_index):
        raise ValueError("artifact refers to a different calibration index")
    rows = [json.loads(line) for line in args.case_index.read_text().splitlines()]
    validate_seed_set(rows, protocol, args.role)
    codec, codec_path = load_codec()
    computed = []
    for row in rows:
        receipt_path = Path(row["receipt"])
        if sha(receipt_path) != row["receipt_sha256"]:
            raise ValueError("case receipt SHA mismatch")
        receipt = json.loads(receipt_path.read_text())
        if (receipt["archive"]["path"] != row["archive"] or receipt["archive"]["sha256"] != row["archive_sha256"]
                or receipt["seed"] != row["seed"] or receipt["scene"] != row["scene"] or receipt["role"] != args.role
                or receipt["protocol_sha256"] != protocol_sha or not receipt["independent_full_restored_replay_equal"]
                or not receipt["actual_restore"]["all_full_files_actually_written_fsynced_reread"]):
            raise ValueError("case origin/restore identity mismatch")
        selected = literal_payloads(receipt, codec)
        metadata = list(csv.DictReader(io.StringIO(selected["primary/frame_meta.csv"].decode())))
        episode = f"singer_{args.role}_{row['scene']}_{row['seed']}"
        if any(frame["episode"] != episode or frame["split"] != args.role or frame["scene"] != row["scene"]
               or int(frame["seed"]) != row["seed"] or frame["H"] != "0" or frame["scope"] != "NOT_CALIBRATED"
               for frame in metadata):
            raise ValueError("frame role/scene/seed/H identity mismatch")
        audited = audit_trace(selected["errors.bin"], metadata,
            protocol["development_scales_by_scene"][row["scene"]],
            artifact["global_bounds"] if args.role == "test" else None)
        original = json.loads(selected["evaluation.json"])
        for key in ("maxima", "score", "supported_origins", "support_gate_pass"):
            if audited[key] != original[key] or audited[key] != receipt[key]:
                raise ValueError(f"independent raw-error statistic differs: {key}, seed={row['seed']}")
        if audited["error_trace_sha256"] != original["error_trace_sha256"]:
            raise ValueError("original error trace identity mismatch")
        if args.role == "test":
            confirm_test_verdict(audited, receipt["verdict"])
        maxima_sha = hashlib.sha256(json.dumps(audited["maxima"], separators=(",", ":")).encode()).hexdigest()
        computed.append(dict(scene=row["scene"], seed=row["seed"], role=args.role,
            score=audited["score"], supported_origins=audited["supported_origins"],
            support_gate_pass=audited["support_gate_pass"], joint_inside=audited["joint_inside"],
            violating_coordinates=audited["violating_coordinates"], maxima_sha256=maxima_sha,
            error_trace_sha256=audited["error_trace_sha256"], archive_sha256=row["archive_sha256"]))
        if len(computed) % 5 == 0 or len(computed) == expected_count:
            print(json.dumps(dict(role=args.role, audited=len(computed), target=expected_count)), flush=True)
    if args.role == "calibration":
        quantiles = {scene: sorted(row["score"] for row in computed if row["scene"] == scene)[98] for scene in SCENES}
        global_bounds = [[max(quantiles[scene] * protocol["development_scales_by_scene"][scene][k][c]
                              for scene in SCENES) for c in range(CHANNELS)] for k in range(GRID)]
        if quantiles != artifact["quantiles"] or global_bounds != artifact["global_bounds"]:
            raise ValueError("raw error replay rank99/global201x4 artifact mismatch")
        verdict = dict(pass_=all(row["support_gate_pass"] for row in computed),
                       independent_rank99=quantiles, all_804_global_bounds_equal=True)
    else:
        verdict = test_counts(computed)
        for scene, result in verdict["scenes"].items():
            original = complete["verdict"]["scenes"][scene]
            if (result["joint_inside"] != original["joint_inside"]
                    or result["all_support_gates_pass"] != original["all_support_gates_pass"]
                    or result["pass_"] != original["pass"]):
                raise ValueError("independent raw-error test cohort classification differs")
    if sha(args.artifact) != artifact_sha:
        raise ValueError("artifact changed during independent raw trace audit")
    return dict(pass_=verdict["pass_"], role=args.role, episodes=len(computed), results=computed, verdict=verdict,
        artifact_sha256=artifact_sha, protocol_sha256=protocol_sha, case_index_sha256=sha(args.case_index),
        source_sha256=sha(Path(__file__)), codec_sha256=sha(codec_path),
        independent_from_episode_evaluator_and_joint_math=True, GT_error_or_filter_not_reconstructed=True,
        archives_previously_actually_restored_and_SHA_rechecked=True,
        this_audit_uses_literal_memory_decode_not_new_disk_restore=True,
        real_safety_probability=False, H_s=0, GOAL="ACTIVE")


def main() -> int:
    parser = argparse.ArgumentParser()
    for name in ("protocol", "artifact", "artifact-receipt", "cohort-receipt", "case-index", "output"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--role", choices=("calibration", "test"), required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError("refuse existing independent audit output")
    try:
        result = audit_cohort(args)
        save(args.output, result)
        return 0 if result["pass_"] else 1
    except BaseException as error:
        save(args.output, dict(pass_=False, role=args.role, error=repr(error), traceback=traceback.format_exc(),
                              original_inputs_and_all_failures_retained=True, GOAL="ACTIVE"))
        raise


if __name__ == "__main__":
    raise SystemExit(main())
