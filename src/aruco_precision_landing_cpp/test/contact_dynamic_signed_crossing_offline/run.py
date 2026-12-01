"""Seal each one-time correction, or verify the sealed sequences read-only."""
import argparse
from pathlib import Path
import shutil

import numpy as np

from crossing import BUDGET, TARGET, correction, verify
from witness import ARMS, Model, input_records, load, require, save, sha

HERE = Path(__file__).resolve().parent
PRIOR = Path("build/contact_dynamic_joint_first_touch_witness_20261201/evaluation")
OUTPUT = Path("build/contact_dynamic_signed_crossing_20261201")
ACCEPTED = "38e7202dbb336f23333108786f0e59145627b6ae"


def identity():
    pins = {}
    for line in (HERE / "pins.sha256").read_text().splitlines():
        expected, name = line.split(maxsplit=1)
        require(sha(Path(name)) == expected, f"frozen pin mismatch: {name}")
        pins[name] = expected
        if name.endswith("/git_sync_receipts/dynamic-joint-first-touch-witness-20261201.json"):
            receipt = load(Path(name))
            require(receipt["remote_sha"] == receipt["commit_sha"] == ACCEPTED and
                    receipt["status"] == "remote_verified", "prior remote receipt identity")
    ref, entries, provenance = input_records()
    sealed = load(PRIOR / "inputs.json")
    require(sealed["arms"] == entries and sealed["provenance"] == provenance and
            sealed["library_sha256"] == pins[str(PRIOR / "libwitness.so")], "accepted inputs differ")
    return Model(PRIOR / "libwitness.so", ref), entries, pins


def seal(out, model, entries, pins):
    for arm in ARMS:
        path = PRIOR / f"{arm}.candidate.json"
        old = load(path)
        entry = entries[arm]
        require(old["arm"] == arm and old["entry"] == entry, "prior candidate identity")
        attempt = dict(arm=arm, prior_sha256=sha(path),
                       inputs_sha256=pins[str(PRIOR / "inputs.json")], target_m=TARGET)
        save(out / f"{arm}.attempt.json", attempt)
        candidate = dict(attempt)
        candidate["status"] = "UNKNOWN"
        try:
            correction(model, entry, old, candidate)
            candidate["status"] = "SEALED"
        except ValueError as error:
            candidate["criterion"] = str(error)
        destination = out / f"{arm}.candidate.json"
        save(destination, candidate)
        save(out / f"{arm}.seal.json", dict(sha256=sha(destination), **attempt))


def review(out, report_dir, model, entries, pins):
    report_dir.mkdir(exist_ok=False)
    comparison = {}
    for arm in ARMS:
        path = out / f"{arm}.candidate.json"
        report = dict(arm=arm, status="UNKNOWN", sample_kind="PREDICTION", samples=[])
        try:
            old_path = PRIOR / path.name
            candidate, old = load(path), load(old_path)
            receipt = load(out / f"{arm}.seal.json")
            report["candidate_sha256"] = sha(path)
            require(receipt["sha256"] == report["candidate_sha256"] and
                    candidate["prior_sha256"] == sha(old_path) and
                    candidate["inputs_sha256"] == pins[str(PRIOR / "inputs.json")] and
                    candidate["arm"] == arm, "sealed candidate provenance")
            report["correction"] = {key: val for key, val in candidate.items() if key != "controls"}
            require(candidate["status"] == "SEALED", candidate.get("criterion", "candidate not sealed"))
            require(candidate["target_m"] == TARGET and candidate["selected_foot"] == old["selected_foot"],
                    "sealed correction target or foot identity")
            u, prior = np.asarray(candidate["controls"]), np.asarray(old["controls"])
            require(u.shape == (16, 4) and np.array_equal(u[:-1], prior[:-1]) and
                    np.array_equal(u[-1, 1:], prior[-1, 1:]), "command prefix or final body rates changed")
            delta = u[-1, 0] - prior[-1, 0]
            require(delta == candidate["delta_thrust_N"] and
                    abs(candidate["old_endpoint_gap_m"] + candidate["sensitivity_m_per_N"] * delta -
                        TARGET) <= BUDGET, "sealed affine correction residual")
            verify(model, entries[arm], candidate, report)
            report["status"] = "CONTINUOUS_NUMERICAL_WITNESS"
        except (ValueError, OSError, KeyError) as error:
            report["criterion"] = str(error)
        save(report_dir / f"{arm}.verification.json", report)
        event = report.get("event", {})
        margins = event.get("enclosure", {}).get("required_lower")
        v = np.asarray(event.get("foot_velocity_left_deck_mps", [])).reshape(-1, 3)
        comparison[arm] = dict(
            status=report["status"], criterion=report.get("criterion"),
            old_outcome=entries[arm]["old_outcome"], old_dwell=entries[arm]["old_dwell"],
            selected_foot=report.get("correction", {}).get("selected_foot"),
            delta_thrust_N=report.get("correction", {}).get("delta_thrust_N"),
            first_root_abs_s=event.get("abs_bracket_s"), root_width_s=event.get("bracket_width_s"),
            support_order=event.get("support_order"), potentially_first_feet=event.get("near_or_possible_feet"),
            remaining_to_deadline_s=event.get("remaining_at_latest_root_s"),
            normal_speed_left_mps=v[:, 2].tolist(), tangential_speed_left_mps=np.linalg.norm(v[:, :2], axis=1).tolist(),
            foot_proxy_upper=event.get("enclosure", {}).get("foot_proxy_upper"),
            center_proxy_upper=event.get("enclosure", {}).get("center_proxy_upper"),
            min_command_margin=np.min(report["box_slew_margins"]).item() if "box_slew_margins" in report else None,
            min_path39_sample_margin=min(report["path39_sample_min"]) if report.get("path39_sample_min") else None,
            min_terminal_enclosure_margin=min(margins) if margins else None,
            geometry=report.get("geometry"))
    save(report_dir / "comparison.json", comparison)
    save(report_dir / "provenance.json", dict(pinned_inputs=pins, accepted_remote_sha=ACCEPTED,
         source_sha256={p.name: sha(p) for p in sorted(HERE.iterdir()) if p.is_file()}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("seal", "verify"))
    parser.add_argument("output", type=Path)
    parser.add_argument("report", nargs="?", type=Path)
    args = parser.parse_args()
    require(args.output.resolve() == OUTPUT.resolve(), "use the designated evidence root")
    if args.report is not None:
        require(args.report.resolve().parent == OUTPUT.resolve(), "report must be a fresh child of evidence root")
    require(shutil.disk_usage(args.output).free >= 512 * 2**20, "free space below 512 MiB")
    model, entries, pins = identity()
    if args.action == "seal":
        seal(args.output, model, entries, pins)
    else:
        require(args.report is not None, "provide a fresh report directory")
        review(args.output, args.report, model, entries, pins)


if __name__ == "__main__":
    main()
