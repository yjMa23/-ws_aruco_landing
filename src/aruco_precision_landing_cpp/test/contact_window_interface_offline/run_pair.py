"""Run one frozen pair, retaining both arms and rendering the original samples."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import selectors
import subprocess
import time

SCENARIO_SHA = "b89dd4c01a13b2ad236d38614a32139dc307ee471f896934e3fd614652be7249"
LIBRARY_SHA = {
    "CENTER_RELATIVE": "25d62ae848f497c8d97463d99555a0e6eb2ffe2bd92df24a3601236a7d9667a8",
    "CONTACT_POINT": "b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7",
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_arm(directory, arm, binary, library, scenario):
    argv = [binary, library, LIBRARY_SHA[arm]]
    result = {"arm": arm, "argv": argv, "terminal": None}
    start = time.monotonic()
    with (directory / f"{arm}.jsonl").open("x") as evidence, (
        directory / f"{arm}.stderr.log"
    ).open("x") as errors:
        proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=errors)
        selector = selectors.DefaultSelector()
        selector.register(proc.stdout, selectors.EVENT_READ)

        def call(request, evidence=evidence):
            evidence.write(json.dumps({"request": request}) + "\n")
            evidence.flush()
            proc.stdin.write((json.dumps(request) + "\n").encode())
            proc.stdin.flush()
            if not selector.select(10):
                raise TimeoutError("response exceeded 10 s")
            raw = proc.stdout.readline(2**20)
            evidence.write(raw.decode(errors="replace"))
            evidence.flush()
            return json.loads(raw)

        try:
            init = call(scenario)
            assert init["status"] == "INITIALIZED", init
            assert init["loaded_library_sha256"] == LIBRARY_SHA[arm]
            assert Path(init["loaded_library"]) == Path(library).resolve()
            q = call({"action": "query"})
            counts = dict.fromkeys(("both", "commit_only", "wait_only", "neither"), 0)
            for _ in range(11):
                assert q["status"] == "QUERY", q
                commit, wait = q["commit_feasible"], q["wait_feasible"]
                category = ("both" if wait else "commit_only") if commit else (
                    "wait_only" if wait else "neither")
                counts[category] += 1
                if not (commit or wait):
                    result["terminal"] = {"status":"NO_QUALIFIED_ACTION",
                                          "reason": q["candidate_reason"]}
                    break
                decision = "COMMIT" if commit else "WAIT"
                response = call({"action": "execute", "decision": decision,
                                 "query_id": q["query_id"]})
                if response["status"] != "WAIT_ADVANCED":
                    result["terminal"] = {k: v for k, v in response.items() if k != "trace"}
                    for sample in response.get("trace", []):
                        if "applied" in sample and sample["kind"] == "TASK":
                            assert sample["applied"] == sample["witness_u0"]
                            assert sample["owner_terminal_eligible"]
                    identity = {key: response[key] for key in (
                        "episode_id", "decision_time_abs_s", "forecast_sequence",
                        "configuration_fingerprint")}
                    assert "query_id" not in response and "next_query" not in response
                    with (directory / f"{arm}.terminal-replay.jsonl").open("x") as replay:
                        assert call(dict(identity, action="query"), replay) == response
                        assert call(dict(identity, action="execute", decision=decision,
                                         query_id=q["query_id"]), replay) == response
                        stale = dict(identity, action="query",
                                     decision_time_abs_s=q["decision_time_abs_s"])
                        if stale["decision_time_abs_s"] != identity["decision_time_abs_s"]:
                            assert call(stale, replay)["status"] == "STALE_QUERY"
                    break
                q = response["next_query"]
            result["action_counts"] = counts
        except (AssertionError, OSError, TimeoutError, ValueError, KeyError) as error:
            result["error"] = str(error)
        finally:
            selector.close()
            proc.stdin.close()
            try:
                result["process_rc"] = proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                result["process_rc"] = proc.wait()
            proc.stdout.close()
    result["wall_s"] = time.monotonic() - start
    return result


def plot(directory, scenario):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    fig, axes = plt.subplots(5, 1, sharex=True, figsize=(9, 9))
    origin = scenario["epoch_origin_s"]
    labels = ("Minimum gap [m]", "Minimum foot vn [m/s]", "Maximum foot vt [m/s]",
              "Loaded feet [count]", "Longest sampled quiet [s]")
    for color, arm in zip(("tab:blue", "tab:orange"), LIBRARY_SHA):
        times, gap, vn, vt, feet, quiet = [], [], [], [], [], []
        with (directory / f"{arm}.jsonl").open() as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                for sample in row.get("trace", []):
                    value = sample.get("actual_metrics") if sample["kind"] == "TASK" else sample
                    if not value or "gap_m" not in value:
                        continue
                    times.append(sample["time_s"] - origin)
                    gap.append(min(value["gap_m"]))
                    vn.append(min(value["vn_mps"]))
                    vt.append(max(value["vt_mps"]))
                    feet.append(sample.get("loaded_feet", float("nan")))
                    quiet.append(sample.get("longest_sampled_quiet_s", float("nan")))
                first = row.get("first_contact")
                if first:
                    for axis in axes:
                        axis.axvline(first["time_s"]-origin, color=color, alpha=.4, linestyle=":")
        for axis, values in zip(axes, (gap, vn, vt, feet, quiet)):
            axis.plot(times, values, color=color, label=arm, marker=".", markersize=2)
    for axis, label in zip(axes, labels):
        axis.set_ylabel(label)
        axis.axvline(scenario["precontact_terminal_time_abs_s"]-origin, color="black",
                     linestyle="--", linewidth=.8)
        axis.grid(alpha=.2)
    axes[0].legend()
    axes[-1].set_xlabel("Time from epoch [s]")
    axes[-1].set_xlim(-.02, scenario["mission_deadline_abs_s"]-origin+.02)
    fig.suptitle("Independent synthetic plant samples | dashed = precontact Tc")
    fig.tight_layout()
    fig.savefig(directory / "timeline.svg")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenario", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("center_binary")
    parser.add_argument("center_library")
    parser.add_argument("contact_binary")
    parser.add_argument("contact_library")
    args = parser.parse_args()
    scenario = json.loads(args.scenario.read_text())
    args.output.mkdir()
    (args.output / "frozen_input.json").write_bytes(args.scenario.read_bytes())
    arms = list(zip(LIBRARY_SHA, (args.center_binary, args.contact_binary),
                    (args.center_library, args.contact_library)))
    manifest = {
        "scenario_sha256": digest(args.scenario), "seed": scenario["scene"]["seed"],
        "binaries": {a: digest(Path(b)) for a, b, _ in arms},
        "library_sha256": {a: digest(Path(l)) for a, _, l in arms},
    }
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    assert manifest["scenario_sha256"] == SCENARIO_SHA
    assert manifest["library_sha256"] == LIBRARY_SHA
    results = []
    for arm, binary, library in arms:
        try:
            results.append(run_arm(args.output, arm, binary, library, scenario))
        except (OSError, ValueError) as error:
            results.append({"arm": arm, "error": str(error)})
    (args.output / "pair.json").write_text(json.dumps(results, indent=2) + "\n")
    with (args.output / "pair.csv").open("x") as stream:
        columns = ("arm", "status", "reason", "terminal_time_abs_s", "coverage_end_abs_s",
                   "first_time", "first_foot", "vn_mps", "vt_mps", "rebound_sampled",
                   "max_loaded_foot_slip_speed_mps", "four_foot_support_time_abs_s",
                   "longest_sampled_quiet_s", "dwell_100ms", "dwell_1s")
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for r in results:
            row = r.get("terminal") or {"status": "RUN_ERROR", "reason": r.get("error")}
            first = row.get("first_contact") or {}
            values = {k: row.get(k) for k in columns}
            values.update(arm=r["arm"], first_time=first.get("time_s"),
                          first_foot=first.get("foot_index"), vn_mps=first.get("vn_mps"),
                          vt_mps=first.get("vt_mps"),
                          coverage_end_abs_s=row.get("decision_time_abs_s"),
                          terminal_time_abs_s=scenario["precontact_terminal_time_abs_s"])
            writer.writerow(values)
    plot(args.output, scenario)
    return int(any(r.get("process_rc") != 0 or r.get("error") for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
