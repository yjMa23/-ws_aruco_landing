"""Recompute the twelve frozen signed gap envelopes without running a plant."""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
PRIOR = HERE.with_name("contact_dynamic_gap_contraction_offline")


def compile_cpp(name, output):
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-fno-fast-math", "-ffp-contract=off", str(HERE / name),
                    "-o", str(output)], check=True, timeout=60)


def pinned_inputs():
    data = {}
    for row in (HERE / "inputs.sha256").read_text().splitlines():
        digest, name = row.split("  ", 1)
        path = Path(name)
        if path.is_absolute() or ".." in path.parts:
            raise ValueError(f"expected relative input: {name}")
        raw = (ROOT / path).read_bytes()
        if hashlib.sha256(raw).hexdigest() != digest:
            raise ValueError(f"SHA-256 mismatch for {name}")
        data[name] = raw
    return data


def analyze(cli, data):
    spec = importlib.util.spec_from_file_location("prior_gap_check", PRIOR / "check.py")
    old = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(old)

    def read_prior(name):
        return data[str((PRIOR / name).relative_to(ROOT))]

    source = old.rows(data[old.REQUESTS])
    grid = old.rows(data[old.GRID])
    old.require(len(source) == len(grid) == 82, "unexpected archive length")
    previous = {(r["arm"], r["start_s"], r["target_s"]): r
                for r in old.rows(read_prior("results.jsonl"))}
    old.require(len(previous) == 12, "expected twelve previous results")
    independent = {r["arm"]: r for r in json.loads(read_prior("independent_summary.json"))}
    tracks = {arm: old.rows(data[f"{old.TRACKS}/{arm}.jsonl"]) for arm in old.ARMS}
    work = []
    for arm in old.ARMS:
        for start in old.STARTS:
            (request, reference), = [(r, b) for r, b in zip(source, grid, strict=True)
                                     if r["arm"] == arm and r["decision_s"] == start]
            query = {key: value for key, value in request.items()
                     if key not in ("reference_command", "provenance", "predicted_root_bracket_s")}
            query["candidates"] = [{"s": t} for t in old.TARGETS]
            work.append((arm, start, query, reference))

    process = subprocess.run([str(cli)], text=True, stdout=subprocess.PIPE, check=True, timeout=5,
                             input="".join(json.dumps(q, allow_nan=False) + "\n"
                                           for _, _, q, _ in work))

    def witness(pairs, field):
        pair = max(pairs, key=lambda p: p[field])
        value = pair[field]
        return {"feet": [pair["i"], pair["j"]], "spread_lower_m": value,
                "four_gaps_4mm": "EXCLUDED" if old.number(value) >
                old.number(math.nextafter(float(old.LIMIT + old.MARGIN), math.inf)) else "NOT_EXCLUDED"}

    results = []
    for (arm, start, query, reference), result in zip(work, old.rows(process.stdout), strict=True):
        old.require(result["status"] == "SCREENED", f"{arm} {start}: {result}")
        line, initial = old.bind_left(query, tracks[arm], arm)
        for target, candidate, signed in zip(old.TARGETS, result["old"]["candidates"],
                                             result["targets"], strict=True):
            prior, = [r for r in reference["candidates"] if r["s"] == target]
            old.require(candidate == prior and signed["s"] == target, "old screen mismatch")
            pairs = signed["pairs"]
            old.require([(p["i"], p["j"]) for p in pairs] ==
                        [(i, j) for i in range(4) for j in range(i + 1, 4)], "missing foot pair")
            baseline = previous[arm, start, target]
            # 用因果几何决定足身份。相对脚 0 的足间净空已足够排序。
            relative = [0.] + [-p["initial_gap_m"][0] for p in pairs if p["i"] == 0]
            i = max(range(4), key=relative.__getitem__)
            j = min(range(4), key=relative.__getitem__)
            old.require((i, j) == (baseline["high_foot"], baseline["low_foot"]),
                        f"archived extremal pair mismatch: {arm} {start} {relative}")
            fixed_prior = old.capacity(start, target, i, j, candidate)
            old.require(all(baseline[k] == v for k, v in fixed_prior.items()),
                        f"old fixed-pair mismatch: {arm} {start} {target} {fixed_prior}")
            first, second = sorted((i, j))
            fixed, = [p for p in pairs if (p["i"], p["j"]) == (first, second)]
            contraction = {
                scope: fixed[f"{scope}_change_m"][1] if i > j
                else -fixed[f"{scope}_change_m"][0] for scope in ("endpoint", "prefix")
            }
            fixed_need = fixed_prior["required_contraction_m"][0]
            fixed_screen = {scope: "EXCLUDED" if old.number(fixed_need) - old.number(cap) >
                            old.MARGIN else "NOT_EXCLUDED" for scope, cap in contraction.items()}
            observed = old.observation(tracks[arm], target, i, j, old.pair_gap(initial, i, j))
            residual = old.check_summary(independent[arm], start, target, initial, observed)
            for pair in pairs:
                a, b = pair["i"], pair["j"]
                start_gap = old.pair_gap(initial, a, b)
                gap_lo, gap_hi = map(old.number, pair["initial_gap_m"])
                # 归档使用绝对坐标计算。容差只用于独立观测诊断。
                tol = old.number(1e-12)
                old.require(gap_lo - tol <= start_gap <= gap_hi + tol,
                            f"archived initial geometry mismatch: {arm} {start} {pair}")
                if observed["target_sample_phase"] == "BEFORE_FIRST_TOUCH":
                    sample = tracks[arm][observed["target_step_line"] - 1]
                    delta = old.pair_gap(old.gaps(sample["metrics"]["gap_m"]), a, b) - start_gap
                    lower, upper = map(old.number, pair["endpoint_change_m"])
                    old.require(lower - tol <= delta <= upper + tol,
                                f"observed precontact counterexample: {arm} {start} {target} "
                                f"line {observed['target_step_line']} delta {float(delta)} {pair}")
                    pair["observed_precontact_change_m"] = float(delta)
            old_bound = witness(pairs, "old_remaining_lower_m")
            old.require(old_bound["four_gaps_4mm"] == prior["four_gaps_4mm"], "old cutoff mismatch")
            results.append({"arm": arm, "start_s": start, "target_s": target, "start_line": line,
                            "old": old_bound, "endpoint": witness(pairs, "endpoint_remaining_lower_m"),
                            "prefix": witness(pairs, "prefix_remaining_lower_m"),
                            "fixed": {"feet": [i, j], "old_contraction_upper_m": baseline["capacity_upper_m"],
                                      "required_contraction_lower_m": fixed_need,
                                      "endpoint_contraction_upper_m": contraction["endpoint"],
                                      "prefix_contraction_upper_m": contraction["prefix"],
                                      "old_4mm": fixed_prior["fixed_pair_screen"],
                                      "endpoint_4mm": fixed_screen["endpoint"],
                                      "prefix_4mm": fixed_screen["prefix"]},
                            "target_sample_phase": observed["target_sample_phase"],
                            "target_step_line": observed["target_step_line"],
                            "first_touch_s": observed["first_touch_s"],
                            "first_touch_foot": observed["first_touch_foot"],
                            "independent_spread_max_error_mm": residual, "pairs": pairs})
    old.require(len(results) == 12, "expected twelve results")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="run only synthetic fixtures")
    args = parser.parse_args()
    sys.dont_write_bytecode = True
    with tempfile.TemporaryDirectory(prefix="signed-gap-") as temp:
        executable = Path(temp) / "offline"
        if args.self_test:
            compile_cpp("test_envelope.cpp", executable)
            subprocess.run([str(executable)], check=True, timeout=5)
            print("Signed gap synthetic fixtures passed")
        else:
            data = pinned_inputs()
            compile_cpp("query.cpp", executable)
            for row in analyze(executable, data):
                print(json.dumps(row, separators=(",", ":"), allow_nan=False))


if __name__ == "__main__":
    main()
