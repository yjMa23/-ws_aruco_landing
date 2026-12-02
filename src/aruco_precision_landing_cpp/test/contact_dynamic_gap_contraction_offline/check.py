"""Compute fixed-pair contraction needs with the frozen free-flight envelope."""
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
OLD = HERE.with_name("contact_dynamic_window_support_numerical_domain_offline")
REQUESTS = "build/contact_dynamic_window_support_readiness_20261202/adoption_validation/rebuild/requests.jsonl"
GRID = "build/contact_dynamic_window_support_numerical_domain_20261202/verified/grid.jsonl"
TRACKS = "build/contact_dynamic_causal_pair_20261201"
ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
STARTS = (1001.600, 1001.700, 1001.750)
TARGETS = (1001.795, 1001.800)
LIMIT = Fraction(.004)
MARGIN = Fraction(1e-9)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), "non-finite or invalid number")
    return Fraction(value)


def reject_constant(value):
    raise ValueError(f"invalid JSON constant {value}")


def rows(content):
    return [json.loads(line, parse_constant=reject_constant) for line in content.splitlines()]


def pinned_inputs():
    data = {}
    for line in (HERE / "inputs.sha256").read_text().splitlines():
        digest, name = line.split("  ", 1)
        path = Path(name)
        require(not path.is_absolute() and ".." not in path.parts,
                f"expected a worktree-relative input path: {name}")
        raw = (ROOT / path).read_bytes()
        require(hashlib.sha256(raw).hexdigest() == digest, f"SHA-256 mismatch for {name}")
        data[name] = raw
    return data


def gaps(raw):
    require(len(raw) == 4, "expected four feet")
    return tuple(map(number, raw))


def validate_pair(i, j):
    require(type(i) is int and type(j) is int and 0 <= i < 4 and 0 <= j < 4 and i != j,
            "invalid foot pair")


def pair_gap(values, i, j):
    validate_pair(i, j)
    return values[i] - values[j]


def spread(values):
    return max(values) - min(values)


def outward(value, direction):
    nearest = float(value)
    if (Fraction(nearest) - value) * direction < 0:
        return math.nextafter(nearest, math.copysign(math.inf, direction))
    return nearest


def bounds(lo, hi):
    return [outward(lo, -1), outward(hi, 1)]


def capacity(now, target, i, j, screened):
    validate_pair(i, j)
    dt = number(target) - number(now)
    require(dt > 0, "non-positive remaining time")
    require(screened["status"] == "SCREENED" and screened["s"] == target, "invalid screen target")
    pair, = [p for p in screened["pairs"] if (p["i"], p["j"]) == tuple(sorted((i, j)))]
    lo, hi = map(number, pair["gap_difference_m"])
    if i > j:
        lo, hi = -hi, -lo
    upper = number(pair["change_upper_m"])
    require(0 <= lo <= hi and upper >= 0, "invalid initial extremal pair or capacity")
    low_need, high_need = max(0, lo - LIMIT), max(0, hi - LIMIT)
    return {
        "remaining_s": bounds(dt, dt),
        "initial_pair_gap_m": bounds(lo, hi),
        "required_contraction_m": bounds(low_need, high_need),
        "required_average_mps": bounds(low_need / dt, high_need / dt),
        "capacity_upper_m": float(upper),
        "capacity_average_upper_mps": outward(upper / dt, 1),
        "excess_lower_m": outward(low_need - upper, -1),
        "fixed_pair_screen": "EXCLUDED" if low_need - upper > MARGIN else "NOT_EXCLUDED",
        "prior_all_pairs_screen": screened["four_gaps_4mm"],
        "relative_path_upper_rad": screened["relative_path_upper_rad"],
    }


def bind_left(request, track, arm):
    now = request["decision_s"]
    line, row = next((i, r) for i, r in enumerate(track, 1)
                     if r["kind"] == "ADOPT" and r["time_abs_s"] == now)
    prev = [r for r in track[:line - 1] if r["kind"] == "ADOPT"][-1]
    qstate = request["state"]
    previous = request["previous"]
    require(track[0]["arm"] == arm == request["arm"] and
            previous["identity"] == row["old_id"] == prev["identity"] and
            previous["u"] == row["old"] == prev["u"] and
            previous["adopted_s"] == prev["time_abs_s"] and
            qstate["epoch"] == previous["epoch"] == row["epoch"] == prev["epoch"] and
            qstate["sample_s"] == request["next_adoption_s"] == now and
            qstate["contacted"] is row["before"]["contacted"] is False and
            qstate["q_wxyz"] == row["before"]["packed"][6:10] and
            qstate["omega_body_frd_radps"] == row["before"]["packed"][10:13],
            "invalid archived left-state or previous binding")
    return line, gaps(row["metrics"]["gap_m"])


def observation(track, target, i, j, start_gap):
    target_time = number(target)
    line, sample = next((k, r) for k, r in enumerate(track, 1)
                        if r["kind"] == "STEP" and r["end_abs_s"] == target)
    event_line, event = next((k, r["event"]) for k, r in enumerate(track, 1) if r.get("event"))
    first_touch = event["time_abs_s"]
    cutoff = number(first_touch)
    foot = event["foot"]
    require(type(foot) is int and 0 <= foot < 4, "invalid first-touch foot")
    phase = "AT_FIRST_TOUCH"
    if target_time < cutoff:
        phase = "BEFORE_FIRST_TOUCH"
    elif target_time > cutoff:
        phase = "AFTER_FIRST_TOUCH"
    values = gaps(sample["metrics"]["gap_m"])
    event_gaps = gaps(event["metrics"]["gap_m"])
    return {
        "target_step_line": line,
        "target_pair_gap_m": float(pair_gap(values, i, j)),
        "target_spread_m": float(spread(values)),
        "sampled_contraction_m": float(start_gap - pair_gap(values, i, j)),
        "target_sample_phase": phase,
        "first_touch_line": event_line,
        "first_touch_s": first_touch,
        "first_touch_foot": foot,
        "first_touch_left_pair_gap_m": float(pair_gap(event_gaps, i, j)),
        "first_touch_left_spread_m": float(spread(event_gaps)),
    }


def check_summary(summary, now, target, initial, observed):
    checkpoint, = [r for r in summary["checkpoints"] if r["s"] == now]
    errors = [abs(float(spread(initial) * 1000) - checkpoint["spread_mm"])]
    if target == summary["last_precontact_sample"]["s"]:
        errors.append(abs(observed["target_spread_m"] * 1000 -
                          summary["last_precontact_sample"]["spread_mm"]))
    require(max(errors) <= 1e-9 and
            observed["first_touch_s"] == summary["first_touch_s"] and
            observed["first_touch_foot"] == summary["first_touch_foot"],
            "independent historical diagnosis mismatch")
    return max(errors)


def main():
    data = pinned_inputs()
    source = rows(data[REQUESTS])
    baseline = rows(data[GRID])
    require(len(source) == len(baseline) == 82, "unexpected archive length")
    independent = {r["arm"]: r for r in json.loads(data[str((HERE / "independent_summary.json").relative_to(ROOT))])}
    work = []
    for arm in ARMS:
        name = f"{TRACKS}/{arm}.jsonl"
        track = rows(data[name])
        require(hashlib.sha256(data[name]).hexdigest() == independent[arm]["sha256"],
                "independent track digest mismatch")
        for now in STARTS:
            (original, old), = [(r, b) for r, b in zip(source, baseline)
                                if r["arm"] == arm and r["decision_s"] == now]
            line, initial = bind_left(original, track, arm)
            i = max(range(4), key=initial.__getitem__)
            j = min(range(4), key=initial.__getitem__)
            # Only fields needed by the envelope enter the query.
            query = {key: value for key, value in original.items()
                     if key not in ("reference_command", "provenance", "predicted_root_bracket_s")}
            query["candidates"] = [{"s": t} for t in TARGETS]
            work.append((arm, now, line, initial, i, j, query, old, track))

    with tempfile.TemporaryDirectory(prefix="gap-contraction-") as directory:
        cli = Path(directory) / "query"
        subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-fno-fast-math", "-ffp-contract=off", str(OLD / "query.cpp"),
                        "-o", str(cli)], check=True, timeout=60)
        output = subprocess.run([str(cli)], input="".join(json.dumps(item[6], allow_nan=False) + "\n"
                                for item in work), text=True, capture_output=True, check=True, timeout=5)
    results = []
    for (arm, now, line, initial, i, j, _, old, track), result in zip(work, rows(output.stdout), strict=True):
        require(result["status"] == "SCREENED" and result["decision_s"] == now, "invalid screen anchor")
        for target, candidate in zip(TARGETS, result["candidates"], strict=True):
            prior, = [r for r in old["candidates"] if r["s"] == target]
            require(candidate == prior, "prior numerical-domain candidate mismatch")
            bound = capacity(now, target, i, j, candidate)
            witness = max(prior["pairs"], key=lambda p: p["remaining_lower_m"])
            initial_gap = pair_gap(initial, i, j)
            lo, hi = bound["initial_pair_gap_m"]
            # Archived sampled gaps were computed with rounded absolute positions.
            require(lo - 1e-12 <= initial_gap <= hi + 1e-12, "geometry disagrees with archive")
            observed = observation(track, target, i, j, initial_gap)
            residual = check_summary(independent[arm], now, target, initial, observed)
            results.append({"arm": arm, "start_s": now, "target_s": target, "start_adopt_line": line,
                            "high_foot": i, "low_foot": j, "initial_sample_spread_m": float(spread(initial)),
                            **bound, "prior_spread_lower_m": prior["spread_lower_m"],
                            "prior_spread_witness_feet": [witness["i"], witness["j"]],
                            "history": observed, "independent_spread_max_error_mm": residual})
    require(len(results) == 12, "expected twelve combinations")
    for result in results:
        print(json.dumps(result, allow_nan=False, separators=(",", ":")))


if __name__ == "__main__":
    main()
