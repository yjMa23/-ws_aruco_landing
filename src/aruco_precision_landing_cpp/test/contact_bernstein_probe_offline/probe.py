"""Construct fixed development requests; the native certified kernel evaluates them."""
import argparse
import collections
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
import os
from pathlib import Path
import time
from construction import RowPool, candidate_transform, polynomials, require, bounds


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def load(path):
    with (lzma.open(path, "rt") if str(path).endswith(".xz") else path.open()) as source:
        return json.load(source)


def save(path, value):
    with (lzma.open(path, "xt", preset=1) if str(path).endswith(".xz") else path.open("x")) as target:
        json.dump(value, target, separators=(",", ":"), allow_nan=False)
        target.write("\n")
    with path.open("rb") as source:
        os.fsync(source.fileno())


def records(path):
    with lzma.open(path, "rt") as source:
        for line in source:
            yield json.loads(line)


def write_requests(path, values):
    count = 0
    with lzma.open(path, "xt", preset=1) as target:
        for count, value in enumerate(values, 1):
            value["id"] = count - 1
            target.write(json.dumps(value, separators=(",", ":"), allow_nan=False) + "\n")
    with path.open("rb") as source:
        os.fsync(source.fileno())
    return count


def source_contexts(raw, selected_frame):
    pool, proofs, snapshot, summary = RowPool(), [], None, None
    frames = raw_records = 0
    for event in records(raw):
        raw_records += 1
        pool.apply(event)
        kind = event["record"]
        if kind == "current_query_proof" and event["frame_id"] == selected_frame:
            proofs.append(event)
        elif kind == "frame":
            require(event["id"] == frames and event["episode"] == 0, "prefix frame order")
            frames += 1
            if event["id"] == selected_frame:
                snapshot = event
        elif kind == "summary":
            require(summary is None, "duplicate summary")
            summary = event
    require(frames == selected_frame + 1 and summary is not None and summary["frames"] == frames
            and snapshot is not None and snapshot["ready"] and snapshot["proof_snapshot"], "incomplete frozen prefix")
    expected = {(axis, leaf["id"]) for axis, item in enumerate(snapshot["axes"]) for leaf in item["retained"]}
    require(len(proofs) == len(expected) and {(e["axis"], e["leaf"]) for e in proofs} == expected, "missing/duplicate retained leaf proof")
    contexts = []
    for event in proofs:
        axis, spec = event["axis"], event["spec"]
        source_axis = snapshot["axes"][axis]
        current = source_axis["current_time"]
        require(event["query_time"] == current == source_axis["curve"]["reference"]
                and event["time"] == snapshot["origin"] and current <= snapshot["origin"]
                and F(snapshot["origin"]) - F(current) <= 1, "reference clock differs")
        require(source_axis["curve"]["kind"] == "current_state_taylor", "wrong nominal reference")
        frequency_interval = event["interval"]
        if spec["harmonic"]:
            require(len(frequency_interval) == 2 and .1 <= frequency_interval[0] <= frequency_interval[1] <= 3
                    and frequency_interval[0] <= spec["frequency"] <= frequency_interval[1], "leaf frequency identity")
            require(F(spec["radius"]) >= max(F(spec["frequency"])-F(frequency_interval[0]),
                                             F(frequency_interval[1])-F(spec["frequency"])), "frequency radius underbound")
            omega = max(map(abs, frequency_interval))
        else:
            require(frequency_interval is None, "affine frequency interval")
            omega = 0.
        selected = []
        keys = set()
        for support in event["supports"]:
            d, sign = support["derivative"], support["sign"]
            require((d, sign) not in keys and d in (0, 1, 2) and sign in (-1, 1) and support["tau"] == 0., "current support identity")
            keys.add((d, sign))
            problem = pool.selected(event, support["rows"])
            matrix, reason = candidate_transform(problem)
            selected.append(dict(derivative=d, sign=sign, rows=support["rows"], problem=problem,
                                 transform=matrix, candidate_reason=reason))
        require(keys == {(d, s) for d in range(3) for s in (-1, 1)}, "incomplete current objectives")
        mean = source_axis["curve"]["mean_pva"]
        contexts.append(dict(index=len(contexts), episode=event["episode"], axis=axis,
                             generation=event["axis_generation"], leaf=event["leaf"], rhs_revision=event["rhs_revision"],
                             spec=spec, frequency_interval=frequency_interval, current_time=current,
                             mean_pva=mean, omega_max=omega, selected=selected,
                             polynomial=polynomials(spec, current, mean, omega)))
    return snapshot, contexts, dict(records=raw_records, frames=frames, retained_leaves=len(contexts),
        by_axis=dict(collections.Counter(c["axis"] for c in contexts)), rows_published=pool.rows_published,
        rows_refreshed=pool.rows_refreshed, rhs_updates=pool.rhs_updates,
        candidates=dict(collections.Counter(s["candidate_reason"] for c in contexts for s in c["selected"])))


def power_requests(contexts, domains):
    for context in contexts:
        polynomial, n = context["polynomial"], len(context["spec"]["scale"])
        for d in range(3):
            for branch, (left, right) in enumerate(domains):
                for j in range(n):
                    yield dict(op="power", coefficients=[row[j] for row in polynomial["directions"][d]],
                               left=left, right=right, context=dict(leaf=context["index"], derivative=d, branch=branch, column=j))
                for signed, sign in enumerate([1, -1]):
                    yield dict(op="power", coefficients=polynomial["additive"][d][signed], left=left, right=right,
                               context=dict(leaf=context["index"], derivative=d, branch=branch, sign=sign))


def power_outputs(run):
    result = {}
    for record in records(run / "power_native.jsonl.xz"):
        value = record["input"]
        require(value["op"] == "power", "wrong power record")
        meta = value["context"]
        key = (meta["leaf"], meta["derivative"], meta["branch"],
               "q" if "column" in meta else "a", meta.get("column", meta.get("sign")))
        require(key not in result, "duplicate power output")
        result[key] = record["output"]
    return result


def support_requests(contexts, domains, outputs):
    for context in contexts:
        index, n = context["index"], len(context["spec"]["scale"])
        for d in range(3):
            for branch in range(len(domains)):
                columns = [outputs[(index, d, branch, "q", j)] for j in range(n)]
                require(all(len(column) == 8 for column in columns), "missing direction controls")
                for sign in [1, -1]:
                    selected = next(s for s in context["selected"] if s["derivative"] == d and s["sign"] == sign)
                    controls = [[column[k] if sign == 1 else [-column[k][1], -column[k][0]]
                                 for column in columns] for k in range(8)]
                    yield dict(op="support", problem=selected["problem"], transform=selected["transform"],
                               controls=controls, additive=outputs[(index, d, branch, "a", sign)],
                               context=dict(leaf=index, axis=context["axis"], derivative=d, branch=branch, sign=sign))


def aggregate_support(run, contexts, domains):
    values, owners, seen = {}, {}, set()
    for record in records(run / "support_native.jsonl.xz"):
        source = record["input"]
        require(source["op"] == "support" and len(record["output"]) == 8, "wrong support output")
        meta = source["context"]
        identity = (meta["leaf"], meta["derivative"], meta["branch"], meta["sign"])
        require(identity not in seen, "duplicate leaf support")
        seen.add(identity)
        key = (meta["axis"], meta["derivative"], meta["branch"], meta["sign"])
        if key not in values:
            values[key], owners[key] = [-math.inf] * 8, [-1] * 8
        for k, proof in enumerate(record["output"]):
            upper = proof["upper"]
            require(math.isfinite(upper), "nonfinite support control")
            if upper > values[key][k]:
                values[key][k], owners[key][k] = upper, meta["leaf"]
    expected = {(c["index"], d, b, s) for c in contexts for d in range(3)
                for b in range(len(domains)) for s in (1, -1)}
    require(seen == expected, "some physical leaf/objective omitted")
    return [dict(axis=key[0], derivative=key[1], branch=key[2], sign=key[3],
                 controls=values[key], owners=owners[key]) for key in sorted(values)]


def range_requests(snapshot, aggregate, domains):
    lookup = {(a["axis"], a["derivative"], a["branch"], a["sign"]): a for a in aggregate}
    origin = F(snapshot["origin"])
    for cell in range(200):
        left, right = float(cell/200), float((cell+1)/200)
        for axis in range(6):
            current = F(snapshot["axes"][axis]["current_time"])
            h0, h1 = origin + F(left) - current, origin + F(right) - current
            require(0 <= h0 <= h1 <= 2, "elapsed outside frozen causal domain")
            for branch, (a, b) in enumerate(domains):
                lo, hi = max(h0, F(a)), min(h1, F(b))
                if lo > hi:
                    continue
                outer = bounds((lo-F(a))/(F(b)-F(a)), (hi-F(a))/(F(b)-F(a)))
                normalized = [max(0., outer[0]), min(1., outer[1])]
                for d in range(3):
                    for sign in [1, -1]:
                        source = lookup[(axis, d, branch, sign)]
                        yield dict(op="range", controls=[[x, x] for x in source["controls"]], normalized=normalized,
                                   context=dict(cell=cell, start=left, end=right, axis=axis, derivative=d,
                                                branch=branch, sign=sign, exact_h=[str(h0), str(h1)]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--step", choices=["power", "support", "range"], required=True)
    args = parser.parse_args()
    run = args.run.resolve()
    root = run.parents[1]
    protocol = load(run / "protocol_before_implementation.json")
    domains = protocol["analysis_domains"]
    start = time.monotonic()
    if args.step == "power":
        raw = root / protocol["input_raw"]
        require(sha(raw) == protocol["input_raw_sha256"], "original raw hash differs")
        snapshot, contexts, counts = source_contexts(raw, protocol["selected_frame"])
        save(run / "snapshot.json.xz", snapshot)
        save(run / "leaf_contexts.json.xz", contexts)
        save(run / "causal_row_identity.json", counts)
        requests = power_requests(contexts, domains)
    elif args.step == "support":
        contexts = load(run / "leaf_contexts.json.xz")
        requests = support_requests(contexts, domains, power_outputs(run))
    else:
        contexts, snapshot = load(run / "leaf_contexts.json.xz"), load(run / "snapshot.json.xz")
        aggregate = aggregate_support(run, contexts, domains)
        save(run / "aggregate_controls.json.xz", aggregate)
        requests = range_requests(snapshot, aggregate, domains)
    target = run / (args.step + "_requests.jsonl.xz")
    count = write_requests(target, requests)
    save(run / (args.step + "_construction_receipt.json"), dict(records=count, input_sha256=sha(target),
        input_bytes=target.stat().st_size, elapsed_s=time.monotonic()-start, GT_read=False,
        offline_construction_not_source_or_adoption_timing=True))
    print(args.step, count, flush=True)


if __name__ == "__main__":
    main()
