"""Retain raw joint support and its certified intersection with the old envelope."""
import argparse
import json
import lzma
from pathlib import Path
from probe import load, records, require, save, write_requests


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True, type=Path)
    args = parser.parse_args()
    run = args.run.resolve()
    snapshot = load(run / "snapshot.json.xz")
    maxima, coverage, seen = {}, set(), set()
    for record in records(run / "range_native.jsonl.xz"):
        source, output = record["input"], record["output"]
        c = source["context"]
        identity = (c["cell"], c["axis"], c["derivative"], c["sign"], c["branch"])
        require(identity not in seen and source["op"] == "range", "duplicate/wrong range record")
        seen.add(identity)
        key = identity[:4]
        maxima[key] = max(maxima.get(key, -float("inf")), output[1])
        coverage.add(key)
    require(coverage == {(k, a, d, s) for k in range(200) for a in range(6)
                         for d in range(3) for s in (1, -1)}, "incomplete cell coverage")
    raw, intersection = [], []
    old = snapshot["continuous"]["cells"]
    for k in range(200):
        new_cell, shared_cell = [], []
        for axis in range(6):
            new_axis, shared_axis = [], []
            for d in range(3):
                lo, hi = -maxima[(k, axis, d, -1)], maxima[(k, axis, d, 1)]
                require(lo <= hi, "inverted raw joint error")
                a, b = old[k]["axis_error"][axis][d]
                left, right = max(lo, a), min(hi, b)
                require(left <= right, "certified enclosure contradiction")
                new_axis.append([lo, hi])
                shared_axis.append([left, right])
            new_cell.append(new_axis)
            shared_cell.append(shared_axis)
        raw.append(new_cell)
        intersection.append(shared_cell)
    save(run / "raw_joint_errors.json.xz", raw)
    save(run / "intersection_errors.json.xz", intersection)
    variants = [("original_taylor", [c["axis_error"] for c in old]), ("raw_joint", raw),
                ("certified_intersection", intersection)]
    count = write_requests(run / "geometry_requests.jsonl.xz", (dict(variant=name, origin=snapshot["origin"],
        axes=[a["curve"] for a in snapshot["axes"]], rate=snapshot["continuous"]["rate"], errors=errors)
        for name, errors in variants))
    save(run / "geometry_request_summary.json", dict(variants=count, cells_each=200,
         all_closed_subintervals_covered=True, no_estimated_or_executed_state_reset=True,
         no_GT_read=True, no_source_or_controller_qualification=True))
    print("COMPLETE_GEOMETRY_REQUESTS", count, len(seen), flush=True)


if __name__ == "__main__":
    main()
