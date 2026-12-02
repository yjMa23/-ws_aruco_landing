"""Read the two sealed offline traces and locate sampled crossings of the 4 mm spread bound."""
import hashlib
import json
import math
import sys
from pathlib import Path

PINS = {
    "CENTER_RELATIVE": "97c371be5f0bbee9a836d058635d1a1783b7239c8e1c2819a2a0451faf42d7ac",
    "CONTACT_POINT": "790ca634231a70114dce665606fd604dd6f5058e5b6aa980edb9a29cd17b0f07",
}

def measure(time, metrics):
    gaps = metrics["gap_m"]
    if len(gaps) != 4 or not all(math.isfinite(x) for x in gaps):
        raise ValueError("Expected four finite foot gaps")
    return {"s": time, "spread_mm": 1000 * (max(gaps) - min(gaps))}

def summarize(root, arm, pin):
    raw = (root / f"{arm}.jsonl").read_bytes()
    if hashlib.sha256(raw).hexdigest() != pin:
        raise ValueError(f"Input digest mismatch for {arm}")
    rows = [json.loads(line) for line in raw.splitlines()]
    start, = [row for row in rows if row["kind"] == "START"]
    steps = [row for row in rows if row["kind"] == "STEP"]
    event, = [row["event"] for row in steps if row["event"]]
    samples = [measure(start["time_abs_s"], start["metrics"])]
    last_time = start["time_abs_s"]
    for row in steps:
        end = row["end_abs_s"]
        if row["failure"] or abs(last_time - row["start_abs_s"]) > 1e-9 or abs(end - last_time - .005) > 1e-9:
            raise ValueError(f"Failed or discontinuous step in {arm}")
        last_time = end
        if end < event["time_abs_s"]:
            if row["next_or_trial"]["contacted"]:
                raise ValueError("Unexpected contact before first root")
            samples.append(measure(end, row["metrics"]))
    over = [s["spread_mm"] > 4 for s in samples]
    changes = [{"to_over": over[i], "before": samples[i-1], "after": samples[i]}
               for i in range(1, len(samples)) if over[i] != over[i-1]]
    checkpoints = [s for s in samples if s["s"] in (1001.6, 1001.7, 1001.75)]
    if len(checkpoints) != 3:
        raise ValueError("Missing checkpoint")
    return {"arm": arm, "sha256": pin, "first_sample": samples[0], "last_precontact_sample": samples[-1],
            "sample_count": len(samples), "over_count": sum(over), "changes": changes,
            "checkpoints": checkpoints, "first_touch_s": event["time_abs_s"], "first_touch_foot": event["foot"]}

if __name__ == "__main__":
    root = Path(sys.argv[1])
    print(json.dumps([summarize(root, arm, pin) for arm, pin in PINS.items()], indent=2))
