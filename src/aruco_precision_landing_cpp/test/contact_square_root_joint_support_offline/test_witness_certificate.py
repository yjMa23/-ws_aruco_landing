"""Execute the real fixed witness and independently certify it using Fraction."""
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from verify_synthetic import inside, lower_witness, need, number, problem


def main(binary):
    path = Path(__file__).with_name("fixtures") / "near_boundary_witness.json"
    original = path.read_bytes()
    need(hashlib.sha256(original).hexdigest() ==
         "9f04c090cf2d9233c22656628c4d342de2a5ee921191fa3cd5b6a37d87522dc1", "FIXED_FIXTURE_SHA")
    f = json.loads(original)
    run = subprocess.run([binary, str(path)], capture_output=True, text=True, check=True, timeout=15)
    output = json.loads(run.stdout)
    need(path.read_bytes() == original, "FIXTURE_CHANGED")
    need(all(output[k] == f[k] for k in ("problem", "raw", "center", "q")), "PROBE_INPUT_IDENTITY")
    rows, bounds = problem(f)
    need(f["problem"]["columns"] == 7 and len(rows) == 438, "FULL_ORIGINAL_P")
    w = output["witness"]
    need(w["kind"] == "MIX" and w["center"] == f["center"], "ORIGINAL_CENTER")
    value = lower_witness(f["problem"], f["q"], f["raw"], w)
    lower, upper = number(output["lower"]), number(f["upper"])
    need(lower <= number(f["constant_interval"][0]) + value, "ENDPOINT_LOWER")
    ids, weights = f["proof"]["rows"], list(map(number, f["proof"]["weights"]))
    need(ids == [210, 212, 241, 358, 382, 406] and len(weights) == 6 and min(weights) >= 0, "FIXED_NONNEGATIVE_PROOF")
    residual = [number(a)-sum((v*rows[i][j] for i, v in zip(ids, weights)), F(0))
                for j, a in enumerate(f["q"])]
    for value, interval in zip(residual, f["proof"]["residual"]):
        inside(value, interval)
    certified = sum((v*bounds[i] for i, v in zip(ids, weights)), F(0)) + sum(map(abs, residual), F(0))
    need(upper == number(f["proof"]["upper"]) and
         upper >= number(f["constant_interval"][1]) + certified, "FIXED_UPPER_CERTIFICATE")
    need(0 <= upper-lower <= number(1e-9*max(1., abs(output["lower"]))), "ORIGINAL_ENDPOINT_GAP")
    print(json.dumps(dict(passed=True, rows=len(rows), exact_feasible_mix=True,
                          fixed_upper_certified=True, gap=float(upper-lower))))


if __name__ == "__main__":
    main(sys.argv[1])
