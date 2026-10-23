"""Independent Fraction support and feasible-vertex checks; no solver imports.

The caller separately qualifies the complete physical rows and RHS version.
Matrix hashes bind the actual binary64 rows, not their physical provenance.
"""
import argparse
from fractions import Fraction as F
import hashlib
import itertools
import json
import lzma
import math
from pathlib import Path
import struct


def require(condition, message):
    if not condition:
        raise ValueError(message)


def finite(value):
    require(type(value) in (int, float) and math.isfinite(value), "nonfinite or nonnumeric value")
    return F(value)


def matrix(problem):
    n = problem["columns"]
    require(type(n) is int and n in (2, 7), "invalid column count")
    a, b = problem["a"], problem["b"]
    require(len(b) <= 2048 and len(a) == n*len(b), "invalid complete matrix shape")
    values, bounds = list(map(finite, a)), list(map(finite, b))
    return [values[i*n:(i+1)*n] for i in range(len(b))], bounds


def matrix_sha256(problem):
    """Match the original x86 C++ stored_matrix_sha256: A bytes then b bytes."""
    matrix(problem)
    return hashlib.sha256(b"".join(struct.pack("<d", x) for x in problem["a"]+problem["b"])).hexdigest()


def problem_sha256(problem):
    value = {key: problem[key] for key in ("columns", "a", "b")}
    matrix(value)
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def file_sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1048576), b''):
            digest.update(block)
    return digest.hexdigest()


def solve(rows, bounds):
    """Exact Gaussian elimination; singular candidate faces do not define a vertex."""
    n = len(bounds)
    augmented = [list(row)+[value] for row, value in zip(rows, bounds)]
    for j in range(n):
        pivot = next((i for i in range(j, n) if augmented[i][j]), None)
        if pivot is None:
            return None
        augmented[j], augmented[pivot] = augmented[pivot], augmented[j]
        divisor = augmented[j][j]
        augmented[j] = [x/divisor for x in augmented[j]]
        for i in range(n):
            if i != j:
                factor = augmented[i][j]
                augmented[i] = [x-factor*y for x, y in zip(augmented[i], augmented[j])]
    return [row[-1] for row in augmented]


def rank(rows):
    echelon = []
    for row in rows:
        row = list(row)
        for pivot, old in echelon:
            factor = row[pivot]
            row = [x-factor*y for x, y in zip(row, old)]
        pivot = next((i for i, x in enumerate(row) if x), None)
        if pivot is None:
            continue
        divisor = row[pivot]
        echelon.append((pivot, [x/divisor for x in row]))
    return len(echelon)


def independent(rows):
    return rank(rows) == len(rows)


def feasible_lower(problem, q, point):
    rows, bounds = matrix(problem)
    n = problem["columns"]
    require(len(point) == n and len(q) == n, "invalid lower witness shape")
    point, q = list(map(F, point)), list(map(F, q))
    require(all(abs(x) <= 1 for x in point), "lower witness outside unitbox")
    require(all(sum((a*x for a, x in zip(row, point)), F(0)) <= b
                for row, b in zip(rows, bounds)), "infeasible lower witness")
    return sum((a*x for a, x in zip(q, point)), F(0))


def lower_vertex(problem, q, primal, upper):
    rows, bounds = matrix(problem)
    n = problem["columns"]
    for j in range(n):
        for sign in (1, -1):
            rows.append([F(sign if k == j else 0) for k in range(n)])
            bounds.append(F(1))
    # A fixed finite candidate set checks nearby faces; it never relaxes a row.
    distances = [abs(float(b)-math.fsum(float(a)*x for a, x in zip(row, primal))) /
                 max(math.fsum(abs(float(a)) for a in row), 1e-300)
                 for row, b in zip(rows, bounds)]
    order = sorted(range(len(rows)), key=lambda i: (distances[i], i))
    nearby = order[:n+3]
    exact_primal = list(map(F, primal))
    violations = [sum((a*x for a, x in zip(row, exact_primal)), F(0))-b
                  for row, b in zip(rows, bounds)]
    value = sum((a*x for a, x in zip(q, exact_primal)), F(0))
    stats = dict(nearby_face_rank=rank([rows[i] for i in nearby]),
                 nearby_face_zero_columns=[j for j in range(n) if all(rows[i][j] == 0 for i in nearby)],
                 singular_vertices=0, infeasible_vertices=0,
                 raw_primal_feasible=max(violations) <= 0,
                 raw_primal_max_violation_exact=str(max(violations)),
                 raw_primal_lower_exact=str(value), raw_primal_gap_exact=str(upper-value))
    best = (value, exact_primal, None) if stats['raw_primal_feasible'] else None
    # A feasible binary64 point is already an exact rational lower witness;
    # a vertex is unnecessary, especially when nearby faces omit a coordinate.
    if best is not None and upper-value <= F(1e-7)*max(F(1), abs(value)):
        return best, 0, stats
    greedy = []
    for i in order:
        if independent([rows[k] for k in greedy]+[rows[i]]):
            greedy.append(i)
        if len(greedy) == n:
            break
    candidates = itertools.chain([tuple(greedy)], itertools.combinations(nearby, n))
    seen, attempts = set(), 0
    for ids in candidates:
        key = tuple(sorted(ids))
        if len(ids) != n or key in seen:
            continue
        seen.add(key)
        attempts += 1
        point = solve([rows[i] for i in ids], [bounds[i] for i in ids])
        if point is None:
            stats['singular_vertices'] += 1
            continue
        if any(sum((a*x for a, x in zip(row, point)), F(0)) > b for row, b in zip(rows, bounds)):
            stats['infeasible_vertices'] += 1
            continue
        value = sum((a*x for a, x in zip(q, point)), F(0))
        if best is None or value > best[0]:
            best = (value, point, ids)
        if upper-value <= F(1e-7)*max(F(1), abs(value)):
            break
    return best, attempts, stats


def verify_support(problem, record):
    rows, bounds = matrix(problem)
    checked_hash = False
    for source in (problem, record):
        if "matrix_sha256" in source:
            require(source["matrix_sha256"] == matrix_sha256(problem), "constraint SHA mismatch")
            checked_hash = True
        if "problem_sha256" in source:
            require(source["problem_sha256"] == problem_sha256(problem), "constraint JSON SHA mismatch")
            checked_hash = True
    n, result = problem["columns"], record["result"]
    require(result["valid"] is True and type(result["status"]) is int and result["status"] == 0,
            "invalid or failed solver result")
    require(record.get("timed_out", False) is False and result.get("timed_out", False) is False,
            "timed out result cannot be consumed")
    for key in ("prepare_s", "solve_s", "certify_s", "total_s"):
        if key in result:
            require(finite(result[key]) >= 0, "invalid timing sample")
    q, dual, primal = record["q"], result["dual"], result["primal"]
    require(len(q) == n and len(dual) == len(bounds) and len(primal) == n, "invalid support shape")
    q, dual = list(map(finite, q)), list(map(finite, dual))
    list(map(finite, primal))
    require(all(w >= 0 for w in dual), "negative raw dual")
    upper = finite(result["bound"] if "bound" in result else result["certified_bound"])
    rhs = sum((b*w for b, w in zip(bounds, dual)), F(0))
    residual = [q[j]-sum((row[j]*w for row, w in zip(rows, dual)), F(0)) for j in range(n)]
    residual_l1 = sum(map(abs, residual), F(0))
    require(upper >= rhs+residual_l1, "support upper underbounds exact certificate")
    if any(key in record for key in ("controls", "additive", "objective_pad", "upper")):
        require(all(key in record for key in ("controls", "additive", "objective_pad", "upper")),
                "incomplete interval objective certificate")
        controls, additive = record["controls"], record["additive"]
        require(len(controls) == n and len(additive) == 2, "invalid interval objective shape")
        pad = F(0)
        for pair, value in zip(controls, q):
            require(len(pair) == 2, "invalid objective interval")
            lo, hi = map(finite, pair)
            require(lo <= value <= hi, "objective midpoint outside interval")
            pad += max(value-lo, hi-value)
        lo, hi = map(finite, additive)
        require(lo <= hi and finite(record["objective_pad"]) >= pad, "objective interval underbound")
        require(finite(record["upper"]) >= upper+finite(record["objective_pad"])+hi,
                "final control upper underbound")
    best, attempts, stats = lower_vertex(problem, q, primal, upper)
    out = dict(pass_=False, upper=float(upper), upper_exact=str(upper), rhs_exact=str(rhs),
               residual_exact=list(map(str, residual)), residual_l1=float(residual_l1),
               residual_l1_exact=str(residual_l1), raw_negative_multipliers=0,
               constraint_identity_checked=checked_hash, attempted_vertices=attempts,
               lower=None, gap=None, GT_read=False, physical_rows_and_version_qualified_here=False)
    out.update(source_gate_pass=False, timing_deadline_evaluated_here=False, H_s=0)
    out.update(stats)
    if best is None:
        out["reason"] = "NO_EXACT_FEASIBLE_NEARBY_VERTEX"
    else:
        lower, point, ids = best
        require(feasible_lower(problem, q, point) == lower and upper >= lower,
                "lower witness contradicts upper certificate")
        gap, tolerance = upper-lower, F(1e-7)*max(F(1), abs(lower))
        out.update(lower=float(lower), lower_exact=str(lower), lower_point_exact=list(map(str, point)),
                   active_rows=list(ids) if ids is not None else [],
                   lower_method='binary64_primal' if ids is None else 'nearby_exact_vertex',
                   gap=float(gap), gap_exact=str(gap), tolerance_exact=str(tolerance),
                   pass_=gap <= tolerance, reason="PASS" if gap <= tolerance else "TIGHTNESS_GAP")
    out["pass"] = out.pop("pass_")
    return out


def verify(record):
    return verify_support(record["problem"], record)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrices", type=Path)
    parser.add_argument("--raw", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    matrices = None
    if args.matrices:
        with (lzma.open(args.matrices, "rt") if args.matrices.suffix == ".xz"
              else args.matrices.open()) as source:
            matrices = json.load(source)
    reports = []
    with (lzma.open(args.raw, "rt") if args.raw.suffix == ".xz" else args.raw.open()) as source:
        for line in source:
            record = json.loads(line)
            require(record["id"] == len(reports), "query order differs")
            try:
                proof = verify_support(matrices[record["matrix"]], record) if matrices is not None else verify(record)
            except (ValueError, KeyError, AssertionError) as error:
                proof = {"pass": False, "reason": str(error), "error_type": type(error).__name__}
            reports.append(dict(id=record["id"], **proof))
    require(bool(reports), "empty query set")
    report = dict(pass_math=all(x["pass"] for x in reports), queries=len(reports), proofs=reports,
                  GT_read=False, source_gate_pass=False, H_s=0,
                  inputs_sha256={"raw": file_sha256(args.raw),
                                 "matrices": file_sha256(args.matrices) if args.matrices else None})
    with args.output.open("x") as target:
        json.dump(report, target, indent=2, allow_nan=False)
        target.write("\n")
    print(json.dumps(dict(pass_math=report["pass_math"], queries=len(reports))))
    if not report["pass_math"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
