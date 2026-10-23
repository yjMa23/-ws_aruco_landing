"""Exact Fraction proof checks; no native solver or exported candidate is an oracle."""
import argparse
from fractions import Fraction as F
import itertools
import json
import math
from pathlib import Path


def require(condition, message):
    if not condition:
        raise ValueError(message)


def pair(value):
    require(len(value) == 2 and all(type(x) in (int, float) and math.isfinite(x) for x in value)
            and value[0] <= value[1], "invalid interval")
    return tuple(map(F, value))


def solve(matrix, rhs):
    n = len(rhs)
    values = [[F(x) for x in row] + [F(y)] for row, y in zip(matrix, rhs)]
    for column in range(n):
        pivot = next((i for i in range(column, n) if values[i][column]), None)
        if pivot is None:
            return None
        values[column], values[pivot] = values[pivot], values[column]
        scale = values[column][column]
        values[column] = [x / scale for x in values[column]]
        for i in range(n):
            if i != column:
                scale = values[i][column]
                values[i] = [a - scale * b for a, b in zip(values[i], values[column])]
    return [row[-1] for row in values]


def vertices(problem):
    n = problem["columns"]
    rows = [list(map(F, problem["a"][i*n:(i+1)*n])) for i in range(len(problem["b"]))]
    bounds = list(map(F, problem["b"]))
    # The seven-dimensional cases are exact boxes, optionally with diagonal faces.
    if n > 2:
        limits = [[F(-1), F(1)] for _ in range(n)]
        for row, rhs in zip(rows, bounds):
            active = [i for i, x in enumerate(row) if x]
            require(len(active) == 1, "unhandled high-dimensional vertex oracle")
            j = active[0]
            if row[j] > 0:
                limits[j][1] = min(limits[j][1], rhs / row[j])
            else:
                limits[j][0] = max(limits[j][0], rhs / row[j])
        return list(itertools.product(*limits))
    for j in range(n):
        for sign in [-1, 1]:
            rows.append([F(sign if k == j else 0) for k in range(n)])
            bounds.append(F(1))
    result = []
    for indices in itertools.combinations(range(len(rows)), n):
        value = solve([rows[i] for i in indices], [bounds[i] for i in indices])
        if value is not None and all(sum(a*x for a, x in zip(row, value)) <= rhs
                                     for row, rhs in zip(rows, bounds)):
            if value not in result:
                result.append(value)
    return result


def support(source, output):
    p = source["problem"]
    n, m = p["columns"], len(p["b"])
    require(len(output) == len(source["controls"]), "control count differs")
    points = vertices(p)
    require(bool(points), "test fixture unexpectedly empty")
    checks = 0
    for control, additive, proof in zip(source["controls"], source["additive"], output):
        q, plus = list(map(pair, control)), pair(additive)
        midpoint = list(map(F, proof["q_mid"]))
        weights = list(map(F, proof["weights"]))
        require(len(midpoint) == n and len(weights) == m and all(x >= 0 for x in weights), "invalid certificate shape/sign")
        require(all(lo <= x <= hi for (lo, hi), x in zip(q, midpoint)), "midpoint outside input")
        required_pad = sum(max(abs(lo-x), abs(hi-x)) for (lo, hi), x in zip(q, midpoint))
        require(F(proof["objective_pad"]) >= required_pad, "objective interval underbound")
        exact = sum(F(rhs) * w for rhs, w in zip(p["b"], weights))
        exact += sum(abs(midpoint[j] - sum(weights[i] * F(p["a"][i*n+j]) for i in range(m))) for j in range(n))
        require(F(proof["support_bound"]) >= exact, "sparse support certificate underbound")
        require(F(proof["upper"]) >= F(proof["support_bound"]) + F(proof["objective_pad"]) + plus[1], "final control underbound")
        if proof["unitbox"]:
            require(all(x == 0 for x in weights), "unitbox claim with nonzero weights")
        for point in points:
            exact = plus[1] + sum(max(lo*x, hi*x) for (lo, hi), x in zip(q, point))
            require(F(proof["upper"]) >= exact, "feasible vertex outside support")
            checks += 1
    return dict(certificates=len(output), vertices=checks)


def power_matrix(degree, left, right):
    return [[sum(F(math.comb(k, j)) * left**(k-j) * (right-left)**j
                 * F(math.comb(i, j), math.comb(degree, j))
                 for j in range(min(i, k)+1)) for k in range(degree+1)] for i in range(degree+1)]


def linear_intervals(matrix, values):
    return [(sum(min(a*lo, a*hi) for a, (lo, hi) in zip(row, values)),
             sum(max(a*lo, a*hi) for a, (lo, hi) in zip(row, values))) for row in matrix]


def power(source, output):
    values = list(map(pair, source["coefficients"]))
    exact = linear_intervals(power_matrix(len(values)-1, F(source["left"]), F(source["right"])), values)
    require(len(output) == len(exact), "power degree differs")
    for got, (lo, hi) in zip(output, exact):
        outer = pair(got)
        require(outer[0] <= lo <= hi <= outer[1], "Bernstein coefficient outside native interval")
    return dict(power_coefficients=len(output))


def basis(n, z):
    return [F(math.comb(n, i)) * z**i * (1-z)**(n-i) for i in range(n+1)]


def restricted_controls(values, a, b):
    # Solve collocation in the Bernstein basis instead of repeating native subdivision.
    n = len(values)-1
    nodes = [F(j, n) if n else F(0) for j in range(n+1)]
    matrix = [basis(n, z) for z in nodes]
    columns = [solve(matrix, [basis(n, a+(b-a)*z)[i] for z in nodes]) for i in range(n+1)]
    require(all(column is not None for column in columns), "singular exact collocation")
    return linear_intervals(list(map(list, zip(*columns))), values)


def interval_range(source, output):
    values = list(map(pair, source["controls"]))
    a, b = pair(source["normalized"])
    exact = restricted_controls(values, a, b)
    lo, hi = min(x[0] for x in exact), max(x[1] for x in exact)
    outer = pair(output)
    require(outer[0] <= lo <= hi <= outer[1], "whole subinterval control hull underbound")
    return dict(whole_subintervals=1, restricted_coefficients=len(exact))


def check(record):
    require(record["not_source_or_control"] is True, "wrong scope")
    op = record["input"]["op"]
    return {"support": support, "power": power, "range": interval_range}[op](record["input"], record["output"])


def verify(inputs, raw):
    counts, total = {}, 0
    with inputs.open() as source, raw.open() as native:
        for line in source:
            expected = json.loads(line)
            actual = native.readline()
            require(bool(actual), "missing native record")
            record = json.loads(actual)
            require(record["input"] == expected, "native input differs")
            for key, value in check(record).items():
                counts[key] = counts.get(key, 0) + value
            total += 1
        require(not native.readline(), "extra native record")
    return dict(pass_math=True, records=total, counts=counts,
                exact_Fraction_certificates_power_and_collocation=True,
                whole_interval_proof_not_from_sampling=True, GT_read=False,
                not_source_or_development_window=True, H_s=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("inputs", type=Path)
    parser.add_argument("raw", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    result = verify(args.inputs, args.raw)
    with args.report.open("x") as target:
        json.dump(result, target, indent=2)
        target.write("\n")
    print(json.dumps(result))
