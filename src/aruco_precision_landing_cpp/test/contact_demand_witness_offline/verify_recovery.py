"""Independently check recovery records using exact binary64 Fractions; never solve."""
import argparse
from fractions import Fraction as F
import json
import math
from pathlib import Path


def need(ok, why):
    if not ok:
        raise ValueError(why)


def number(value):
    need(type(value) in (int, float) and math.isfinite(value), 'FINITE_BINARY64')
    return F(value)


def dot(a, b):
    need(len(a) == len(b), 'DOT_DIMENSION')
    return sum((x*y for x, y in zip(a, b)), F(0))


def rows(problem):
    n = problem['columns']; bounds = list(map(number, problem['b']))
    need(type(n) is int and n in (2, 7) and len(problem['a']) == n*len(bounds), 'ORIGINAL_SHAPE')
    matrix = [list(map(number, problem['a'][i*n:(i+1)*n])) for i in range(len(bounds))]
    for k in range(n):
        for sign in (1, -1):
            matrix.append([F(sign if j == k else 0) for j in range(n)]); bounds.append(F(1))
    return matrix, bounds


def strict(matrix, bounds, point):
    need(all(dot(row, point) <= bound for row, bound in zip(matrix, bounds)), 'EXACT_ORIGINAL_CONSTRAINTS')


def enclosed(value, outer):
    need(len(outer) == 2 and number(outer[0]) <= value <= number(outer[1]), 'EXACT_INTERVAL_OUTER')


def lower(problem, q, record):
    matrix, bounds = rows(problem); n = problem['columns']
    need(record['admitted'] is True and record['reason'] == 'STRICT_CURRENT_LOWER', 'LOWER_ADMISSION')
    phase = record['phase']
    if record['phase_called']:
        need(phase['valid'] is True and phase['status'] == 0 and len(phase['primal']) == n+1, 'ORIGINAL_PHASE_STATUS')
        strict(matrix, bounds, list(map(number, phase['primal'][:-1])))
    else:
        need(phase is None, 'NO_HIDDEN_PHASE')
    w = record['witness']; need(w['valid'] is True and w['numeric_gate'] is True, 'WITNESS_ADMISSION')
    point = list(map(number, w['point'])); need(len(point) == n, 'POINT_DIMENSION')
    if w['kind'] == 'MIX':
        center = list(map(number, w['center'])); strict(matrix, bounds, center)
        tau = number(w['tau']); need(F(0) < tau < F(1), 'MIX_TAU')
        need(w['point'] == record['bound_raw'], 'MIX_ACTUAL_RAW')
        point = [(1-tau)*x+tau*c for x, c in zip(point, center)]
    else:
        need(w['kind'] == 'POINT' and not w['center'] and w['tau'] == 0, 'POINT_CONTRACT')
    strict(matrix, bounds, point)
    need(len(record['point_interval']) == n, 'POINT_OUTER_DIMENSION')
    for x, outer in zip(point, record['point_interval']):
        enclosed(x, outer)
    target = dot(list(map(number, q)), point); enclosed(target, w['value'])
    return point


def audit(record):
    p = record['problem']; matrix, bounds = rows(p); q = list(map(number, record['q']))
    point = lower(p, record['q'], record['lower']); constant = record['constant_interval']
    if 'seed_lower' in record:
        lower(p, record['seed_q'], record['seed_lower'])
    raw = list(map(number, record['lower']['bound_raw'])); need(len(raw) == p['columns'], 'RAW_DIMENSION')
    residuals = [dot(row, raw)-b for row, b in zip(matrix, bounds)]
    need(max(residuals) <= F(1e-9), 'ORIGINAL_NUMERIC_GATE')
    proof = record['upper_proof']; ids = proof['rows']; weights = list(map(number, proof['weights']))
    need(len(ids) == len(weights) and len(set(ids)) == len(ids), 'UPPER_SHAPE')
    need(all(type(i) is int and 0 <= i < len(matrix) for i in ids) and all(w >= 0 for w in weights), 'ORIGINAL_NONNEGATIVE_UPPER')
    remainder = [v-sum((w*matrix[i][k] for i, w in zip(ids, weights)), F(0)) for k, v in enumerate(q)]
    need(len(proof['residual']) == len(q), 'UPPER_RESIDUAL_DIMENSION')
    for x, outer in zip(remainder, proof['residual']):
        enclosed(x, outer)
    upper = number(proof['upper']); exact_upper = number(constant[1])+sum((w*bounds[i] for i, w in zip(ids, weights)), F(0))+sum(map(abs, remainder), F(0))
    need(upper >= exact_upper, 'ORIGINAL_UPPER_BOUND')
    low = number(record['lower_bound']); exact_lower = number(constant[0])+dot(q, point)
    need(low <= exact_lower <= upper, 'ORIGINAL_LOWER_BOUND')
    gap = upper-low; gate = F(1e-9)*max(F(1), abs(low)); tight = gap <= gate
    phase = record['lower']['phase']; phase_slack = None
    if phase is not None:
        phase_point = list(map(number, phase['primal'][:-1]))
        phase_slack = min(b-dot(row, phase_point) for row, b in zip(matrix, bounds))
    return dict(case=record['case'], constraints_checked=len(matrix), phase_called=record['lower']['phase_called'],
                phase_strict_checked=record['lower']['phase_called'], witness_kind=record['lower']['witness']['kind'],
                raw_has_positive_exact_residual=any(x > 0 for x in residuals), raw_max_residual=float(max(residuals)),
                phase_min_slack=float(phase_slack) if phase_slack is not None else None,
                tau=record['lower']['witness']['tau'], strict_point_and_upper_pass=True,
                gap_exact=str(gap), gap=float(gap), gate=float(gate), tight=tight)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--records', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args(); results = [audit(json.loads(line)) for line in args.records.read_text().splitlines()]
    need(bool(results), 'NO_RECOVERY_RECORDS')
    report = dict(independent_fraction=True, no_native_or_source_calls=True, results=results,
                  strict_points_and_uppers_pass=True, all_original_gaps_pass=all(r['tight'] for r in results),
                  source_gate_pass=False, full_offline_goal_pass=False)
    with args.output.open('x') as out:
        json.dump(report, out, indent=2); out.write('\n')
    print(json.dumps(report))
    return 0 if report['all_original_gaps_pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
