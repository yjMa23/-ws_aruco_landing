"""Separate dyadic-integer strict-point checker, without Fraction feasibility calls."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'contact_row_cone_offline'))
from wire import frames


def need(ok, why):
    if not ok:
        raise ValueError(why)


def dyadic(value):
    need(type(value) in (int, float) and math.isfinite(value), 'FINITE_DYADIC')
    n, d = float(value).as_integer_ratio(); return n, d.bit_length()-1


def add(a, b):
    n, e = a; m, f = b; top = max(e, f); return (n << (top-e))+(m << (top-f)), top


def multiply(a, b):
    return a[0]*b[0], a[1]+b[1]


def less_equal(a, b):
    return add(a, (-b[0], b[1]))[0] <= 0


def mix(raw, center, tau):
    t = dyadic(tau); one_minus = add((1, 0), (-t[0], t[1]))
    return [add(multiply(one_minus, dyadic(x)), multiply(t, dyadic(c))) for x, c in zip(raw, center)]


def strict(problem, point):
    n = problem['columns']; need(type(n) is int and len(point) == n and len(problem['a']) == n*len(problem['b']), 'INTEGER_DIMENSION')
    for i, b in enumerate(problem['b']):
        value = (0, 0)
        for k, x in enumerate(point):
            value = add(value, multiply(dyadic(problem['a'][i*n+k]), x))
        need(less_equal(value, dyadic(b)), 'INTEGER_CURRENT_P')
    for value in point:
        need(less_equal(value, (1, 0)) and less_equal((-value[0], value[1]), (1, 0)), 'INTEGER_UNIT_BOX')


def audit(data, records):
    checked = phases = 0; points = {}
    for r in records:
        if r['record'] != 'lower' or not r['admitted']:
            continue
        m = data['models'][r['leaf']]; need(r['revision'] == m['revision'], 'INTEGER_CURRENT_VERSION'); p = m['problem']; w = r['witness']
        if r['phase_called']:
            phase = r['phase']; need(phase['valid'] is True and len(phase['primal']) == p['columns']+1, 'INTEGER_PHASE_STATUS')
            strict(p, list(map(dyadic, phase['primal'][:-1]))); phases += 1
        if w['kind'] == 'MIX':
            strict(p, list(map(dyadic, w['center']))); point = mix(w['point'], w['center'], w['tau'])
        else:
            need(w['kind'] == 'POINT', 'INTEGER_POINT_KIND'); point = list(map(dyadic, w['point']))
        strict(p, point); need(len(point) == len(r['point_interval']), 'INTEGER_OUTER_DIMENSION')
        for x, (lo, hi) in zip(point, r['point_interval']):
            need(less_equal(dyadic(lo), x) and less_equal(x, dyadic(hi)), 'INTEGER_EXACT_POINT_OUTER')
        points[r['group'], r['leaf']] = point; checked += 1
    for r in records:
        if r['record'] == 'group':
            need((r['lower_group'], r['lower_leaf']) in points, 'INTEGER_LOWER_SOURCE')
    return dict(pass_independent_integer_points=True, lower_requests_checked=checked, strict_phase_points_checked=phases,
                no_Fraction_feasibility_calls=True, no_new_native_or_GT=True, source_gate_pass=False, full_offline_goal_pass=False)


def main():
    p = argparse.ArgumentParser()
    for k in ('input', 'raw', 'output'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); result = audit(json.loads(a.input.read_bytes()), frames(a.raw.read_bytes()))
    result['input_sha256'] = hashlib.sha256(a.input.read_bytes()).hexdigest(); result['raw_sha256'] = hashlib.sha256(a.raw.read_bytes()).hexdigest()
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
