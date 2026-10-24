"""Independent full-P Fraction/bit checks of actual causal numeric proposals."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path


def need(ok, why):
    if not ok:
        raise ValueError(why)


def same(a, b):
    return json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(b, sort_keys=True, allow_nan=False)


def number(x):
    need(type(x) in (int, float) and math.isfinite(x), 'FINITE'); return F(x)


def rows(p):
    n = p['columns']; need(type(n) is int and n in (2, 7) and len(p['a']) == n*len(p['b']), 'MATRIX')
    a = [list(map(number, p['a'][i*n:(i+1)*n])) for i in range(len(p['b']))]; b = list(map(number, p['b']))
    for k in range(n):
        for sign in (1, -1):
            a.append([F(sign if k == j else 0) for j in range(n)]); b.append(F(1))
    return a, b


def residuals(p, point):
    a, b = rows(p); x = list(map(number, point)); need(len(x) == p['columns'], 'POINT_SHAPE')
    return [sum((v*y for v, y in zip(row, x)), F(0))-bound for row, bound in zip(a, b)]


def query_accepted(results):
    for r in results:
        need(type(r['cached']) is bool and type(r['used_backend']) is bool, 'QUERY_FLAGS')
        if r['backend'] is not None:
            need(type(r['backend']['valid']) is bool, 'BACKEND_FLAG')
            if not r['backend']['valid']:
                return False
    return True


def candidate(record, source, target):
    need(record['source_gate_pass'] is False and type(record['valid']) is bool and number(record['mean_total_s']) >= 0, 'CANDIDATE_FLAGS')
    for context in (source, target):
        need(context is not None and len(context['key']) == 4 and all(type(x) is int and x >= 0 for x in context['key']) and all(type(context[k]) is int and context[k] >= 0 for k in ('frame_id', 'samples', 'rhs_revision')), 'CONTEXT_INTEGER_TYPES')
        number(context['observed'])
    need(source is not None and source['key'] == target['key'] and source['observed'] == target['observed'] and source['samples'] == target['samples'] and source['frame_id'] <= target['frame_id'] and source['rhs_revision'] <= target['rhs_revision'], 'CURRENT_CAUSAL_CONTEXT')
    a = {k: v for k, v in source['spec'].items() if k != 'amplitude'}; b = {k: v for k, v in target['spec'].items() if k != 'amplitude'}; need(same(a, b), 'PARAMETER_COORDINATES')
    n = target['problem']['columns']; expected = 4 if n == 7 else 2; points = source['points']; accepted = source['queries_accepted'] and target['queries_accepted']
    need(type(source['queries_accepted']) is bool and type(target['queries_accepted']) is bool, 'ORIGINAL_GATE_TYPES')
    source_ok = len(points) == expected and all(len(p) == n and all(type(x) in (int, float) and math.isfinite(x) for x in p) for p in points)
    if source_ok:
        source_ok = all(max(residuals(source['problem'], p)) <= F(1e-9) for p in points)
    if not accepted or not source_ok:
        need(record['valid'] is False, 'ORIGINAL_FAILURE_NOT_ADOPTED'); return dict(valid=False, reason=record['reason'], source_numeric=False)
    mean = [0.]*n
    for p in points:
        for k, v in enumerate(p):
            mean[k] += v/expected
    need(same(mean, record['mean']), 'EXACT_BINARY64_MEAN_ORDER'); values = residuals(target['problem'], mean)
    maximum = record['maximum_residual']; need(len(maximum) == 2, 'RESIDUAL_INTERVAL'); lo, hi = map(number, maximum)
    index = record['maximum_row']; need(type(index) is int and 0 <= index < len(values) and lo <= values[index] <= hi and max(values) <= hi, 'FULL_CURRENT_RESIDUAL_BOUND')
    need(record['valid'] == (hi <= 0), 'NATIVE_CURRENT_P_DECISION')
    if record['valid']:
        need(max(values) <= 0, 'STRICT_MEAN_POINT')
    return dict(valid=record['valid'], reason=record['reason'], source_numeric=True, exact_strict=max(values) <= 0,
                exact_maximum_residual=str(max(values)), native_maximum_upper=float(hi))


def originals(path):
    cases = {}; count = 0
    with path.open() as stream:
        for line in stream:
            c = json.loads(line)
            if c['record'] == 'joint_case':
                count += 1
                if c['kind'] in ('precontract_100', 'precontract_193', 'state_100', 'state_193'):
                    cases[(c['frame_id'], tuple(c['key']), c['kind'].split('_')[0])] = c
            else:
                need(c['cases'] == 2182 and count == 2182, 'ORIGINAL_BATTERY_FOOTER')
    return cases


def linked(data, original):
    need(same(data['problem'], original['problem']) and same(data['spec'], original['spec']) and data['samples'] == original['samples'] and data['rhs_revision'] == original['rhs_revision'] and data['observed'] == original['current_time'], 'SAME_COMPLETE_ORIGINAL_P_VERSION')


def verify(path, cases):
    pre = {}; seen = set(); details = []; totals = {100: [0, 0, 0.], 193: [0, 0, 0.]}
    with path.open() as stream:
        for line in stream:
            e = json.loads(line)
            if e['record'] == 'coefficient_proposals':
                key = (e['frame_id'], tuple(e['key'])); need(key not in pre, 'ONE_CURRENT_COEFFICIENT_BATCH'); linked(e, cases[(*key, 'precontract')]); pre[key] = {k: v for k, v in e.items() if k != 'record'}
                need(len(e['results']) == 4 and e['queries_accepted'] == query_accepted(e['results']), 'ORIGINAL_COEFFICIENT_GUARD')
                continue
            need(e['record'] == 'witness_candidate', 'PROPOSAL_RECORD'); target, source = e['target'], e['source']; key = (target['frame_id'], tuple(target['key']))
            need(key not in seen and target['frame_id'] in totals, 'ALL_UNIQUE_CURRENT_TARGETS'); seen.add(key); linked(target, cases[(*key, 'state')])
            need(len(target['results']) == 6 and all(type(r['derivative']) is int and type(r['sign']) is int for r in target['results']) and target['queries_accepted'] == query_accepted(target['results']), 'ORIGINAL_CURRENT_GUARD')
            originals_by_q = {(q['context']['derivative'], q['context']['sign']): q['q'] for q in cases[(*key, 'state')]['queries'] if q['context']['kind'] == 'current'}
            need(len(originals_by_q) == 6 and all(r['tau'] == 0 and same(r['q'], originals_by_q[(r['derivative'], r['sign'])]) for r in target['results']), 'ORIGINAL_CURRENT_DIRECTIONS')
            if target['spec']['harmonic']:
                need(source is not None and same(source, pre[key]), 'ACTUAL_CURRENT_COEFFICIENT_POINTS')
                for i, r in enumerate(source['results']):
                    q = [0.]*7; q[2+i//2] = 1. if i%2 else -1.; need(same(r['q'], q), 'ORIGINAL_FOUR_DIRECTIONS')
            else:
                need(source is not None and same(source, target), 'ACTUAL_CURRENT_AFFINE_POINTS')
            result = candidate(e, source, target); totals[key[0]][0] += 1; totals[key[0]][1] += result['valid']; totals[key[0]][2] += e['mean_total_s']
            details.append(dict(frame=key[0], key=list(key[1]), **result))
    expected = {(frame, key) for frame, key, kind in cases if kind == 'state'}; need(seen == expected and all(v[0] == 275 for v in totals.values()) and len(pre) == 544, 'FULL_550_CONTEXTS_544_COEFFICIENT_BATCHES')
    by_frame = {k: dict(contexts=v[0], strict=v[1], mean_total_ms=v[2]*1000) for k, v in totals.items()}
    return dict(pass_math=True, frames=by_frame, pass_coverage=by_frame[193]['strict'] >= 248, pass_mean_cost=by_frame[193]['mean_total_ms'] <= 10., details=details,
                source_gate_pass=False, adoptable=False, full_offline_goal_pass=False)


def main():
    p = argparse.ArgumentParser(); p.add_argument('--root', type=Path, required=True); p.add_argument('--proposals', type=Path, required=True); p.add_argument('--output', type=Path, required=True); a = p.parse_args()
    original = a.root/'build/contact_primal_stream_20261023/inputs/battery.jsonl'
    need(hashlib.sha256(original.read_bytes()).hexdigest() == '6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12', 'ORIGINAL_BATTERY')
    report = verify(a.proposals, originals(original)); report['proposals_sha256'] = hashlib.sha256(a.proposals.read_bytes()).hexdigest()
    with a.output.open('x') as out:
        json.dump(report, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'details'}))


if __name__ == '__main__':
    main()
