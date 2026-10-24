"""Independent dyadic-integer source/target check; no Fraction feasibility calls."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from verify import linked, need, originals, same


def scaled(values):
    pairs = [float(v).as_integer_ratio() for v in values]; e = max((d.bit_length()-1 for n, d in pairs), default=0)
    return [n << (e-(d.bit_length()-1)) for n, d in pairs], e


def residuals(p, point):
    n = p['columns']; raw, e = scaled(p['a']+p['b']); x, f = scaled(point); a = raw[:len(p['a'])]; b = raw[len(p['a']):]
    need(len(x) == n, 'INTEGER_POINT_DIMENSION'); values = [sum(a[i*n+k]*x[k] for k in range(n))-(bound << f) for i, bound in enumerate(b)]
    for v in x:
        values.extend(((v-(1 << f)) << e, (-v-(1 << f)) << e))
    return values, e+f


def below(value, exponent, bound):
    n, d = float(bound).as_integer_ratio(); return value*d <= n*(1 << exponent)


def verify(path, cases, report):
    expected = {(x['frame'], tuple(x['key'])): x for x in report['details']}; counts = {100: 0, 193: 0}; checked = 0
    with path.open() as stream:
        for line in stream:
            e = json.loads(line)
            if e['record'] != 'witness_candidate':
                continue
            t, s = e['target'], e['source']; key = (t['frame_id'], tuple(t['key'])); linked(t, cases[(*key, 'state')]); original = expected.pop(key)
            need(s is not None, 'ACTUAL_SOURCE_REQUIRED'); linked(s, cases[(*key, 'precontract' if t['spec']['harmonic'] else 'state')])
            n = t['problem']['columns']; points = s['points']; source_numeric = len(points) == (4 if n == 7 else 2) and all(len(p) == n for p in points)
            if source_numeric:
                source_numeric = all(all(below(v, exponent, 1e-9) for v in values) for values, exponent in (residuals(s['problem'], p) for p in points))
            source_numeric = source_numeric and s['queries_accepted'] and t['queries_accepted']
            need(bool(source_numeric) == original['source_numeric'], 'INDEPENDENT_SOURCE_NUMERIC_GATE')
            if not source_numeric:
                need(e['valid'] is False, 'MISSING_POINT_NOT_ADOPTED'); checked += 1; continue
            mean = [0.]*n
            for p in points:
                for k in range(n):
                    mean[k] += p[k]/len(points)
            need(same(mean, e['mean']), 'INTEGER_READER_MEAN_BITS'); values, exponent = residuals(t['problem'], mean); maximum = max(values)
            lo, hi = e['maximum_residual']; index = e['maximum_row']; need(below(maximum, exponent, hi) and below(values[index], exponent, hi) and below(-values[index], exponent, -lo), 'INTEGER_PUBLISHED_OUTER')
            need((maximum <= 0) == original['exact_strict'] and e['valid'] == original['valid'], 'INTEGER_CURRENT_P_PREDICATE')
            if e['valid']:
                need(maximum <= 0, 'INTEGER_STRICT_POINT'); counts[key[0]] += 1
            checked += 1
    need(not expected and checked == 550, 'ALL_INTEGER_CANDIDATES')
    return dict(pass_independent_integer=True, candidates=checked, strict_by_frame=counts, all_adopted_means_exactly_feasible=True,
                no_Fraction_feasibility_calls=True, no_new_LP_QR_source_or_GT=True, source_gate_pass=False, full_offline_goal_pass=False)


def main():
    p = argparse.ArgumentParser()
    for k in ('root', 'proposals', 'report', 'output'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); report = json.loads(a.report.read_bytes()); need(hashlib.sha256(a.proposals.read_bytes()).hexdigest() == report['proposals_sha256'], 'SAME_ACTUAL_PROPOSALS')
    result = verify(a.proposals, originals(a.root/'build/contact_primal_stream_20261023/inputs/battery.jsonl'), report)
    result.update(proposals_sha256=report['proposals_sha256'], report_sha256=hashlib.sha256(a.report.read_bytes()).hexdigest())
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
