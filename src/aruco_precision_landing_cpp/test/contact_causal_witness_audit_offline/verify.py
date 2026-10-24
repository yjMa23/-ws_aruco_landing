"""Independent dyadic-integer check of every edge; no Fraction feasibility code."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from inputs import load, need, numbers, sha


def typed(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))


def scaled(values):
    pairs = [float(x).as_integer_ratio() for x in numbers(values)]
    exponent = max((b.bit_length()-1 for a, b in pairs), default=0)
    return [a << (exponent-(b.bit_length()-1)) for a, b in pairs], exponent


def rational_string(n, exponent):
    denominator = 1 << exponent; common = math.gcd(n, denominator); n //= common; denominator //= common
    return str(n) if denominator == 1 else str(n)+'/'+str(denominator)


def integer_predicate(p, point, cache=None):
    columns = p['columns']; need(len(point) == columns, 'POINT_DIMENSION')
    data = cache if cache is not None else scaled(p['a']+p['b']); all_values, e = data
    a = all_values[:len(p['a'])]; bounds = all_values[len(p['a']):]; x, f = scaled(point); rows = len(bounds)
    for i in range(rows+2*columns):
        if i < rows:
            residual = sum(a[i*columns+k]*x[k] for k in range(columns))-(bounds[i] << f)
        else:
            k, sign = divmod(i-rows, 2); residual = (((-1 if sign else 1)*x[k])-(1 << f)) << e
        if residual > 0:
            return dict(strict=False, first_violating_row=i, residual_exact=rational_string(residual, e+f), rows_checked=i+1)
    return dict(strict=True, first_violating_row=None, residual_exact=None, rows_checked=rows+2*columns)


def changed(source, target):
    a, b = source['problem'], target['problem']; m, n = len(a['b']), a['columns']
    if typed(a) == typed(b):
        return 'SAME_P'
    if n == b['columns'] and len(b['b']) >= m and typed(a['a']) == typed(b['a'][:m*n]):
        tightening = not any(new > old for old, new in zip(a['b'], b['b']))
        if len(b['b']) == m:
            return 'RHS_TIGHTENED' if tightening else 'RHS_CHANGED'
        return 'APPEND_WITH_NONINCREASING_OLD_RHS' if tightening else 'APPEND_WITH_CHANGED_OLD_RHS'
    return 'ROW_REBUILD'


def independent(cases, phases):
    by_id = {c['id']: c for c in cases}; by_key = {}
    for c in cases:
        by_key.setdefault(tuple(c['key']), []).append(c['id'])
    caches = {c['id']: scaled(c['problem']['a']+c['problem']['b']) for c in cases}; details = []; counts = Counter(); targets = {}; admitted_count = 0
    for identifier in sorted(phases):
        c = by_id[identifier]; phase = phases[identifier]; point = phase['point']; own = integer_predicate(c['problem'], point, caches[identifier])
        qualified = phase['valid'] is True and type(phase['status']) is int and phase['status'] == 0 and type(phase['iterations']) is int and 0 <= phase['iterations'] <= 100
        admitted = qualified and own['strict']; admitted_count += admitted
        for target_id in sorted(i for i in by_key[tuple(c['key'])] if i >= identifier):
            t = by_id[target_id]; coord_a = {k: v for k, v in c['spec'].items() if k != 'amplitude'}; coord_b = {k: v for k, v in t['spec'].items() if k != 'amplitude'}
            if typed(coord_a) != typed(coord_b):
                check = dict(strict=False, reason='CONTEXT_OR_COORDINATES', first_violating_row=None, residual_exact=None, rows_checked=0)
            else:
                check = dict(reason='FULL_CURRENT_P_CHECK', **integer_predicate(t['problem'], point, caches[target_id]))
            accepted = admitted and check['strict']; label = (c['kind'], t['kind']); counts[(label, 'total')] += 1; counts[(label, 'strict')] += check['strict']; counts[(label, 'eligible')] += accepted
            if accepted:
                targets.setdefault(t['kind'], set()).add(tuple(t['key']))
            details.append(dict(source=identifier, target=target_id, source_kind=c['kind'], target_kind=t['kind'], key=c['key'],
                                source_revision=c['rhs_revision'], target_revision=t['rhs_revision'], relation=changed(c, t),
                                source_qualified=qualified, source_strict=own['strict'], eligible=accepted, **check))
    return dict(phase_sources=len(phases), source_strict_and_qualified=admitted_count, edges=len(details),
                counts=[dict(source_kind=k[0], target_kind=k[1], total=counts[(k, 'total')], strict=counts[(k, 'strict')], eligible=counts[(k, 'eligible')]) for k in sorted({k for k, label in counts})],
                target_contexts_with_any_causal_phase_point={k: len(v) for k, v in sorted(targets.items())}, details=details)


def main():
    p = argparse.ArgumentParser(); p.add_argument('--root', type=Path, required=True); p.add_argument('--run', type=Path, required=True); a = p.parse_args(); root, run = a.root.resolve(), a.run.resolve()
    before = json.loads((run/'before_execution.json').read_bytes()); need(all(sha(root/k) == v for k, v in before['files'].items()), 'FROZEN_INPUTS')
    report = json.loads((run/'audit_report.json').read_bytes()); cases, phases, metrics = load(root); expected = independent(cases, phases)
    need(typed(expected) == typed({k: report[k] for k in expected}), 'ALL_INDEPENDENT_INTEGER_EDGES')
    need(typed(metrics) == typed(report['original_metrics']) and report['input_sha256'] == before['files'], 'ORIGINAL_TIMING_AND_IDENTITY')
    need(all(sha(root/k) == v for k, v in before['files'].items()), 'INPUTS_UNCHANGED')
    result = dict(pass_independent=True, phase_sources=expected['phase_sources'], edges=expected['edges'], exact_edge_results_same=True,
                  audit_sha256=sha(run/'audit_report.json'), no_Fraction_feasibility_code_used=True, no_new_LP_QR_source_or_GT=True, source_gate_pass=False, full_offline_goal_pass=False)
    with (run/'independent_report.json').open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
