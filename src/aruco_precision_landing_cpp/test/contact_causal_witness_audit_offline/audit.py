"""Exact Fraction audit of original phase-point carry across captured P versions."""
import argparse
from collections import Counter, defaultdict
from fractions import Fraction as F
import json
from pathlib import Path
import time
from inputs import bits, coordinates, load, need, numbers, sha


def predicate(p, point):
    n = p['columns']; need(len(point) == n, 'POINT_DIMENSION'); numbers(point); x = list(map(F, point))
    rows = [p['a'][i*n:(i+1)*n] for i in range(len(p['b']))]; bounds = p['b'][:]
    for k in range(n):
        for sign in (1, -1):
            rows.append([sign if j == k else 0 for j in range(n)]); bounds.append(1.)
    for i, (row, b) in enumerate(zip(rows, bounds)):
        v = sum((F(a)*value for a, value in zip(row, x)), F(0))-F(b)
        if v > 0:
            return dict(strict=False, first_violating_row=i, residual_exact=str(v), rows_checked=i+1)
    return dict(strict=True, first_violating_row=None, residual_exact=None, rows_checked=len(rows))


def relation(old, new):
    p, q = old['problem'], new['problem']
    if bits(p) == bits(q):
        return 'SAME_P'
    n = p['columns']; m = len(p['b'])
    prefix = n == q['columns'] and len(q['b']) >= m and bits(p['a']) == bits(q['a'][:m*n])
    if prefix:
        tight = all(b <= a for a, b in zip(p['b'], q['b'][:m]))
        if len(q['b']) == m:
            return 'RHS_TIGHTENED' if tight else 'RHS_CHANGED'
        return 'APPEND_WITH_NONINCREASING_OLD_RHS' if tight else 'APPEND_WITH_CHANGED_OLD_RHS'
    return 'ROW_REBUILD'


def edge(source, target, point):
    need(source['id'] <= target['id'], 'CAUSAL_CASE_ORDER')
    if source['key'] != target['key'] or coordinates(source) != coordinates(target):
        return dict(strict=False, reason='CONTEXT_OR_COORDINATES', first_violating_row=None, residual_exact=None, rows_checked=0)
    return dict(reason='FULL_CURRENT_P_CHECK', **predicate(target['problem'], point))


def compute(cases, phases):
    grouped = defaultdict(list)
    for c in cases:
        grouped[tuple(c['key'])].append(c)
    details = []; counts = Counter(); self_valid = {}; targets = defaultdict(set)
    for c in cases:
        if c['id'] not in phases:
            continue
        phase = phases[c['id']]; qualified = phase['valid'] is True and type(phase['status']) is int and phase['status'] == 0 and type(phase['iterations']) is int and 0 <= phase['iterations'] <= 100
        own = predicate(c['problem'], phase['point']); admitted = qualified and own['strict']; self_valid[c['id']] = admitted
        for target in grouped[tuple(c['key'])]:
            if target['id'] < c['id']:
                continue
            result = edge(c, target, phase['point']); accepted = admitted and result['strict']
            label = (c['kind'], target['kind']); counts[(label, 'total')] += 1; counts[(label, 'strict')] += result['strict']; counts[(label, 'eligible')] += accepted
            if accepted:
                targets[target['kind']].add(tuple(target['key']))
            details.append(dict(source=c['id'], target=target['id'], source_kind=c['kind'], target_kind=target['kind'],
                                key=c['key'], source_revision=c['rhs_revision'], target_revision=target['rhs_revision'],
                                relation=relation(c, target), source_qualified=qualified, source_strict=own['strict'], eligible=accepted, **result))
    return dict(phase_sources=len(phases), source_strict_and_qualified=sum(self_valid.values()), edges=len(details),
                counts=[dict(source_kind=k[0], target_kind=k[1], total=counts[(k, 'total')], strict=counts[(k, 'strict')], eligible=counts[(k, 'eligible')]) for k in sorted({k for k, label in counts})],
                target_contexts_with_any_causal_phase_point={k: len(v) for k, v in sorted(targets.items())}, details=details)


def main():
    p = argparse.ArgumentParser(); p.add_argument('--root', type=Path, required=True); p.add_argument('--run', type=Path, required=True); a = p.parse_args(); root, run = a.root.resolve(), a.run.resolve()
    before = json.loads((run/'before_execution.json').read_bytes()); need(all(sha(root/k) == v for k, v in before['files'].items()), 'FROZEN_INPUTS')
    started = time.perf_counter(); cases, phases, metrics = load(root); report = compute(cases, phases)
    report.update(pass_audit=True, input_sha256=before['files'], original_metrics=metrics, no_new_LP_QR_source_or_GT=True, source_gate_pass=False, adoptable=False, full_offline_goal_pass=False)
    need(all(sha(root/k) == v for k, v in before['files'].items()), 'INPUTS_UNCHANGED')
    with (run/'audit_report.json').open('x') as out:
        json.dump(report, out, indent=2); out.write('\n')
    (run/'audit_wall.json').write_text(json.dumps(dict(wall_s=time.perf_counter()-started, evaluation_only=True))+'\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('details', 'input_sha256')}))


if __name__ == '__main__':
    main()
