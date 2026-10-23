"""Independent Fraction reader for original leaf-affine certificates; no solver."""
import argparse
from fractions import Fraction as F
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
from wire import frames


def need(ok, why):
    if not ok:
        raise ValueError(why)


def finite(x):
    need(type(x) in (int, float) and math.isfinite(x), 'FINITE_NUMBER')
    return F(x)


def interval(x):
    need(type(x) is list and len(x) == 2, 'INTERVAL_SHAPE')
    a, b = map(finite, x); need(a <= b, 'INTERVAL_ORDER'); return a, b


def problem(m):
    p = m['problem']; n = p['columns']
    need(type(n) is int and n in (2, 7) and len(p['a']) == n*len(p['b']), 'ORIGINAL_PROBLEM')
    rows = [list(map(finite, p['a'][i*n:(i+1)*n])) for i in range(len(p['b']))]
    bounds = list(map(finite, p['b']))
    for k in range(n):
        for sign in (1, -1):
            rows.append([F(sign if i == k else 0) for i in range(n)]); bounds.append(F(1))
    return rows, bounds


def verify(data, records):
    models = data['models']; originals = list(map(problem, models))
    need(all(type(m['id']) is int and type(m['axis']) is int for m in models), 'MODEL_ID_TYPES')
    need([m['id'] for m in models] == list(range(len(models))), 'ORIGINAL_LEAF_ORDER')
    need(type(data['generation']) is int and data['generation'] > 0 and 0 <= data['now']-data['observed'] <= .05 and data['now'] <= data['deadline'], 'FRAME_CLOCK')
    need(all(type(m['revision']) is int and m['revision'] >= 0 for m in models), 'REVISION_TYPE')
    need(len(records) == len(data['groups'])+1 and records[-1]['record'] == 'summary', 'COMPLETE_GROUPS_AND_SUMMARY')
    total_visits, total_queries, details = 0, 0, []
    for g, (group, result) in enumerate(zip(data['groups'], records)):
        need(all(type(q['leaf']) is int for q in group['queries']), 'QUERY_LEAF_TYPE')
        qmap = {q['leaf']: q for q in group['queries']}; members = sorted(qmap)
        need(len(qmap) == len(group['queries']) and set(members) == {m['id'] for m in models if m['axis'] == group['axis']}, 'ALL_ORIGINAL_AXIS_LEAVES')
        need(type(result['id']) is int and type(result['axis']) is int and result['record'] == 'group' and result['id'] == g and result['axis'] == group['axis'] and result['context'] == group['context'], 'QUERY_CONTEXT')
        for i, q in qmap.items():
            need(type(q['revision']) is int and q['revision'] == models[i]['revision'] and len(q['q']) == models[i]['problem']['columns'], 'QUERY_VERSION')
            lo, hi = interval(q['constant_interval']); need(lo <= F(q['constant_exact']) <= hi, 'EXACT_ORIGINAL_CONSTANT')
        pools = result['pools']; m = len(models[members[0]]['problem']['b']); n = models[members[0]]['problem']['columns']
        initial = 3 if m >= 2 else 1
        need(len(pools) == initial+len(result['visits']) and pools[0] == dict(source=-1, weights=[]), 'FINITE_POOL')
        if m >= 2:
            need(pools[1] == dict(source=-2, weights=[[m-2, 1.]]) and pools[2] == dict(source=-3, weights=[[m-1, 1.]]), 'FIXED_ANALYTIC_MULTIPLIERS')
        for pool in pools:
            need(type(pool['source']) is int, 'POOL_SOURCE_TYPE')
            seen = set()
            for row, weight in pool['weights']:
                need(type(row) is int and row not in seen and 0 <= row < m+2*n and finite(weight) > 0, 'STRICT_NONNEGATIVE_SPARSE_WEIGHT'); seen.add(row)
        @lru_cache(maxsize=None)
        def projection(i, k):
            a, b = originals[i]; pool = pools[k]
            rhs = sum((finite(w)*b[row] for row, w in pool['weights']), F(0))
            columns = [sum((finite(w)*a[row][j] for row, w in pool['weights']), F(0)) for j in range(n)]
            return rhs, columns
        def certificate(i, k):
            rhs, columns = projection(i, k); q = qmap[i]
            residual = [finite(v)-a for v, a in zip(q['q'], columns)]
            return rhs+sum(map(abs, residual), F(0))+F(q['constant_exact']), residual
        fixed_lowers = {}
        for i, q in qmap.items():
            a, b = originals[i]; point = list(map(F, q['point_exact']))
            need(len(point) == n and all(sum((x*y for x, y in zip(row, point)), F(0)) <= bound for row, bound in zip(a, b)), 'STRICT_ORIGINAL_POINT')
            low = sum((finite(x)*y for x, y in zip(q['q'], point)), F(0))+F(q['constant_exact'])
            lo, hi = interval(q['lower_interval']); need(lo <= low <= hi, 'EXACT_LEAF_LOWER'); fixed_lowers[i] = low
        visited, lower = [], None
        # The producer chooses priority with outward binary64 U. Exact U may differ by
        # rounding at ties; trace membership and final proof establish soundness, while
        # the frozen native code fixes the deterministic discovery rule.
        for step, visit in enumerate(result['visits']):
            i, k = visit['leaf'], visit['pool']; need(type(i) is int and i in qmap and i not in visited and k == initial+step, 'SINGLE_CAUSAL_ORACLE_VISIT')
            need(step != 0 or i == members[0], 'FIRST_ORIGINAL_LEAF')
            pool = pools[k]; need(pool['source'] == i, 'VISITED_POOL_SOURCE')
            expanded = [F(0)]*(m+2*n)
            for row, w in pool['weights']:
                expanded[row] = finite(w)
            need(expanded == list(map(finite, qmap[i]['dual'])), 'ORIGINAL_ORACLE_WEIGHTS')
            need(finite(visit['before']) >= min(certificate(i, p)[0] for p in range(k)), 'VISIT_PRE_UPPER')
            lo = interval(qmap[i]['lower_interval'])[0]; need(finite(visit['lower']) == lo, 'VISIT_ORIGINAL_LOWER')
            lower = lo if lower is None else max(lower, lo); visited.append(i)
        proofs = {p['leaf']: p for p in result['proofs']}
        need(all(type(p['leaf']) is int for p in result['proofs']), 'PROOF_LEAF_TYPE')
        need(len(proofs) == len(result['proofs']) and set(proofs) == set(members), 'COMPLETE_LEAF_PROOFS')
        upper = None
        for i, proof in proofs.items():
            k = proof['pool']; need(type(k) is int and 0 <= k < len(pools), 'FINAL_POOL_ID')
            bound, residual = certificate(i, k); need(len(proof['residual']) == n, 'RESIDUAL_DIMENSION')
            magnitudes = F(0)
            for value, out in zip(residual, proof['residual']):
                lo, hi = interval(out); need(lo <= value <= hi, 'ORIGINAL_RESIDUAL_CONTAINMENT')
                magnitudes += max(abs(lo), abs(hi))
            need(finite(proof['upper']) >= bound >= fixed_lowers[i], 'COMPLETE_ORIGINAL_CERTIFICATE')
            need(finite(proof['upper']) >= projection(i, k)[0]+F(qmap[i]['constant_exact'])+magnitudes, 'PUBLISHED_RESIDUAL_COMPENSATION')
            upper = finite(proof['upper']) if upper is None else max(upper, finite(proof['upper']))
        need(finite(result['lower']) == lower and finite(result['upper']) == upper, 'GLOBAL_MAX_AFTER_LEAF_CERTIFICATION')
        tight = upper-lower <= F(1e-7)*max(F(1), abs(lower)); need(result['tight'] is tight and tight, 'GLOBAL_TIGHTNESS')
        fixed = max(fixed_lowers.values()); need(upper-fixed <= F(1e-7)*max(F(1), abs(fixed)), 'FIXED_INDEPENDENT_GLOBAL_LOWER')
        total_visits += len(visited); total_queries += len(qmap)
        details.append(dict(context=group['context'], visits=len(visited), obligations=len(qmap), upper=float(upper),
                            lower=float(lower), gap_exact=str(upper-lower), fixed_lower_gap_exact=str(upper-fixed)))
    summary = records[-1]; need(summary['models'] == len(models) and summary['groups'] == len(data['groups']) and summary['visits'] == total_visits and summary['obligations'] == total_queries, 'SUMMARY_COUNTS')
    need(all(type(summary[k]) is int for k in ('models', 'groups', 'visits', 'obligations', 'new_lp_calls')) and finite(summary['math_ms']) >= 0, 'SUMMARY_TYPES_AND_TIME')
    need(summary['tight'] is True and summary['pass_reduction'] is (total_visits*5 <= total_queries) and summary['source_gate_pass'] is False and summary['new_lp_calls'] == 0, 'SUMMARY_GATES')
    return dict(pass_math=True, models=len(models), groups=len(data['groups']), obligations=total_queries, visits=total_visits,
                pass_reduction=total_visits*5 <= total_queries, math_ms=summary['math_ms'], source_gate_pass=False, details=details)


def main():
    p = argparse.ArgumentParser()
    for k in ('input', 'raw', 'output'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); raw = a.raw.read_bytes(); data = a.input.read_bytes(); report = verify(json.loads(data), frames(raw))
    report.update(raw_sha256=hashlib.sha256(raw).hexdigest(), input_sha256=hashlib.sha256(data).hexdigest())
    with a.output.open('x') as stream:
        json.dump(report, stream, indent=2); stream.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'details'}))


if __name__ == '__main__':
    main()
