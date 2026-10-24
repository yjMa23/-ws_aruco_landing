"""Exact original-row certificate reader, independent of native QR/selection."""
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
from wire import frames


def need(ok, why):
    if not ok:
        raise ValueError(why)


def number(x):
    need(type(x) in (int, float) and math.isfinite(x), 'FINITE_NUMBER'); return F(x)


def interval(x):
    need(type(x) is list and len(x) == 2, 'INTERVAL_SHAPE'); a, b = map(number, x); need(a <= b, 'INTERVAL_ORDER'); return a, b


def original(m):
    p = m['problem']; n = p['columns']; need(type(n) is int and n in (2, 7) and len(p['a']) == n*len(p['b']), 'ORIGINAL_P')
    rows = [list(map(number, p['a'][i*n:(i+1)*n])) for i in range(len(p['b']))]; bounds = list(map(number, p['b']))
    for k in range(n):
        for sign in (1, -1):
            rows.append([F(sign if j == k else 0) for j in range(n)]); bounds.append(F(1))
    return rows, bounds


def rank(rows):
    a = [r[:] for r in rows]; pivot = 0
    for k in range(len(a[0])):
        source = next((i for i in range(pivot, len(a)) if a[i][k]), None)
        if source is None:
            continue
        a[pivot], a[source] = a[source], a[pivot]; value = a[pivot][k]; a[pivot] = [x/value for x in a[pivot]]
        for i in range(pivot+1, len(a)):
            value = a[i][k]; a[i] = [x-value*y for x, y in zip(a[i], a[pivot])]
        pivot += 1
        if pivot == len(a):
            break
    return pivot


def strict(m, point):
    rows, bounds = original(m); need(len(point) == m['problem']['columns'], 'POINT_DIMENSION')
    need(all(sum((a*x for a, x in zip(row, point)), F(0)) <= b for row, b in zip(rows, bounds)), 'STRICT_ORIGINAL_POINT')


def verify(data, records, fixed=None):
    models = data['models']; need(all(type(m['id']) is int and type(m['axis']) is int and type(m['revision']) is int and m['revision'] >= 0 for m in models), 'MODEL_ID_TYPES')
    need([m['id'] for m in models] == list(range(len(models))), 'MODEL_ORDER')
    need(type(data['generation']) is int and data['generation'] > 0 and 0 <= data['now']-data['observed'] <= .05 and data['now'] <= data['deadline'], 'FRAME_CLOCK')
    need(len(records) == len(data['groups'])+1 and records[-1]['record'] == 'summary', 'COMPLETE_OUTPUT')
    matrices = list(map(original, models)); families = []; family_keys = set(); points = {}; ranks = Counter(); visits = 0; obligations = 0; details = []; evaluated = set()
    fixed_map = {(w['case_id'], w['query_id']): w for w in fixed['witnesses']} if fixed else {}
    counters = Counter()
    for g, (source, result) in enumerate(zip(data['groups'], records)):
        need(type(result['id']) is int and type(result['axis']) is int and type(source['axis']) is int and result['id'] == g and result['record'] == 'group' and result['axis'] == source['axis'] and result['context'] == source['context'] and result['cohort'] == source['cohort'], 'GROUP_IDENTITY')
        need(all(type(q['leaf']) is int and type(q['revision']) is int for q in source['queries']), 'QUERY_TYPES')
        qmap = {q['leaf']: q for q in source['queries']}; need(len(qmap) == len(source['queries']) and set(qmap) == set(source['members']), 'COHORT_FULL_COVERAGE')
        if source['cohort'] == 'current_control':
            need(set(qmap) == {m['id'] for m in models if m['axis'] == source['axis']}, 'FULL_CURRENT_AXIS')
        else:
            need(source['cohort'] == 'state_screen', 'COHORT_KIND')
        for i, q in qmap.items():
            need(0 <= i < len(models) and models[i]['axis'] == source['axis'] and q['revision'] == models[i]['revision'] and len(q['q']) == models[i]['problem']['columns'], 'CURRENT_QUERY_VERSION')
            lo, hi = interval(q['constant_interval']); need(lo <= F(q['constant_exact']) <= hi, 'CONSTANT_EXACT')
        events = {}; n = models[next(iter(qmap))]['problem']['columns']; m = len(models[next(iter(qmap))]['problem']['b'])
        need(all(models[i]['problem']['columns'] == n and len(models[i]['problem']['b']) == m for i in qmap), 'GROUP_ROW_NAMESPACE')
        for event in result['visits']:
            i = event['leaf']; need(type(i) is int and i in qmap and i not in events and qmap[i]['oracle_admitted'] is True, 'SINGLE_QUALIFIED_VISIT'); events[i] = event
            q = qmap[i]; need(event['weights'] == q['dual'] and len(q['dual']) == m+2*n and all(number(x) >= 0 for x in q['dual']), 'ORACLE_NONNEGATIVE')
            point = list(map(F, q['point_exact'])); strict(models[i], point)
            need(event['point_interval'] == q['point_interval'] and len(q['point_interval']) == n, 'ORIGINAL_POINT_COORDINATES')
            for value, box in zip(point, q['point_interval']):
                lo, hi = interval(box); need(lo <= value <= hi, 'POINT_ENCLOSURE')
            points[(g, i)] = point
        for family in result['families_added']:
            fid = family['id']; need(type(fid) is int and fid == len(families), 'FAMILY_ORDER')
            need(all(type(family[k]) is int for k in ('axis', 'columns', 'original_rows')) and family['axis'] == source['axis'] and family['columns'] == n and family['original_rows'] == m, 'FAMILY_CURRENT_NAMESPACE')
            ids = family['rows']; need(ids and len(ids) <= family['columns'] and len(set(ids)) == len(ids) and all(type(r) is int and 0 <= r < family['original_rows']+2*family['columns'] for r in ids), 'ORIGINAL_FAMILY_ROWS')
            sg, leaf = family['source_group'], family['source_leaf']; need(type(sg) is int and type(leaf) is int, 'FAMILY_SOURCE_TYPES')
            if sg < 0:
                need(sg == leaf == -1 and ids in ([family['original_rows']-2], [family['original_rows']-1]), 'ANALYTIC_FAMILY')
            else:
                need(sg == g and leaf in events, 'VISITED_FAMILY_SOURCE')
                expected = [r for r, w in enumerate(qmap[leaf]['dual']) if w > 0]
                need(ids == expected, 'ALL_POSITIVE_ORIGINAL_ROWS')
            key = (family['axis'], n, m, tuple(ids)); need(key not in family_keys, 'NO_DUPLICATE_FAMILY'); family_keys.add(key); families.append(family)
        for leaf, event in events.items():
            fid = event['family']; need(type(fid) is int and -1 <= fid < len(families), 'VISIT_FAMILY_ID')
            positive = [r for r, w in enumerate(qmap[leaf]['dual']) if w > 0]
            need((fid < 0 and (not positive or len(positive) > n)) or (fid >= 0 and families[fid]['rows'] == positive), 'VISIT_ALL_POSITIVE_ROWS')
        proofs = {p['leaf']: p for p in result['proofs']}; need(all(type(p['leaf']) is int for p in result['proofs']) and len(proofs) == len(result['proofs']) and set(proofs) == set(qmap), 'ALL_LEAF_PROOFS')
        high = None
        for i, proof in proofs.items():
            rows, bounds = matrices[i]; q = qmap[i]; fid = proof['family']; need(type(fid) is int and len(proof['rows']) == len(proof['weights']) and len(set(proof['rows'])) == len(proof['rows']), 'PROOF_SHAPE')
            ids = proof['rows']; w = list(map(number, proof['weights'])); need(all(type(row) is int and 0 <= row < len(bounds) for row in ids) and all(x >= 0 for x in w), 'FRESH_NONNEGATIVE_PROOF')
            if fid >= 0:
                f = families[fid]; need(f['axis'] == models[i]['axis'] and f['columns'] == n and f['original_rows'] == m and ids == f['rows'], 'TARGET_ORIGINAL_FAMILY')
                ranks[(n, len(ids), rank([rows[row] for row in ids]))] += 1
            elif fid == -1:
                need(ids == w == [], 'ZERO_PROOF')
            else:
                need(fid == -2 and i in events, 'DIRECT_CURRENT_SOURCE')
                expected = [(row, number(v)) for row, v in enumerate(q['dual']) if v > 0]; need(list(zip(ids, w)) == expected, 'DIRECT_ORIGINAL_DUAL')
            residual = [number(v)-sum((weight*rows[row][k] for row, weight in zip(ids, w)), F(0)) for k, v in enumerate(q['q'])]
            need(len(proof['residual']) == n, 'RESIDUAL_SHAPE'); compensation = F(0)
            for value, outer in zip(residual, proof['residual']):
                lo, hi = interval(outer); need(lo <= value <= hi, 'EXACT_CURRENT_RESIDUAL'); compensation += max(abs(lo), abs(hi))
            bound = F(q['constant_exact'])+sum((weight*bounds[row] for row, weight in zip(ids, w)), F(0))+compensation
            need(number(proof['upper']) >= bound, 'PUBLISHED_NONNEGATIVE_CERTIFICATE')
            high = number(proof['upper']) if high is None else max(high, number(proof['upper']))
            if fixed and source['cohort'] == 'state_screen':
                key = (q['fixed_case'], q['fixed_query']); wfix = fixed_map[key]; need(wfix['q'] == q['q'] and wfix['matrix_sha256'] == models[i]['matrix_sha256'], 'INDEPENDENT_FIXED_L_IDENTITY')
                point = list(map(F, wfix['point_exact'])); strict(models[i], point); low = sum((number(a)*b for a, b in zip(q['q'], point)), F(0))
                need(low == F(wfix['lower_exact']) and number(proof['upper'])-low <= F(1e-7)*max(F(1), abs(low)), 'INDEPENDENT_120_TIGHTNESS'); evaluated.add(key)
        lg, li = result['lower_group'], result['lower_leaf']; need(type(lg) is int and type(li) is int and li in qmap and (lg, li) in points and lg <= g, 'ONLY_VISITED_CURRENT_P_POINT')
        q = qmap[li]; lower = number(result['lower']); true_lower = sum((number(a)*b for a, b in zip(q['q'], points[(lg, li)])), F(0))+F(q['constant_exact'])
        need(lower <= true_lower and high == number(result['upper']) and high >= lower, 'GLOBAL_UPPER_LOWER')
        need(result['tight'] is True and high-lower <= F(1e-9)*max(F(1), abs(lower)), 'RUNTIME_GLOBAL_GAP')
        fixed_current = []
        for i, q in qmap.items():
            point = list(map(F, q['point_exact'])); strict(models[i], point)
            fixed_current.append(sum((number(a)*b for a, b in zip(q['q'], point)), F(0))+F(q['constant_exact']))
        fixed_l = max(fixed_current); need(high-fixed_l <= F(1e-7)*max(F(1), abs(fixed_l)), 'ALL_ORIGINAL_FIXED_POINTS')
        for name in ('factorizations', 'trials', 'negative_rejections', 'numeric_rejections'):
            need(type(result[name]) is int and result[name] >= 0, 'COUNTER_TYPE'); counters[name] += result[name]
        visits += len(events); obligations += len(qmap); details.append(dict(cohort=source['cohort'], context=source['context'], visits=len(events), upper=float(high), lower=float(lower), gap_exact=str(high-lower)))
    summary = records[-1]; need(summary['models'] == len(models) and summary['groups'] == len(data['groups']) and summary['visits'] == visits and summary['obligations'] == obligations and summary['families'] == len(families), 'ALL_COUNTS')
    need(all(type(summary[k]) is int for k in ('models', 'groups', 'visits', 'obligations', 'families', 'new_lp_calls')) and summary['new_lp_calls'] == 0 and summary['source_gate_pass'] is False and summary['tight'] is True, 'SUMMARY_TYPES')
    need(all(summary[k] == v for k, v in counters.items()) and number(summary['math_ms']) >= 0, 'COST_COUNTERS')
    if fixed:
        need(evaluated == set(fixed_map) and len(evaluated) == 120, 'ALL_120_FIXED_L')
    return dict(pass_math=True, models=len(models), groups=len(data['groups']), obligations=obligations, visits=visits,
                math_ms=summary['math_ms'], pass_reduction=visits*5 <= obligations, families=len(families),
                ranks=[dict(columns=n, rows=k, exact_rank=r, proofs=count) for (n, k, r), count in sorted(ranks.items())],
                counters=dict(counters), source_gate_pass=False, details=details)


def main():
    p = argparse.ArgumentParser()
    for name in ('input', 'raw', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--fixed-lowers', type=Path); a = p.parse_args(); data, raw = a.input.read_bytes(), a.raw.read_bytes()
    report = verify(json.loads(data), frames(raw), json.loads(a.fixed_lowers.read_bytes()) if a.fixed_lowers else None)
    report.update(input_sha256=hashlib.sha256(data).hexdigest(), raw_sha256=hashlib.sha256(raw).hexdigest())
    with a.output.open('x') as f:
        json.dump(report, f, indent=2); f.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('details', 'ranks')}))


if __name__ == '__main__':
    main()
