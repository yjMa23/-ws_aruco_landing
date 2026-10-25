"""Independent exact original-row certificate reader; no producer, QR, or LP imports."""
from fractions import Fraction as F
import math


def need(ok, why):
    if not ok:
        raise ValueError(why)


def number(value):
    need(type(value) in (int, float) and math.isfinite(value), 'FINITE_NUMBER')
    return F(value)


def rows(model):
    p = model['problem']; n = p['columns']; b = list(map(number, p['b']))
    need(n in (2, 7) and len(p['a']) == len(b)*n, 'ORIGINAL_SHAPE')
    a = [list(map(number, p['a'][i*n:(i+1)*n])) for i in range(len(b))]
    for k in range(n):
        for sign in (1, -1):
            a.append([F(sign) if j == k else F(0) for j in range(n)]); b.append(F(1))
    return a, b


def certificate(model, query, proof):
    a, b = rows(model); n = model['problem']['columns']; q = list(map(number, query['q']))
    need(query['revision'] == model['revision'] and len(q) == n, 'CURRENT_VERSION')
    ids = proof['rows']; w = list(map(number, proof['weights']))
    need(len(ids) == len(w) and len(set(ids)) == len(ids) and all(type(i) is int and 0 <= i < len(b) for i in ids) and all(x >= 0 for x in w), 'NONNEGATIVE_FULL_ORIGINAL_ROWS')
    residual = [x-sum((v*a[i][k] for i, v in zip(ids, w)), F(0)) for k, x in enumerate(q)]
    need(len(proof['residual']) == n, 'ALL_RESIDUALS')
    outer = []
    for actual, interval in zip(residual, proof['residual']):
        lo, hi = map(number, interval); need(lo <= actual <= hi, 'EXACT_RESIDUAL_OUTER'); outer.append(max(abs(lo), abs(hi)))
    lo, hi = map(number, query['constant_interval']); need(lo <= hi, 'CONSTANT_ORDER')
    safe = hi+sum((v*b[i] for i, v in zip(ids, w)), F(0))+sum(outer, F(0))
    upper = number(proof['upper']); need(upper >= safe, 'FULL_RHS_AND_RESIDUAL_BOUND')
    return upper


def audit(data, result):
    need(data['synthetic'] is True and result['synthetic'] is True, 'SYNTHETIC_ONLY')
    need(result['native_calls'] == 0 and result['source_gate_pass'] is False and result['adoptable'] is False, 'NO_SOURCE_OR_NATIVE')
    models = data['models']; count = 0
    need(len(result['results']) == len(data['proposals']), 'ALL_REQUESTS')
    for queries, group in zip(data['proposals'], result['results']):
        need(group['tight'] is False and group['lower'] is None and group['lower_leaf'] == -1 and group['visits'] == group['lower_requests'] == 0, 'NO_LOWER_DISCOVERY_OR_TIGHT_CLAIM')
        ordered = sorted(queries, key=lambda q: models[q['leaf']]['id'])
        need(len(group['proofs']) == len(ordered), 'ALL_CURRENT_LEAVES')
        upper = []
        for q, proof in zip(ordered, group['proofs']):
            need(proof['leaf'] == q['leaf'], 'ORIGINAL_LEAF_ORDER')
            u = certificate(models[q['leaf']], q, proof); upper.append(u); count += 1
            if proof['family'] == -1:
                need(proof['rows'] == proof['weights'] == proof['signed_weights'] == [], 'REAL_UNIT_BOX_FALLBACK')
            else:
                need(type(proof['family']) is int and 0 <= proof['family'] < len(result['families']), 'CURRENT_FAMILY')
                f = result['families'][proof['family']]; m = models[q['leaf']]
                need(f['axis'] == m['axis'] and f['columns'] == m['problem']['columns'] and f['original_rows'] == len(m['problem']['b']), 'CURRENT_FAMILY_SHAPE')
                if proof['signed_weights']:
                    need(len(proof['signed_weights']) == len(f['rows']), 'ALL_SIGNED_FAMILY_WEIGHTS')
                    a, _ = rows(m); expected = [sum((number(w)*a[i][k] for i, w in zip(f['rows'], proof['signed_weights'])), F(0)) for k in range(m['problem']['columns'])]
                    actual = [sum((number(w)*a[i][k] for i, w in zip(proof['rows'], proof['weights'])), F(0)) for k in range(m['problem']['columns'])]
                    # 合成夹具各展开项互不重行，故此处精确相等；真实事务读者须另核binary64重行累加。
                    need(expected == actual, 'COMPLETE_NEGATIVE_MASS')
        need(number(group['upper']) == max(upper), 'UNION_MAXIMUM')
    return dict(valid=True, certificates=count, synthetic_only=True, source_gate_pass=False, adoptable=False)
