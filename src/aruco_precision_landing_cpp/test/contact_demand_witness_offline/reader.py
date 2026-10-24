"""Independent full-original-row arithmetic, live transactions, and complete cohorts."""
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'contact_row_cone_offline'))
from live_io import live_input
from verify import interval, need, number, original, strict
from wire import frames


def same(a, b):
    return json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(b, sort_keys=True, allow_nan=False)


def certificate(model, query, proof):
    rows, bounds = original(model); ids = proof['rows']; weights = list(map(number, proof['weights']))
    need(len(ids) == len(weights) and len(set(ids)) == len(ids) and all(type(i) is int and 0 <= i < len(rows) for i in ids) and all(w >= 0 for w in weights), 'NONNEGATIVE_ORIGINAL_ROWS')
    residual = [number(q)-sum((w*rows[i][k] for i, w in zip(ids, weights)), F(0)) for k, q in enumerate(query['q'])]
    need(len(proof['residual']) == len(residual), 'ALL_RESIDUALS'); compensation = F(0)
    for v, outer in zip(residual, proof['residual']):
        lo, hi = interval(outer); need(lo <= v <= hi, 'EXACT_RESIDUAL_OUTER'); compensation += max(abs(lo), abs(hi))
    safe = F(query['constant_exact'])+sum((w*bounds[i] for i, w in zip(ids, weights)), F(0))+compensation
    need(number(proof['upper']) >= safe, 'FULL_ORIGINAL_UPPER'); return number(proof['upper'])


def upper(model, query, record):
    need(record['admitted'] is True and record['reason'] == 'CURRENT_NONNEGATIVE_UPPER', 'UPPER_ADMISSION')
    n = model['problem']['columns']; m = len(model['problem']['b']); raw = record['raw']; need(type(raw['backend_attempted']) is bool and type(record['full_backend_certificate']) is bool, 'RAW_FLAGS')
    weights = [0.]*(m+2*n)
    if raw['backend_attempted']:
        b = raw['backend']; need(b['valid'] is True and type(b['status']) is int and b['status'] == 0 and 0 <= b['iterations'] <= 100, 'ORIGINAL_BACKEND_STATUS')
        need(len(b['dual']) == m, 'RAW_DUAL_DIMENSION'); list(map(number, b['dual']))
    else:
        need(raw['backend'] is None, 'NO_HIDDEN_BACKEND')
    full = raw['backend_attempted'] and raw['backend']['bound'] < raw['sparse_bound']; need(full == record['full_backend_certificate'], 'UNCHANGED_CERTIFICATE_CHOICE')
    if full:
        weights[:m] = [max(0., x) for x in raw['backend']['dual']]
    else:
        need(len(raw['rows']) == len(raw['weights']) and len(set(raw['rows'])) == len(raw['rows']), 'RAW_SPARSE_SHAPE')
        for i, w in zip(raw['rows'], raw['weights']):
            need(type(i) is int and 0 <= i < len(weights) and number(w) >= 0, 'RAW_SPARSE_NONNEGATIVE'); weights[i] = w
    need(record['weights'] == weights, 'ACTUAL_UPPER_WEIGHTS')
    if record['numeric']:
        rows, bounds = original(model); point = list(map(number, record['numeric'])); need(len(point) == n, 'NUMERIC_DIMENSION')
        need(all(sum((a*x for a, x in zip(row, point)), F(0))-b <= F(1e-9) for row, b in zip(rows, bounds)), 'CURRENT_NUMERIC')


def lower(model, query, record):
    need(record['admitted'] is True and record['reason'] == 'STRICT_CURRENT_LOWER' and type(record['phase_called']) is bool, 'LOWER_ADMISSION')
    if record['phase_called']:
        p = record['phase']; need(p['valid'] is True and type(p['status']) is int and p['status'] == 0 and type(p['iterations']) is int and 0 <= p['iterations'] <= 100 and len(p['primal']) == model['problem']['columns']+1, 'ORIGINAL_PHASE_STATUS')
        strict(model, list(map(number, p['primal'][:-1])))
    else:
        need(record['phase'] is None, 'NO_HIDDEN_PHASE')
    w = record['witness']; need(w['valid'] is True and w['numeric_gate'] is True, 'STRICT_LOWER_FLAGS'); point = list(map(number, w['point']))
    if w['kind'] == 'MIX':
        need(same(w['point'], record['bound_raw']), 'UNCHANGED_MIX_RAW'); center = list(map(number, w['center'])); strict(model, center); tau = number(w['tau']); need(0 < tau < 1, 'MIX_TAU')
        point = [(1-tau)*x+tau*c for x, c in zip(point, center)]
    else:
        need(w['kind'] == 'POINT' and w['center'] == [] and w['tau'] == 0, 'STRICT_POINT_KIND')
    strict(model, point); need(len(record['point_interval']) == len(point), 'POINT_OUTER_DIMENSION')
    for x, outer in zip(point, record['point_interval']):
        lo, hi = interval(outer); need(lo <= x <= hi, 'EXACT_POINT_OUTER')
    need(interval(w['value'])[0] <= sum((number(q)*x for q, x in zip(query['q'], point)), F(0)), 'LOWER_VALUE'); return point


def audit(source, supplied, records):
    need(same(supplied, live_input(source)), 'ORIGINAL_INPUT_NO_PREPAID_ORACLE'); models = source['models']; groups = source['groups']; points = {}; families = []; counts = Counter(); pending_u = []; pending_l = []; details = []; failure = None; summary = None
    need(len(models) == 275 and len(groups) == 132 and sum(len(g['queries']) for g in groups) == 670, 'FIXED_FULL_INPUT')
    for record in records:
        g = len(details); need(g < len(groups) or record['record'] == 'summary', 'RECORD_ORDER')
        if record['record'] in ('upper', 'lower'):
            i = record['leaf']; qmap = {q['leaf']: q for q in groups[g]['queries']}; need(type(i) is int and type(record['group']) is int and type(record['revision']) is int and record['group'] == g and i in qmap and same(record['q'], qmap[i]['q']) and record['revision'] == models[i]['revision'] == qmap[i]['revision'], 'LIVE_CURRENT_P_Q_VERSION')
            counts[record['record']] += 1
            if record['record'] == 'upper':
                counts['native'] += record['raw']['backend_attempted']; pending_u.append(record)
            else:
                counts['phase'] += record['phase_called']; counts['native'] += record['phase_called']; pending_l.append(record)
            if record['admitted'] is False:
                need(failure is None and record is records[-1], 'FAILED_TRANSACTION_FINAL'); failure = dict(group=g, kind=record['record'], leaf=i, reason=record['reason']); continue
            if record['record'] == 'upper':
                upper(models[i], qmap[i], record)
            else:
                need(any(u['leaf'] == i for u in pending_u), 'LOWER_ONLY_AFTER_CURRENT_UPPER'); points[g, i] = lower(models[i], qmap[i], record)
            continue
        if record['record'] == 'summary':
            need(record is records[-1] and not pending_u and not pending_l and failure is None, 'SUMMARY_FINAL'); summary = record; break
        need(record['record'] == 'group' and record['id'] == g and failure is None, 'GROUP_ORDER'); src = groups[g]; qmap = {q['leaf']: q for q in src['queries']}
        need(record['axis'] == src['axis'] and record['context'] == src['context'] and record['cohort'] == src['cohort'] and set(qmap) == set(src['members']), 'FULL_COHORT_IDENTITY')
        need([v['leaf'] for v in record['visits']] == [u['leaf'] for u in pending_u] and [v['leaf'] for v in record['lower_requests']] == [l['leaf'] for l in pending_l], 'ALL_UPPER_LOWER_EVENTS')
        events = {u['leaf']: u for u in pending_u}; need(len(events) == len(pending_u), 'ONE_UPPER_PER_LEAF')
        for v in record['visits']:
            need(v['weights'] == events[v['leaf']]['weights'] and v['point_interval'] == [], 'UPPER_WITHOUT_STRICT_POINT')
        for v, l in zip(record['lower_requests'], pending_l):
            need(v['point_interval'] == l['point_interval'] and v['weights'] == [], 'STRICT_LOWER_REQUEST')
        n = models[src['members'][0]]['problem']['columns']; m = len(models[src['members'][0]]['problem']['b'])
        for f in record['families_added']:
            need(f['id'] == len(families) and f['axis'] == src['axis'] and f['columns'] == n and f['original_rows'] == m and 0 < len(f['rows']) <= n, 'CURRENT_FAMILY')
            if f['source_group'] < 0:
                need(f['source_group'] == f['source_leaf'] == -1 and f['rows'] in ([m-2], [m-1]), 'ANALYTIC_ROWS')
            else:
                need(f['source_group'] == g and f['source_leaf'] in events and f['rows'] == [i for i, w in enumerate(events[f['source_leaf']]['weights']) if w > 0], 'REAL_DISCOVERED_ROWS')
            families.append(f)
        proofs = {p['leaf']: p for p in record['proofs']}; need(len(proofs) == len(record['proofs']) and set(proofs) == set(qmap), 'ALL_ORIGINAL_LEAVES'); high = None
        for i, p in proofs.items():
            need(qmap[i]['revision'] == models[i]['revision'] and models[i]['axis'] == src['axis'], 'PROOF_CURRENT_VERSION'); fid = p['family']
            if fid >= 0:
                need(type(fid) is int and fid < len(families), 'FAMILY_ID'); f = families[fid]; need(f['axis'] == src['axis'] and f['columns'] == models[i]['problem']['columns'] and f['original_rows'] == len(models[i]['problem']['b']) and p['rows'] == f['rows'], 'TARGET_CURRENT_ORIGINAL_ROWS')
            elif fid == -2:
                need(i in events and list(zip(p['rows'], p['weights'])) == [(k, w) for k, w in enumerate(events[i]['weights']) if w > 0], 'DIRECT_ORIGINAL_CERTIFICATE')
            else:
                need(fid == -1 and p['rows'] == p['weights'] == [], 'ZERO_BOX_CERTIFICATE')
            v = certificate(models[i], qmap[i], p); high = v if high is None else max(high, v)
        lg, li = record['lower_group'], record['lower_leaf']; need((lg, li) in points and li in qmap and lg <= g, 'ONLY_CERTIFIED_CURRENT_P_POINT'); q = qmap[li]
        exact_l = F(q['constant_exact'])+sum((number(a)*x for a, x in zip(q['q'], points[lg, li])), F(0)); low = number(record['lower'])
        need(low <= exact_l and high == number(record['upper']) and low <= high, 'GLOBAL_CERTIFICATE'); tight = high-low <= F(1e-9)*max(F(1), abs(low)); need(record['tight'] == tight, 'TIGHTNESS_DECISION')
        fixed = []
        for i, q in qmap.items():
            p = list(map(F, q['point_exact'])); strict(models[i], p); fixed.append(F(q['constant_exact'])+sum((number(a)*x for a, x in zip(q['q'], p)), F(0)))
        fixed_tight = high-max(fixed) <= F(1e-7)*max(F(1), abs(max(fixed)))
        details.append(dict(group=g, obligations=len(qmap), tight=tight, fixed_tight=fixed_tight, gap_exact=str(high-low), math_ms=record['math_ms']))
        pending_u = []; pending_l = []
    if summary:
        need(summary['groups'] == len(details) and summary['obligations'] == sum(x['obligations'] for x in details) and summary['upper_calls'] == counts['upper'] and summary['lower_calls'] == counts['lower'] and summary['phases'] == counts['phase'] and summary['native_calls'] == counts['native'], 'COUNTS')
        need(summary['source_gate_pass'] is False and summary['full_offline_goal_pass'] is False, 'NO_SOURCE_QUALIFICATION')
    complete = len(details) == len(groups) and summary is not None and failure is None
    return dict(pass_completed_group_math=True, complete=complete, pass_math=complete and all(x['tight'] and x['fixed_tight'] for x in details), completed_groups=len(details), obligations=sum(x['obligations'] for x in details), counts=dict(counts), failure=failure, details=details, summary=summary, source_gate_pass=False, full_offline_goal_pass=False)


def main():
    p = argparse.ArgumentParser()
    for k in ('source', 'input', 'raw', 'output'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); need(hashlib.sha256(a.source.read_bytes()).hexdigest() == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f', 'FROZEN_ORIGINAL_SOURCE')
    need(hashlib.sha256(a.input.read_bytes()).hexdigest() == 'b19565b78de94e5d467e732bc09469a4593b8ab36a5dfc188fdc411f40e9404f', 'FROZEN_PRODUCER_INPUT')
    result = audit(json.loads(a.source.read_bytes()), json.loads(a.input.read_bytes()), frames(a.raw.read_bytes()))
    result['files'] = {k: hashlib.sha256(getattr(a, k).read_bytes()).hexdigest() for k in ('source', 'input', 'raw')}
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('details', 'summary')}))


if __name__ == '__main__':
    main()
