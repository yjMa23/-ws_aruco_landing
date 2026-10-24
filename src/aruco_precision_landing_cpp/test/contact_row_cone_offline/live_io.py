"""Strip prepaid producer inputs and independently check real discoveries."""
from copy import deepcopy
from fractions import Fraction as F
import json
from verify import interval, need, number, original, strict, verify

PREPAID = {'dual', 'point_exact', 'point_interval', 'oracle_admitted', 'oracle_source'}


def live_input(source):
    data = deepcopy(source)
    for g in data['groups']:
        for q in g['queries']:
            need(PREPAID <= set(q), 'COMPLETE_PREPAID_SOURCE')
            for key in PREPAID:
                del q[key]
    data.pop('old_oracle_cost_is_prepaid', None)
    data['real_discovery_required'] = True
    return data


def guards(raw, revision, phase=False, zero=False):
    need(raw['valid'] is True and type(raw['revision']) is int and raw['revision'] == revision, 'LIVE_RAW_VALID_VERSION')
    need(all(raw[k] is False for k in ('budget', 'deadline', 'callback_error')), 'LIVE_RAW_GUARDS')
    need(number(raw['total_s']) >= 0, 'LIVE_RAW_TIME')
    if zero:
        need(raw['native_called'] is False and type(raw['status']) is int and raw['status'] == -1 and type(raw['iterations']) is int and raw['iterations'] == 0 and raw['reason'] == 'ZERO_DIRECTION' and raw['primal'] == [], 'LIVE_ZERO_NOT_NONEMPTY')
    else:
        need(raw['native_called'] is True and type(raw['status']) is int and raw['status'] == 0 and type(raw['iterations']) is int and 0 <= raw['iterations'] <= 100, 'LIVE_RAW_STATUS')
    if phase:
        need(type(raw['certificate']['state']) is int and raw['certificate']['state'] == 1, 'LIVE_PHASE_STATE')


def raw_certificate(model, q, raw, phase=False):
    rows, bounds = original(model); weights = list(map(number, raw['weights'])); mapping = raw['library_to_canonical']
    need(len(weights) == len(rows) and all(x >= 0 for x in weights), 'LIVE_RAW_NONNEGATIVE')
    need(all(type(i) is int for i in mapping) and sorted(mapping) == list(range(len(rows))) and len(raw['library_weights']) == len(rows), 'LIVE_CANONICAL_MAPPING')
    need(all(number(raw['library_weights'][k]) == weights[i] for k, i in enumerate(mapping)), 'LIVE_LIBRARY_WEIGHTS')
    cert = raw['certificate']; lo, hi = interval(cert['rhs']); rhs = sum((w*b for w, b in zip(weights, bounds)), F(0)); need(lo <= rhs <= hi, 'LIVE_RAW_RHS')
    need(len(cert['columns']) == model['problem']['columns'], 'LIVE_RAW_COLUMNS'); compensation = F(0)
    for k, column in enumerate(cert['columns']):
        lo, hi = interval(column); exact = sum((w*row[k] for w, row in zip(weights, rows)), F(0)); need(lo <= exact <= hi, 'LIVE_RAW_COLUMN_ENCLOSURE')
        if not phase:
            compensation += max(abs(number(q[k])-lo), abs(number(q[k])-hi))
    if not phase:
        need(interval(cert['upper'])[1] >= interval(cert['rhs'])[1]+compensation, 'LIVE_RAW_SUPPORT_CERTIFICATE')


def discovery_point(model, q, d):
    need(d['admitted'] is True and d['reason'] == 'CERTIFIED_CURRENT_DISCOVERY', 'LIVE_DISCOVERY_REJECTED')
    zero = all(number(x) == 0 for x in q); raw = d['support']; guards(raw, model['revision'], zero=zero)
    if zero:
        need(raw['weights'] == [0.]*(len(model['problem']['b'])+2*model['problem']['columns']), 'LIVE_ZERO_WEIGHTS')
    else:
        raw_certificate(model, q, raw)
        point = list(map(number, raw['primal'])); rows, bounds = original(model)
        need(len(point) == model['problem']['columns'] and all(sum((a*x for a, x in zip(row, point)), F(0))-b <= F(1e-9) for row, b in zip(rows, bounds)), 'LIVE_ORIGINAL_NUMERIC_POINT')
    need(type(d['phase_called']) is bool, 'LIVE_PHASE_TYPE')
    need(not zero or d['phase_called'], 'LIVE_ZERO_NEEDS_REAL_PHASE')
    if d['phase_called']:
        phase = d['phase']; guards(phase, model['revision'], phase=True); raw_certificate(model, q, phase, phase=True)
        need(len(phase['primal']) == model['problem']['columns']+1, 'LIVE_PHASE_DIMENSION'); strict(model, list(map(number, phase['primal'][:-1])))
    else:
        need(d['phase'] is None, 'LIVE_UNUSED_PHASE')
    lower = d['lower']; need(lower['valid'] is True and lower['numeric_gate'] is True, 'LIVE_LOWER_GUARD')
    point = list(map(number, lower['point'])); need(len(point) == model['problem']['columns'], 'LIVE_POINT_DIMENSION')
    if lower['kind'] == 'MIX':
        need(lower['point'] == raw['primal'] and not zero, 'LIVE_UNCHANGED_MIX_RAW'); center = list(map(number, lower['center'])); strict(model, center)
        tau = number(lower['tau']); need(0 < tau < 1, 'LIVE_MIX_TAU'); point = [(1-tau)*x+tau*c for x, c in zip(point, center)]
    else:
        need(lower['kind'] == 'POINT' and lower['center'] == [] and number(lower['tau']) == 0, 'LIVE_POINT_KIND')
    strict(model, point); need(len(d['point_interval']) == len(point), 'LIVE_POINT_OUTER_DIMENSION')
    for x, outer in zip(point, d['point_interval']):
        lo, hi = interval(outer); need(lo <= x <= hi, 'LIVE_EXACT_POINT_ENCLOSURE')
    need(interval(lower['value'])[0] <= sum((number(a)*x for a, x in zip(q, point)), F(0)), 'LIVE_LOWER_VALUE')
    return point


def verify_live(source, supplied, records, fixed=None):
    need(json.dumps(supplied, sort_keys=True, allow_nan=False) == json.dumps(live_input(source), sort_keys=True, allow_nan=False), 'LIVE_INPUT_SAME_ORIGINAL_P_Q_C_CLOCK')
    evaluation = deepcopy(source); groups = []; pending = []; discoveries = 0; phases = 0; native_calls = 0
    for record in records:
        if record['record'] == 'discovery':
            need(type(record['group']) is int and record['group'] == len(groups), 'LIVE_DISCOVERY_ORDER'); pending.append(record)
        elif record['record'] == 'group':
            g = len(groups); need(g < len(source['groups']) and record['id'] == g, 'LIVE_GROUP_ORDER')
            queries = {q['leaf']: q for q in evaluation['groups'][g]['queries']}
            need([d['leaf'] for d in pending] == [e['leaf'] for e in record['visits']], 'LIVE_ALL_DISCOVERIES_RECORDED')
            for d in pending:
                i = d['leaf']; need(type(i) is int and i in queries and type(d['revision']) is int and d['revision'] == queries[i]['revision'] and d['q'] == queries[i]['q'], 'LIVE_CURRENT_QUERY')
                point = discovery_point(source['models'][i], queries[i]['q'], d)
                queries[i].update(dual=d['support']['weights'], point_exact=list(map(str, point)), point_interval=d['point_interval'], oracle_admitted=True)
                discoveries += 1; phases += d['phase_called']; native_calls += d['support']['native_called']+(d['phase']['native_called'] if d['phase_called'] else 0)
            pending = []; groups.append(record)
        else:
            need(record['record'] == 'summary' and not pending and record is records[-1], 'LIVE_COMPLETE_SUMMARY')
    need(records and records[-1]['record'] == 'summary', 'LIVE_SUMMARY_REQUIRED'); summary = deepcopy(records[-1])
    need(all(type(summary[k]) is int for k in ('discoveries', 'phases', 'new_lp_calls')) and summary['discoveries'] == discoveries == summary['visits'] and summary['phases'] == phases and summary['new_lp_calls'] == native_calls, 'LIVE_TRUE_CALL_COUNTS')
    # 原数学读者只支持已付oracle的summary常量；真实调用数在上方独立强制并在报告保留。
    summary['new_lp_calls'] = 0; report = verify(evaluation, groups+[summary], fixed)
    for source_group, result in zip(source['groups'], groups):
        lowers = []
        for q in source_group['queries']:
            p = list(map(F, q['point_exact'])); strict(source['models'][q['leaf']], p)
            lowers.append(sum((number(a)*x for a, x in zip(q['q'], p)), F(0))+F(q['constant_exact']))
        low = max(lowers); need(number(result['upper'])-low <= F(1e-7)*max(F(1), abs(low)), 'LIVE_ORIGINAL_EVALUATION_L')
    report.update(real_support_discoveries=discoveries, real_phase_calls=phases, real_native_lp_calls=native_calls, old_oracle_not_in_producer=True)
    return report
