"""Read-only full-row prefix/failure audit; never calls LP, QR, or native."""
import argparse
from copy import deepcopy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
from live_io import discovery_point, verify_live
from verify import need, number, original, strict
from wire import frames


def audit_fixture(fixture):
    d, m, q = [fixture[k] for k in ('failure', 'model', 'original_query')]; raw = d['support']
    need(d['record'] == 'discovery' and d['admitted'] is False and d['reason'] == 'SUPPORT_REJECTED' and raw['valid'] is False and raw['reason'] == 'RAW_WEIGHTS_OR_POINT', 'PRESERVED_REAL_REJECTION')
    need(d['leaf'] == m['id'] == q['leaf'] and d['revision'] == m['revision'] == q['revision'] and d['q'] == q['q'], 'SAME_ORIGINAL_MODEL_QUERY')
    need(raw['status'] == 0 and type(raw['iterations']) is int and 0 <= raw['iterations'] <= 100 and all(raw[k] is False for k in ('budget', 'deadline', 'callback_error')), 'REAL_STATUS_NOT_TIMEOUT')
    rows, bounds = original(m); mapping = raw['library_to_canonical']; w = list(map(number, raw['library_weights']))
    need(all(type(x) is int for x in mapping) and sorted(mapping) == list(range(len(rows))) and len(w) == len(rows), 'ORIGINAL_CANONICAL_MAP')
    negative = [dict(library=i, canonical=mapping[i], value=float(x), exact=str(x)) for i, x in enumerate(w) if x < 0]
    need(negative, 'ORIGINAL_NEGATIVE_NOT_HIDDEN'); point = list(map(number, raw['primal'])); need(len(point) == m['problem']['columns'], 'RAW_POINT_DIMENSION')
    violation = max(sum((a*x for a, x in zip(row, point)), F(0))-b for row, b in zip(rows, bounds))
    need(violation <= F(1e-9), 'RAW_NUMERIC_GATE')
    old_w = list(map(number, q['dual'])); old_point = list(map(F, q['point_exact'])); strict(m, old_point)
    need(len(old_w) == len(rows) and all(x >= 0 for x in old_w), 'OLD_NONNEGATIVE_CERTIFICATE')
    residual = [number(a)-sum((x*row[k] for x, row in zip(old_w, rows)), F(0)) for k, a in enumerate(q['q'])]
    high = F(q['constant_exact'])+sum((x*b for x, b in zip(old_w, bounds)), F(0))+sum(map(abs, residual), F(0))
    low = F(q['constant_exact'])+sum((number(a)*x for a, x in zip(q['q'], old_point)), F(0)); gap = high-low
    need(0 <= gap <= F(1e-7)*max(F(1), abs(low)), 'OLD_SAME_QUERY_TIGHT_CERTIFICATE')
    return dict(pass_failure_audit=True, leaf=m['id'], revision=m['revision'], group=d['group'], negative_weights=negative,
                raw_numeric_violation_exact=str(violation), raw_numeric_gate_pass=True, old_strict_point_pass=True,
                old_nonnegative_gap_exact=str(gap), old_nonnegative_gap=float(gap), raw_status=raw['status'], raw_iterations=raw['iterations'],
                raw_failure_not_relaxed=True, no_native_or_LP_or_QR_calls=True, source_gate_pass=False)


def audit_prefix(source, supplied, records):
    complete = [x for x in records if x['record'] == 'group']; n = len(complete)
    need(n and records[-1]['record'] == 'discovery' and records[-1]['admitted'] is False and not any(x['record'] == 'summary' for x in records), 'ORIGINAL_INCOMPLETE_STOP')
    discoveries = [x for x in records if x['record'] == 'discovery']; good = [x for x in discoveries if x['admitted'] is True]
    for d in good:
        original_q = next(q for q in source['groups'][d['group']]['queries'] if q['leaf'] == d['leaf'])
        need(d['q'] == original_q['q'] and d['revision'] == original_q['revision'], 'PARTIAL_DISCOVERY_QUERY')
        discovery_point(source['models'][d['leaf']], d['q'], d)
    prefix = [x for x in records if (x['record'] == 'group' and x['id'] < n) or (x['record'] == 'discovery' and x['group'] < n)]
    pd = [x for x in prefix if x['record'] == 'discovery']; local_source, local_input = deepcopy(source), deepcopy(supplied)
    local_source['groups'] = local_source['groups'][:n]; local_input['groups'] = local_input['groups'][:n]
    # 仅为旧完整数学reader构造前缀形状；不是native summary、完成帧或时限资格。
    summary = dict(record='summary', models=len(source['models']), groups=n, visits=len(pd), obligations=sum(len(g['proofs']) for g in complete),
                   families=sum(len(g['families_added']) for g in complete), tight=True, source_gate_pass=False,
                   discoveries=len(pd), phases=sum(d['phase_called'] for d in pd), new_lp_calls=sum(d['support']['native_called']+(d['phase']['native_called'] if d['phase_called'] else 0) for d in pd),
                   math_ms=sum(g['math_ms'] for g in complete))
    for key in ('factorizations', 'trials', 'negative_rejections', 'numeric_rejections'):
        summary[key] = sum(g[key] for g in complete)
    result = verify_live(local_source, local_input, prefix+[summary])
    return dict(pass_prefix_math=True, completed_groups=n, completed_obligations=result['obligations'],
                all_admitted_discoveries_independently_checked=len(good), total_real_discovery_attempts=len(discoveries),
                real_phase_calls=sum(d['phase_called'] for d in discoveries),
                real_native_lp_calls=sum(d['support']['native_called']+(d['phase']['native_called'] if d['phase_called'] else 0) for d in discoveries),
                recorded_completed_group_math_ms=summary['math_ms'], complete_frame_math_pass=False,
                support_transaction_ms=float(sum((number(d['support']['total_s']) for d in discoveries), F(0))*1000),
                phase_transaction_ms=float(sum((number(d['phase']['total_s']) for d in discoveries if d['phase_called']), F(0))*1000),
                distinct_visited_models=len({d['leaf'] for d in discoveries}),
                transaction_durations_already_inside_group_and_parent_clocks=True,
                synthetic_prefix_shape_only=True, no_new_LP_or_QR_or_native_calls=True, source_gate_pass=False)


def main():
    p = argparse.ArgumentParser()
    for key in ('fixture', 'original', 'input', 'raw', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); raw = a.raw.read_bytes(); fixture = json.loads(lzma.open(a.fixture, 'rt').read()); records = frames(raw)
    need(fixture['raw_sha256'] == hashlib.sha256(raw).hexdigest() and fixture['failure'] == records[-1], 'FIXTURE_ACTUAL_RAW_IDENTITY')
    result = dict(failure=audit_fixture(fixture), prefix=audit_prefix(json.loads(a.original.read_bytes()), json.loads(a.input.read_bytes()), records), raw_sha256=hashlib.sha256(raw).hexdigest())
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
