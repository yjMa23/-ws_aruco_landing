"""Frozen1100 d0 queries and two point geometries; no continuous-window claim."""
import argparse
import collections
import json
import lzma
import math
from pathlib import Path
import time

ENTRY_TIME = time.monotonic()
from oracle_highs import discover, OPTIONS, raw_json
from run_direction import ROOT, OLD, load, records, save, upward, matrix_sha
from finish_windows import sha, native
from probe import write_requests
from fractions import Fraction as F
IMPORT_S = time.monotonic()-ENTRY_TIME
PARENT = ROOT/'build/contact_direction_matched_support_20261023'


def prepare(run):
    protocol = load(run/'protocol_before_implementation.json')
    assert protocol['taus'] == [.15, .16] and protocol['derivatives'] == [0] and protocol['signs'] == [1, -1]
    assert protocol['expected_queries'] == 1100 and protocol['method'] == 'highs-ds' and protocol['options'] == OPTIONS
    assert protocol['no_fallback'] and protocol['no_transfer'] and protocol['no_GT']
    for name, digest in {**protocol['inputs_sha256'], **protocol['contract_sha256']}.items():
        assert sha(ROOT/name) == digest, name
    assert load(PARENT/'independent_physical_rows_report.json')['pass_complete_physical_rows'] is True
    support = load(PARENT/'certified_complete_independent_report.json')
    assert support['pass_math'] is True and support['queries'] == 39600
    assert load(PARENT/'support_link_report.json')['pass_support_link'] is True
    assert load(PARENT/'independent_windows_report.json')['pass_math'] is True
    models = {m['index']: m for m in records(PARENT/'models.jsonl.xz') if m['record'] == 'model'}
    contexts, matrices = load(OLD/'leaf_contexts.json.xz'), load(PARENT/'matrices.json.xz')
    snapshot = load(PARENT/'snapshot.json.xz')
    assert len(models) == len(contexts) == len(matrices) == 275 and snapshot['origin'] == protocol['origin'] == 1009.65
    assert collections.Counter(c['axis'] for c in contexts) == {0: 1, 1: 1, 2: 94, 3: 1, 4: 89, 5: 89}
    keys = set()
    for i, c in enumerate(contexts):
        m, p, axis = models[i], matrices[i], c['axis']
        key = [c[k] for k in ('episode', 'axis', 'generation', 'leaf')]
        assert tuple(key) not in keys
        keys.add(tuple(key))
        assert c['index'] == m['index'] == p['index'] == i and key == m['key'] == p['key']
        assert m['frame_id'] == 193 and c['rhs_revision'] == m['rhs_revision'] == p['rhs_revision']
        assert c['spec'] == m['spec'] and m['problem'] == {k: p[k] for k in ('columns', 'a', 'b')}
        assert matrix_sha(p) == p['matrix_sha256'] == m['matrix_sha256']
        curve = snapshot['axes'][axis]['curve']
        assert c['current_time'] == snapshot['origin'] == snapshot['axes'][axis]['current_time'] == curve['reference']
        assert c['mean_pva'] == curve['mean_pva'] and curve['kind'] == 'current_state_taylor'
    return protocol, models, contexts, matrices, snapshot


def direction_inputs(models, contexts, snapshot, taus):
    fields = ('index', 'episode', 'axis', 'generation', 'leaf', 'rhs_revision', 'spec', 'current_time', 'mean_pva')
    metadata = ('index', 'key', 'frame_id', 'rhs_revision', 'spec', 'interval', 'initial_rows', 'samples', 'initial_samples', 'row_caps')
    for ti, tau in enumerate(taus):
        for c in contexts:
            for sign in (1, -1):
                yield dict(op='direction', tau_index=ti, tau=tau, sign=sign, origin=snapshot['origin'],
                    current_time=c['current_time'], curve=snapshot['axes'][c['axis']]['curve'],
                    context={k: c[k] for k in fields}, model={k: models[c['index']][k] for k in metadata})


def accepted(result, problem):
    return (result['valid'] is True and result['status'] == 0 and not result.get('timed_out', False)
            and len(result['dual']) == len(problem['b']) and len(result['primal']) == problem['columns']
            and all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in result['dual'])
            and all(type(v) in (int, float) and math.isfinite(v) for v in result['primal'])
            and type(result['bound']) in (int, float) and math.isfinite(result['bound']))


def support_record(request, direction, problem, result):
    c = request['context']
    record = dict(id=request['id'], matrix=c['index'], matrix_sha256=problem['matrix_sha256'], key=request['model']['key'],
        rhs_revision=c['rhs_revision'], tau_index=request['tau_index'], tau=request['tau'], origin=request['origin'],
        current_time=request['current_time'], curve=request['curve'], spec=c['spec'],
        context=dict(leaf=c['index'], axis=c['axis'], derivative=0, sign=request['sign'], tau_index=request['tau_index'], tau=request['tau']),
        direction=direction, q=direction['q'], controls=[[v, v] for v in direction['q']],
        objective_pad=0., additive=direction['additive'], result=result, upper=None)
    if accepted(result, problem):
        record['upper'] = upward(F(result['bound'])+F(direction['additive'][1]))
    return record


def union_errors(source, contexts):
    axes = {c['index']: c['axis'] for c in contexts}
    expected = {(ti, leaf, s) for ti in range(2) for leaf in axes for s in (1, -1)}
    maxima, owners, seen = {}, {}, set()
    for i, record in enumerate(source):
        c = record['context']
        identity = (record['tau_index'], c['leaf'], c['sign'])
        assert record['id'] == i and identity in expected and identity not in seen and c['derivative'] == 0
        assert axes[c['leaf']] == c['axis'] and record['result']['valid'] and record['result']['status'] == 0 and not record['result'].get('timed_out', False) and record['upper'] is not None
        assert record['tau'] == (.15, .16)[record['tau_index']] and c['tau_index'] == record['tau_index'] and c['tau'] == record['tau']
        assert type(record['upper']) in (int, float) and math.isfinite(record['upper'])
        seen.add(identity)
        key = (record['tau_index'], c['axis'], c['sign'])
        if key not in maxima or record['upper'] > maxima[key]:
            maxima[key], owners[key] = record['upper'], c['leaf']
    assert seen == expected, 'missing fixed point/leaf/sign support'
    result = []
    for ti, tau in enumerate((.15, .16)):
        errors = [[-maxima[(ti, axis, -1)], maxima[(ti, axis, 1)]] for axis in range(6)]
        assert all(a <= b for a, b in errors), 'inverted point union'
        result.append(dict(tau_index=ti, tau=tau, errors=errors,
            owners=[[owners[(ti, axis, -1)], owners[(ti, axis, 1)]] for axis in range(6)]))
    return result


def main(run, binary):
    protocol, models, contexts, matrices, snapshot = prepare(run)
    digest = sha(binary)
    save(run/'implementation_before_execution.json', dict(source_sha256=sha(Path(__file__).resolve()),
         binary=str(binary), binary_sha256=digest, dependency_import_s=IMPORT_S, method='highs-ds', options=OPTIONS,
         no_fallback=True, no_transfer=True, no_GT_read=True, H_s=0))
    count = write_requests(run/'direction_requests.jsonl.xz', direction_inputs(models, contexts, snapshot, protocol['taus']))
    assert count == 1100
    native(run, 'direction', binary, count)
    invalid, timings, count = [], [], 0
    with lzma.open(run/'support_raw.jsonl.xz', 'xt', preset=1) as output:
        for count, item in enumerate(records(run/'direction_native.jsonl.xz'), 1):
            request, direction = item['input'], item['output']
            assert request['id'] == count-1
            problem = matrices[request['context']['index']]
            result = discover(problem, direction['q'])
            record = support_record(request, direction, problem, result)
            output.write(json.dumps(raw_json(record), allow_nan=False)+'\n');output.flush()
            timings.append(result['total_s'])
            if not accepted(result, problem):
                invalid.append(count-1)
                break
    if invalid:
        save(run/'execution_receipt.json', dict(status='STOP_INVALID_SUPPORT', queries=count, expected_queries=1100,
            invalid_ids=invalid, support_raw_sha256=sha(run/'support_raw.jsonl.xz'),
            query_total_s=timings, full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME,
            no_retry=True, no_transfer=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
        raise SystemExit(1)
    assert count == 1100
    unions = union_errors(records(run/'support_raw.jsonl.xz'), contexts)
    save(run/'union_errors.json.xz', unions)
    geometry = [dict(op='geometry', id=point['tau_index'], **{k: point[k] for k in ('tau_index', 'tau', 'errors')},
        origin=snapshot['origin'], axes=[a['curve'] for a in snapshot['axes']],
        current_time=[a['current_time'] for a in snapshot['axes']], rate=snapshot['continuous']['rate']) for point in unions]
    assert write_requests(run/'geometry_requests.jsonl.xz', geometry) == 2
    native(run, 'geometry', binary, 2)
    points = [x['output'] for x in records(run/'geometry_native.jsonl.xz')]
    parent = next(x for x in records(PARENT/'geometry_native.jsonl.xz') if x['variant'] == 'certified_intersection')
    comparison = [dict(tau=point['tau'], comparison_cell=cell, original_cell_budget_m=parent['cells'][cell]['ideal_gap_budget_m'],
        direct_point_budget_m=point['ideal_gap_budget_m'], improvement_m=parent['cells'][cell]['ideal_gap_budget_m']-point['ideal_gap_budget_m']) for point, cell in zip(points, (29, 31))]
    necessary = all(F(p['ideal_gap_budget_m']) < F(protocol['strict_gap_m']) for p in points) and F(parent['cells'][31]['ideal_gap_budget_m'])-F(points[1]['ideal_gap_budget_m']) >= F(protocol['minimum_improvement_m'])
    save(run/'gate_report.json', dict(comparison=comparison, producer_necessary_gate_pass=necessary,
        independent_math_required=True, full_window_qualified=False, no_continuous_interval_claim=True,
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    save(run/'execution_receipt.json', dict(status='POINT_OUTPUT_INDEPENDENT_READER_REQUIRED', queries=count,
        query_total_s=timings, maximum_query_s=max(timings), query_over50ms=sum(t > .05 for t in timings),
        support_raw_sha256=sha(run/'support_raw.jsonl.xz'),
        full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME,
        no_retry=True, no_transfer=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    assert sha(binary) == digest
    print(json.dumps(dict(queries=count, producer_necessary_gate_pass=necessary, independent_math_required=True)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--binary', type=Path, required=True)
    args = parser.parse_args()
    main(args.run.resolve(), args.binary.resolve())
