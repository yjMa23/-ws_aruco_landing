"""Five frozen endpoint queries and six C2 cells; no source qualification."""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import time

ENTRY_TIME = time.monotonic()
import direct_future as d
from finish_windows import native, sha
from oracle_highs import discover, OPTIONS, raw_json
from probe import write_requests
from run_direction import ROOT, load, records, save, upward
IMPORT_S = time.monotonic()-ENTRY_TIME
PARENT, POINT = d.PARENT, ROOT/'build/contact_direct_future_support_20261023'
TAUS, CELLS = [.13, .135, .14, .145, .155], list(range(26, 32))
PROTOCOL_SHA = '773b379cb650e33bb40f4495c657d120cd0b5c077cbf1203ee29bd0ce475fb63'


def prepare(run):
    assert sha(run/'protocol_before_implementation.json') == PROTOCOL_SHA, 'wrong frozen endpoint protocol'
    p = load(run/'protocol_before_implementation.json')
    assert p['taus'] == TAUS and p['cells'] == CELLS and p['boundary_indices'] == list(range(26, 33))
    assert p['derivatives'] == [0] and p['signs'] == [1, -1] and p['expected_queries'] == 2750
    assert p['reuse_taus'] == [.15, .16] and p['reuse_queries'] == 1100 and p['unchanged_cells'] == 194
    assert p['method'] == 'highs-ds' and p['options'] == OPTIONS and p['origin'] == 1009.65 and p['age_s'] == 0
    assert p['gap_relative'] == 1e-7 and p['strict_gap_m'] == .005 and p['minimum_connected_ideal_s'] == .16
    assert p['Tc_s'] == .1 and p['assumed_delay_s'] == .05
    assert all(p[k] is True for k in ('no_GT', 'no_fallback', 'no_transfer', 'no_retry'))
    for name, digest in {**p['inputs_sha256'], **p['contract_sha256']}.items():
        assert sha(ROOT/name) == digest, name
    assert sha(Path(p['geometry_binary'])) == p['geometry_binary_sha256']
    _, models, contexts, matrices, snapshot = d.prepare(POINT)
    report = load(POINT/'independent_report.json')
    assert report['pass_math'] is True and report['necessary_point_gate_pass'] is True
    assert report['complete_support'] is True and report['queries'] == report['expected_queries'] == 1100
    for name, digest in report['inputs_sha256'].items():
        assert sha(POINT/name) == digest, name
    prior_report = load(PARENT/'independent_windows_report.json')
    for name in ('intersection_errors.json.xz', 'geometry_native.jsonl.xz'):
        assert prior_report['inputs_sha256'][name] == sha(PARENT/name)
    reused = load(POINT/'union_errors.json.xz')
    assert reused == d.union_errors(records(POINT/'support_raw.jsonl.xz'), contexts)
    return p, models, contexts, matrices, snapshot, reused


def query_supports(source, matrices, output):
    """Persist each actual result before deciding whether the fixed prefix stops."""
    timings, count, invalid = [], 0, []
    for count, item in enumerate(source, 1):
        request, direction = item['input'], item['output']
        assert request['id'] == count-1
        problem = matrices[request['context']['index']]
        result = discover(problem, direction['q'])
        record = d.support_record(request, direction, problem, result)
        output.write(json.dumps(raw_json(record), allow_nan=False)+'\n');output.flush()
        timings.append(result['total_s'])
        if not d.accepted(result, problem):
            invalid.append(count-1)
            break
    return count, timings, invalid


def endpoint_errors(source, contexts, reused):
    axes = {c['index']: c['axis'] for c in contexts}
    assert len(axes) == len(contexts) and sorted(axes) == list(range(len(contexts)))
    maxima, owners, count = {}, {}, 0
    for count, record in enumerate(source, 1):
        c, index = record['context'], count-1
        ti, remainder = divmod(index, len(contexts)*2)
        leaf, sign_index = divmod(remainder, 2)
        sign = (1, -1)[sign_index]
        assert ti < 5 and record['id'] == index and record['tau_index'] == c['tau_index'] == ti
        assert record['tau'] == c['tau'] == TAUS[ti] and c['leaf'] == leaf and c['sign'] == sign
        assert c['axis'] == axes[leaf] and c['derivative'] == 0
        assert record['result']['valid'] is True and record['result']['status'] == 0 and not record['result'].get('timed_out', False)
        value = record['upper']
        assert type(value) in (int, float) and math.isfinite(value)
        key = (ti, axes[leaf], sign)
        if key not in maxima or value > maxima[key]:
            maxima[key], owners[key] = value, leaf
    assert count == len(contexts)*10, 'incomplete endpoint/leaf/sign support'
    by_tau = {}
    for ti, tau in enumerate(TAUS):
        errors = [[-maxima[(ti, a, -1)], maxima[(ti, a, 1)]] for a in range(6)]
        assert all(lo <= hi for lo, hi in errors), 'inverted endpoint union'
        by_tau[tau] = dict(tau=tau, errors=errors, owners=[[owners[(ti, a, -1)], owners[(ti, a, 1)]] for a in range(6)],
                           source='NEW_ENDPOINT_SUPPORT', source_tau_index=ti)
    assert len(reused) == 2
    for ti, item in enumerate(reused):
        assert item['tau_index'] == ti and item['tau'] == (.15, .16)[ti] and item['tau'] not in by_tau
        by_tau[item['tau']] = dict(tau=item['tau'], errors=item['errors'], owners=item['owners'],
                                  source='FROZEN_DIRECT_POINT', source_tau_index=ti)
    return [dict(boundary_index=k, **by_tau[float(k/200)]) for k in range(26, 33)]


def pair(value):
    assert len(value) == 2 and all(type(x) in (int, float) and math.isfinite(x) for x in value)
    assert value[0] <= value[1]
    return tuple(F(x) for x in value)


def combine(endpoints, prior):
    assert len(endpoints) == 7 and len(prior) == 200
    for i, endpoint in enumerate(endpoints, 26):
        assert endpoint['boundary_index'] == i and endpoint['tau'] == float(i/200) and len(endpoint['errors']) == 6
        for error in endpoint['errors']:
            pair(error)
    shared, audit = copy.deepcopy(prior), []
    for cell in CELLS:
        a, b = endpoints[cell-26], endpoints[cell-25]
        h = F(b['tau'])-F(a['tau'])
        assert h > 0
        curvature, intersections, exact = [], [], []
        for axis in range(6):
            la, ua = pair(a['errors'][axis]);lb, ub = pair(b['errors'][axis])
            l2, u2 = pair(prior[cell][axis][2]);old_lo, old_hi = pair(prior[cell][axis][0])
            lower_sub, upper_add = max(F(0), u2)*h*h/8, max(F(0), -l2)*h*h/8
            lo, hi = min(la, lb)-lower_sub, max(ua, ub)+upper_add
            rounded = [-upward(-lo), upward(hi)]
            intersection = [max(prior[cell][axis][0][0], rounded[0]), min(prior[cell][axis][0][1], rounded[1])]
            assert intersection[0] <= intersection[1], dict(reason='empty certified intersection', cell=cell, axis=axis,
                endpoints=[a['errors'][axis], b['errors'][axis]], parent=prior[cell][axis][0], curvature=rounded)
            assert old_lo <= F(intersection[0]) <= F(intersection[1]) <= old_hi
            shared[cell][axis][0] = intersection
            curvature.append(rounded);intersections.append(intersection)
            exact.append(dict(lower_subtrahend_exact=str(lower_sub), upper_addend_exact=str(upper_add),
                              lower_exact=str(lo), upper_exact=str(hi)))
        audit.append(dict(cell=cell, start=a['tau'], end=b['tau'], h_exact=str(h), endpoint_indices=[cell, cell+1],
            parent_d2=[prior[cell][axis][2] for axis in range(6)], endpoint_curvature=curvature,
            intersection_d0=intersections, per_axis_exact=exact))
    return shared, audit


def compact(value):
    return json.dumps(value, separators=(',', ':'), allow_nan=False).encode()


def literal_protection(prior, shared):
    assert len(prior) == len(shared) == 200
    before_hashes, after_hashes = [], []
    for cell in range(200):
        before, after = compact(prior[cell]), compact(shared[cell])
        if cell not in CELLS:
            assert before == after, ('unmodified cell differs', cell)
        for axis in range(6):
            assert compact(prior[cell][axis][1:]) == compact(shared[cell][axis][1:]), ('derivative changed', cell, axis)
        before_hashes.append(hashlib.sha256(before).hexdigest());after_hashes.append(hashlib.sha256(after).hexdigest())
    return dict(unchanged_cells=194, all200_d1_d2_byte_equal=True,
        parent_compact_sha256=before_hashes, after_compact_sha256=after_hashes)


def windows(cells, delay=F(0)):
    assert len(cells) == 200 and delay >= 0
    intervals = []
    for i, cell in enumerate(cells):
        assert cell['start'] == float(i/200) and cell['end'] == float((i+1)/200)
        gap = cell['ideal_gap_budget_m']
        assert type(gap) in (int, float) and math.isfinite(gap) and gap >= 0
        assert cell['ideal_cell_sufficient'] == (cell['inside_original_task'] and F(gap) < F(.005))
        if cell['ideal_cell_sufficient']:
            a, b = F(cell['start']), F(cell['end'])
            if intervals and intervals[-1][1] == a:
                intervals[-1][1] = b
            else:
                intervals.append([a, b])
    connected = next((ab for ab in intervals if ab[0] == 0), [F(0), F(0)])
    remaining = max(F(0), connected[1]-max(connected[0], delay))
    return dict(intervals_exact=[[str(x) for x in ab] for ab in intervals],
        available_intervals_exact=[[str(max(a, delay)), str(b)] for a, b in intervals if b > max(a, delay)],
        sufficient_cells=[i for i, c in enumerate(cells) if c['ideal_cell_sufficient']],
        longest_exact=str(max((b-a for a, b in intervals), default=F(0))),
        connected_exact=[str(x) for x in connected], connected_ideal_length_exact=str(connected[1]-connected[0]),
        connected_remaining_exact=str(remaining), connected_remaining_s=float(remaining), retains_Tc=remaining >= F(.1))


def main(run, binary):
    protocol, models, contexts, matrices, snapshot, reused = prepare(run)
    digest = sha(binary)
    save(run/'implementation_before_execution.json', dict(source_sha256=sha(Path(__file__).resolve()),
        binary=str(binary), binary_sha256=digest, dependency_import_s=IMPORT_S, method='highs-ds', options=OPTIONS,
        geometry_binary=protocol['geometry_binary'], geometry_binary_sha256=protocol['geometry_binary_sha256'],
        no_fallback=True, no_transfer=True, no_retry=True, no_GT_read=True, H_s=0))
    count = write_requests(run/'direction_requests.jsonl.xz', d.direction_inputs(models, contexts, snapshot, TAUS))
    assert count == 2750
    native(run, 'direction', binary, count)
    with lzma.open(run/'support_raw.jsonl.xz', 'xt', preset=1) as output:
        count, timings, invalid = query_supports(records(run/'direction_native.jsonl.xz'), matrices, output)
    receipt = dict(queries=count, expected_queries=2750, invalid_ids=invalid, query_total_s=timings,
        maximum_query_s=max(timings, default=0), query_over50ms=sum(t > .05 for t in timings),
        support_raw_sha256=sha(run/'support_raw.jsonl.xz'), no_retry=True, no_transfer=True,
        no_GT_read=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
    if invalid:
        save(run/'execution_receipt.json', dict(status='STOP_INVALID_SUPPORT', **receipt,
            full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME))
        raise SystemExit(1)
    assert count == 2750
    endpoints = endpoint_errors(records(run/'support_raw.jsonl.xz'), contexts, reused)
    save(run/'endpoint_errors.json.xz', endpoints)
    prior = load(PARENT/'intersection_errors.json.xz')
    shared, audit = combine(endpoints, prior)
    save(run/'curvature_cells.json.xz', audit)
    save(run/'literal_protection.json', literal_protection(prior, shared))
    save(run/'intersection_errors.json.xz', shared)
    request = dict(variant='endpoint_curvature_intersection', origin=snapshot['origin'],
        axes=[a['curve'] for a in snapshot['axes']], rate=snapshot['continuous']['rate'], errors=shared)
    assert write_requests(run/'geometry_requests.jsonl.xz', [request]) == 1
    native(run, 'geometry', Path(protocol['geometry_binary']), 1)
    result = next(records(run/'geometry_native.jsonl.xz'))
    assert result['variant'] == request['variant'] and result['origin'] == request['origin']
    assert result['curves'] == request['axes'] and result['rate'] == request['rate']
    parents = {item['variant']: item for item in records(PARENT/'geometry_native.jsonl.xz')}
    for i in range(200):
        assert compact(result['cells'][i]['axis_error']) == compact(shared[i])
        if i not in CELLS:
            assert compact(result['cells'][i]) == compact(parents['certified_intersection']['cells'][i])
    variants = dict(original_taylor=parents['original_taylor'], parent_130ms=parents['certified_intersection'],
                    endpoint_curvature=result)
    comparison = {key: dict(ideal=windows(value['cells']), after_50ms=windows(value['cells'], F(.05)),
        after_original_source=windows(value['cells'], F(.286453596))) for key, value in variants.items()}
    chosen = comparison['endpoint_curvature']
    gate = (F(chosen['ideal']['connected_exact'][1]) >= F(.16)
        and F(chosen['ideal']['connected_ideal_length_exact']) >= F(.16)
        and F(chosen['after_50ms']['connected_remaining_exact']) >= F(.1))
    save(run/'gate_report.json', dict(comparison=comparison, producer_necessary_gate_pass=gate,
        boundary_cells=[dict(cell=i, parent_budget_m=parents['certified_intersection']['cells'][i]['ideal_gap_budget_m'],
            new_budget_m=result['cells'][i]['ideal_gap_budget_m']) for i in CELLS],
        stop_this_candidate=not gate, independent_math_required=True, full_window_qualified=False,
        unchanged_cells=194, all_d1_d2_literal_equal=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    assert sha(binary) == digest
    save(run/'execution_receipt.json', dict(status='CONTINUOUS_OUTPUT_INDEPENDENT_READER_REQUIRED', **receipt,
        full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME))
    print(json.dumps(dict(queries=count, producer_necessary_gate_pass=gate, independent_math_required=True)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--binary', type=Path, required=True)
    args = parser.parse_args()
    try:
        main(args.run.resolve(), args.binary.resolve())
    except Exception as error:
        save(args.run/'exception_receipt.json', dict(reason=repr(error),
            full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME,
            no_retry=True, no_GT_read=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
        raise
