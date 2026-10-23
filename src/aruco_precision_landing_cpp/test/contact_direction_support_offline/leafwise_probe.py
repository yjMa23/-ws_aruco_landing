"""Three frozen boundary cells, existing leaf controls, zero new LP calls."""
import argparse
import copy
from fractions import Fraction as F
import json
import math
from pathlib import Path
import time
from run_direction import ROOT, OLD, load, records, save
from probe import write_requests
from construction import bounds
from finish_windows import sha, native, geometry_binary

PARENT = ROOT/'build/contact_direction_matched_support_20261023'
CELLS = [25, 26, 31]


def leaf_controls(source, contexts):
    axes = {c['index']: c['axis'] for c in contexts}
    expected = {(leaf, d, b, s, k) for leaf in axes for d in range(3)
                for b in range(3) for s in (1, -1) for k in range(8)}
    seen, groups = set(), {}
    for i, record in enumerate(source):
        c = record['context']
        key = (c['leaf'], c['derivative'], c['branch'], c['sign'])
        identity = key+(c['control'],)
        assert record['id'] == i and identity in expected and identity not in seen
        assert c['axis'] == axes[c['leaf']] and record['result']['valid'] and record['result']['status'] == 0
        assert type(record['upper']) in (int, float) and math.isfinite(record['upper'])
        seen.add(identity)
        groups.setdefault(key, [None]*8)[c['control']] = record['upper']
    assert seen == expected, 'missing original leaf control'
    return groups


def range_inputs(snapshot, contexts, controls, cells=CELLS):
    assert cells == CELLS, 'only the three frozen cells are permitted'
    for cell in cells:
        left, right = float(cell/200), float((cell+1)/200)
        for context in contexts:
            leaf, axis = context['index'], context['axis']
            current = F(snapshot['axes'][axis]['current_time'])
            assert current == F(snapshot['origin']) == F(context['current_time']), 'nonzero or mismatched causal age'
            h0, h1 = F(snapshot['origin'])+F(left)-current, F(snapshot['origin'])+F(right)-current
            assert 0 <= h0 <= h1 <= F(.25)
            normalized = bounds(h0/F(.25), h1/F(.25))
            for d in range(3):
                for sign in (1, -1):
                    yield dict(op='range', controls=[[v, v] for v in controls[(leaf, d, 0, sign)]],
                        normalized=normalized, context=dict(leaf=leaf, axis=axis, derivative=d,
                        branch=0, sign=sign, cell=cell, start=left, end=right, exact_h=[str(h0), str(h1)]))


def combine(source, contexts, prior):
    axes = {c['index']: c['axis'] for c in contexts}
    expected = {(cell, leaf, d, sign) for cell in CELLS for leaf in axes for d in range(3) for sign in (1, -1)}
    seen, upper = set(), {}
    for i, record in enumerate(source):
        request, output = record['input'], record['output']
        c = request['context']
        identity = (c['cell'], c['leaf'], c['derivative'], c['sign'])
        assert request['id'] == i and request['op'] == 'range' and identity in expected and identity not in seen
        assert c['axis'] == axes[c['leaf']] and c['branch'] == 0 and len(output) == 2
        assert all(type(v) in (int, float) and math.isfinite(v) for v in output) and output[0] <= output[1]
        seen.add(identity)
        key = (c['cell'], c['axis'], c['derivative'], c['sign'])
        upper[key] = max(upper.get(key, -math.inf), output[1])
    assert seen == expected, 'missing leafwise range'
    raw, shared = {}, copy.deepcopy(prior)
    for cell in CELLS:
        errors = []
        for axis in range(6):
            row = []
            for d in range(3):
                lo, hi = -upper[(cell, axis, d, -1)], upper[(cell, axis, d, 1)]
                old_lo, old_hi = prior[cell][axis][d]
                assert lo <= hi and max(lo, old_lo) <= min(hi, old_hi), 'certified intersection contradiction'
                row.append([lo, hi])
                shared[cell][axis][d] = [max(lo, old_lo), min(hi, old_hi)]
            errors.append(row)
        raw[str(cell)] = errors
    return raw, shared


def main(run):
    started = time.monotonic()
    protocol = load(run/'protocol_before_implementation.json')
    assert protocol['cells'] == CELLS and protocol['expected_ranges'] == 4950 and protocol['zero_new_LP'] is True
    for name, digest in {**protocol['inputs_sha256'], **protocol['contract_sha256']}.items():
        assert sha(ROOT/name) == digest, name
    support_report = load(PARENT/'certified_complete_independent_report.json')
    assert support_report['pass_math'] is True and support_report['queries'] == 39600
    assert load(PARENT/'support_link_report.json')['pass_support_link'] is True
    assert load(PARENT/'independent_windows_report.json')['pass_math'] is True
    parent_protocol = load(PARENT/'windows_protocol_before_execution.json')
    for name, digest in parent_protocol['sha256'].items():
        assert sha(Path(name)) == digest, name
    kernel = Path(parent_protocol['kernel_binary'])
    assert sha(kernel) == parent_protocol['kernel_binary_sha256']
    binary, _ = geometry_binary()
    assert sha(binary) == parent_protocol['geometry_binary_sha256']
    save(run/'execution_before_output.json', dict(source_sha256=sha(Path(__file__).resolve()),
         kernel_binary=str(kernel), kernel_binary_sha256=sha(kernel), geometry_binary=str(binary),
         geometry_binary_sha256=sha(binary), no_new_LP=True, no_GT_read=True, H_s=0))
    contexts, snapshot = load(OLD/'leaf_contexts.json.xz'), load(PARENT/'snapshot.json.xz')
    assert len(contexts) == 275
    controls = leaf_controls(records(PARENT/'certified_complete_raw.jsonl.xz'), contexts)
    count = write_requests(run/'range_requests.jsonl.xz', range_inputs(snapshot, contexts, controls))
    assert count == 4950
    native(run, 'range', kernel, count)
    prior = load(PARENT/'intersection_errors.json.xz')
    raw, shared = combine(records(run/'range_native.jsonl.xz'), contexts, prior)
    save(run/'leafwise_raw_errors.json.xz', raw)
    save(run/'intersection_errors.json.xz', shared)
    count = write_requests(run/'geometry_requests.jsonl.xz', [dict(variant='leafwise_diagnostic',
        origin=snapshot['origin'], axes=[a['curve'] for a in snapshot['axes']], rate=snapshot['continuous']['rate'], errors=shared)])
    assert count == 1
    native(run, 'geometry', binary, 1)
    result = next(records(run/'geometry_native.jsonl.xz'))
    variants = {x['variant']: x for x in records(PARENT/'geometry_native.jsonl.xz')}
    parent = variants['certified_intersection']
    assert result['variant'] == 'leafwise_diagnostic' and len(result['cells']) == 200
    assert all(result['cells'][i] == parent['cells'][i] for i in range(200) if i not in CELLS)
    rows = [dict(cell=i, old_budget_m=parent['cells'][i]['ideal_gap_budget_m'],
                 new_budget_m=result['cells'][i]['ideal_gap_budget_m'],
                 improvement_m=parent['cells'][i]['ideal_gap_budget_m']-result['cells'][i]['ideal_gap_budget_m']) for i in CELLS]
    expansions = []
    for cell in CELLS:
        for axis in range(6):
            for d in range(3):
                before = variants['raw_joint']['cells'][cell]['axis_error'][axis][d]
                after = raw[str(cell)][axis][d]
                if after[0] < before[0] or after[1] > before[1]:
                    expansions.append(dict(cell=cell, axis=axis, derivative=d, before=before, after=after))
    may_continue = all(F(result['cells'][i]['ideal_gap_budget_m']) < F(protocol['strict_gap_m']) and
        F(parent['cells'][i]['ideal_gap_budget_m'])-F(result['cells'][i]['ideal_gap_budget_m']) >= F(protocol['minimum_improvement_m']) for i in (26, 31))
    save(run/'gate_report.json', dict(cells=rows, may_freeze_full200=may_continue,
         stop_this_order_candidate=not may_continue, cell31_still_fails=F(rows[2]['new_budget_m']) >= F(protocol['strict_gap_m']),
         raw_expansions_against_old_mixed=expansions, no_tolerance_used=True,
         full_window_qualified=False, unchanged_cells=197, no_new_LP=True, no_GT_read=True,
         H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False))
    save(run/'execution_receipt.json', dict(range_records=4950, geometry_records=1,
         full_prepare_controls_range_geometry_encoding_wall_s=time.monotonic()-started,
         no_new_LP=True, no_GT_read=True, H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False))
    print(json.dumps(dict(may_freeze_full200=may_continue, cells=rows)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    main(parser.parse_args().run.resolve())
