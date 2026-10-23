"""Independent fixed-cell leafwise range/geometry proof; no LP or GT imports."""
import argparse
import copy
from fractions import Fraction as F
from functools import lru_cache
import json
import math
from pathlib import Path
import time
from verify_direction import file_sha256 as sha, require
from verify_direction_windows import ROOT, OLD, dependencies, load, pair, records

CELLS = (25, 26, 31)
PARENT = ROOT/'build/contact_direction_matched_support_20261023'


def frozen_source(run):
    protocol = load(run/'protocol_before_implementation.json')
    require(protocol['cells'] == list(CELLS) and protocol['expected_ranges'] == 4950
            and protocol['zero_new_LP'] is True and protocol['minimum_improvement_m'] == 1e-6
            and protocol['strict_gap_m'] == .005, 'fixed diagnostic protocol differs')
    for section in ('inputs_sha256', 'contract_sha256'):
        for name, digest in protocol[section].items():
            require(sha(ROOT/name) == digest, 'frozen diagnostic input/contract SHA differs: '+name)
    support = load(PARENT/'certified_complete_independent_report.json')
    link = load(PARENT/'support_link_report.json')
    windows = load(PARENT/'independent_windows_report.json')
    require(support['pass_math'] is True and support['queries'] == 39600
            and link['pass_support_link'] is True and link['queries'] == 39600
            and windows['pass_math'] is True and windows['complete_geometry_cells'] == 600,
            'parent support/link/window mathematics did not pass')
    require(support['inputs_sha256']['raw'] == sha(PARENT/'certified_complete_raw.jsonl.xz')
            and link['inputs_sha256']['certified_complete_raw.jsonl.xz'] == support['inputs_sha256']['raw']
            and windows['inputs_sha256']['support_link_report.json'] == sha(PARENT/'support_link_report.json'),
            'parent qualification reports belong to different inputs')
    inherited = windows['inherited_row_polynomial_math_sha256']
    for name in ('leaf_contexts.json.xz', 'snapshot.json.xz', 'independent_protocol_before_execution.json'):
        require(sha(OLD/name) == inherited[name], 'inherited physical context/reference/helper identity differs')
    contexts, snapshot = load(OLD/'leaf_contexts.json.xz'), load(OLD/'snapshot.json.xz')
    expected = {(a, leaf['id']) for a, item in enumerate(snapshot['axes']) for leaf in item['retained']}
    require(len(contexts) == 275 and {(c['axis'], c['leaf']) for c in contexts} == expected,
            'a current physical leaf was omitted')
    for i, c in enumerate(contexts):
        require(c['index'] == i and c['current_time'] == snapshot['axes'][c['axis']]['current_time'] == snapshot['origin'],
                'original leaf order or age-zero clock differs')
    parent_geometry = list(records(PARENT/'geometry_native.jsonl.xz'))
    require([x['variant'] for x in parent_geometry] == ['original_taylor', 'raw_joint', 'certified_intersection'],
            'parent geometry variants differ')
    require(sha(PARENT/'geometry_native.jsonl.xz') == windows['inputs_sha256']['geometry_native.jsonl.xz'],
            'parent geometry differs from independent proof')
    return protocol, contexts, snapshot, parent_geometry[2], parent_geometry[1]


def leaf_controls(path, contexts):
    controls, count = {}, 0
    for count, record in enumerate(records(path), 1):
        require(record['id'] == count-1 and record['result']['valid'] is True, 'qualified raw order/status differs')
        c = record['context']
        leaf, d, branch, sign, k = (c[x] for x in ('leaf', 'derivative', 'branch', 'sign', 'control'))
        require(type(leaf) is int and 0 <= leaf < len(contexts) and c['axis'] == contexts[leaf]['axis']
                and d in range(3) and branch in range(3) and sign in (1, -1) and k in range(8),
                'invalid original fixed query identity')
        require(record['id'] == leaf*144+d*48+branch*16+(0 if sign == 1 else 8)+k,
                'fixed original query identity/order differs')
        if branch != 0:
            continue
        key = (leaf, d, sign)
        values = controls.setdefault(key, [None]*8)
        require(values[k] is None and type(record['upper']) in (int, float) and math.isfinite(record['upper']),
                'duplicate or nonfinite original control point')
        values[k] = record['upper']
    expected = {(c['index'], d, s) for c in contexts for d in range(3) for s in (1, -1)}
    require(count == 39600 and set(controls) == expected and all(None not in row for row in controls.values()),
            'original physical leaf/control omitted')
    return controls


def restriction_checker(kernel):
    @lru_cache(None)
    def restriction(a, b):
        matrix = [kernel.basis(7, F(j, 7)) for j in range(8)]
        columns = [kernel.solve(matrix, [kernel.basis(7, a+(b-a)*F(j, 7))[i] for j in range(8)]) for i in range(8)]
        return list(map(list, zip(*columns)))

    def check(values, normalized, output):
        exact = kernel.linear_intervals(restriction(*normalized), list(map(pair, values)))
        lo, hi = pair(output)
        require(lo <= min(v[0] for v in exact) and hi >= max(v[1] for v in exact),
                'whole leafwise interval range underbound')
    return check


def check_range(record, controls, contexts, snapshot, check_restriction):
    request, output = record['input'], record['output']
    require(request['op'] == 'range' and record['not_source_or_control'] is True, 'wrong native operation/scope')
    c = request['context']
    leaf, axis, d, sign, cell = (c[x] for x in ('leaf', 'axis', 'derivative', 'sign', 'cell'))
    require(type(leaf) is int and 0 <= leaf < len(contexts) and axis == contexts[leaf]['axis']
            and d in range(3) and sign in (1, -1) and cell in CELLS and c['branch'] == 0,
            'wrong leafwise cell/leaf/branch identity')
    require(request['controls'] == [[v, v] for v in controls[(leaf, d, sign)]],
            'leafwise range changed an original certified control')
    require(c['start'] == float(cell/200) and c['end'] == float((cell+1)/200), 'changed original time grid')
    h0 = F(snapshot['origin'])+F(c['start'])-F(contexts[leaf]['current_time'])
    h1 = F(snapshot['origin'])+F(c['end'])-F(contexts[leaf]['current_time'])
    require(contexts[leaf]['current_time'] == snapshot['origin'] and F(0) <= h0 <= h1 <= F(.25)
            and c['exact_h'] == [str(h0), str(h1)], 'leafwise causal time/branch differs')
    normalized = pair(request['normalized'])
    require(0 <= normalized[0] <= h0/F(.25) <= h1/F(.25) <= normalized[1] <= 1,
            'leafwise normalized interval excludes actual times')
    check_restriction(request['controls'], normalized, output)
    if 'kernel_only_s' in record:
        require(type(record['kernel_only_s']) in (int, float) and math.isfinite(record['kernel_only_s'])
                and record['kernel_only_s'] >= 0, 'invalid retained range timing sample')
    return (leaf, cell, d, sign), (cell, axis, d, sign), output[1]


def error_intersection(maxima, baseline):
    errors, raw = copy.deepcopy(baseline), {}
    for cell in CELLS:
        candidate, intersection = [], []
        for axis in range(6):
            a, b = [], []
            for d in range(3):
                lo, hi = -maxima[(cell, axis, d, -1)], maxima[(cell, axis, d, 1)]
                require(lo <= hi, 'inverted leafwise error')
                old_lo, old_hi = baseline[cell][axis][d]
                left, right = max(lo, old_lo), min(hi, old_hi)
                require(left <= right, 'empty certified error intersection')
                a.append([lo, hi])
                b.append([left, right])
            candidate.append(a)
            intersection.append(b)
        raw[str(cell)] = candidate
        errors[cell] = intersection
    return raw, errors


def geometry_checks(result, errors, baseline, snapshot, geometry):
    require(result['variant'] == 'leafwise_diagnostic' and result['origin'] == snapshot['origin']
            and result['curves'] == [a['curve'] for a in snapshot['axes']]
            and result['rate'] == snapshot['continuous']['rate'] and len(result['cells']) == 200
            and result['H_s'] == 0 and result['not_actual_source_or_control_or_plant'] is True,
            'leafwise geometry nominal/clock/scope differs')
    budgets, inside, best = {}, 0, None
    for k, cell in enumerate(result['cells']):
        require(cell['axis_error'] == errors[k] and cell['start'] == float(k/200) and cell['end'] == float((k+1)/200),
                'published geometry error/time grid differs')
        if k not in CELLS:
            require(cell == baseline['cells'][k], 'an unchanged cell differs from the original certified geometry')
        else:
            error = [[pair(value) for value in axis] for axis in cell['axis_error']]
            radii = [[max(map(abs, value))+F(2e-10) for value in axis] for axis in error]
            balls = list(map(F, cell['balls']))
            require(len(balls) == 4 and all(x >= 0 for x in balls), 'invalid leafwise geometry balls')
            for d in (0, 1):
                require(balls[d]**2 >= sum(radii[a][d]**2 for a in range(3)), 'leafwise translation ball underbound')
            roll, pitch = map(F, result['rate'])
            rate = sum(radii[a][1] for a in range(3, 6))+(roll+pitch)*radii[3][0]+pitch*radii[4][0]+F(2e-10)
            require(balls[2] >= sum(radii[a][0] for a in range(3, 6)) and balls[3] >= rate,
                    'leafwise attitude/rate ball underbound')
            required = geometry.gap(result['curves'], result['origin'], (F(cell['start']), F(cell['end'])), error)
            require(F(cell['ideal_gap_budget_m']) >= required, 'leafwise complete four-foot geometry underbound')
            old, new = F(baseline['cells'][k]['ideal_gap_budget_m']), F(cell['ideal_gap_budget_m'])
            budgets[str(k)] = dict(old_exact=str(old), new_exact=str(new), old_m=float(old), new_m=float(new),
                                   improvement_exact=str(old-new), improvement_m=float(old-new))
        in_task = F(result['origin'])+F(cell['end']) <= 1030
        good = in_task and F(cell['ideal_gap_budget_m']) < F(.005)
        require(cell['inside_original_task'] == in_task and cell['ideal_cell_sufficient'] == good, 'original physical gate changed')
        inside += good
        if in_task:
            best = cell['ideal_gap_budget_m'] if best is None else min(best, cell['ideal_gap_budget_m'])
    require(result['ideal_inside_cells'] == inside and result['minimum_inside_ideal_gap_m'] == best,
            'leafwise geometry summary differs')
    return budgets


def verify(run):
    started = time.monotonic()
    protocol, contexts, snapshot, baseline, old_mixed = frozen_source(run)
    controls = leaf_controls(PARENT/'certified_complete_raw.jsonl.xz', contexts)
    kernel, geometry = dependencies()
    check_restriction = restriction_checker(kernel)
    maxima, seen, count = {}, set(), 0
    for count, record in enumerate(records(run/'range_native.jsonl.xz'), 1):
        require(record['input']['id'] == count-1, 'leafwise native range order differs')
        identity, key, value = check_range(record, controls, contexts, snapshot, check_restriction)
        require(identity not in seen, 'duplicate leafwise range')
        seen.add(identity)
        maxima[key] = max(maxima.get(key, -math.inf), value)
    expected = {(c['index'], cell, d, sign) for c in contexts for cell in CELLS for d in range(3) for sign in (1, -1)}
    require(count == 4950 and seen == expected, 'missing physical leaf/derivative/sign/cell')
    baseline_errors = [x['axis_error'] for x in baseline['cells']]
    raw, errors = error_intersection(maxima, baseline_errors)
    require(raw == load(run/'leafwise_raw_errors.json.xz') and errors == load(run/'intersection_errors.json.xz'),
            'leafwise aggregated or intersected errors differ')
    output = list(records(run/'geometry_native.jsonl.xz'))
    require(len(output) == 1, 'wrong leafwise geometry variant count')
    budgets = geometry_checks(output[0], errors, baseline, snapshot, geometry)
    passed = all(F(budgets[str(k)]['new_exact']) < F(protocol['strict_gap_m'])
                 and F(budgets[str(k)]['improvement_exact']) >= F(protocol['minimum_improvement_m']) for k in (26, 31))
    # Any widening against the old mixed bound is recorded explicitly;
    # no arithmetic tolerance is used to pass the intersection or geometry gate.
    widening = []
    for cell in CELLS:
        for axis in range(6):
            for d in range(3):
                lo, hi = raw[str(cell)][axis][d]
                old_lo, old_hi = old_mixed['cells'][cell]['axis_error'][axis][d]
                if lo < old_lo or hi > old_hi:
                    widening.append(dict(cell=cell, axis=axis, derivative=d,
                                         before=[old_lo, old_hi], after=[lo, hi],
                                         lower_expansion_exact=str(max(F(0), F(old_lo)-F(lo))),
                                         upper_expansion_exact=str(max(F(0), F(hi)-F(old_hi)))))
    producer = load(run/'gate_report.json')
    require(producer['may_freeze_full200'] == passed and producer['stop_this_order_candidate'] == (not passed)
            and producer['full_window_qualified'] is False and producer['no_new_LP'] is True
            and producer['no_GT_read'] is True and producer['no_tolerance_used'] is True,
            'producer diagnostic gate/scope differs')
    expected_rows = [dict(cell=k, old_budget_m=budgets[str(k)]['old_m'], new_budget_m=budgets[str(k)]['new_m'],
                          improvement_m=budgets[str(k)]['old_m']-budgets[str(k)]['new_m']) for k in CELLS]
    require(producer['cells'] == expected_rows and producer['raw_expansions_against_old_mixed'] ==
            [{k: x[k] for k in ('cell', 'axis', 'derivative', 'before', 'after')} for x in widening],
            'producer budgets/raw expansion report differs')
    parent_kernel = load(OLD/'protocol_before_implementation.json')['kernel_binary_sha256']
    parent_geometry = load(OLD/'geometry_execution_protocol.json')['binary_sha256']
    for name, expected_count, binary_sha in (('range', 4950, parent_kernel), ('geometry', 1, parent_geometry)):
        receipt = load(run/(name+'_native_receipt.json'))
        require(receipt['exit_code'] == 0 and receipt['records'] == expected_count
                and receipt['raw_sha256'] == sha(run/(name+'_native.jsonl.xz'))
                and receipt['input_sha256'] == sha(run/(name+'_requests.jsonl.xz'))
                and receipt['binary_sha256'] == binary_sha, 'actual native leafwise receipt/input/binary differs')
    return dict(pass_math=True, complete_leafwise_ranges=count, diagnostic_cells=list(CELLS), budgets=budgets,
                may_freeze_full200=passed, stop_this_aggregation_candidate=not passed,
                unchanged_geometry_cells=197, raw_widening_before_certified_intersection=widening,
                new_LP_calls=0, K_or_segment_or_input_or_gate_change=False, GT_read=False,
                sparse_three_cell_diagnostic_only=True, full_window_qualified=False,
                source_gate_pass=False, full_offline_goal_pass=False, H_s=0, wall_s=time.monotonic()-started,
                inputs_sha256={p.name: sha(p) for p in (run/'protocol_before_implementation.json', run/'range_native.jsonl.xz',
                    run/'geometry_native.jsonl.xz', run/'leafwise_raw_errors.json.xz', run/'intersection_errors.json.xz')})


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = verify(args.run.resolve())
    with args.output.open('x') as target:
        json.dump(result, target, indent=2, allow_nan=False)
        target.write('\n')
    print(json.dumps({k: result[k] for k in ('pass_math', 'complete_leafwise_ranges', 'may_freeze_full200', 'stop_this_aggregation_candidate')}))
