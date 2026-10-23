"""Fixed five-endpoint support, C2 cell intersections and full-window checks.

The frozen direct-point reader supplies physical/support mathematics.  This
reader neither imports the new producer nor calls an optimizer or GT evaluator.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import time
import verify_direct_future as point
from verify_direction import require
from verify_direction_windows import ROOT, dependencies, decision, load, pair, records

PARENT, POINT = point.PARENT, ROOT/'build/contact_direct_future_support_20261023'
TAUS, CELLS = (.13, .135, .14, .145, .155), tuple(range(26, 32))
PROTOCOL_SHA = '773b379cb650e33bb40f4495c657d120cd0b5c077cbf1203ee29bd0ce475fb63'


def compact(value):
    return json.dumps(value, separators=(',', ':'), allow_nan=False).encode()


def frozen_inputs(run):
    require(point.sha(run/'protocol_before_implementation.json') == PROTOCOL_SHA, 'original endpoint protocol SHA differs')
    protocol = load(run/'protocol_before_implementation.json')
    expected = dict(taus=list(TAUS), expected_queries=2750, derivatives=[0], signs=[1, -1],
        cells=list(CELLS), boundary_indices=list(range(26, 33)), reuse_taus=[.15, .16], reuse_queries=1100,
        origin=1009.65, age_s=0, frame_id=193, gap_relative=1e-7, strict_gap_m=.005,
        minimum_connected_ideal_s=.16, Tc_s=.1, assumed_delay_s=.05, unchanged_cells=194,
        no_GT=True, no_fallback=True, no_transfer=True, no_retry=True, method='highs-ds',
        options=dict(presolve=False, maxiter=100, primal_feasibility_tolerance=1e-9, dual_feasibility_tolerance=1e-9))
    require(all(protocol[k] == v for k, v in expected.items()), 'frozen endpoint protocol differs')
    for section in ('inputs_sha256', 'contract_sha256'):
        for name, digest in protocol[section].items():
            require(point.sha(ROOT/name) == digest, 'endpoint frozen SHA mismatch: '+name)
    require(point.sha(Path(protocol['geometry_binary'])) == protocol['geometry_binary_sha256'], 'original geometry ELF differs')
    _, contexts, models, matrices, snapshot, parent_geometry = point.frozen_inputs(POINT)
    certified = load(POINT/'independent_report.json')
    require(certified['pass_math'] is True and certified['necessary_point_gate_pass'] is True
            and certified['queries'] == 1100 and len(certified['support_proofs']) == 1100
            and all(p['pass'] is True and p['id'] == i for i, p in enumerate(certified['support_proofs'])),
            'two-point complete independent qualification missing')
    for name, digest in certified['inputs_sha256'].items():
        require(point.sha(POINT/name) == digest, 'qualified direct-point input changed: '+name)
    parent_windows = load(PARENT/'independent_windows_report.json')
    require(parent_windows['pass_math'] is True, 'parent d2/full-cell qualification missing')
    for name, digest in parent_windows['inputs_sha256'].items():
        require(point.sha(PARENT/name) == digest, 'qualified parent cell input changed: '+name)
    return protocol, contexts, models, matrices, snapshot, parent_geometry


def check_request(request, contexts, models, snapshot, number):
    require(type(number) is int and 0 <= number < 2750, 'outside fixed endpoint count')
    ti, index, sign = number//550, (number % 550)//2, (1 if number % 2 == 0 else -1)
    c, model = contexts[index], models[index]
    fields = ('index', 'episode', 'axis', 'generation', 'leaf', 'rhs_revision', 'spec', 'current_time', 'mean_pva')
    metadata = ('index', 'key', 'frame_id', 'rhs_revision', 'spec', 'interval', 'initial_rows', 'samples', 'initial_samples', 'row_caps')
    expected = dict(op='direction', id=number, tau_index=ti, tau=TAUS[ti], sign=sign, origin=snapshot['origin'],
        current_time=c['current_time'], curve=snapshot['axes'][c['axis']]['curve'],
        context={k: c[k] for k in fields}, model={k: model[k] for k in metadata})
    require(request == expected and all(type(request[k]) is int for k in ('id', 'tau_index', 'sign')),
            'endpoint query order/key/version/clock differs')
    require(c['current_time'] == snapshot['origin'] == request['curve']['reference'], 'stale endpoint query')
    return ti, index, sign


def new_unions(source, contexts):
    require(len(source) == 2750, 'missing fixed endpoint support')
    maxima, owners = {}, {}
    for number, record in enumerate(source):
        ti, leaf, sign = number//550, (number % 550)//2, (1 if number % 2 == 0 else -1)
        c = record['context']
        require(record['id'] == number and c == dict(leaf=leaf, axis=contexts[leaf]['axis'], derivative=0,
                sign=sign, tau_index=ti, tau=TAUS[ti]), 'duplicate/unordered endpoint leaf')
        key, value = (ti, c['axis'], sign), point.finite(record['upper'])
        if key not in maxima or value > maxima[key]:
            maxima[key], owners[key] = value, leaf
    return [dict(tau_index=ti, tau=tau,
            errors=[[-float(maxima[(ti, a, -1)]), float(maxima[(ti, a, 1)])] for a in range(6)],
            owners=[[owners[(ti, a, -1)], owners[(ti, a, 1)]] for a in range(6)]) for ti, tau in enumerate(TAUS)]


def combine_endpoints(new, inherited):
    require([p['tau'] for p in new] == list(TAUS) and [p['tau'] for p in inherited] == [.15, .16], 'endpoint order/times differ')
    by_time = {p['tau']: (p, 'NEW_ENDPOINT_SUPPORT') for p in new}
    by_time.update({p['tau']: (p, 'FROZEN_DIRECT_POINT') for p in inherited})
    result = []
    for k in range(26, 33):
        tau = float(k/200)
        require(tau in by_time, 'original shared cell boundary omitted')
        p, source = by_time[tau]
        require(len(p['errors']) == len(p['owners']) == 6, 'missing six-axis endpoint box/owner')
        for value in p['errors']:
            pair(value)
        result.append(dict(boundary_index=k, tau=tau, errors=p['errors'], owners=p['owners'],
                           source=source, source_tau_index=p['tau_index']))
    return result


def outward(value, upper):
    import math
    result = float(value)
    if (upper and F(result) < value) or (not upper and F(result) > value):
        result = math.nextafter(result, math.inf if upper else -math.inf)
    return result


def curvature_intersection(endpoints, parent):
    require(len(parent) == 200 and [p['boundary_index'] for p in endpoints] == list(range(26, 33)), 'incomplete closed-cell input')
    shared, audit = copy.deepcopy(parent), []
    for j, k in enumerate(CELLS):
        a, b = float(k/200), float((k+1)/200)
        left, right = endpoints[j], endpoints[j+1]
        require(left['tau'] == a and right['tau'] == b, 'endpoint does not equal original cell boundary')
        h = F(b)-F(a)
        new, exact, d2 = [], [], []
        for axis in range(6):
            la, ua = pair(left['errors'][axis])
            lb, ub = pair(right['errors'][axis])
            l2, u2 = pair(parent[k][axis][2])
            sub, add = max(F(0), u2)*h*h/8, max(F(0), -l2)*h*h/8
            lo, hi = min(la, lb)-sub, max(ua, ub)+add
            envelope = [outward(lo, False), outward(hi, True)]
            old_lo, old_hi = pair(parent[k][axis][0])
            intersection = [max(float(old_lo), envelope[0]), min(float(old_hi), envelope[1])]
            require(intersection[0] <= intersection[1], 'empty certified endpoint/parent intersection')
            shared[k][axis][0] = intersection
            new.append(envelope)
            d2.append(parent[k][axis][2])
            exact.append(dict(lower_subtrahend_exact=str(sub), upper_addend_exact=str(add), lower_exact=str(lo), upper_exact=str(hi)))
        audit.append(dict(cell=k, start=a, end=b, h_exact=str(h), endpoint_indices=[k, k+1], parent_d2=d2,
            endpoint_curvature=new, intersection_d0=[axis[0] for axis in shared[k]], per_axis_exact=exact))
    return shared, audit


def unchanged_bytes(shared, parent):
    require(len(shared) == len(parent) == 200, 'full200 cells required')
    for k in range(200):
        require(len(shared[k]) == len(parent[k]) == 6, 'missing six-axis cell')
        for axis in range(6):
            require(len(shared[k][axis]) == len(parent[k][axis]) == 3, 'missing derivative')
            require(compact(shared[k][axis][1:]) == compact(parent[k][axis][1:]), 'original d1/d2 byte representation changed')
        if k not in CELLS:
            require(compact(shared[k]) == compact(parent[k]), 'unchanged194 cell byte representation changed')
    return dict(unchanged_cells=194, all200_d1_d2_byte_equal=True,
        parent_compact_sha256=[hashlib.sha256(compact(cell)).hexdigest() for cell in parent],
        after_compact_sha256=[hashlib.sha256(compact(cell)).hexdigest() for cell in shared])


def geometry_checks(result, shared, parent_geometry, snapshot, geometry):
    curves, rate = [a['curve'] for a in snapshot['axes']], snapshot['continuous']['rate']
    require(result['variant'] == 'endpoint_curvature_intersection' and result['origin'] == snapshot['origin']
            and result['curves'] == curves and result['rate'] == rate and len(result['cells']) == 200
            and result['H_s'] == 0 and result['not_actual_source_or_control_or_plant'] is True,
            'full geometry scope/clock/reference differs')
    good_count, best, proofs = 0, None, []
    for k, cell in enumerate(result['cells']):
        require(cell['axis_error'] == shared[k] and cell['start'] == float(k/200) and cell['end'] == float((k+1)/200),
                'whole-cell geometry input/grid differs')
        if k not in CELLS:
            require(compact(cell) == compact(parent_geometry['cells'][k]), 'unchanged194 geometry cell byte representation changed')
        error = [[pair(p) for p in axis] for axis in shared[k]]
        radii = [[max(map(abs, p))+point.PAD for p in axis] for axis in error]
        balls = [point.finite(v) for v in cell['balls']]
        require(len(balls) == 4 and all(v >= 0 for v in balls), 'invalid original ball output')
        require(all(balls[d]**2 >= sum(radii[a][d]**2 for a in range(3)) for d in (0, 1)), 'position/velocity ball underbound')
        roll, pitch = map(point.finite, rate)
        required_rate = sum(radii[a][1] for a in range(3, 6))+(roll+pitch)*radii[3][0]+pitch*radii[4][0]+point.PAD
        require(balls[2] >= sum(radii[a][0] for a in range(3, 6)) and balls[3] >= required_rate, 'angle/rate ball underbound')
        period = F(cell['start']), F(cell['end'])
        exact = geometry.gap(curves, snapshot['origin'], period, error)
        budget = point.finite(cell['ideal_gap_budget_m'])
        require(budget >= exact, 'full-cell independent foot geometry underbound')
        inside = F(snapshot['origin'])+period[1] <= 1030
        good = inside and budget < F(.005)
        require(cell['inside_original_task'] == inside and cell['ideal_cell_sufficient'] == good, 'original strict5mm/task gate changed')
        good_count += good
        if inside:
            best = cell['ideal_gap_budget_m'] if best is None else min(best, cell['ideal_gap_budget_m'])
        proofs.append(dict(cell=k, independent_gap_exact=str(exact), outward_slack_exact=str(budget-exact), sufficient=good))
    require(result['ideal_inside_cells'] == good_count and result['minimum_inside_ideal_gap_m'] == best, 'geometry summary differs')
    return proofs


def windows(cells):
    ideal, delayed = decision(cells, F(0), F(.1)), decision(cells, F(.05), F(.1))
    intervals = [[F(x) for x in p] for p in ideal['intervals_exact']]
    end = next((b for a, b in intervals if a == 0), F(0))
    remaining = max(F(0), end-F(.05))
    return dict(ideal=ideal, after_assumed50ms=delayed, connected_zero_end_exact=str(end),
        connected_zero_remaining_exact=str(remaining), assumed_delay_only_not_measured_source=True,
        necessary_window_gate_pass=end >= F(.16) and remaining >= F(.1))


def check_published_windows(published, cells, delay):
    independent = decision(cells, delay, F(.1))
    intervals = [[F(x) for x in p] for p in independent['intervals_exact']]
    connected = next((ab for ab in intervals if ab[0] == 0), [F(0), F(0)])
    remaining = max(F(0), connected[1]-max(connected[0], delay))
    expected = dict(intervals_exact=independent['intervals_exact'],
        available_intervals_exact=[[str(max(a, delay)), str(b)] for a, b in intervals if b > max(a, delay)],
        sufficient_cells=[k for k, c in enumerate(cells) if c['ideal_cell_sufficient']],
        longest_exact=independent['longest_exact'], connected_exact=list(map(str, connected)),
        connected_ideal_length_exact=str(connected[1]-connected[0]), connected_remaining_exact=str(remaining),
        connected_remaining_s=float(remaining), retains_Tc=remaining >= F(.1))
    require(published == expected, 'published full/available/connected window differs')


def verify_run(run):
    started = time.monotonic()
    protocol, contexts, models, matrices, snapshot, parent_geometry = frozen_inputs(run)
    implementation = load(run/'implementation_before_execution.json')
    require(implementation['method'] == protocol['method'] and implementation['options'] == protocol['options']
            and implementation['no_fallback'] is True and implementation['no_transfer'] is True
            and implementation['no_GT_read'] is True and implementation['H_s'] == 0, 'endpoint implementation contract differs')
    point.check_native_receipt(run, 'direction', 2750, implementation['binary_sha256'])
    directions, requests = list(records(run/'direction_native.jsonl.xz')), list(records(run/'direction_requests.jsonl.xz'))
    source = list(records(run/'support_raw.jsonl.xz'))
    require(len(directions) == len(requests) == 2750 and 0 < len(source) <= 2750, 'incomplete native endpoints/support prefix')
    receipt = load(run/'execution_receipt.json')
    require(receipt['support_raw_sha256'] == point.sha(run/'support_raw.jsonl.xz') and receipt['queries'] == len(source)
            and receipt['no_retry'] is True and receipt['no_transfer'] is True
            and receipt['H_s'] == 0 and receipt['source_gate_pass'] is False and receipt['full_offline_goal_pass'] is False,
            'endpoint execution receipt differs')
    require(len(receipt['query_total_s']) == len(source)
            and all(point.finite(v) >= 0 for v in receipt['query_total_s'])
            and point.finite(receipt['full_process_entry_import_prepare_output_wall_s']) >= 0, 'invalid complete timing samples')
    proofs, physical, failures = [], [], []
    for i, item in enumerate(directions):
        try:
            require(item['input'] == requests[i], 'actual endpoint input stream differs')
            _, index, _ = check_request(item['input'], contexts, models, snapshot, i)
            physical.append(dict(id=i, **point.check_direction(item['input'], item['output'])))
            if i < len(source):
                proofs.append(point.check_support(source[i], item['input'], item['output'], matrices[index]))
                require(receipt['query_total_s'][i] == source[i]['result']['total_s'], 'query timing differs')
        except (ValueError, KeyError, AssertionError, TypeError, IndexError) as error:
            failures.append(dict(id=i, reason=str(error), error_type=type(error).__name__))
    complete = len(source) == len(proofs) == len(physical) == 2750 and not failures
    result = dict(pass_math=False, necessary_window_gate_pass=False, queries=len(source), expected_queries=2750,
        support_proofs=proofs, physical_direction_proofs=physical, failures=failures, complete_support=complete,
        no_GT_read=True, no_new_LP=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False,
        actual_adoption_or_reachability_qualified=False, complete_causal_source_qualified=False,
        inputs_sha256={name: point.sha(run/name) for name in ('protocol_before_implementation.json',
            'implementation_before_execution.json', 'direction_requests.jsonl.xz', 'direction_native.jsonl.xz',
            'support_raw.jsonl.xz', 'execution_receipt.json')})
    if not complete:
        result.update(reason='STOP_INVALID_OR_INCOMPLETE_ENDPOINT_SUPPORT', independent_wall_s=time.monotonic()-started)
        return result
    old_raw = list(records(POINT/'support_raw.jsonl.xz'))
    old_unions = point.point_union(old_raw, contexts)
    require(old_unions == load(POINT/'union_errors.json.xz'), 'frozen point raw/union link differs')
    endpoints = combine_endpoints(new_unions(source, contexts), old_unions)
    require(endpoints == load(run/'endpoint_errors.json.xz'), 'seven endpoint maxima/owners/source differs')
    parent = load(PARENT/'intersection_errors.json.xz')
    shared, audit = curvature_intersection(endpoints, parent)
    require(audit == load(run/'curvature_cells.json.xz'), 'exact curvature/cell publication differs')
    require(compact(shared) == compact(load(run/'intersection_errors.json.xz')), 'curvature intersection publication differs')
    result['literal_regression'] = unchanged_bytes(shared, parent)
    require(result['literal_regression'] == load(run/'literal_protection.json'), 'literal protection publication differs')
    point.check_native_receipt(run, 'geometry', 1, protocol['geometry_binary_sha256'])
    geometry_requests, geometries = list(records(run/'geometry_requests.jsonl.xz')), list(records(run/'geometry_native.jsonl.xz'))
    require(len(geometry_requests) == len(geometries) == 1, 'full200 geometry operation missing')
    require(geometry_requests[0] == dict(id=0, variant='endpoint_curvature_intersection', origin=snapshot['origin'],
        axes=[a['curve'] for a in snapshot['axes']], rate=snapshot['continuous']['rate'], errors=shared), 'geometry whole200 request differs')
    _, geometry = dependencies()
    result['qualified_geometry_dependency_receipt'] = point.geometry_dependency_receipt(geometry)
    require(result['qualified_geometry_dependency_receipt'] ==
            load(POINT/'independent_report.json')['qualified_geometry_dependency_receipt'],
            'effective geometry mathematics differ from qualified point proof')
    result['complete_geometry_proofs'] = geometry_checks(geometries[0], shared, parent_geometry, snapshot, geometry)
    variants = list(records(PARENT/'geometry_native.jsonl.xz'))
    comparison = {p['variant']: windows(p['cells']) for p in (variants[0], parent_geometry, geometries[0])}
    new_window = comparison['endpoint_curvature_intersection']
    require(F(geometries[0]['longest_ideal_run_s']) <= F(new_window['ideal']['longest_exact']), 'native window duration overclaim')
    gate_report = load(run/'gate_report.json')
    for label, cells in (('original_taylor', variants[0]['cells']), ('parent_130ms', parent_geometry['cells']),
                         ('endpoint_curvature', geometries[0]['cells'])):
        for key, delay in (('ideal', F(0)), ('after_50ms', F(.05)), ('after_original_source', F(.286453596))):
            check_published_windows(gate_report['comparison'][label][key], cells, delay)
    require(gate_report['producer_necessary_gate_pass'] == new_window['necessary_window_gate_pass']
            and gate_report['stop_this_candidate'] == (not new_window['necessary_window_gate_pass'])
            and gate_report['full_window_qualified'] is False and gate_report['source_gate_pass'] is False
            and gate_report['full_offline_goal_pass'] is False and gate_report['H_s'] == 0,
            'producer necessary window gate/scope differs')
    result.update(pass_math=True, necessary_window_gate_pass=new_window['necessary_window_gate_pass'],
        comparison=comparison, complete_geometry_cells=200, inherited_direct_point_queries=1100,
        continuous_proof_not_sampling=True,
        reason='CONTINUOUS_NECESSARY_GATE_PASS_REQUIRES_CAUSAL_SOURCE_PROTOCOL' if new_window['necessary_window_gate_pass'] else 'STOP_CONTINUOUS_NECESSARY_GATE_FAILED',
        independent_wall_s=time.monotonic()-started)
    for name in ('endpoint_errors.json.xz', 'curvature_cells.json.xz', 'intersection_errors.json.xz',
                 'geometry_requests.jsonl.xz', 'geometry_native.jsonl.xz', 'literal_protection.json', 'gate_report.json'):
        result['inputs_sha256'][name] = point.sha(run/name)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = verify_run(args.run.resolve())
    with args.output.open('x') as target:
        json.dump(report, target, indent=2, allow_nan=False)
        target.write('\n')
    print(json.dumps({k: report[k] for k in ('pass_math', 'necessary_window_gate_pass', 'queries', 'reason')}), flush=True)
    raise SystemExit(0 if report['pass_math'] else 1)


if __name__ == '__main__':
    main()
