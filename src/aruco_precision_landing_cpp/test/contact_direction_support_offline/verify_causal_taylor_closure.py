"""Zero-LP proof from the original causal Taylor snapshot and certified points.

Only pure mathematics is reused from older readers.  No old prepare/frozen_inputs
is called, and neither forbidden polynomial continuous-error file is opened.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import time
import verify_endpoint_curvature as endpoint
from verify_direction import require
from verify_direction_windows import ROOT, dependencies, load, pair, records

PREFIX = ROOT/'build/contact_current_state_capture_prefix_20261019'
ENDPOINT = ROOT/'build/contact_endpoint_curvature_envelope_20261023'
POINT = ROOT/'build/contact_direct_future_support_20261023'
CHANGED = tuple(range(22, 32))
PROTOCOL_SHA = 'b793a017075e0ea7a340037eed44616314fd117772faa87f061ccc22465527a1'


def frozen_inputs(run):
    require(endpoint.point.sha(run/'protocol_before_implementation.json') == PROTOCOL_SHA, 'closure protocol SHA differs')
    protocol = load(run/'protocol_before_implementation.json')
    expected = dict(bridge=[.11, .13], bridge_left_cell=21, bridge_cells=list(range(22, 26)),
        endpoint_cells=list(range(26, 32)), changed_cells=list(CHANGED), unchanged_cells=190,
        new_LP_queries=0, inherited_endpoint_queries=3850, origin=1009.65, age_s=0, frame_id=193,
        strict_gap_m=.005, minimum_connected_ideal_s=.16, Tc_s=.1, assumed_delay_s=.05,
        no_GT=True, no_new_LP=True, no_parameter_search=True, baseline='original_causal_current_state_Taylor')
    require(all(protocol[k] == v for k, v in expected.items()), 'fixed causal closure contract differs')
    forbidden = {str((ROOT/name).resolve()) for name in protocol['forbidden_continuous_inputs']}
    for section in ('inputs_sha256', 'contract_sha256'):
        for name, digest in protocol[section].items():
            path = (ROOT/name).resolve()
            require(str(path) not in forbidden, 'forbidden polynomial continuous input requested')
            require(endpoint.point.sha(path) == digest, 'causal closure input SHA differs: '+name)
    require(endpoint.point.sha(Path(protocol['geometry_binary'])) == protocol['geometry_binary_sha256'], 'geometry ELF differs')
    snapshot = load(PREFIX/'snapshots/0_193.json.xz')
    parent_snapshot = load(endpoint.PARENT/'snapshot.json.xz')
    require(endpoint.compact(snapshot) == endpoint.compact(parent_snapshot), 'prefix/current physical snapshot differs')
    require(snapshot['id'] == 193 and snapshot['origin'] == 1009.65 and snapshot['proof_snapshot'] is True
            and snapshot['continuous']['kind'] == 'current_state_taylor', 'wrong original causal snapshot')
    prefix_report, receipt = load(PREFIX/'independent_report.json'), load(PREFIX/'verified_input_receipt.json')
    require(prefix_report['pass_math'] is True and prefix_report['GT_read'] is False
            and prefix_report['counts']['frames'] == 194 and prefix_report['counts']['continuous_snapshots'] == 2
            and receipt['pass_'] is True and receipt['only_original_prefix'] is True and receipt['frames'] == 194,
            'original causal prefix qualification missing')
    require(receipt['sha256']['inputs/frames.json'] == endpoint.point.sha(PREFIX/'inputs/frames.json'), 'original observation frame identity differs')
    frames = load(PREFIX/'inputs/frames.json')
    require(len(frames) == 194 and [f['id'] for f in frames] == list(range(194))
            and all(frames[i]['time'] < frames[i+1]['time'] for i in range(193)), 'original causal prefix order differs')
    require(all(snapshot[k] == frames[193][k] for k in ('id', 'episode', 'tick', 'available', 'recapture'))
            and snapshot['origin'] == frames[193]['time'], 'snapshot is not the last original observation')
    matches = [r for r in records(PREFIX/'native_raw.jsonl.xz') if r.get('record') == 'frame' and r.get('id') == 193]
    require(len(matches) == 1 and endpoint.compact(matches[0]) == endpoint.compact(snapshot), 'prefix raw frame193/snapshot literal differs')
    inherited = [load(ENDPOINT/'independent_report.json'), load(POINT/'independent_report.json')]
    for directory, report, count in zip((ENDPOINT, POINT), inherited, (2750, 1100)):
        require(report['pass_math'] is True and report['complete_support'] is True and report['queries'] == count
                and len(report['support_proofs']) == count
                and all(p['id'] == i and p['pass'] is True for i, p in enumerate(report['support_proofs'])),
                'complete inherited endpoint support qualification missing')
        # Check only permitted support/point dependencies; do not walk the
        # inherited report's continuous-error links into forbidden files.
        for name in ('support_raw.jsonl.xz', 'protocol_before_implementation.json'):
            require(report['inputs_sha256'][name] == endpoint.point.sha(directory/name), 'inherited support proof belongs to different raw input')
    require(inherited[0]['necessary_window_gate_pass'] is True and inherited[1]['necessary_point_gate_pass'] is True,
            'inherited endpoint development gates missing')
    require(inherited[0]['inputs_sha256']['endpoint_errors.json.xz'] == endpoint.point.sha(ENDPOINT/'endpoint_errors.json.xz')
            and inherited[1]['inputs_sha256']['union_errors.json.xz'] == endpoint.point.sha(POINT/'union_errors.json.xz'),
            'inherited endpoint error publication differs')
    points = load(ENDPOINT/'endpoint_errors.json.xz')
    require([p['boundary_index'] for p in points] == list(range(26, 33))
            and [p['tau'] for p in points] == [float(k/200) for k in range(26, 33)], 'seven original endpoints differ')
    return protocol, snapshot, points, inherited[0]


def check_taylor(snapshot, geometry):
    require(len(snapshot['axes']) == 6 and len(snapshot['continuous']['cells']) == 200, 'complete causal Taylor input required')
    proofs, jerk = [], []
    for axis in snapshot['axes']:
        require(axis['current_time'] == axis['curve']['reference'] == snapshot['origin']
                and axis['curve']['kind'] == 'current_state_taylor' and axis['complete'] is True, 'Taylor reference/age changed')
        require(axis['retained'] and len({p['id'] for p in axis['retained']}) == len(axis['retained']), 'missing/duplicate physical leaf')
        exact = F(0)
        for leaf in axis['retained']:
            cap = endpoint.point.finite(leaf['cap'])
            require(cap >= 0, 'negative physical cap')
            if leaf['interval'] is None:
                require(cap == 0, 'affine leaf acquired harmonic jerk')
            else:
                interval = pair(leaf['interval'])
                exact = max(exact, cap*max(map(abs, interval))**3)
        require(endpoint.point.finite(axis['physical_jerk_cap']) >= exact, 'physical J omits a retained leaf')
        jerk.append(dict(required_J_exact=str(exact), stored_J=axis['physical_jerk_cap']))
    for k, cell in enumerate(snapshot['continuous']['cells']):
        period = F(float(k/200)), F(float((k+1)/200))
        require((F(cell['start']), F(cell['end'])) == period and len(cell['axis_error']) == 6, 'Taylor cell grid differs')
        for a, axis in enumerate(snapshot['axes']):
            require(len(cell['axis_error'][a]) == 3, 'Taylor derivative omitted')
            for d in range(3):
                exact = geometry.current_math.error(axis, snapshot['origin'], d, period)
                lo, hi = pair(cell['axis_error'][a][d])
                require(lo <= exact[0] <= exact[1] <= hi, 'original causal Taylor error formula underbound')
                proofs.append(dict(cell=k, axis=a, derivative=d, exact=list(map(str, exact)),
                    maximum_outward_excess_exact=str(max(exact[0]-lo, hi-exact[1]))))
    for a in (4, 5):
        bound = geometry.current_math.reference(snapshot['axes'][a]['curve'], snapshot['origin'], 1, (F(0), F(1)))
        require(endpoint.point.finite(snapshot['continuous']['rate'][a-4]) >= max(map(abs, bound)), 'original nominal rate underbound')
    return dict(derivative_intervals=3600, physical_J=jerk, proofs=proofs)


def bridge_intersection(points, parent):
    require(len(parent) == 200 and len(points) == 7 and points[0]['tau'] == .13, 'causal bridge endpoints missing')
    shared, audit = endpoint.curvature_intersection(points, parent)
    h = F(.13)-F(.11)
    new, exact, d2 = [], [], []
    for a in range(6):
        la, ua = pair(parent[21][a][0])
        lb, ub = pair(points[0]['errors'][a])
        curvature = [pair(parent[k][a][2]) for k in range(22, 26)]
        l2, u2 = min(v[0] for v in curvature), max(v[1] for v in curvature)
        sub, add = max(F(0), u2)*h*h/8, max(F(0), -l2)*h*h/8
        lo, hi = min(la, lb)-sub, max(ua, ub)+add
        new.append([endpoint.outward(lo, False), endpoint.outward(hi, True)])
        d2.append([float(l2), float(u2)])
        exact.append(dict(lower_subtrahend_exact=str(sub), upper_addend_exact=str(add), lower_exact=str(lo), upper_exact=str(hi)))
    bridge = []
    for k in range(22, 26):
        for a in range(6):
            lo, hi = pair(parent[k][a][0])
            shared[k][a][0] = [max(float(lo), new[a][0]), min(float(hi), new[a][1])]
            require(shared[k][a][0][0] <= shared[k][a][0][1], 'empty certified causal bridge intersection')
        bridge.append(dict(cell=k, start=float(k/200), end=float((k+1)/200), bridge=[.11, .13],
            h_exact=str(h), endpoint_indices=[22, 26], left_source_cell=21, parent_d2=d2,
            endpoint_curvature=new, intersection_d0=[v[0] for v in shared[k]], per_axis_exact=exact))
    return shared, bridge+audit


def literal_protection(shared, parent):
    require(len(shared) == len(parent) == 200, 'full200 error input required')
    for k in range(200):
        if k not in CHANGED:
            require(endpoint.compact(shared[k]) == endpoint.compact(parent[k]), 'unchanged190 cell byte representation changed')
        for a in range(6):
            require(endpoint.compact(shared[k][a][1:]) == endpoint.compact(parent[k][a][1:]), 'all200 original d1/d2 changed')
    return dict(unchanged_cells=190, all200_d1_d2_byte_equal=True,
        parent_compact_sha256=[hashlib.sha256(endpoint.compact(v)).hexdigest() for v in parent],
        after_compact_sha256=[hashlib.sha256(endpoint.compact(v)).hexdigest() for v in shared])


def check_geometry(result, shared, snapshot, geometry):
    require(result['variant'] == 'causal_taylor_endpoint_closure' and result['origin'] == snapshot['origin']
            and result['curves'] == [a['curve'] for a in snapshot['axes']]
            and result['rate'] == snapshot['continuous']['rate'] and len(result['cells']) == 200
            and result['H_s'] == 0 and result['not_actual_source_or_control_or_plant'] is True, 'causal geometry identity/scope differs')
    proofs, good_count, best = [], 0, None
    for k, cell in enumerate(result['cells']):
        require(cell['axis_error'] == shared[k] and cell['start'] == float(k/200) and cell['end'] == float((k+1)/200), 'geometry input/grid differs')
        if k not in CHANGED:
            require(endpoint.compact(cell) == endpoint.compact(snapshot['continuous']['cells'][k]), 'unchanged190 geometry cell differs')
        error = [[pair(v) for v in axis] for axis in shared[k]]
        radii = [[max(map(abs, v))+endpoint.point.PAD for v in axis] for axis in error]
        balls = list(map(endpoint.point.finite, cell['balls']))
        require(len(balls) == 4 and all(v >= 0 for v in balls)
                and all(balls[d]**2 >= sum(radii[a][d]**2 for a in range(3)) for d in (0, 1)), 'original position/velocity ball underbound')
        roll, pitch = map(F, result['rate'])
        required_rate = sum(radii[a][1] for a in range(3, 6))+(roll+pitch)*radii[3][0]+pitch*radii[4][0]+endpoint.point.PAD
        require(balls[2] >= sum(radii[a][0] for a in range(3, 6)) and balls[3] >= required_rate, 'original attitude/rate ball underbound')
        period = F(cell['start']), F(cell['end'])
        exact = geometry.gap(result['curves'], snapshot['origin'], period, error)
        budget = endpoint.point.finite(cell['ideal_gap_budget_m'])
        require(budget >= exact, 'independent full-cell foot geometry underbound')
        inside = F(snapshot['origin'])+period[1] <= 1030
        good = inside and budget < F(.005)
        require(cell['inside_original_task'] == inside and cell['ideal_cell_sufficient'] == good, 'original strict5mm/task gate differs')
        good_count += good
        if inside:
            best = cell['ideal_gap_budget_m'] if best is None else min(best, cell['ideal_gap_budget_m'])
        proofs.append(dict(cell=k, independent_gap_exact=str(exact), outward_slack_exact=str(budget-exact), sufficient=good))
    require(result['ideal_inside_cells'] == good_count and result['minimum_inside_ideal_gap_m'] == best, 'geometry summary differs')
    return proofs


def verify_run(run):
    started = time.monotonic()
    protocol, snapshot, points, inherited = frozen_inputs(run)
    _, geometry = dependencies()
    receipt = endpoint.point.geometry_dependency_receipt(geometry)
    require(receipt == inherited['qualified_geometry_dependency_receipt'], 'actual Taylor/geometry math differs from inherited proof')
    taylor = check_taylor(snapshot, geometry)
    parent = [c['axis_error'] for c in snapshot['continuous']['cells']]
    shared, audit = bridge_intersection(points, parent)
    require(audit == load(run/'curvature_cells.json.xz'), 'bridge/curvature publication differs')
    require(endpoint.compact(shared) == endpoint.compact(load(run/'intersection_errors.json.xz')), 'causal shared error publication differs')
    protection = literal_protection(shared, parent)
    require(protection == load(run/'literal_protection.json'), '190cell/d1d2 byte receipt differs')
    endpoint.point.check_native_receipt(run, 'geometry', 1, protocol['geometry_binary_sha256'])
    requests, geometries = list(records(run/'geometry_requests.jsonl.xz')), list(records(run/'geometry_native.jsonl.xz'))
    require(len(requests) == len(geometries) == 1 and requests[0] == dict(id=0, variant='causal_taylor_endpoint_closure',
        origin=snapshot['origin'], axes=[a['curve'] for a in snapshot['axes']], rate=snapshot['continuous']['rate'], errors=shared), 'original geometry request differs')
    proofs = check_geometry(geometries[0], shared, snapshot, geometry)
    chosen = endpoint.windows(geometries[0]['cells'])
    require(F(geometries[0]['longest_ideal_run_s']) <= F(chosen['ideal']['longest_exact']), 'native duration overclaim')
    gate = load(run/'gate_report.json')
    for label, cells in (('original_taylor', snapshot['continuous']['cells']), ('causal_taylor_endpoint_closure', geometries[0]['cells'])):
        for key, delay in (('ideal', F(0)), ('after_50ms', F(.05)), ('after_original_source', F(.286453596))):
            endpoint.check_published_windows(gate['comparison'][label][key], cells, delay)
    require(gate['previous_endpoint_curvature_independent_comparison'] == inherited['comparison']['endpoint_curvature_intersection']
            and gate['producer_necessary_gate_pass'] == chosen['necessary_window_gate_pass']
            and gate['stop_this_candidate'] == (not chosen['necessary_window_gate_pass']),
            'causal closure window report differs')
    require(gate['full_window_qualified'] is False and gate['source_gate_pass'] is False
            and gate['full_offline_goal_pass'] is False and gate['H_s'] == 0
            and gate['no_new_LP'] is True and gate['inherited_endpoint_queries'] == 3850
            and gate['no_free_online_endpoint_cache'] is True, 'causal closure scope overclaim')
    execution = load(run/'execution_receipt.json')
    require(execution['new_LP_queries'] == 0 and execution['geometry_records'] == 1
            and execution['inherited_endpoint_queries'] == 3850 and execution['no_GT_read'] is True
            and execution['source_gate_pass'] is False and execution['full_offline_goal_pass'] is False
            and execution['H_s'] == 0 and endpoint.point.finite(execution['full_process_entry_import_prepare_output_wall_s']) >= 0,
            'complete causal closure execution receipt differs')
    result = dict(pass_math=True, necessary_window_gate_pass=chosen['necessary_window_gate_pass'],
        reason='CAUSAL_TAYLOR_MATH_PASS_REQUIRES_COMPLETE_SOURCE_TIMING' if chosen['necessary_window_gate_pass'] else 'STOP_CAUSAL_TAYLOR_WINDOW_GATE_FAILED',
        new_LP_queries=0, inherited_endpoint_queries=3850, original_causal_taylor=taylor,
        complete_geometry_cells=200, complete_geometry_proofs=proofs, literal_regression=protection,
        qualified_geometry_dependency_receipt=receipt, comparison=dict(original_taylor=endpoint.windows(snapshot['continuous']['cells']),
            prior_160ms=inherited['comparison']['endpoint_curvature_intersection'], causal_taylor_endpoint_closure=chosen),
        forbidden_continuous_inputs_read=False, continuous_proof_not_sampling=True,
        no_GT_read=True, no_new_LP=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False,
        actual_adoption_or_reachability_qualified=False, complete_causal_source_qualified=False,
        independent_wall_s=time.monotonic()-started,
        inputs_sha256={name: endpoint.point.sha(run/name) for name in ('protocol_before_implementation.json',
            'curvature_cells.json.xz', 'intersection_errors.json.xz', 'literal_protection.json',
            'geometry_requests.jsonl.xz', 'geometry_native.jsonl.xz', 'gate_report.json', 'execution_receipt.json')})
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
    print(json.dumps({k: report[k] for k in ('pass_math', 'necessary_window_gate_pass', 'new_LP_queries', 'reason')}), flush=True)
    raise SystemExit(0 if report['pass_math'] else 1)


if __name__ == '__main__':
    main()
