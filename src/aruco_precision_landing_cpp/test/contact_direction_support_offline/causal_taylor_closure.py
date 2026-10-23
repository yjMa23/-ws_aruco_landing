"""Zero new LP: original causal Taylor plus seven certified endpoint boxes."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import time

ENTRY_TIME = time.monotonic()
import endpoint_curvature as e
from finish_windows import native, sha
from probe import write_requests
from run_direction import ROOT, load, records, save, upward
IMPORT_S = time.monotonic()-ENTRY_TIME
PREFIX = ROOT/'build/contact_current_state_capture_prefix_20261019'
ENDPOINT = ROOT/'build/contact_endpoint_curvature_envelope_20261023'
POINT = ROOT/'build/contact_direct_future_support_20261023'
CHANGED = list(range(22, 32))
PROTOCOL_SHA = 'b793a017075e0ea7a340037eed44616314fd117772faa87f061ccc22465527a1'


def prepare(run):
    assert sha(run/'protocol_before_implementation.json') == PROTOCOL_SHA, 'wrong frozen closure protocol'
    p = load(run/'protocol_before_implementation.json')
    assert p['bridge'] == [.11, .13] and p['bridge_left_cell'] == 21 and p['bridge_cells'] == list(range(22, 26))
    assert p['endpoint_cells'] == e.CELLS and p['changed_cells'] == CHANGED and p['unchanged_cells'] == 190
    assert p['new_LP_queries'] == 0 and p['inherited_endpoint_queries'] == 3850 and p['baseline'] == 'original_causal_current_state_Taylor'
    assert p['origin'] == 1009.65 and p['age_s'] == 0 and p['frame_id'] == 193
    assert p['strict_gap_m'] == .005 and p['minimum_connected_ideal_s'] == .16 and p['Tc_s'] == .1 and p['assumed_delay_s'] == .05
    assert p['no_GT'] is True and p['no_new_LP'] is True and p['no_parameter_search'] is True
    for name in p['forbidden_continuous_inputs']:
        assert name not in p['inputs_sha256'], 'forbidden continuous input included'
    for name, digest in {**p['inputs_sha256'], **p['contract_sha256']}.items():
        assert sha(ROOT/name) == digest, name
    assert sha(Path(p['geometry_binary'])) == p['geometry_binary_sha256']
    previous, point = load(ENDPOINT/'independent_report.json'), load(POINT/'independent_report.json')
    for report, parent, count in ((previous, ENDPOINT, 2750), (point, POINT, 1100)):
        assert report['pass_math'] is True and report['complete_support'] is True and report['queries'] == report['expected_queries'] == count
        # Only compare already-frozen allowed names; never follow the previous
        # report's poly continuous-input links or call either older prepare().
        for name, digest in report['inputs_sha256'].items():
            relative = str((parent/name).relative_to(ROOT))
            if relative in p['inputs_sha256']:
                assert digest == p['inputs_sha256'][relative], name
    assert previous['necessary_window_gate_pass'] is True and previous['inherited_direct_point_queries'] == 1100
    assert point['necessary_point_gate_pass'] is True
    source = load(PREFIX/'independent_report.json')
    assert source['pass_math'] is True and source['GT_read'] is False and source['counts']['frames'] == 194
    receipt = load(PREFIX/'verified_input_receipt.json')
    assert receipt['pass_'] is True and receipt['frames'] == 194 and receipt['only_original_prefix'] is True
    assert receipt['sha256']['inputs/frames.json'] == p['inputs_sha256'][str((PREFIX/'inputs/frames.json').relative_to(ROOT))]
    snapshot = load(PREFIX/'snapshots/0_193.json.xz')
    assert snapshot['id'] == 193 and snapshot['episode'] == 0 and snapshot['tick'] == 193 and snapshot['origin'] == p['origin']
    assert snapshot['ready'] is True and len(snapshot['axes']) == 6 and len(snapshot['continuous']['cells']) == 200
    for axis in snapshot['axes']:
        assert axis['complete'] is True and axis['current_time'] == p['origin'] == axis['curve']['reference']
        assert axis['curve']['kind'] == 'current_state_taylor'
    return p, snapshot, load(ENDPOINT/'endpoint_errors.json.xz'), previous['comparison']['endpoint_curvature_intersection']


def combine(endpoints, prior):
    """Use Taylor e'' for both the single bridge and the six endpoint cells."""
    shared, tail = e.combine(endpoints, prior)
    left, right, h = [prior[21][a][0] for a in range(6)], endpoints[0]['errors'], F(.13)-F(.11)
    for cell in range(22, 26):
        for axis in range(6):
            e.pair(prior[cell][axis][2])
    d2 = [[min(prior[k][a][2][0] for k in range(22, 26)), max(prior[k][a][2][1] for k in range(22, 26))] for a in range(6)]
    curvature, exact = [], []
    for axis in range(6):
        la, ua = e.pair(left[axis]);lb, ub = e.pair(right[axis]);l2, u2 = e.pair(d2[axis])
        sub, add = max(F(0), u2)*h*h/8, max(F(0), -l2)*h*h/8
        lo, hi = min(la, lb)-sub, max(ua, ub)+add
        curvature.append([-upward(-lo), upward(hi)])
        exact.append(dict(lower_subtrahend_exact=str(sub), upper_addend_exact=str(add), lower_exact=str(lo), upper_exact=str(hi)))
    bridge = []
    for cell in range(22, 26):
        for axis in range(6):
            old_lo, old_hi = e.pair(prior[cell][axis][0]);lo, hi = curvature[axis]
            intersection = [max(prior[cell][axis][0][0], lo), min(prior[cell][axis][0][1], hi)]
            assert intersection[0] <= intersection[1], dict(reason='empty bridge intersection', cell=cell, axis=axis, parent=prior[cell][axis][0], curvature=curvature[axis])
            assert old_lo <= F(intersection[0]) <= F(intersection[1]) <= old_hi
            shared[cell][axis][0] = intersection
        bridge.append(dict(cell=cell, start=float(cell/200), end=float((cell+1)/200), bridge=[.11, .13], h_exact=str(h),
            endpoint_indices=[22, 26], left_source_cell=21, parent_d2=d2, endpoint_curvature=curvature,
            intersection_d0=[shared[cell][a][0] for a in range(6)], per_axis_exact=exact))
    return shared, bridge+tail


def literal_protection(prior, shared):
    assert len(prior) == len(shared) == 200
    before_hashes, after_hashes = [], []
    for cell in range(200):
        before, after = e.compact(prior[cell]), e.compact(shared[cell])
        if cell not in CHANGED:
            assert before == after, ('unmodified Taylor cell differs', cell)
        for axis in range(6):
            assert e.compact(prior[cell][axis][1:]) == e.compact(shared[cell][axis][1:]), ('Taylor derivative changed', cell, axis)
        before_hashes.append(hashlib.sha256(before).hexdigest());after_hashes.append(hashlib.sha256(after).hexdigest())
    return dict(unchanged_cells=190, all200_d1_d2_byte_equal=True,
                parent_compact_sha256=before_hashes, after_compact_sha256=after_hashes)


def main(run):
    p, snapshot, endpoints, previous = prepare(run)
    save(run/'implementation_before_execution.json', dict(source_sha256=sha(Path(__file__).resolve()),
        geometry_binary=p['geometry_binary'], geometry_binary_sha256=p['geometry_binary_sha256'],
        dependency_import_s=IMPORT_S, no_new_LP=True, no_GT_read=True, H_s=0))
    original = snapshot['continuous']['cells']
    prior = [cell['axis_error'] for cell in original]
    shared, audit = combine(endpoints, prior)
    save(run/'curvature_cells.json.xz', audit)
    save(run/'literal_protection.json', literal_protection(prior, shared))
    save(run/'intersection_errors.json.xz', shared)
    request = dict(variant='causal_taylor_endpoint_closure', origin=snapshot['origin'],
        axes=[a['curve'] for a in snapshot['axes']], rate=snapshot['continuous']['rate'], errors=shared)
    assert write_requests(run/'geometry_requests.jsonl.xz', [request]) == 1
    native(run, 'geometry', Path(p['geometry_binary']), 1)
    result = next(records(run/'geometry_native.jsonl.xz'))
    assert result['variant'] == request['variant'] and result['origin'] == request['origin']
    assert result['curves'] == request['axes'] and result['rate'] == request['rate']
    for i in range(200):
        assert e.compact(result['cells'][i]['axis_error']) == e.compact(shared[i])
        if i not in CHANGED:
            assert e.compact(result['cells'][i]) == e.compact(original[i])
    comparison = {key: dict(ideal=e.windows(cells), after_50ms=e.windows(cells, F(.05)),
        after_original_source=e.windows(cells, F(.286453596))) for key, cells in
        [('original_taylor', original), ('causal_taylor_endpoint_closure', result['cells'])]}
    chosen = comparison['causal_taylor_endpoint_closure']
    gate = (F(chosen['ideal']['connected_exact'][1]) >= F(.16) and F(chosen['ideal']['connected_ideal_length_exact']) >= F(.16)
            and F(chosen['after_50ms']['connected_remaining_exact']) >= F(.1))
    save(run/'gate_report.json', dict(comparison=comparison, previous_endpoint_curvature_independent_comparison=previous,
        producer_necessary_gate_pass=gate, stop_this_candidate=not gate, independent_math_required=True,
        changed_cells=CHANGED, unchanged_cells=190, no_new_LP=True, inherited_endpoint_queries=3850,
        no_free_online_endpoint_cache=True, full_window_qualified=False, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    save(run/'execution_receipt.json', dict(status='TAYLOR_CLOSURE_INDEPENDENT_READER_REQUIRED',
        full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME,
        geometry_records=1, new_LP_queries=0, inherited_endpoint_queries=3850, no_GT_read=True,
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    print(json.dumps(dict(new_LP_queries=0, producer_necessary_gate_pass=gate, independent_math_required=True)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    try:
        main(args.run.resolve())
    except Exception as error:
        save(args.run/'exception_receipt.json', dict(reason=repr(error),
            full_process_entry_import_prepare_output_wall_s=time.monotonic()-ENTRY_TIME,
            no_new_LP=True, no_GT_read=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
        raise
