"""Independent exact-clock/80-digit physical direction and point-foot checks.

Only the existing Fraction support verifier is reused.  No producer, LP solver,
GT evaluator, or stopped polynomial experiment is imported or executed.
"""
import argparse
from fractions import Fraction as F
import json
import math
from pathlib import Path
import sys
import time
import mpmath as mp
from verify_direction import file_sha256 as sha, matrix_sha256, require, verify_support
from verify_direction_windows import ROOT, OLD, dependencies, load, pair, records

PARENT = ROOT/'build/contact_direction_matched_support_20261023'
TAUS = (.15, .16)
PAD = F(2e-10)
mp.iv.dps = mp.mp.dps = 80


def finite(value):
    require(type(value) in (int, float) and math.isfinite(value), 'nonfinite or nonnumeric physical value')
    return F(value)


def iv(value):
    value = F(value)
    return mp.iv.mpf(value.numerator)/mp.iv.mpf(value.denominator)


def bounds(value):
    def exact(v):
        sign, mantissa, exponent, _ = v
        return F(-mantissa if sign else mantissa)*F(2)**exponent
    return tuple(map(exact, value._mpi_))


def physical_direction(spec, origin, tau, signed_q, sign):
    require(sign in (1, -1), 'invalid direction sign')
    origin, tau = finite(origin), finite(tau)
    reference = finite(spec['reference'])
    cap, radius = finite(spec['amplitude']), finite(spec['radius'])
    scales = list(map(finite, spec['scale']))
    harmonic, n = spec['harmonic'], len(scales)
    require(type(harmonic) is bool and n == (7 if harmonic else 2) and len(signed_q) == n
            and all(s > 0 for s in scales) and cap >= 0 and radius >= 0, 'invalid original physical spec')
    q = [sign*finite(x) for x in signed_q]
    s = origin+tau-reference
    g = [iv(1), iv(s)]+([iv(0)]*5 if harmonic else [])
    if harmonic:
        w = iv(finite(spec['frequency']))
        sn, cs = mp.iv.sin(w*iv(s)), mp.iv.cos(w*iv(s))
        g[2:6] = [sn, cs-iv(1), iv(s)*cs, -iv(s)*sn]
    else:
        require(cap == 0 and radius == 0 and finite(spec['frequency']) == 0, 'affine spec acquired harmonic prior')
    coefficients = [bounds(value*iv(scale)) for value, scale in zip(g, scales)]
    coefficient_error = sum((max(abs(lo-value), abs(hi-value))
                             for (lo, hi), value in zip(coefficients, q)), F(0))
    remainder = cap*radius**2*s**2/2 if harmonic else F(0)
    return dict(time_exact=str(origin+tau), physical_elapsed_exact=str(s),
                coefficient_error_exact=str(coefficient_error), frequency_remainder_exact=str(remainder),
                required_pad_exact=str(coefficient_error+remainder+PAD), query_PAD_exact=str(PAD),
                true_coefficient_intervals_exact=[[str(x) for x in value] for value in coefficients])


def nominal(curve, origin, tau):
    require(curve['kind'] == 'current_state_taylor', 'original quadratic reference required')
    h = finite(origin)+finite(tau)-finite(curve['reference'])
    p, v, a = map(finite, curve['mean_pva'])
    return p+v*h+a*h*h/2


def frozen_inputs(run):
    protocol = load(run/'protocol_before_implementation.json')
    expected = dict(taus=list(TAUS), expected_queries=1100, derivatives=[0], signs=[1, -1],
                    origin=1009.65, age_s=0, frame_id=193, gap_relative=1e-7, strict_gap_m=.005,
                    minimum_improvement_m=1e-6, comparison_cell_160=31, no_GT=True, no_fallback=True,
                    no_transfer=True, method='highs-ds', options=dict(presolve=False, maxiter=100,
                    primal_feasibility_tolerance=1e-9, dual_feasibility_tolerance=1e-9))
    require(all(protocol[k] == value for k, value in expected.items()), 'frozen direct-future protocol differs')
    for section in ('inputs_sha256', 'contract_sha256'):
        for name, digest in protocol[section].items():
            require(sha(ROOT/name) == digest, 'direct-future input/contract SHA mismatch: '+name)
    physical, rebuild = load(PARENT/'independent_physical_rows_report.json'), load(PARENT/'rebuild_execution.json')
    parent_math = load(PARENT/'certified_complete_independent_report.json')
    link, windows = load(PARENT/'support_link_report.json'), load(PARENT/'independent_windows_report.json')
    require(physical['pass_complete_physical_rows'] is True and rebuild['exit_code'] == 0
            and parent_math['pass_math'] is True and link['pass_support_link'] is True and windows['pass_math'] is True,
            'parent current rows/math/link/window qualification missing')
    contexts, snapshot = load(OLD/'leaf_contexts.json.xz'), load(PARENT/'snapshot.json.xz')
    model_records = [x for x in records(PARENT/'models.jsonl.xz') if x['record'] == 'model']
    models = {tuple(x['key']): x for x in model_records}
    matrices = load(PARENT/'matrices.json.xz')
    require(len(contexts) == len(model_records) == len(models) == len(matrices) == 275,
            'full current leaf count/identity differs')
    require(snapshot['id'] == 193 and snapshot['origin'] == protocol['origin'], 'original frame/clock differs')
    for i, c in enumerate(contexts):
        key = (c['episode'], c['axis'], c['generation'], c['leaf'])
        model, p = models[key], matrices[i]
        require(c['index'] == p['index'] == i and p['key'] == list(key)
                and c['spec'] == model['spec'] and c['rhs_revision'] == model['rhs_revision'] == p['rhs_revision'],
                'original current constraint coordinates/version differ')
        require(all(p[k] == model['problem'][k] for k in ('columns', 'a', 'b'))
                and p['matrix_sha256'] == model['matrix_sha256'] == matrix_sha256(p), 'complete actual matrix differs')
        axis = snapshot['axes'][c['axis']]
        require(c['current_time'] == axis['current_time'] == axis['curve']['reference'] == snapshot['origin']
                and c['mean_pva'] == axis['curve']['mean_pva'], 'stale/original nominal reference differs')
    parent_geometry = list(records(PARENT/'geometry_native.jsonl.xz'))
    require(parent_geometry[2]['variant'] == 'certified_intersection', 'parent point comparison geometry differs')
    return protocol, contexts, [models[tuple(p['key'])] for p in matrices], matrices, snapshot, parent_geometry[2]


def encloses(value, expected, message):
    lo, hi = pair(value)
    a, b = expected if isinstance(expected, tuple) else (expected, expected)
    require(lo <= a <= b <= hi, message)


def check_request(request, contexts, models, snapshot, number):
    require(type(number) is int and 0 <= number < 1100, 'outside fixed query count')
    ti, index, sign = number//550, (number % 550)//2, (1 if number % 2 == 0 else -1)
    c, model = contexts[index], models[index]
    fields = ('index', 'episode', 'axis', 'generation', 'leaf', 'rhs_revision', 'spec', 'current_time', 'mean_pva')
    metadata = ('index', 'key', 'frame_id', 'rhs_revision', 'spec', 'interval', 'initial_rows',
                'samples', 'initial_samples', 'row_caps')
    expected = dict(op='direction', id=number, tau_index=ti, tau=TAUS[ti], sign=sign,
                    origin=snapshot['origin'], current_time=c['current_time'],
                    curve=snapshot['axes'][c['axis']]['curve'], context={k: c[k] for k in fields},
                    model={k: model[k] for k in metadata})
    require(request == expected and type(request['id']) is int and type(request['tau_index']) is int
            and type(request['sign']) is int, 'direction input/order/key/version/reference differs')
    require(c['current_time'] == snapshot['origin'] == request['curve']['reference'], 'stale direction')
    return ti, index, sign


def check_direction(request, output):
    spec, sign, origin, tau = request['context']['spec'], request['sign'], request['origin'], request['tau']
    proof = physical_direction(spec, origin, tau, output['q'], sign)
    require(output['q'] == [sign*finite(v) for v in output['basis_q']], 'signed basis direction differs')
    true_coefficients = [[F(x) for x in p] for p in proof['true_coefficient_intervals_exact']]
    require(len(output['coefficient_intervals']) == len(true_coefficients), 'missing physical coefficient')
    rounding = F(0)
    for interval, q, exact in zip(output['coefficient_intervals'], output['basis_q'], true_coefficients):
        lo, hi = pair(interval)
        require(q == min(interval[1], max(interval[0], interval[0]/2+interval[1]/2)),
                'original interval midpoint differs')
        encloses(interval, tuple(exact), 'physical coefficient interval underbound')
        rounding += max(abs(lo-finite(q)), abs(hi-finite(q)))
    absolute = finite(origin)+finite(tau)
    require(F(1000) <= absolute <= F(1030), 'future point outside original task')
    encloses(output['absolute_time'], absolute, 'absolute time addition lost precision')
    encloses(output['model_elapsed'], absolute-finite(spec['reference']), 'physical elapsed clock differs')
    encloses(output['elapsed'], absolute-finite(request['curve']['reference']), 'nominal elapsed clock differs')
    frequency = finite(output['frequency_pad'])
    require(frequency >= F(proof['frequency_remainder_exact'])
            and finite(output['coefficient_rounding_pad']) >= rounding,
            'frequency or coefficient-rounding pad underbound')
    basis_pad, query_pad = finite(output['basis_pad']), finite(output['query_pad'])
    require(basis_pad >= finite(output['coefficient_rounding_pad'])+frequency
            and query_pad >= basis_pad+PAD and query_pad >= F(proof['required_pad_exact']),
            'physical/query pad underbound')
    mean = nominal(request['curve'], origin, tau)
    encloses(output['mean_interval'], mean, 'quadratic nominal mean underbound')
    signed = sign*(finite(spec['offset'])-mean)
    encloses(output['signed_offset_minus_mean'], signed, 'signed offset/mean underbound')
    lo, hi = pair(output['signed_offset_minus_mean'])
    encloses(output['additive'], (query_pad+lo, query_pad+hi), 'signed additive underbound')
    require(finite(output['kernel_only_s']) >= 0, 'invalid native direction timing')
    proof.update(mean_exact=str(mean), signed_offset_minus_mean_exact=str(signed),
                 native_coefficient_rounding_pad=output['coefficient_rounding_pad'],
                 native_basis_pad=output['basis_pad'], native_frequency_pad=output['frequency_pad'],
                 native_query_pad=output['query_pad'])
    return proof


def check_raw_backend(result):
    raw = result['highs_raw']
    require(result['source'] == 'HIGHS_DS_DISCOVERY' and result['valid'] is True
            and result['status'] == raw['status'] == 0 and raw['success'] is True
            and type(result['iterations']) is int and result['iterations'] == raw['nit']
            and 0 <= result['iterations'] <= 100, 'failed/changed original HiGHS result')
    require(result.get('timed_out', False) is False and 'transfer' not in result
            and 'discovery_result' not in result, 'timeout/fallback/transfer cannot be consumed')
    marginals = list(map(finite, raw['ineqlin']['marginals']))
    require(result['dual'] == [-v for v in marginals] and result['primal'] == raw['x'],
            'exported dual/primal differ from original backend')
    require(all(-v >= 0 for v in marginals) and result['raw_dual_nonnegative'] is True
            and result['negative_dual_count'] == 0, 'negative original backend dual')
    require(finite(result['bound']) == finite(result['certified_bound']), 'two exported support bounds differ')


def check_support(record, request, direction, matrix):
    c = request['context']
    expected = dict(id=request['id'], matrix=c['index'], matrix_sha256=matrix['matrix_sha256'],
        key=request['model']['key'], rhs_revision=c['rhs_revision'], tau_index=request['tau_index'],
        tau=request['tau'], origin=request['origin'], current_time=request['current_time'],
        curve=request['curve'], spec=c['spec'], context=dict(leaf=c['index'], axis=c['axis'],
        derivative=0, sign=request['sign'], tau_index=request['tau_index'], tau=request['tau']),
        direction=direction, q=direction['q'], controls=[[v, v] for v in direction['q']],
        objective_pad=0., additive=direction['additive'])
    require(all(record[k] == value for k, value in expected.items()), 'support direction/context/version differs')
    require(record.get('timed_out', False) is False, 'timed out support cannot be consumed')
    check_raw_backend(record['result'])
    proof = verify_support(matrix, {k: record[k] for k in ('q', 'result', 'matrix_sha256')})
    require(proof['pass'] is True, 'support tightness/feasible-lower gate failed: '+proof['reason'])
    require(finite(record['upper']) >= F(proof['upper_exact'])+pair(record['additive'])[1],
            'signed point support upper underbound')
    proof.update(id=record['id'], tau_index=record['tau_index'], context=record['context'],
                 upper_error_exact=str(finite(record['upper'])),
                 lower_plus_same_padding_diagnostic_exact=str(F(proof['lower_exact'])+pair(record['additive'])[1]))
    return proof


def point_union(source, contexts, expected_queries=1100):
    require(len(source) == expected_queries, 'missing fixed support query/leaf')
    maxima, owners = {}, {}
    for number, record in enumerate(source):
        ti, leaf, sign = number//550, (number % 550)//2, (1 if number % 2 == 0 else -1)
        c = record['context']
        require(record['id'] == number and c == dict(leaf=leaf, axis=contexts[leaf]['axis'], derivative=0,
                sign=sign, tau_index=ti, tau=TAUS[ti]), 'unordered/duplicate/missing support leaf')
        upper = finite(record['upper'])
        key = ti, c['axis'], sign
        if key not in maxima or upper > maxima[key]:
            maxima[key], owners[key] = upper, leaf
    points = []
    for ti, tau in enumerate(TAUS):
        errors = [[-maxima[(ti, a, -1)], maxima[(ti, a, 1)]] for a in range(6)]
        require(all(lo <= hi for lo, hi in errors), 'inverted point union')
        points.append(dict(tau_index=ti, tau=tau, errors=[[float(v) for v in p] for p in errors],
            owners=[[owners[(ti, a, -1)], owners[(ti, a, 1)]] for a in range(6)]))
    return points


def geometry_dependency_receipt(geometry):
    manifest_path = ROOT/'build/contact_lossless_proof_source_20261019/delivery_bundle_manifest.json'
    manifest = load(manifest_path)['members']
    paths = [Path(geometry.current_math.__file__).resolve(),
             Path(sys.modules[geometry.current_math.poly.__module__].__file__).resolve()]
    for path in paths:
        require('frozen_source/repo/' in str(path) and sha(path) == manifest[str(path.relative_to(ROOT))]['sha256'],
                'effective qualified geometry dependency differs')
    return dict(manifest_sha256=sha(manifest_path), effective_dependency_sha256={str(p): sha(p) for p in paths})


def check_geometry(item, point, snapshot, geometry):
    request, output = item['input'], item['output']
    ti, tau, origin = point['tau_index'], point['tau'], snapshot['origin']
    curves = [a['curve'] for a in snapshot['axes']]
    expected = dict(op='geometry', id=ti, tau_index=ti, tau=tau, origin=origin, axes=curves,
                    current_time=[a['current_time'] for a in snapshot['axes']],
                    rate=snapshot['continuous']['rate'], errors=point['errors'])
    require(request == expected, 'point geometry input/clock/union differs')
    require(output['tau_index'] == ti and output['tau'] == tau and output['origin'] == origin
            and output['curves'] == curves and output['rate'] == expected['rate']
            and output['errors'] == point['errors'] and output['H_s'] == 0
            and output['not_actual_source_or_control_or_plant'] is True, 'point geometry identity/scope differs')
    absolute = finite(origin)+finite(tau)
    encloses(output['absolute_time'], absolute, 'geometry absolute time underbound')
    require(len(output['angle_intervals']) == 3, 'missing nominal angle')
    for curve, angle in zip(curves[3:], output['angle_intervals']):
        value = nominal(curve, origin, tau)
        encloses(angle, (value-PAD, value+PAD), 'geometry nominal angle/PAD underbound')
    errors = [[pair(p)] for p in point['errors']]
    exact = geometry.gap(curves, origin, (finite(tau), finite(tau)), errors)
    budget = finite(output['ideal_gap_budget_m'])
    require(budget >= exact, 'point geometry budget underbounds independent 80-digit geometry')
    inside = F(1000) <= absolute <= F(1030)
    require(output['inside_original_task'] == inside and output['ideal_point_sufficient'] == (inside and budget < F(.005)),
            'strict point/task gate differs')
    require(finite(output['kernel_only_s']) >= 0, 'invalid native geometry timing')
    return dict(tau_index=ti, tau=tau, ideal_gap_budget_m=float(budget), independent_gap_exact=str(exact),
                outward_slack_exact=str(budget-exact), inside_original_task=inside,
                strict_point_sufficient=inside and budget < F(.005), errors=point['errors'], owners=point['owners'])


def necessary_point_gate(points, parent_geometry):
    budgets = [finite(p['ideal_gap_budget_m']) for p in points]
    improvement = finite(parent_geometry['cells'][31]['ideal_gap_budget_m'])-budgets[1]
    return all(b < F(.005) for b in budgets) and improvement >= F(1e-6), improvement


def check_native_receipt(run, name, count, binary_sha256):
    receipt = load(run/(name+'_native_receipt.json'))
    require(receipt['exit_code'] == 0 and receipt['records'] == receipt['expected_records'] == count
            and receipt['raw_sha256'] == sha(run/(name+'_native.jsonl.xz'))
            and receipt['input_sha256'] == sha(run/(name+'_requests.jsonl.xz'))
            and receipt['binary_sha256'] == binary_sha256, 'native point execution receipt differs')
    require(finite(receipt['elapsed_s']) >= 0 and receipt['not_source_or_controller_timing'] is True,
            'invalid native wall timing scope')


def verify_run(run):
    started = time.monotonic()
    protocol, contexts, models, matrices, snapshot, parent_geometry = frozen_inputs(run)
    implementation = load(run/'implementation_before_execution.json')
    require(implementation['no_fallback'] is True and implementation['no_transfer'] is True
            and implementation['no_GT_read'] is True and implementation['H_s'] == 0
            and implementation['method'] == protocol['method'] and implementation['options'] == protocol['options'],
            'point implementation contract differs')
    binary_sha = implementation['binary_sha256']
    check_native_receipt(run, 'direction', 1100, binary_sha)
    directions, requests = list(records(run/'direction_native.jsonl.xz')), list(records(run/'direction_requests.jsonl.xz'))
    require(len(directions) == len(requests) == 1100, 'missing original point directions')
    raw_path = run/'support_raw.jsonl.xz'
    source = list(records(raw_path))
    require(0 < len(source) <= 1100, 'invalid support prefix count')
    receipt = load(run/'execution_receipt.json')
    require(receipt['support_raw_sha256'] == sha(raw_path) and receipt['queries'] == len(source)
            and receipt['no_retry'] is True and receipt['no_transfer'] is True
            and receipt['H_s'] == 0 and receipt['source_gate_pass'] is False
            and receipt['full_offline_goal_pass'] is False, 'point support execution receipt differs')
    require(len(receipt['query_total_s']) == len(source)
            and all(finite(v) >= 0 for v in receipt['query_total_s'])
            and finite(receipt['full_process_entry_import_prepare_output_wall_s']) >= 0,
            'missing/invalid complete process timing samples')
    proofs, failures, physical = [], [], []
    for i, item in enumerate(directions):
        try:
            require(item['input'] == requests[i], 'native request differs from original stream')
            _, index, _ = check_request(item['input'], contexts, models, snapshot, i)
            pad = check_direction(item['input'], item['output'])
            physical.append(dict(id=i, **pad))
            if i < len(source):
                proof = check_support(source[i], item['input'], item['output'], matrices[index])
                require(receipt['query_total_s'][i] == source[i]['result']['total_s'], 'query timing sample differs')
                proofs.append(proof)
        except (ValueError, KeyError, AssertionError, TypeError, IndexError) as error:
            failures.append(dict(id=i, pass_=False, reason=str(error), error_type=type(error).__name__))
    complete = len(source) == len(proofs) == len(physical) == 1100 and not failures
    result = dict(pass_math=False, necessary_point_gate_pass=False, expected_queries=1100,
        queries=len(source), support_proofs=proofs, physical_direction_proofs=physical,
        failures=failures, complete_support=complete, no_GT_read=True, no_new_LP=True,
        H_s=0, full_window_qualified=False, source_gate_pass=False, full_offline_goal_pass=False,
        continuous_window_or_reachability_proved=False,
        lower_plus_padding_diagnostic_is_not_physical_outer_bound=True,
        inputs_sha256={p.name: sha(p) for p in [raw_path, run/'direction_native.jsonl.xz',
            run/'direction_requests.jsonl.xz', run/'protocol_before_implementation.json',
            run/'execution_receipt.json', run/'implementation_before_execution.json']})
    if not complete:
        result.update(reason='STOP_INVALID_OR_INCOMPLETE_SUPPORT', independent_wall_s=time.monotonic()-started)
        return result
    unions = point_union(source, contexts)
    require(unions == load(run/'union_errors.json.xz'), 'point union maxima/owners differ')
    _, geometry = dependencies()
    result['qualified_geometry_dependency_receipt'] = geometry_dependency_receipt(geometry)
    check_native_receipt(run, 'geometry', 2, binary_sha)
    geometries = list(records(run/'geometry_native.jsonl.xz'))
    geometry_requests = list(records(run/'geometry_requests.jsonl.xz'))
    require(len(geometries) == len(geometry_requests) == 2, 'missing point geometry')
    require([g['input'] for g in geometries] == geometry_requests, 'point geometry stream differs')
    points = [check_geometry(g, p, snapshot, geometry) for g, p in zip(geometries, unions)]
    gate, improvement = necessary_point_gate(points, parent_geometry)
    producer_gate = load(run/'gate_report.json')
    require(producer_gate['producer_necessary_gate_pass'] == gate
            and producer_gate['full_window_qualified'] is False and producer_gate['source_gate_pass'] is False
            and producer_gate['full_offline_goal_pass'] is False, 'producer necessary gate/scope differs')
    for point, cell in zip(points, (29, 31)):
        point.update(original_comparison_cell=cell, original_cell_budget_m=parent_geometry['cells'][cell]['ideal_gap_budget_m'])
    result.update(pass_math=True, necessary_point_gate_pass=gate, points=points,
        improvement_160_vs_original_cell31_exact=str(improvement),
        reason='POINT_GATE_PASS_REQUIRES_SEPARATE_CONTINUOUS_PROTOCOL' if gate else 'STOP_POINT_GATE_FAILED',
        independent_wall_s=time.monotonic()-started)
    for name in ('union_errors.json.xz', 'geometry_native.jsonl.xz', 'geometry_requests.jsonl.xz', 'gate_report.json'):
        result['inputs_sha256'][name] = sha(run/name)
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
    print(json.dumps({k: report[k] for k in ('pass_math', 'necessary_point_gate_pass', 'queries', 'reason')}), flush=True)
    raise SystemExit(0 if report['pass_math'] else 1)


if __name__ == '__main__':
    main()
