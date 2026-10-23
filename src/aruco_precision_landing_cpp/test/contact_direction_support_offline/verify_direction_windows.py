"""Independent links from frozen control directions to whole-cell geometry.

The old polynomial/row mathematics is inherited by hash.  No candidate producer,
LP solver, polynomial constructor, or GT evaluator is imported or executed.
"""
import argparse
from fractions import Fraction as F
from functools import lru_cache
import importlib.util
import itertools
import json
import lzma
import math
from pathlib import Path
import sys
from verify_direction import file_sha256 as sha, matrix_sha256, require

ROOT = Path(__file__).resolve().parents[4]
OLD = ROOT/'build/contact_bernstein_development_probe_20261019'


def load(path):
    with (lzma.open(path, 'rt') if path.suffix == '.xz' else path.open()) as source:
        return json.load(source)


def records(path):
    with (lzma.open(path, 'rt') if path.suffix == '.xz' else path.open()) as source:
        for line in source:
            yield json.loads(line)


def pair(value):
    require(len(value) == 2 and all(type(x) in (int, float) and math.isfinite(x) for x in value)
            and value[0] <= value[1], 'invalid finite interval')
    return tuple(map(F, value))


def frozen_inputs(run):
    protocol = load(run/'protocol_before_execution.json')
    snapshots = {'docs/reference/CONTACT_DIRECTION_MATCHED_SUPPORT.md': 'theory_before_implementation.md',
                 'docs/guides/CONTACT_DIRECTION_MATCHED_SUPPORT_BUILD.md': 'build_before_implementation.md'}
    for name, digest in protocol['input_sha256'].items():
        source = run/snapshots[name] if name in snapshots else ROOT/name
        require(sha(source) == digest, 'original frozen input SHA differs: '+name)
    complete = load(run/'complete_queries_before_execution.json')
    require(complete['expected_queries'] == 39600 and complete['screen_gate_pass'] is True,
            'complete query protocol differs')
    for name, digest in complete['inputs_sha256'].items():
        require(sha(run/name) == digest, 'complete query input SHA differs: '+name)
    evidence = load(ROOT/'docs/results/CONTACT_BERNSTEIN_DEVELOPMENT_PROBE_EVIDENCE_INDEX.json')['evidence']
    inherited = {}
    for name in ('independent_math_report.json', 'independent_protocol_before_execution.json',
                 'leaf_contexts.json.xz', 'snapshot.json.xz', 'power_native.jsonl.xz'):
        path = OLD/name
        expected = evidence[str(path.relative_to(ROOT))]['sha256']
        require(sha(path) == expected, 'inherited polynomial proof/input SHA differs: '+name)
        inherited[name] = expected
    require(load(OLD/'independent_math_report.json')['pass_math'] is True,
            'old row/polynomial proof did not pass')
    physical = load(run/'independent_physical_rows_report.json')
    require(physical['pass_complete_physical_rows'] is True, 'complete physical rows were not qualified')
    model_digests = [digest for name, digest in physical['inputs_sha256'].items()
                     if (Path(name) if Path(name).is_absolute() else ROOT/name).resolve() == run/'models.jsonl.xz']
    require(model_digests == [sha(run/'models.jsonl.xz')],
            'physical row report belongs to different models')
    rebuild = load(run/'rebuild_execution.json')
    require(rebuild['exit_code'] == 0 and rebuild['models_sha256'] == sha(run/'models.jsonl.xz'),
            'version replay receipt belongs to different models')
    contexts, snapshot = load(OLD/'leaf_contexts.json.xz'), load(OLD/'snapshot.json.xz')
    models = {tuple(x['key']): x for x in records(run/'models.jsonl.xz') if x['record'] == 'model'}
    matrices = load(run/'matrices.json.xz')
    require(len(contexts) == len(models) == len(matrices) == 275, 'complete live model count differs')
    expected = {(axis, leaf['id']) for axis, item in enumerate(snapshot['axes']) for leaf in item['retained']}
    require({(c['axis'], c['leaf']) for c in contexts} == expected, 'a physical live leaf was omitted')
    for index, (context, matrix) in enumerate(zip(contexts, matrices)):
        key = (context['episode'], context['axis'], context['generation'], context['leaf'])
        model = models[key]
        require(context['index'] == matrix['index'] == index and matrix['key'] == list(key),
                'model order/identity differs')
        require(model['spec'] == context['spec'] and model['rhs_revision'] == context['rhs_revision']
                == matrix['rhs_revision'] and model['interval'] == context['frequency_interval'],
                'model coordinates/RHS version differs')
        require(all(matrix[k] == model['problem'][k] for k in ('columns', 'a', 'b'))
                and matrix['matrix_sha256'] == model['matrix_sha256'] == matrix_sha256(matrix),
                'actual full current matrix differs')
        axis = snapshot['axes'][context['axis']]
        require(context['current_time'] == axis['current_time']
                and context['mean_pva'] == axis['curve']['mean_pva'], 'nominal reference/clock differs')
    return contexts, matrices, snapshot, inherited


def frozen_power():
    output = {}
    for record in records(OLD/'power_native.jsonl.xz'):
        source = record['input']
        require(source['op'] == 'power', 'wrong inherited native operation')
        c = source['context']
        key = (c['leaf'], c['derivative'], c['branch'],
               'q' if 'column' in c else 'a', c.get('column', c.get('sign')))
        require(key not in output and len(record['output']) == 8, 'duplicate/malformed inherited power output')
        output[key] = record['output']
    return output


def check_query(record, contexts, matrices, power):
    c = record['context']
    index, d, branch, sign, k = (c[x] for x in ('leaf', 'derivative', 'branch', 'sign', 'control'))
    require(type(index) is int and 0 <= index < 275 and d in range(3) and branch in range(3)
            and sign in (1, -1) and k in range(8), 'invalid support query identity')
    expected_id = index*144+d*48+branch*16+(0 if sign == 1 else 8)+k
    require(record['id'] == expected_id and record['matrix'] == index
            and c['axis'] == contexts[index]['axis'], 'support query order/context differs')
    p = matrices[index]
    require(record['matrix_sha256'] == p['matrix_sha256'], 'query uses different constraints')
    controls = []
    for j in range(p['columns']):
        value = power[(index, d, branch, 'q', j)][k]
        controls.append(value if sign == 1 else [-value[1], -value[0]])
    additive = power[(index, d, branch, 'a', sign)][k]
    require(record['controls'] == controls and record['additive'] == additive,
            'query control direction/additive differs from original power output')
    require(record['q'] == [min(b, max(a, a/2+b/2)) for a, b in controls], 'query midpoint differs')
    padding = sum((max(abs(F(a)-F(q)), abs(F(b)-F(q)))
                   for (a, b), q in zip(controls, record['q'])), F(0))
    require(F(record['objective_pad']) >= padding, 'objective interval padding underbound')
    result = record['result']
    require(result['valid'] is True and result['status'] == 0
            and all(type(x) in (int, float) and math.isfinite(x) and x >= 0 for x in result['dual']),
            'unusable or negative-dual support result')
    require(math.isfinite(record['upper']) and F(record['upper']) >=
            F(result['bound'])+F(record['objective_pad'])+pair(additive)[1], 'final support control underbound')
    return (c['axis'], d, branch, sign), k, index


def transfer_candidate(problem, q, rows, weights, source):
    n, bounds = problem['columns'], problem['b']
    require(len(rows) == len(weights) and len(set(rows)) == len(rows)
            and all(type(i) is int and 0 <= i < len(bounds) for i in rows)
            and all(type(w) in (int, float) and math.isfinite(w) and w >= 0 for w in weights),
            'invalid original witness rows/weights')
    rhs = sum((F(bounds[i])*F(w) for i, w in zip(rows, weights)), F(0))
    residual = [F(q[j])-sum((F(problem['a'][i*n+j])*F(w) for i, w in zip(rows, weights)), F(0)) for j in range(n)]
    exact = rhs+sum(map(abs, residual), F(0))
    bound = float(exact)
    if F(bound) < exact:
        bound = math.nextafter(bound, math.inf)
    dual = [0.]*len(bounds)
    for i, w in zip(rows, weights):
        dual[i] = w
    return dict(source=source, rows=rows, weights=weights, dual=dual, bound=bound,
                rhs_exact=str(rhs), residual_exact=list(map(str, residual)), bound_exact=str(exact))


def check_transfer(record, original, context, problem, source, source_path, source_sha):
    c, result, discovery = record['context'], record['result'], original['result']
    require({k: v for k, v in record.items() if k not in ('result', 'upper')}
            == {k: v for k, v in original.items() if k not in ('result', 'upper')}, 'transfer changed original request')
    require(discovery['valid'] is False and discovery['status'] == 0 and discovery['highs_raw']['success'] is True
            and (c['derivative'], c['branch'], c['control']) == (0, 0, 0), 'transfer outside frozen failure/endpoint rule')
    raw_dual = discovery['dual']
    require(len(raw_dual) == len(problem['b']) and all(type(x) in (int, float) and math.isfinite(x) for x in raw_dual)
            and any(x < 0 for x in raw_dual) and raw_dual == [-x for x in discovery['highs_raw']['ineqlin']['marginals']]
            and discovery['bound'] is None, 'original rejected marginal proof differs')
    require(result['source'] == 'CURRENT_ENDPOINT_ORIGINAL_WITNESS_TRANSFER'
            and result['discovery_result'] == discovery and result['primal'] == discovery['primal'],
            'transfer did not retain original failed discovery')
    transfer = result['transfer']
    key = [context['episode'], context['axis'], context['generation'], context['leaf']]
    require(transfer['source_key'] == key == [source[k] for k in ('episode', 'axis', 'axis_generation', 'leaf')]
            and transfer['rhs_revision'] == source['rhs_revision'] == problem['rhs_revision']
            and source['spec'] == transfer['source_spec'] == context['spec'], 'transfer source coordinates/version differs')
    require(source['record'] == 'current_query_proof' and source['frame_id'] == transfer['source_frame_id'] == 193
            and transfer['source_query_time'] == source['query_time'] == context['current_time']
            and transfer['source_observed_clock'] == source['observed_clock']
            and transfer['source_time'] == source['time'], 'transfer source clock differs')
    require(Path(transfer['source_raw']).resolve() == source_path.resolve()
            and transfer['source_raw_sha256'] == source_sha, 'transfer original journal SHA differs')
    support = [x for x in source['supports'] if x['derivative'] == 0 and x['sign'] == c['sign'] and x['tau'] == 0]
    require(len(support) == 1 and transfer['source_support'] == support[0], 'transfer source objective/support differs')
    support = support[0]
    candidates = [transfer_candidate(problem, record['q'], support['rows'], support['weights'], 'ORIGINAL_SPARSE')]
    backend = support.get('backend')
    if backend and backend['valid'] is True and backend['status'] == 0:
        old_dual = backend['dual']
        n, initial = problem['columns'], source['initial_rows']
        if len(old_dual) == len(problem['b'])-2*n and all(type(x) in (int, float) and math.isfinite(x) and x >= 0 for x in old_dual):
            dual = old_dual[:initial]+[0.]*(2*n)+old_dual[initial:]
            rows = [i for i, w in enumerate(dual) if w != 0]
            candidates.append(transfer_candidate(problem, record['q'], rows, [dual[i] for i in rows], 'ORIGINAL_NATIVE_BACKEND'))
    require(transfer['candidates'] == candidates, 'transfer candidates do not equal original witnesses')
    chosen = min(candidates, key=lambda x: x['bound'])
    require(transfer['selected_source'] == chosen['source'] and transfer['selected_rows'] == chosen['rows']
            and transfer['selected_weights'] == chosen['weights'] and result['dual'] == chosen['dual']
            and result['bound'] == result['certified_bound'] == chosen['bound'], 'transferred selected certificate differs')


def verify_support_link(run, support_report):
    contexts, matrices, _, inherited = frozen_inputs(run)
    raw = run/'certified_complete_raw.jsonl.xz'
    math_report = load(support_report)
    require(math_report['pass_math'] is True and math_report['queries'] == 39600,
            'all support/tightness certificates have not passed')
    require(math_report['inputs_sha256'] == {'raw': sha(raw), 'matrices': sha(run/'matrices.json.xz')},
            'support mathematical report belongs to different actual inputs')
    execution = load(run/'highs_complete_execution.json')
    require(execution['exit_code'] == 0 and execution['records'] == 39600,
            'complete discovery execution did not finish')
    power = frozen_power()
    transfer_protocol = load(run/'transfer_protocol_before_implementation.json')
    discovery_raw = run/'highs_complete_raw.jsonl.xz'
    require(sha(discovery_raw) == transfer_protocol['complete_discovery_raw_sha256'], 'original discovery raw changed')
    original_protocol = load(OLD/'protocol_before_implementation.json')
    source_path = ROOT/original_protocol['input_raw']
    source_sha = original_protocol['input_raw_sha256']
    require(sha(source_path) == source_sha, 'original endpoint witness journal changed')
    sources = {}
    for event in records(source_path):
        if event['record'] == 'current_query_proof' and event['frame_id'] == 193:
            key = tuple(event[k] for k in ('episode', 'axis', 'axis_generation', 'leaf'))
            require(key not in sources, 'duplicate original endpoint source')
            sources[key] = event
    require(len(sources) == 275, 'missing original endpoint source')
    values, owners, count = {}, {}, 0
    transferred = []
    with lzma.open(raw, 'rt') as combined, lzma.open(discovery_raw, 'rt') as discovery:
        for count, (line, old_line) in enumerate(itertools.zip_longest(combined, discovery), 1):
            require(line is not None and old_line is not None, 'derived/original record count differs')
            record, original = json.loads(line), json.loads(old_line)
            key, k, index = check_query(record, contexts, matrices, power)
            require(record['id'] == original['id'] == count-1, 'duplicate/missing support query')
            if original['result']['valid']:
                require(line == old_line, 'original valid discovery record was changed')
            else:
                context = contexts[index]
                source_key = (context['episode'], context['axis'], context['generation'], context['leaf'])
                check_transfer(record, original, context, matrices[index], sources[source_key], source_path, source_sha)
                transferred.append(record['id'])
            proof = math_report['proofs'][count-1]
            require(proof['id'] == count-1 and proof['pass'] is True
                    and F(proof['upper_exact']) == F(record['result']['bound']), 'support proof/query mismatch')
            values.setdefault(key, [-math.inf]*8)
            owners.setdefault(key, [-1]*8)
            if record['upper'] > values[key][k]:
                values[key][k], owners[key][k] = record['upper'], index
    require(count == 39600 and len(values) == 108 and all(math.isfinite(v) for row in values.values() for v in row),
            'a complete query or aggregate coefficient was omitted')
    aggregate = [dict(axis=k[0], derivative=k[1], branch=k[2], sign=k[3], controls=values[k], owners=owners[k])
                 for k in sorted(values)]
    require(aggregate == load(run/'aggregate_controls.json.xz'), 'aggregate maxima/owners differ')
    derived = load(run/'certified_complete_execution.json')
    require(derived['records'] == count and derived['transferred_ids'] == transferred
            and derived['raw_sha256'] == sha(raw) and derived['no_new_LP'] is True and derived['no_clip'] is True
            and len(transferred) == 17, 'derived certificate execution receipt differs')
    return dict(pass_support_link=True, queries=count, full_current_models=275,
                aggregate_polynomials=108, aggregate_control_maxima=864, aggregate=aggregate,
                transferred_query_ids=transferred, original_discovery_records_byte_equal=count-len(transferred),
                inherited_row_polynomial_math_sha256=inherited,
                inputs_sha256={p.name: sha(p) for p in (raw, support_report, run/'matrices.json.xz',
                                                      run/'aggregate_controls.json.xz')},
                GT_read=False, H_s=0, source_gate_pass=False)


def dependencies():
    base = ROOT/'build/contact_bernstein_support_kernel_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test'
    path = base/'contact_bernstein_support_offline/independent_kernel.py'
    old_tests = ROOT/'build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test'
    qualified = load(OLD/'independent_protocol_before_execution.json')['sha256']
    for helper in (path, old_tests/'contact_joint_continuous_offline/verify_continuous.py'):
        require(sha(helper) == qualified[str(helper.relative_to(ROOT))], 'qualified independent helper changed')
    spec = importlib.util.spec_from_file_location('qualified_bernstein_fraction_kernel', path)
    kernel = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(kernel)
    sys.path.insert(0, str(old_tests/'contact_joint_continuous_offline'))
    import verify_continuous as geometry
    return kernel, geometry


def decision(cells, delay, tc):
    intervals = []
    for cell in cells:
        if not cell['ideal_cell_sufficient']:
            continue
        a, b = F(cell['start']), F(cell['end'])
        if intervals and intervals[-1][1] == a:
            intervals[-1][1] = b
        else:
            intervals.append([a, b])
    longest = max((b-a for a, b in intervals), default=F(0))
    remaining = max((max(F(0), b-max(a, delay)) for a, b in intervals), default=F(0))
    return dict(intervals_exact=[[str(x) for x in ab] for ab in intervals], longest_exact=str(longest),
                longest_s=float(longest), remaining_exact=str(remaining), remaining_s=float(remaining), retains_Tc=remaining >= tc)


def verify_windows(run, link_report):
    _, _, snapshot, inherited = frozen_inputs(run)
    link = load(link_report)
    require(link['pass_support_link'] is True, 'support links not qualified')
    for name, digest in link['inputs_sha256'].items():
        require(sha(run/name) == digest, 'linked support input changed: '+name)
    aggregate = link['aggregate']
    require(aggregate == load(run/'aggregate_controls.json.xz'), 'linked aggregate changed')
    lookup = {(x['axis'], x['derivative'], x['branch'], x['sign']): x['controls'] for x in aggregate}
    domains = load(OLD/'protocol_before_implementation.json')['analysis_domains']
    require(domains == [[0., .25], [.25, 1.], [1., 2.]], 'frozen analysis domain differs')
    kernel, geometry = dependencies()

    @lru_cache(None)
    def restriction_matrix(a, b):
        matrix = [kernel.basis(7, F(j, 7)) for j in range(8)]
        columns = [kernel.solve(matrix, [kernel.basis(7, a+(b-a)*F(j, 7))[i] for j in range(8)]) for i in range(8)]
        return list(map(list, zip(*columns)))

    upper, seen, count = {}, set(), 0
    for name, expected_records in (('range', 7308), ('geometry', 3)):
        receipt = load(run/(name+'_native_receipt.json'))
        require(receipt['exit_code'] == 0 and receipt['records'] == expected_records
                and receipt['raw_sha256'] == sha(run/(name+'_native.jsonl.xz'))
                and receipt['input_sha256'] == sha(run/(name+'_requests.jsonl.xz')),
                'actual native operation receipt differs: '+name)
    for count, record in enumerate(records(run/'range_native.jsonl.xz'), 1):
        request, output = record['input'], record['output']
        require(request['id'] == count-1 and request['op'] == 'range' and record['not_source_or_control'] is True,
                'native range scope/order differs')
        c = request['context']
        cell, axis, d, branch, sign = (c[x] for x in ('cell', 'axis', 'derivative', 'branch', 'sign'))
        require(0 <= cell < 200 and axis in range(6) and d in range(3) and branch in range(3) and sign in (1, -1),
                'invalid complete range identity')
        require(request['controls'] == [[x, x] for x in lookup[(axis, d, branch, sign)]], 'range polynomial differs')
        require(c['start'] == float(cell/200) and c['end'] == float((cell+1)/200), 'physical cell time grid differs')
        h0 = F(snapshot['origin'])+F(c['start'])-F(snapshot['axes'][axis]['current_time'])
        h1 = F(snapshot['origin'])+F(c['end'])-F(snapshot['axes'][axis]['current_time'])
        a, b = map(F, domains[branch])
        lo, hi = max(h0, a), min(h1, b)
        require(lo <= hi and c['exact_h'] == [str(h0), str(h1)], 'wrong causal branch interval')
        z0, z1 = pair(request['normalized'])
        require(0 <= z0 <= (lo-a)/(b-a) <= (hi-a)/(b-a) <= z1 <= 1, 'normalized range excludes actual times')
        exact = kernel.linear_intervals(restriction_matrix(z0, z1), list(map(pair, request['controls'])))
        out_lo, out_hi = pair(output)
        require(out_lo <= min(x[0] for x in exact) and out_hi >= max(x[1] for x in exact), 'whole interval range underbound')
        identity = (cell, axis, d, branch, sign)
        require(identity not in seen, 'duplicate range interval')
        seen.add(identity)
        key = (cell, axis, d, sign)
        upper[key] = max(upper.get(key, -math.inf), output[1])
    expected = set()
    for cell in range(200):
        for axis in range(6):
            h0 = F(snapshot['origin'])+F(float(cell/200))-F(snapshot['axes'][axis]['current_time'])
            h1 = F(snapshot['origin'])+F(float((cell+1)/200))-F(snapshot['axes'][axis]['current_time'])
            for branch, (a, b) in enumerate(domains):
                if max(h0, F(a)) <= min(h1, F(b)):
                    expected.update((cell, axis, d, branch, sign) for d in range(3) for sign in (1, -1))
    require(seen == expected, 'closed cell/branch endpoint omitted')
    raw, intersection = [], []
    for cell in range(200):
        new, shared = [], []
        for axis in range(6):
            a, b = [], []
            for d in range(3):
                lo, hi = -upper[(cell, axis, d, -1)], upper[(cell, axis, d, 1)]
                old_lo, old_hi = snapshot['continuous']['cells'][cell]['axis_error'][axis][d]
                require(lo <= hi and max(lo, old_lo) <= min(hi, old_hi), 'certified enclosure contradiction')
                a.append([lo, hi])
                b.append([max(lo, old_lo), min(hi, old_hi)])
            new.append(a)
            shared.append(b)
        raw.append(new)
        intersection.append(shared)
    require(raw == load(run/'raw_joint_errors.json.xz') and intersection == load(run/'intersection_errors.json.xz'),
            'raw or intersection error publication differs')
    results = list(records(run/'geometry_native.jsonl.xz'))
    require([x['variant'] for x in results] == ['original_taylor', 'raw_joint', 'certified_intersection'], 'missing geometry variant')
    decisions = {}
    tc, old_delay = F(.1), F(.286453596)
    for result, errors in zip(results, [[c['axis_error'] for c in snapshot['continuous']['cells']], raw, intersection]):
        require(result['H_s'] == 0 and result['not_actual_source_or_control_or_plant'] is True
                and result['origin'] == snapshot['origin'] and result['curves'] == [a['curve'] for a in snapshot['axes']]
                and result['rate'] == snapshot['continuous']['rate'] and len(result['cells']) == 200,
                'changed geometry nominal/clock/scope')
        good_count, best = 0, None
        for k, cell in enumerate(result['cells']):
            require(cell['axis_error'] == errors[k] and cell['start'] == float(k/200) and cell['end'] == float((k+1)/200),
                    'geometry input/time grid differs')
            error = [[pair(value) for value in axis] for axis in cell['axis_error']]
            radii = [[max(map(abs, value))+F(2e-10) for value in axis] for axis in error]
            balls = list(map(F, cell['balls']))
            require(len(balls) == 4 and all(x >= 0 for x in balls), 'invalid geometry balls')
            for d in (0, 1):
                require(balls[d]**2 >= sum(radii[a][d]**2 for a in range(3)), 'position/velocity ball underbound')
            angle = sum(radii[a][0] for a in range(3, 6))
            roll, pitch = map(F, result['rate'])
            rate = sum(radii[a][1] for a in range(3, 6))+(roll+pitch)*radii[3][0]+pitch*radii[4][0]+F(2e-10)
            require(balls[2] >= angle and balls[3] >= rate, 'attitude/rate ball underbound')
            period = F(cell['start']), F(cell['end'])
            require(F(cell['ideal_gap_budget_m']) >= geometry.gap(result['curves'], result['origin'], period, error),
                    'complete four-foot geometry underbound')
            inside = F(result['origin'])+period[1] <= 1030
            good = inside and F(cell['ideal_gap_budget_m']) < F(.005)
            require(cell['inside_original_task'] == inside and cell['ideal_cell_sufficient'] == good, 'original physical gate changed')
            good_count += good
            if inside:
                best = cell['ideal_gap_budget_m'] if best is None else min(best, cell['ideal_gap_budget_m'])
        decisions[result['variant']] = dict(ideal=decision(result['cells'], F(0), tc),
                                          after_50ms=decision(result['cells'], F(.05), tc),
                                          after_original_source=decision(result['cells'], old_delay, tc))
        require(result['ideal_inside_cells'] == good_count and result['minimum_inside_ideal_gap_m'] == best
                and F(result['longest_ideal_run_s']) <= F(decisions[result['variant']]['ideal']['longest_exact']),
                'geometry summary overclaim')
    require(results[0]['cells'] == snapshot['continuous']['cells'], 'original Taylor geometry regression differs')
    selected = decisions['certified_intersection']
    return dict(pass_math=True, range_certificates=count, complete_geometry_cells=600, decisions=decisions,
                window_improvement_gate_pass=F(selected['ideal']['longest_exact']) >= F(.16) and selected['after_50ms']['retains_Tc'],
                inherited_row_polynomial_math_sha256=inherited,
                inputs_sha256={p.name: sha(p) for p in (link_report, run/'range_native.jsonl.xz', run/'geometry_native.jsonl.xz',
                                                       run/'raw_joint_errors.json.xz', run/'intersection_errors.json.xz')},
                continuous_proof_not_sampling=True, GT_read=False, H_s=0, source_gate_pass=False,
                reachable_or_actual_adoptable_window_qualified=False, full_offline_goal_pass=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True, type=Path)
    parser.add_argument('--stage', required=True, choices=['link', 'windows'])
    parser.add_argument('--support-report', type=Path)
    parser.add_argument('--link-report', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    run = args.run.resolve()
    if args.stage == 'link':
        result = verify_support_link(run, (args.support_report or run/'certified_complete_independent_report.json').resolve())
    else:
        result = verify_windows(run, (args.link_report or run/'support_link_report.json').resolve())
    with args.output.open('x') as target:
        json.dump(result, target, indent=2, allow_nan=False)
        target.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k in ('pass_support_link', 'pass_math', 'queries', 'window_improvement_gate_pass')}))


if __name__ == '__main__':
    main()
