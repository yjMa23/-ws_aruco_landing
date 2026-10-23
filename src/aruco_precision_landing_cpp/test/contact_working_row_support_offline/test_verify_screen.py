"""Synthetic identity, exact feasibility and unmodified-raw certificate faults."""
import copy
from fractions import Fraction as F
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import verify_screen as v


def problem():
    rows = [[0., 0.] for _ in range(346)]
    for i, row in enumerate(([1., 0.], [-1., 0.], [0., 1.], [0., -1.]), 186):
        rows[i] = row
    return dict(columns=2, a=[x for row in rows for x in row], b=[1.]*346)


def current():
    return dict(id=0, key=[0, 0, 0, 0], frame_id=193, rhs_revision=0, observed_clock=1009.65,
        query_time=1009.65, time=1009.65, spec={'harmonic': False}, initial_rows=186,
        initial_samples=93, samples=171, interval=None,
        supports=[dict(derivative=d, sign=s, tau=0., rows=[186]) for d in range(3) for s in (1, -1)])


def input_fixture():
    p, c = problem(), current()
    model = dict(index=0, key=c['key'], frame_id=193, rhs_revision=0, spec=c['spec'], problem=p,
                 matrix_sha256=v.matrix_sha(p), samples=171, initial_samples=93, initial_rows=186, interval=None)
    ref = dict(id=550, q=[1., 0.], context=dict(leaf=0, axis=0, derivative=0, sign=1, tau_index=1, tau=.16),
        curve=dict(kind='current_state_taylor', reference=1009.65, mean_pva=[0., 0., 0.]),
        direction=dict(q=[1., 0.]), controls=[[1., 1.], [0., 0.]], objective_pad=0., additive=[0., 0.])
    value = dict(id=0, matrix=0, key=c['key'], frame_id=193, rhs_revision=0, observed_clock=1009.65,
        query_time=1009.65, time=1009.65, spec=c['spec'], matrix_sha256=model['matrix_sha256'], problem=p,
        seed_rows=v.seed_rows(p, c)[0], original_query_id=550, origin=1009.65, current_time=1009.65,
        seed_receipt={}, **{k: ref[k] for k in ('q', 'context', 'curve', 'direction', 'controls', 'objective_pad', 'additive')})
    return value, c, model, ref


def attempt(value, kind='subset', reject=None):
    rows = value['seed_rows'] if kind == 'subset' else list(range(len(value['problem']['b'])))
    dual = [0.]*len(rows)
    dual[rows.index(186)] = 1.
    raw = dict(valid=True, status=0, iterations=1, primal=[0., 0.], dual=dual,
        certified_bound=1., prepare_s=.001, solve_s=.001, certify_s=.001, total_s=.003)
    if reject == 'negative':
        raw['dual'][0] = -1e-30
    elif reject == 'status':
        raw['status'] = 2
    elif reject == 'full_row':
        raw['primal'][0] = 1.1
    elif reject == 'nonfinite':
        raw['dual'][0] = 'NaN'
    runtime = v.runtime_expected(value['problem'], value['q'], rows, raw)
    if runtime['pass']:
        runtime['bound'] = 1.
    return dict(kind=kind, problem_rows=rows, raw=raw, exception=None, runtime=runtime,
        stage_s=dict(build=.001, solver_call=.004, full_check_certificate=.001, total=.007))


def result(value, fallback=False, mode='work'):
    attempts = [attempt(value, 'subset' if mode == 'work' else 'full', 'negative' if fallback else None)]
    if fallback:
        attempts.append(attempt(value, 'fallback'))
    chosen = attempts[-1]
    return dict(attempts=attempts, selected_attempt=len(attempts)-1, valid=True,
        bound=chosen['runtime']['bound'], mapped_dual=chosen['runtime']['mapped_dual'],
        primal=chosen['raw']['primal'], fallback_used=fallback, record='working_row_result',
        id=value['id'], mode=mode, input=value, seed_rows=value['seed_rows'], upper=1.,
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False, adoptable=False)


def raw_stream():
    inputs, values = [], []
    for i in range(6):
        value = copy.deepcopy(input_fixture()[0])
        value['id'] = i
        inputs.append(value)
        values.append(result(value))
        values.append(dict(record='working_row_timing', id=i, parse_s=.001, validation_s=.001,
            query_solve_s=.008, result_encode_s=.001, result_write_flush_s=.001,
            query_through_result_flush_s=.013, deadline_s=.05, over_deadline=False, adoptable=False, H_s=0))
    values.append(dict(record='working_row_summary', mode='work', queries=6, accepted=6, fallbacks=0,
        all_valid=True, process_through_before_summary_s=.1, outer_wall_is_complete_cost=True,
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False, adoptable=False))
    return inputs, values


class ExactMath(unittest.TestCase):
    def test_unitbox_residual_and_sparse_full_mapping(self):
        p = problem()
        weights = [0.]*346
        upper, rhs, residual = v.support(p, [1., -2.], weights)
        self.assertEqual((upper, rhs, residual), (F(3), F(0), [F(1), F(-2)]))
        weights[186] = 1.
        self.assertEqual(v.support(p, [1., 0.], weights)[0], 1)

    def test_negative_raw_multiplier_rejected_even_tiny(self):
        weights = [0.]*346
        weights[186] = -math.ulp(0.)
        with self.assertRaisesRegex(ValueError, 'negative'):
            v.support(problem(), [1., 0.], weights)

    def test_exact_lower_rechecks_all_rows_and_scalar(self):
        proof = dict(lower_point_exact=['1', '0'], lower_exact='1', pass_=True)
        self.assertEqual(v.lower(problem(), [1., 0.], proof)[0], 1)
        for changed in (dict(lower_point_exact=['10000000001/10000000000', '0'], lower_exact='1'),
                        dict(lower_point_exact=['1', '0'], lower_exact='0')):
            with self.assertRaises(ValueError):
                v.lower(problem(), [1., 0.], changed)
        p = problem()
        p['a'][345*2] = 1.
        p['b'][345] = .9999999999
        with self.assertRaisesRegex(ValueError, 'full physical row'):
            v.lower(p, [1., 0.], proof)

    def test_unknown_duplicate_nonfinite_or_wrong_type_rejected(self):
        for raw in ('{"x":0,"x":1}', '{"x":NaN}'):
            with self.assertRaises(ValueError):
                v.parse(raw)
        for val in (True, None, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                v.finite(val)
        with self.assertRaises(ValueError):
            v.exact(0., -0.)


class InputIdentity(unittest.TestCase):
    def test_fixed_current_six_seed_not_old_coefficients(self):
        value, c, model, ref = input_fixture()
        rows, base = v.check_input(value, c, model, ref, 0)
        self.assertEqual(rows, [186, 187, 188, 189, 344, 345])
        self.assertEqual(base, rows)

    def test_stale_wrong_version_old_bound_missing_row_and_oracle_rejected(self):
        mutations = (
            lambda x: x.update(rhs_revision=1),
            lambda x: x.update(observed_clock=1009.60),
            lambda x: x['problem']['b'].__setitem__(345, .9),
            lambda x: x['problem']['a'].pop(),
            lambda x: x['seed_rows'].pop(),
            lambda x: x.update(lower_point_exact=['1', '0']),
            lambda x: x.update(original_query_id=552),
            lambda x: x['curve'].update(reference=1009.6),
        )
        for mutate in mutations:
            value, c, model, ref = input_fixture()
            value = copy.deepcopy(value)
            mutate(value)
            with self.assertRaises(ValueError):
                v.check_input(value, c, model, ref, 0)

    def test_duplicate_fractional_outside_or_noncurrent_seed_rejected(self):
        mutations = (
            lambda c: c['supports'][0].update(rows=[186, 186]),
            lambda c: c['supports'][0].update(rows=[1.5]),
            lambda c: c['supports'][0].update(rows=[346]),
            lambda c: c['supports'][0].update(tau=.16),
            lambda c: c['supports'][1].update(sign=1),
            lambda c: c['supports'][0].update(weights=[1.]),
        )
        for mutate in mutations:
            c = current()
            mutate(c)
            with self.assertRaises(ValueError):
                v.seed_rows(problem(), c)


class RuntimeChecks(unittest.TestCase):
    def test_raw_negative_status_nonfinite_and_full_rows_are_independent(self):
        value = input_fixture()[0]
        for fault, reason in (('negative', 'NEGATIVE_RAW_DUAL'), ('status', 'SOLVER_STATUS'),
                              ('nonfinite', 'SOLVER_NONFINITE'), ('full_row', 'FULL_ROW_VIOLATION')):
            bad = attempt(value, reject=fault)
            self.assertFalse(v.check_attempt(bad, value, 'subset')['accepted'])
            self.assertEqual(bad['runtime']['reason'], reason)
        bad = attempt(value, reject='negative')
        bad['runtime'].update(pass_=True)
        with self.assertRaises(ValueError):
            v.check_attempt(bad, value, 'subset')

    def test_valid_subset_and_single_runtime_failure_fallback(self):
        value = input_fixture()[0]
        for fallback in (False, True):
            proof = v.check_result(result(value, fallback), value, {'lower_exact': '1'}, 'work')
            self.assertTrue(proof['pass_math'])
            self.assertEqual(proof['fallback_used'], fallback)
        full = v.check_result(result(value, mode='full'), value, {'lower_exact': '1'}, 'full')
        self.assertTrue(full['pass_math'])

    def test_no_fallback_from_gap_or_after_runtime_acceptance(self):
        value = input_fixture()[0]
        accepted = result(value)
        proof = v.check_result(accepted, value, {'lower_exact': '0'}, 'work')
        self.assertFalse(proof['pass_math'])
        self.assertEqual(proof['reason'], 'TIGHTNESS_GAP')
        accepted['attempts'].append(attempt(value, 'fallback'))
        with self.assertRaisesRegex(ValueError, 'fallback after runtime acceptance'):
            v.check_result(accepted, value, {'lower_exact': '0'}, 'work')

    def test_missing_second_fallback_third_attempt_wrong_mapping_or_upper_rejected(self):
        value = input_fixture()[0]
        mutations = (
            lambda x: x['attempts'].pop(),
            lambda x: x['attempts'].append(attempt(value, 'fallback')),
            lambda x: x['attempts'][1]['runtime']['mapped_dual'].__setitem__(186, 0.),
            lambda x: x['attempts'][1]['runtime'].update(bound=.5),
            lambda x: x.update(upper=.5),
            lambda x: x.update(adoptable=True),
        )
        for mutate in mutations:
            bad = result(value, True)
            mutate(bad)
            with self.assertRaises(ValueError):
                v.check_result(bad, value, {'lower_exact': '1'}, 'work')

    def test_small_numeric_violation_never_becomes_exact_feasibility(self):
        value = input_fixture()[0]
        a = attempt(value)
        a['raw']['primal'] = [1.+1e-10, 0.]
        a['runtime'] = v.runtime_expected(value['problem'], value['q'], a['problem_rows'], a['raw'])
        a['runtime']['bound'] = 1.
        self.assertTrue(v.check_attempt(a, value, 'subset')['accepted'])
        with self.assertRaises(ValueError):
            v.lower(value['problem'], value['q'], dict(lower_point_exact=a['raw']['primal'], lower_exact='1'))

    def check_stream(self, mutate=None):
        inputs, values = raw_stream()
        if mutate:
            mutate(values)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'raw.jsonl'
            path.write_text(''.join(json.dumps(value, allow_nan=False)+'\n' for value in values))
            return v.check_raw(path, inputs, [{'lower_exact': '1'}]*6, 'work')

    def test_all_six_results_timing_summary_and_initial_cost_preserved(self):
        report = self.check_stream()
        self.assertTrue(report['pass_math'])
        self.assertEqual((report['queries'], report['accepted'], report['fallbacks']), (6, 6, 0))

    def test_missing_extra_unordered_or_timing_scope_corruption_rejected(self):
        mutations = (
            lambda x: x.pop(),
            lambda x: x.append(x[-1]),
            lambda x: x[2].update(id=0),
            lambda x: x[1].update(query_through_result_flush_s=.001),
            lambda x: x[1].update(over_deadline=True),
            lambda x: x[-1].update(accepted=5),
            lambda x: x[-1].update(source_gate_pass=True),
        )
        for mutate in mutations:
            with self.assertRaises(ValueError):
                self.check_stream(mutate)

    def test_cost_pairs_forbidden_after_math_failure(self):
        with self.assertRaisesRegex(ValueError, 'forbidden'):
            v.check_cost_pairs(Path('/unused'), Path('/unused'), [], [], {'pass_math': False}, {})


class CompleteCostChecks(unittest.TestCase):
    def test_outer_includes_exit_output_and_strict_provenance(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root/'inputs').mkdir()
            (root/'inputs/screen.jsonl').write_text('synthetic input\n')
            binary, raw, stderr = root/'binary', root/'native_raw.jsonl', root/'native_stderr.txt'
            binary.write_bytes(b'synthetic binary'); raw.write_bytes(b'synthetic raw'); stderr.write_bytes(b'')
            protocol = dict(binary=str(binary), binary_sha256=v.sha(binary), input=str(root/'inputs/screen.jsonl'),
                input_sha256=v.sha(root/'inputs/screen.jsonl'), environment={'LD_LIBRARY_PATH': '/pinned'})
            (root/'protocol_before_execution.json').write_text(json.dumps(protocol))
            receipt = dict(mode='work', argv=[str(binary), '--work'], exit_code=0, failure=None,
                start_monotonic_ns=100, end_monotonic_ns=200000100, outer_wall_ns=200000000,
                binary_sha256=v.sha(binary), input_sha256=protocol['input_sha256'], raw_path=str(raw),
                raw_sha256=v.sha(raw), stderr_path=str(stderr), stderr_sha256=v.sha(stderr),
                runner_sha256=v.sha(Path(v.__file__).with_name('run_screen.py')), environment=protocol['environment'],
                scope='protocol/read/hash/input/open/spawn/all6/native proofs/output flush/close/fsync/child exit',
                excluded=['receipt and post-run provenance hashing', 'static input preparation',
                    'causal source initialization/update/reacquisition', 'remaining3850/source/control/plant'],
                H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
            path = root/'outer_receipt.json'
            report = dict(accepted=6, process_through_before_summary_s=.1)
            path.write_text(json.dumps(receipt))
            v.check_outer(root, raw, report, 'work', path)
            mutations = (
                lambda x: x.update(exit_code=-1, failure='TimeoutExpired'),
                lambda x: x.update(end_monotonic_ns=100000100),
                lambda x: x.update(scope='solver kernel only'),
                lambda x: x.update(raw_sha256='0'*64),
                lambda x: x.update(source_gate_pass=True),
            )
            for mutate in mutations:
                changed = copy.deepcopy(receipt)
                mutate(changed)
                path.write_text(json.dumps(changed))
                with self.assertRaises(ValueError):
                    v.check_outer(root, raw, report, 'work', path)

    def cost_pairs(self, work=80, mutate=None):
        with tempfile.TemporaryDirectory() as temporary:
            root, receipts, pairs, start = Path(temporary), {}, [], 100
            for i, modes in enumerate((('full', 'work'), ('work', 'full'), ('full', 'work'))):
                pair = []
                for j, mode in enumerate(modes):
                    duration = 100 if mode == 'full' else work
                    raw, receipt = root/f'raw{i}{j}', root/f'receipt{i}{j}'
                    pair.append(dict(mode=mode, raw=str(raw), receipt=str(receipt)))
                    receipts[receipt] = dict(start_monotonic_ns=start, end_monotonic_ns=start+duration,
                                            outer_wall_ns=duration)
                    start += duration
                pairs.append(pair)
            if mutate:
                mutate(pairs)
            path = root/'pairs.json'
            path.write_text(json.dumps(dict(pairs=pairs)))
            with patch.object(v, 'check_raw', return_value={'pass_math': True}), \
                    patch.object(v, 'check_outer', side_effect=lambda run, raw, report, mode, path: receipts[path]):
                return v.check_cost_pairs(root, path, [], [], {'pass_math': True}, {'end_monotonic_ns': 100})

    def test_all_three_fixed_pairs_must_individually_meet_exact_eighty_percent(self):
        self.assertTrue(self.cost_pairs()['pass_cost'])
        self.assertFalse(self.cost_pairs(81)['pass_cost'])
        self.assertEqual(len(self.cost_pairs()['pairs']), 3)

    def test_pair_order_and_reused_cold_sample_rejected(self):
        for mutate in (lambda pairs: pairs[1].reverse(),
                       lambda pairs: pairs[2][1].update(raw=pairs[0][1]['raw'])):
            with self.assertRaises(ValueError):
                self.cost_pairs(mutate=mutate)


if __name__ == '__main__':
    unittest.main()
