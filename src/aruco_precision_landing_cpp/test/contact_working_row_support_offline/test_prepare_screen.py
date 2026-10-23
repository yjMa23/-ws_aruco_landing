"""Small input/provenance checks; no solver or historical replay."""
import copy
import tempfile
import unittest
from pathlib import Path

import prepare_screen as p


def fixture(harmonic=False):
    n, m, initial = (7, 384, 214) if harmonic else (2, 346, 186)
    problem = dict(columns=n, a=[0.]*(m*n), b=[1.]*m)
    model = dict(index=0, key=[0, 0, 0, 0], frame_id=193, rhs_revision=2 if harmonic else 0,
                 spec=dict(harmonic=harmonic), interval=[.1, .2] if harmonic else None,
                 initial_rows=initial, initial_samples=93, samples=171, problem=problem,
                 matrix_sha256=p.matrix_sha(problem))
    event = dict(record='current_query_proof', episode=0, axis=0, axis_generation=0, leaf=0,
                 query_time=1009.65, time=1009.65, observed_clock=1009.65,
                 supports=[dict(derivative=d, sign=s, tau=0., rows=[30+d],
                                weights=[999.], bound=-999., primal=[999.], backend=dict(dual=[999.]))
                           for d in range(3) for s in (-1, 1)])
    event.update({k: model[k] for k in ('frame_id', 'rhs_revision', 'spec', 'interval',
                                      'initial_rows', 'initial_samples', 'samples')})
    return model, event


class PrepareTests(unittest.TestCase):
    def test_trim_never_copies_old_numerical_fields(self):
        model, event = fixture()
        out = p.current_rows(event, model, 0)
        self.assertEqual(set(out['supports'][0]), {'derivative', 'sign', 'tau', 'rows'})
        self.assertNotIn('backend', p.compact(out))
        self.assertNotIn('weights', p.compact(out))
        self.assertNotIn('bound', p.compact(out))
        self.assertNotIn('primal', p.compact(out))

    def test_exact_base_plus_current_no_coefficient_lift(self):
        for harmonic in (False, True):
            model, event = fixture(harmonic)
            prov = p.current_rows(event, model, 0)
            rows, base, current = p.seed(model, prov)
            expected = list(range(12))+list(range(198, 228))+[382, 383] if harmonic else list(range(186, 190))+[344, 345]
            self.assertEqual(base, expected)
            self.assertEqual(current, [30, 31, 32])
            self.assertEqual(rows, sorted(set(expected+[30, 31, 32])))
            self.assertNotIn(99, rows)

    def test_reject_wrong_version_clock_coverage_and_rows(self):
        model, original = fixture()
        cases = []
        event = copy.deepcopy(original); event['rhs_revision'] += 1; cases.append(event)
        event = copy.deepcopy(original); event['query_time'] -= .05; cases.append(event)
        event = copy.deepcopy(original); event['supports'].pop(); cases.append(event)
        event = copy.deepcopy(original); event['supports'][0]['tau'] = .16; cases.append(event)
        for rows in ([3, 3], [-1], [346], [3.1], [True]):
            event = copy.deepcopy(original); event['supports'][0]['rows'] = rows; cases.append(event)
        for event in cases:
            with self.subTest(event=event), self.assertRaises(ValueError):
                p.current_rows(event, model, 0)

    def test_nonfinite_matrix_json_and_fractional_column_reject(self):
        model, _ = fixture()
        for value in (float('nan'), float('inf'), True):
            problem = copy.deepcopy(model['problem']); problem['a'][0] = value
            with self.assertRaises(ValueError):
                p.matrix_sha(problem)
        problem = copy.deepcopy(model['problem']); problem['columns'] = 2.1
        with self.assertRaises(ValueError):
            p.matrix_sha(problem)
        with self.assertRaises(ValueError):
            p.decode('{"tau":NaN}')

    def test_gap_selection_exact_and_key_tie(self):
        models = {i: dict(index=i, key=[0, i % 6, 0, i]) for i in range(12)}
        proofs = [dict(id=i, context=dict(tau=.15, derivative=0, sign=1, tau_index=0, leaf=0, axis=0)) for i in range(1100)]
        for i in range(12):
            proofs[i].update(context=dict(tau=.16, derivative=0, sign=1, tau_index=1, leaf=i, axis=i % 6),
                             gap_exact='1/10' if i == 6 else '1/20')
        report = dict(pass_math=True, queries=1100, support_proofs=proofs)
        self.assertEqual(p.select(report, models), [(6, 6), (1, 1), (2, 2), (3, 3), (4, 4), (5, 5)])
        proofs[5]['id'] = 4
        with self.assertRaises(ValueError):
            p.select(report, models)

    def test_output_exclusive_fsync_reopen(self):
        with tempfile.TemporaryDirectory() as name:
            path = Path(name)/'request.jsonl'
            result = p.write(path, '{}\n')
            self.assertEqual(path.read_bytes(), b'{}\n')
            self.assertEqual(result['sha256'], p.sha(path))
            with self.assertRaises(FileExistsError):
                p.write(path, 'changed')
            self.assertEqual(path.read_bytes(), b'{}\n')


if __name__ == '__main__':
    unittest.main()
