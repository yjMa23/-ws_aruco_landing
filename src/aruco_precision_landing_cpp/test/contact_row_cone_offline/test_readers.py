"""Synthetic rectangular cones, strict-point provenance and damaged proofs."""
from copy import deepcopy
from fractions import Fraction as F
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import prepare
from prepare import enclosing
from verify import verify
from wire import frames
from run import qualify, execute


def toy():
    models = [dict(id=i, axis=0, revision=0, problem=dict(columns=2, a=[s, 0., -s, 0.], b=[s*.25, s])) for i, s in enumerate((1., 2.))]
    a = [0.]*42
    for k in range(6):
        a[k*7+k] = 1.
    models.append(dict(id=2, axis=1, revision=0, problem=dict(columns=7, a=a, b=[.25]*6)))
    def q(leaf, values, point, weights):
        return dict(leaf=leaf, revision=0, q=values, constant_exact='0', constant_interval=[0., 0.], dual=weights,
                    point_exact=[str(F(x)) for x in point], point_interval=[[x, x] for x in point], oracle_admitted=True)
    groups = []
    for sign in (1., -1.):
        queries = []
        for i, scale in enumerate((1., 2.)):
            weights = [0.]*6; weights[0 if sign > 0 else 1] = 1./scale
            queries.append(q(i, [sign, 0.], [.25 if sign > 0 else -1., .375], weights))
        groups.append(dict(axis=0, cohort='current_control', context=[0, sign], members=[0, 1], queries=queries))
    weights = [1.]*6+[0.]*14; point = [.25]*6+[.375]
    groups.append(dict(axis=1, cohort='current_control', context=[1, 0], members=[2], queries=[q(2, [1.]*6+[0.], point, weights)]))
    groups.append(dict(axis=1, cohort='state_screen', context=[1, 1], members=[2], queries=[q(2, [2.]+[1.]*5+[0.], point, [2.]+[1.]*5+[0.]*14)]))
    weights = [1.]*6+[0.]*14; weights[18] = 1.
    groups.append(dict(axis=1, cohort='state_screen', context=[1, 2], members=[2], queries=[q(2, [1.]*7, [.25]*6+[1.], weights)]))
    return dict(generation=1, observed=1., now=1., deadline=1.05, models=models, groups=groups)


class Reader(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(); cls.path = Path(cls.temp.name)/'input.json'; cls.data = toy(); cls.path.write_text(json.dumps(cls.data))
        cls.raw = subprocess.run([os.environ['ROW_CONE_PROBE'], str(cls.path)], capture_output=True, check=True).stdout
        cls.records = frames(cls.raw); cls.result = verify(cls.data, cls.records)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def reject(self, mutate):
        data, records = deepcopy(self.data), deepcopy(self.records); mutate(data, records)
        with self.assertRaises((ValueError, IndexError, KeyError)):
            verify(data, records)

    def test_rectangular_and_parameter_adaptation(self):
        self.assertTrue(self.result['pass_math']); self.assertTrue(any(x['columns'] == 7 and x['rows'] == x['exact_rank'] == 6 for x in self.result['ranks']))
        self.assertEqual(self.records[3]['visits'], [])

    def test_missing_cohort_leaf(self):
        self.reject(lambda d, r: r[0]['proofs'].pop())

    def test_duplicate_proof(self):
        self.reject(lambda d, r: r[0]['proofs'].append(r[0]['proofs'][0]))

    def test_negative_weight(self):
        self.reject(lambda d, r: r[0]['proofs'][0]['weights'].__setitem__(0, -.1))

    def test_wide_residual_requires_compensation(self):
        self.reject(lambda d, r: r[0]['proofs'][0]['residual'].__setitem__(0, [-10., 10.]))

    def test_q_not_replaced(self):
        self.reject(lambda d, r: d['groups'][0]['queries'][0]['q'].__setitem__(0, 2.))

    def test_source_type(self):
        self.reject(lambda d, r: r[0]['families_added'][0].update(source_group=False))
        self.reject(lambda d, r: r[0].update(id=False))

    def test_revision_boolean(self):
        self.reject(lambda d, r: d['models'][0].update(revision=False))

    def test_unvisited_point(self):
        self.reject(lambda d, r: r[0].update(lower_group=99))

    def test_invalid_strict_point(self):
        self.reject(lambda d, r: d['groups'][0]['queries'][0]['point_exact'].__setitem__(0, '2'))

    def test_point_interval_not_a_new_feasible_state(self):
        self.reject(lambda d, r: r[0]['visits'][0]['point_interval'].__setitem__(0, [2., 2.]))

    def test_bad_family_index(self):
        self.reject(lambda d, r: r[3]['proofs'][0].update(family=999))

    def test_truncated_wire(self):
        with self.assertRaises(ValueError):
            frames(self.raw[:-1])

    def test_enclosure_exact_or_neighbor(self):
        self.assertEqual(enclosing(F(1, 4)), [.25, .25])
        a, b = enclosing(F(1, 3)); self.assertLessEqual(F(a), F(1, 3)); self.assertGreaterEqual(F(b), F(1, 3))

    def test_original_screen_summary_is_preserved(self):
        cases = [dict(record='joint_case', id=i, model_index=m, queries=[None]*20) for i, m in enumerate((0, 1, 78, 96, 107, 268))]
        summary = dict(record='battery_preparation_summary', cases=6, queries=120, phase_cases=0)
        parsed, footer = prepare.screen_records(cases+[summary])
        self.assertEqual(parsed, cases); self.assertEqual(footer, summary)

    def test_complete_qualification_gates(self):
        data = dict(pass_math=True, models=275, groups=132, obligations=670, visits=100, math_ms=20.)
        self.assertTrue(qualify(data, 0, 400., True)['pass_screen'])
        self.assertFalse(qualify(data, 1, 400., True)['pass_screen'])
        self.assertFalse(qualify(data, 0, 451., True)['pass_screen'])
        self.assertFalse(qualify(data, 0, 400., False)['pass_screen'])
        self.assertFalse(qualify(dict(data, math_ms=26.), 0, 400., True)['pass_screen'])
        self.assertFalse(qualify(dict(data, visits=135), 0, 400., True)['pass_screen'])

    def test_timeout_keeps_partial_output(self):
        import sys
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp); script = folder/'slow.py'; script.write_text('import sys,time\nsys.stdout.buffer.write(b"prefix");sys.stdout.flush()\ntime.sleep(3)\n')
            code, elapsed = execute(sys.executable, script, folder, timeout=.2)
            self.assertEqual(code, 124); self.assertGreaterEqual(elapsed, 200.); self.assertEqual((folder/'stdout.cbor').read_bytes(), b'prefix')


if __name__ == '__main__':
    unittest.main()
