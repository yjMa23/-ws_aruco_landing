"""Synthetic independent checks and adversarial proof/clock/wire mutations."""
from copy import deepcopy
from fractions import Fraction as F
import json
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from verify_union import verify
from wire import frames, decode
from run_screen import qualify, execute


def enclosure(value):
    import math
    x = float(value)
    return [math.nextafter(x, -math.inf), math.nextafter(x, math.inf)]


def toy():
    models, groups = [], []
    for axis, n in ((0, 2), (1, 7)):
        for j in range(3):
            rows, rhs = [], []
            for k in range(n):
                for sign in (1, -1):
                    rows.extend([float(sign if i == k else 0) for i in range(n)]); rhs.append(1.)
            m = dict(id=len(models), axis=axis, revision=0, problem=dict(columns=n, a=rows, b=rhs),
                     q0=[1.]+[.125]*(n-1), scale=[1.]*n, shift=.25*j, frequency=.2)
            models.append(m)
        for sign in (1, -1):
            queries = []
            for m in models[-3:]:
                q = [sign*x for x in m['q0']]; w = []
                for x in q:
                    w.extend([max(x, 0), max(-x, 0)])
                low = sum(map(F, map(abs, q)), F(0))
                queries.append(dict(leaf=m['id'], revision=m['revision'], q=q, dual=w+[0.]*(2*n),
                                    point_exact=[str(sign)]*n, constant_exact='0', constant_interval=[0., 0.],
                                    lower_interval=enclosure(low)))
            groups.append(dict(axis=axis, context=[axis, 0, 0, sign, 0], queries=queries))
    return dict(generation=1, observed=1., now=1., deadline=1.05, models=models, groups=groups)


class Readers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        binary = Path(os.environ['UNION_PROBE']).resolve()
        cls.folder = tempfile.TemporaryDirectory(); path = Path(cls.folder.name)/'toy.json'
        cls.data = toy(); path.write_text(json.dumps(cls.data))
        cls.raw = subprocess.run([str(binary), str(path)], capture_output=True, check=True).stdout
        cls.records = frames(cls.raw)
        cls.result = verify(cls.data, cls.records)

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def reject(self, mutate):
        data, records = deepcopy(self.data), deepcopy(self.records)
        mutate(data, records)
        with self.assertRaises((ValueError, KeyError, IndexError, ZeroDivisionError)):
            verify(data, records)

    def test_complete_exact_proof(self):
        self.assertTrue(self.result['pass_math']); self.assertTrue(self.result['pass_tightness'])

    def test_missing_frontier(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'group')['frontier'].clear())

    def test_duplicate_frontier(self):
        def mutate(d, r):
            a = next(x for x in r if x['record'] == 'group')['frontier']; a.append(a[0])
        self.reject(mutate)

    def test_parent_is_not_lower(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'visit').update(lower=100.))

    def test_negative_weight(self):
        self.reject(lambda d, r: d['groups'][0]['queries'][0]['dual'].__setitem__(0, -.1))

    def test_matrix_enclosure(self):
        def mutate(d, r):
            a = next(x for x in r if x['record'] == 'bound' and x['kind'] == 'block')['rows'][0]
            a['coefficients'][0] = [100., 100.]
        self.reject(mutate)

    def test_missing_nonzero_row(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'bound' and x['kind'] == 'block')['rows'].pop())

    def test_underestimated_direction_spread(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'bound' and x['kind'] == 'block').update(constant=-100.))

    def test_underestimated_rhs(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'bound' and x['kind'] == 'block')['rows'][0].update(rhs=-100.))

    def test_inverse_algebra(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'leaf')['inverse'][0].__setitem__(0, [0., 0.]))

    def test_original_box_proof(self):
        self.reject(lambda d, r: next(x for x in r if x['record'] == 'leaf')['original']['box'].__setitem__(0, [0., 0.]))

    def test_revision_type_and_identity(self):
        self.reject(lambda d, r: d['models'][0].update(revision=False))
        self.reject(lambda d, r: d['groups'][0]['queries'][0].update(revision=2))

    def test_missing_group_leaf(self):
        self.reject(lambda d, r: d['groups'][0]['queries'].pop())

    def test_stale_clock(self):
        self.reject(lambda d, r: d.update(now=1.1))

    def test_truncated_and_nonfinite_wire(self):
        with self.assertRaises(ValueError):
            frames(self.raw[:-1])
        with self.assertRaises(ValueError):
            decode(b'\xfb'+struct.pack('>d', float('nan')))

    def test_equal_cannot_be_pruned(self):
        def mutate(d, r):
            g = next(x for x in r if x['record'] == 'group')
            g['lower'] = g['upper']; g['frontier'][0]['pruned'] = True
        self.reject(mutate)

    def test_conditional_cost_and_process_gate(self):
        report = dict(pass_math=True, pass_tightness=True, models=275, groups=12, obligations=550, visits=100, pass_reduction=True)
        self.assertTrue(qualify(report, 0, 400., True)['pass_screen'])
        self.assertFalse(qualify(report, 1, 400., True)['pass_screen'])
        self.assertFalse(qualify(report, 0, 400., False)['pass_screen'])
        self.assertFalse(qualify(report, 0, 451., True)['pass_screen'])

    def test_all_original_unitbox_multipliers_retained(self):
        m = self.data['models'][0]; n = m['problem']['columns']; w = self.data['groups'][0]['queries'][0]['dual']
        self.assertEqual(len(w), len(m['problem']['b'])+2*n)
        self.assertEqual(w[-2*n:], [0.]*(2*n))

    def test_process_timeout_retains_partial_output(self):
        import sys
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp); script = folder/'slow.py'
            script.write_text('import sys,time\nsys.stdout.buffer.write(b"partial");sys.stdout.flush()\ntime.sleep(3)\n')
            code, elapsed = execute(sys.executable, script, folder, timeout=.2)
            self.assertEqual(code, 124); self.assertGreaterEqual(elapsed, 200.)
            self.assertEqual((folder/'stdout.cbor').read_bytes(), b'partial')


if __name__ == '__main__':
    unittest.main()
