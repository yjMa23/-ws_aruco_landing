"""Synthetic independent affine certificates and malicious proof mutations."""
from copy import deepcopy
from fractions import Fraction as F
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from verify_correlated import verify
from wire import frames
from run_screen import qualify, execute


def toy():
    models, groups = [], []
    for axis, n in ((0, 2), (1, 7)):
        for x in (0., 1.):
            a = [0.]*(2*n); a[0] = 1.; a[n] = -1.
            models.append(dict(id=len(models), axis=axis, revision=0, problem=dict(columns=n, a=a, b=[x, -x])))
        for sign in (-1, 1):
            queries = []
            for i in range(len(models)-2, len(models)):
                x = models[i]['problem']['b'][0]; c = F(1)-F(x); low = sign*F(x)+c; value = float(low)
                q = [float(sign)]+[0.]*(n-1); dual = [0.]*(2+2*n); dual[0 if sign > 0 else 1] = 1.
                queries.append(dict(leaf=i, revision=0, q=q, dual=dual, point_exact=[str(F(x))]+['0']*(n-1),
                                    constant_exact=str(c), constant_interval=[float(c), float(c)],
                                    lower_interval=[math.nextafter(value, -math.inf), math.nextafter(value, math.inf)]))
            groups.append(dict(axis=axis, context=[axis, 0, 0, sign, 0], queries=queries))
    return dict(generation=1, observed=1., now=1., deadline=1.05, models=models, groups=groups)


class Reader(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(); cls.path = Path(cls.temp.name)/'input.json'; cls.data = toy()
        cls.path.write_text(json.dumps(cls.data))
        cls.raw = subprocess.run([os.environ['CORRELATED_PROBE'], str(cls.path)], capture_output=True, check=True).stdout
        cls.records = frames(cls.raw); cls.result = verify(cls.data, cls.records)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def reject(self, mutate):
        data, records = deepcopy(self.data), deepcopy(self.records); mutate(data, records)
        with self.assertRaises((ValueError, KeyError, IndexError)):
            verify(data, records)

    def test_affine_complete(self):
        self.assertTrue(self.result['pass_math']); self.assertEqual(self.result['visits'], 4)
        self.assertLess(self.records[1]['upper'], 1.+1e-12)

    def test_missing_leaf(self):
        self.reject(lambda d, r: r[0]['proofs'].pop())

    def test_duplicate_leaf(self):
        self.reject(lambda d, r: r[0]['proofs'].append(r[0]['proofs'][0]))

    def test_negative_weight(self):
        self.reject(lambda d, r: r[0]['pools'][1]['weights'][0].__setitem__(1, -1.))

    def test_wrong_original_matrix(self):
        self.reject(lambda d, r: d['models'][0]['problem']['b'].__setitem__(0, -1.))

    def test_false_global_max(self):
        self.reject(lambda d, r: r[0].update(upper=0.))

    def test_wrong_constant(self):
        self.reject(lambda d, r: d['groups'][0]['queries'][0].update(constant_exact='2'))

    def test_wrong_residual(self):
        self.reject(lambda d, r: r[0]['proofs'][0]['residual'].__setitem__(0, [1., 1.]))

    def test_wide_residual_requires_matching_upper(self):
        self.reject(lambda d, r: r[0]['proofs'][0]['residual'].__setitem__(0, [-10., 10.]))

    def test_invalid_strict_point(self):
        self.reject(lambda d, r: d['groups'][0]['queries'][0]['point_exact'].__setitem__(0, '2'))

    def test_revision_boolean_rejected(self):
        self.reject(lambda d, r: d['models'][0].update(revision=False))

    def test_unvisited_oracle_rejected(self):
        self.reject(lambda d, r: r[0]['pools'][-1].update(source=1))
        self.reject(lambda d, r: r[0]['pools'][-1].update(source=False))

    def test_truncation_rejected(self):
        with self.assertRaises(ValueError):
            frames(self.raw[:-1])

    def test_stale_clock(self):
        self.reject(lambda d, r: d.update(now=1.1))

    def test_native_bad_input(self):
        with tempfile.TemporaryDirectory() as temp:
            p = Path(temp)/'bad.json'; data = toy(); data['groups'][0]['queries'][0]['dual'][0] = -1.; p.write_text(json.dumps(data))
            result = subprocess.run([os.environ['CORRELATED_PROBE'], str(p)], capture_output=True)
            self.assertEqual(result.returncode, 1); self.assertIn(b'CORRELATED_SUPPORT_INVALID', result.stderr)

    def test_all_qualification_gates(self):
        report = dict(pass_math=True, models=275, groups=12, obligations=550, visits=100, pass_reduction=True, math_ms=20.)
        self.assertTrue(qualify(report, 0, 400., True)['pass_screen'])
        self.assertFalse(qualify(report, 1, 400., True)['pass_screen'])
        self.assertFalse(qualify(report, 0, 451., True)['pass_screen'])
        self.assertFalse(qualify(report, 0, 400., False)['pass_screen'])
        self.assertFalse(qualify(dict(report, math_ms=26.), 0, 400., True)['pass_screen'])
        self.assertFalse(qualify(dict(report, visits=111), 0, 400., True)['pass_screen'])

    def test_process_timeout_retains_output(self):
        import sys
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp); path = folder/'slow.py'
            path.write_text('import sys,time\nsys.stdout.buffer.write(b"prefix");sys.stdout.flush()\ntime.sleep(3)\n')
            code, elapsed = execute(sys.executable, path, folder, timeout=.2)
            self.assertEqual(code, 124); self.assertGreaterEqual(elapsed, 200.)
            self.assertEqual((folder/'stdout.cbor').read_bytes(), b'prefix')


if __name__ == '__main__':
    unittest.main()
