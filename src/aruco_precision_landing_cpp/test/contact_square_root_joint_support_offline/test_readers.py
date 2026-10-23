"""Adversarial checks of independent full-model certificates; no native replay."""
import copy
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
import unittest
import verify_synthetic as s
import verify_newton as n


class ReaderTests(unittest.TestCase):
    def setUp(self):
        raw=lzma.decompress((Path(__file__).parent/'fixtures/synthetic.jsonl.xz').read_bytes())
        self.records=[json.loads(line)for line in raw.splitlines()]

    def reject(self,mutate):
        records=copy.deepcopy(self.records);mutate(records)
        with self.assertRaises(ValueError):s.verify(records)

    def test_frozen_synthetic(self):
        r=s.verify(self.records);self.assertTrue(r['pass_synthetic_math']);self.assertEqual(r['synthetic_linear_steps'],4)

    def test_negative_multiplier_rejected(self):
        self.reject(lambda r:r[0]['supports'][0]['weights'].__setitem__(0,-1e-30))

    def test_missing_constraint_rejected(self):
        self.reject(lambda r:r[0]['problem']['b'].pop())

    def test_upper_or_residual_tamper_rejected(self):
        self.reject(lambda r:r[0]['supports'][0].__setitem__('U',[0.,0.]))
        self.reject(lambda r:r[0]['supports'][0].__setitem__('C',[[0.,0.]]*2))

    def test_mixed_point_infeasible_rejected(self):
        self.reject(lambda r:r[8]['witness'].__setitem__('tau',0.))
        self.reject(lambda r:r[8]['witness'].__setitem__('center',[.6,0.]))
        self.reject(lambda r:r[8]['witness'].__setitem__('tau',-1e-16))

    def test_lower_interval_tamper_rejected(self):
        self.reject(lambda r:r[8]['witness'].__setitem__('value',[.6,.6]))

    def test_numeric_or_nonempty_bypass_rejected(self):
        self.reject(lambda r:r[13]['witness'].__setitem__('valid',True))
        self.reject(lambda r:r[12]['witness'].__setitem__('valid',True))
        self.reject(lambda r:r[0]['supports'][0].__setitem__('numeric_gate',False))

    def test_identity_and_scope_rejected(self):
        self.reject(lambda r:r[0].__setitem__('revision',2))
        self.reject(lambda r:r[8].__setitem__('source_gate_pass',True))
        self.reject(lambda r:r.pop())

    def test_newton_bad_direction_fails_frozen_error(self):
        r=self.records[14];g=[[F(x)for x in r['G'][2*i:2*i+2]]for i in range(4)]
        vectors=[list(map(F,r[k]))for k in('s','w','rp','rd','rc','dx','ds','dw')]
        self.assertTrue(n.check(g,*vectors)['pass_newton']);vectors[5][0]+=F(1,100)
        self.assertFalse(n.check(g,*vectors)['pass_newton'])

    def test_newton_state_number_and_shape_rejected(self):
        with self.assertRaises(ValueError):n.number(float('nan'))
        with self.assertRaises(ValueError):n.number(True)
        with self.assertRaises(ValueError):n.vector([0.],2)
        with self.assertRaises(ValueError):n.matrix(dict(rows=2,columns=2,values=[0.]*4),3,2)
        with self.assertRaises(ValueError):n.check([[F(1)]],[F(0)],[F(1)],[F(0)],[F(0)],[F(0)],[F(0)],[F(0)],[F(0)])

    def test_huge_fraction_hex_has_no_decimal_conversion(self):
        report=n.rational(F(2**16000+1,2**16001));self.assertTrue(report['numerator_hex'].startswith('0x'));json.dumps(report)


if __name__=='__main__':unittest.main()
