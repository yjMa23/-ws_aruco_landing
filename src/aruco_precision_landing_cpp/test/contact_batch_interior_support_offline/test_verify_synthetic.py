"""Small exact-math reader rejection tests, independent of the C++ solver."""
from fractions import Fraction as F
import unittest
import verify_synthetic as v


class ReaderBoundaries(unittest.TestCase):
    def test_fraction_inside_and_outside(self):
        v.inside(F(1,3),[0.,1.])
        with self.assertRaises(ValueError):v.inside(F(2),[0.,1.])

    def test_nonfinite_boolean_and_bad_interval_refused(self):
        for x in(float('nan'),float('inf'),True):
            with self.assertRaises(ValueError):v.number(x)
        for x in([], [1.], [1.,0.]):
            with self.assertRaises(ValueError):v.inside(F(0),x)

    def test_complete_box_rows(self):
        p,qs=v.expected(1);rows,b=v.problem(dict(problem=p));self.assertEqual((len(rows),len(b),len(qs)),(28,28,14))
        self.assertEqual(rows[-1][-1],-1)

    def test_original_point_all_rows_and_box(self):
        p,_=v.expected(0);rows,b=v.problem(dict(problem=p));v.strict_point(rows,b,[0.,0.])
        for point in([.6,0.],[0.], [True,0.]):
            with self.assertRaises(ValueError):v.strict_point(rows,b,point)

    def proof(self):
        return dict(weights=[1.,0.],B=[.5,.5],C=[[1.,1.],[0.,0.]])

    def test_exact_certificate_sums(self):
        w,b,c=v.sums([[F(1),F(0)],[-F(1),F(0)]],[F(1,2),F(1,2)],self.proof())
        self.assertEqual((w,b,c),([1,0],F(1,2),[1,0]))

    def test_negative_weight_not_clipped(self):
        p=self.proof();p['weights'][1]=-1e-300
        with self.assertRaises(ValueError):v.sums([[F(1),F(0)],[-F(1),F(0)]],[F(1,2)]*2,p)

    def test_truncated_or_false_residual_refused(self):
        for field,value in(('weights',[1.]),('B',[0.,0.]),('C',[[0.,0.],[0.,0.]])):
            p=self.proof();p[field]=value
            with self.assertRaises(ValueError):v.sums([[F(1),F(0)],[-F(1),F(0)]],[F(1,2)]*2,p)

    def test_stream_coverage_rejected(self):
        for data in([], [{}]*8,[{}]*10):
            with self.assertRaises(ValueError):v.verify(data)

    def test_original_analytic_models_stay_fixed(self):
        p,q=v.expected(5);self.assertEqual(q,[[1.,-1.]]);self.assertEqual(p['b'],[.5e6,.5e-6,.5e6,.5e-6])
        self.assertEqual(v.expected(4)[0]['b'][1],-.75)


if __name__=='__main__':unittest.main()
