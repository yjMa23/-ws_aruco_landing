import copy,math,unittest
from fractions import Fraction as F
import numpy as np
from product_ball_obstruction import certificate,verify


class ProductBallObstructionTest(unittest.TestCase):
    def test_position_necessary_bound_and_static_counterexample(self):
        for p,r in [(.006,0.),(.004627119226897545,.004161224009447002)]:
            result=certificate(p,r);verify(result)
            self.assertEqual(result['status'],'CERTIFIED_PRODUCT_SET_EMPTY')
            self.assertGreater(F(result['exact_excess_lower']),0)
    def test_small_product_is_only_unresolved(self):
        result=certificate(.001,.001);verify(result);self.assertEqual(result['status'],'UNRESOLVED')
    def test_corrupt_certificate_and_invalid_inputs_rejected(self):
        result=certificate(.006,.01);result['exact_rational_width_lower']='0'
        with self.assertRaises(AssertionError):verify(result)
        for p,r in [(-1.,0.),(0.,float('nan'))]:
            with self.assertRaises(ValueError):certificate(p,r)
    def test_normal_cap_projection_bound_for_rigid_diagonal(self):
        theta=.03
        for polar in np.linspace(0.,math.pi,51):
            v=np.array([math.sin(polar),0.,math.cos(polar)])
            if v[2]<0:v=-v
            alpha=math.acos(min(1.,max(-1.,v[2])))
            if alpha<=theta:normal=v
            else:normal=np.array([math.copysign(math.sin(theta),v[0]),0.,math.cos(theta)])
            self.assertGreaterEqual(abs(normal@v)+1e-14,math.sin(theta))


if __name__=='__main__':unittest.main()
