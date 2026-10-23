import copy,unittest
from fractions import Fraction as F
import numpy as np
from bounded_harmonic import BOUNDS,PAD,basis,bound
from lifted_enclosure import geometry,lifted_basis,matrix,remainder
from coefficient_contraction import coefficient_caps,contract_channel,tightened_matrix


class CoefficientContractionTest(unittest.TestCase):
    def test_four_coefficient_certificates_on_exact_box(self):
        a=np.r_[np.eye(6),-np.eye(6)];b=np.array([1.,1.,.02,.03,.1,.1]*2)
        result=coefficient_caps(a,b,[2.]*6)
        self.assertEqual(result['kind'],'COEFFICIENT_BOUNDS')
        self.assertLessEqual(result['caps'][0],.020000001);self.assertLessEqual(result['caps'][1],.030000001)
        for index,proof in zip([2,3],result['coefficient_support']):
            objective=np.eye(6)[index]
            self.assertGreaterEqual(F(proof['upper']),bound(a,b,[2.]*6,proof['dual'][1],objective))
            self.assertLessEqual(F(proof['lower']),-bound(a,b,[2.]*6,proof['dual'][0],-objective))
    def test_empty_model_requires_positive_exact_phase(self):
        a=np.array([[1.,0,0,0,0,0],[-1.,0,0,0,0,0]])
        result=coefficient_caps(a,np.array([-.1,-.1]),[1.]*6)
        self.assertEqual(result['kind'],'EXACT_CONTRACTION_PRUNED');self.assertGreater(result['phase']['lower'],1e-10)
    def test_true_product_and_remainder_remain_inside(self):
        times=np.linspace(-2.,2.,13);interval=(.69,.71);w,delta=geometry(interval)
        for frequency in [.69,.7,.71]:
            c,d=.02,-.03;values=[float(basis(t,frequency)@[.1,.01,c,d])for t in times]
            a,b,box=matrix(times,values,.01,0.,interval,2)
            new_b,new_box,amplitude=tightened_matrix(b,box,times,delta,1.,[.021,.031])
            true=np.array([.1,.01,c,d,c*(frequency-w),d*(frequency-w)])
            self.assertTrue(np.all(np.abs(true)<=new_box));self.assertTrue(np.all(a@true<=new_b))
            self.assertLess(amplitude,.04);self.assertTrue(np.all(new_b<=b));self.assertTrue(np.all(np.array(new_box)<=box))
            for t in [-3.,0.,3.]:
                for derivative in range(3):
                    exact=float(basis(t,frequency,derivative)@true[:4]);lifted=float(lifted_basis(t,w,derivative)@true)
                    self.assertLessEqual(abs(exact-lifted),float(remainder(F(t),delta,amplitude,derivative))+PAD)
    def test_linear_channel_preserved_without_lp(self):
        parent=dict(channel=0,complete=True,lower=[[0]*3]*3,upper=[[1]*3]*3)
        snapshot=copy.deepcopy(parent);self.assertEqual(contract_channel({},parent,parent,[]),parent);self.assertEqual(parent,snapshot)


if __name__=='__main__':unittest.main()
