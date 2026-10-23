import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
from fractions import Fraction as F
from realizability import I,curve,exact_observation,inequalities,inspect,mix_witness,noise_check,parameters,residuals


class Realizability(unittest.TestCase):
    def test_nonfinite_optimizer_proposal_is_retained_as_failure(self):
        from retained_halfspace import specification
        history={'times':[1000.,1000.1,1000.2,1000.3],'values':[0.]*4,'errors':[.026]*4};spec=specification(history,2,(1.,1.4));spec['interval']=[1.,1.4]
        with patch('realizability.lp',side_effect=[SimpleNamespace(x=np.full(7,np.nan)),SimpleNamespace(x=np.zeros(8),fun=0.)]):
            result=inspect(history,spec,{'origin':1000.3},[],1.)
        self.assertEqual(result['status'],'INVALID_NUMERIC_PROPOSAL');self.assertIn('nan',result['proposal_repr'])

    def test_exact_mixture_repairs_tiny_proposal_violation(self):
        a,b=inequalities([[1.],[-1.]],[1.,1.]);point,rho=mix_witness(a,b,[F(1)+F(1,10**12)],[F(0)]);self.assertTrue(0<rho<1);self.assertLess(max(residuals(a,b,point)),0)
        with self.assertRaises(ValueError):mix_witness(a,b,[F(2)],[F(1)])

    def test_nonlinear_product_and_circle_exact(self):
        spec={'scale':[1.,8.,1.,1.,.25,.25,.2],'frequency':1.,'radius':.2,'product_factor':.8,'offset':0.,'reference':1000.};job={'first_velocity':[0.,0.,0.],'first_body':[0.,0.,0.],'first_time':1000.};point=list(map(F,[0.,0.,.5,0.,.4,0.,1.]));_,rel=parameters(spec,point,job);self.assertEqual(rel['e_product_residual_normalized'],0);point[4]=F(0);_,rel=parameters(spec,point,job);self.assertNotEqual(rel['e_product_residual_normalized'],0)

    def test_first_available_coasting_exact(self):
        job={'first_body':[0.,0.,-5.],'first_velocity':[0.,0.,.3],'first_time':1000.05};row={'rel_pz':'5.','uav_pz':'-5.','time_s':'1000.05'};self.assertEqual(exact_observation(row,job),F(5.))

    def test_original_noise_cube_strict_and_violation(self):
        job={'first_body':[0.,0.,0.],'first_velocity':[0.,0.,0.],'first_time':1000.};rows=[{'rel_pz':'0','uav_pz':'0','time_s':str(1000.+i*.1)}for i in range(5)];values={k:F(0)for k in ['offset','a0','b','c','d']};values['omega']=F(1)
        self.assertEqual(noise_check(values,1000.,rows,job)['status'],'STRICT_NOISE_CONSISTENCY');values['a0']=F(.04);self.assertEqual(noise_check(values,1000.,rows,job)['status'],'CERTIFIED_NOISE_VIOLATION')
        interval=curve(values,1000.,F(1000.2));self.assertLessEqual(float(interval.lo),.04);self.assertGreaterEqual(float(interval.hi),.04)
        values['a0']=F(float((I(3.).root()*I(.015)).midpoint()));self.assertEqual(noise_check(values,1000.,rows,job)['status'],'ROUNDING_UNRESOLVED')


if __name__=='__main__':unittest.main()
