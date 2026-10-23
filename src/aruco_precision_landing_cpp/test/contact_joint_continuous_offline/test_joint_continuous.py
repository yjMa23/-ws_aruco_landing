import copy,math,unittest
from unittest.mock import patch
from fractions import Fraction as F
import numpy as np
from scipy.spatial.transform import Rotation
from joint_continuous import I,PAD,caps,coefficient_intervals,nominal_interval,predict,validate


def fixture():
    curve={'reference':1000.,'offset':0.,'frequency':0.,'harmonic':False,'coefficients':[0.,0.,0.,0.]};axis={'curve':curve,'lower':np.full((3,3),-.0001).tolist(),'upper':np.full((3,3),.0001).tolist(),'retained':[{'parent_leaf':0,'interval':None,'cap':0.}]};return {'qualified_compact_input':True,'origin':1001.,'axes':[copy.deepcopy(axis)for _ in range(6)]}

class Continuous(unittest.TestCase):
    def test_closed_cells_short_extrapolation_and_no_LP(self):
        with patch('bounded_harmonic.linprog',side_effect=AssertionError('no LP')):
            result=predict(fixture())
        self.assertEqual(len(result['cells']),200);self.assertEqual(len(result['forecast']),201);self.assertEqual(result['cells'][0]['start'],0.);self.assertEqual(result['cells'][-1]['end'],1.);self.assertTrue(all(a['end']==b['start']for a,b in zip(result['cells'],result['cells'][1:])));self.assertTrue(all(x['ideal_cell_sufficient']for x in result['cells']));self.assertTrue(result['no_new_LP_solves'])

    def test_general_yaw_foot_coefficients_against_rotation_derivative(self):
        angles=np.array([.7,.13,-.19]);x,y=.125,-.132;normal,coeff=coefficient_intervals([I(v)for v in angles],x,y);l=np.diag([1.,-1.,-1.]);r=l@Rotation.from_euler('ZXY',angles).as_matrix();np.testing.assert_allclose([float(z.midpoint())for z in normal],r[:,2],atol=1e-14)
        for j in range(3):
            step=np.eye(3)[j]*1e-6;left=l@Rotation.from_euler('ZXY',angles-step).as_matrix();right=l@Rotation.from_euler('ZXY',angles+step).as_matrix();expected=((right[:,2]-left[:,2])/(2e-6))@(r@np.array([x,y,.005]));self.assertAlmostEqual(float(coeff[j].midpoint()),expected,delta=1e-10)

    def test_exact_time_nominal_interval_and_caps(self):
        axis=fixture()['axes'][2];curve=axis['curve'];curve.update(reference=1000.05,offset=.3,frequency=1.2,harmonic=True,coefficients=[.1,-.2,.03,.04]);axis['retained']=[{'parent_leaf':0,'interval':[1.1,1.3],'cap':.08}];cap,amplitude=caps(axis);self.assertGreaterEqual(amplitude**2,F(.03)**2+F(.04)**2);self.assertGreaterEqual(cap[6],F(.08)*F(1.3)**6+amplitude*F(1.2)**6)
        values=nominal_interval(curve,1001.1,I(.2,.205))
        for tau in np.linspace(.2,.205,11):
            s=1001.1+tau-curve['reference'];truth=curve['offset']+.1-.2*s+.03*math.sin(1.2*s)+.04*(math.cos(1.2*s)-1);self.assertLessEqual(float(values[0].lo)-1e-12,truth);self.assertGreaterEqual(float(values[0].hi)+1e-12,truth)

    def test_invalid_input_and_parent_leaves_rejected(self):
        original=fixture()
        for action in [lambda x:x.update(qualified_compact_input=False),lambda x:x.update(origin=float('nan')),lambda x:x['axes'].pop(),lambda x:x['axes'][0]['lower'][0].__setitem__(0,float('nan')),lambda x:x['axes'][0]['upper'][0].__setitem__(0,-1.),lambda x:x['axes'][0]['retained'].append(copy.deepcopy(x['axes'][0]['retained'][0]))]:
            bad=copy.deepcopy(original);action(bad)
            with self.assertRaises(ValueError):validate(bad)

    def test_original_task_end_does_not_count_later_cells(self):
        data=fixture();data['origin']=1030.;result=predict(data);self.assertFalse(any(x['inside_original_task']or x['ideal_cell_sufficient']for x in result['cells']))


if __name__=='__main__':unittest.main()
