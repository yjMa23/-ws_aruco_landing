import copy,unittest
import mpmath as mp
import numpy as np
from lifted_enclosure import solve
from state_rotation_enclosure import angle_noise,predict
from verify_state_rotation_enclosure import expected_noise,verify_refinements,verify_nominal


class IndependentStateRotationTest(unittest.TestCase):
    def data(self):
        times=np.linspace(0.,1.,8).tolist();values=[.03*np.sin(.7*t)for t in times]
        job=dict(times=times,values=[values]*5,noise=[.01]*5,origin=1.)
        channels=[solve(times,values,.01,i,1.,max_depth=1)for i in range(5)]
        return job,channels,predict(job,channels)
    def test_independent_cube_support_is_outward(self):
        for r,p in [(0.,0.),(.3,-.2),(-.3,.3)]:
            for actual,expected in zip(angle_noise(r,p),expected_noise(r,p)):
                self.assertGreaterEqual(mp.mpf(actual),expected)
                self.assertLess(mp.mpf(actual)-expected,mp.mpf('1e-12'))
    def test_full_rhs_and_nominal_replay(self):
        job,parents,result=self.data()
        for old,new in zip(parents,result['channels']):
            verify_refinements(job,old,new,result['epsilons']);verify_nominal(old,new,1.)
    def test_missing_frequency_leaf_or_tightened_bound_rejected(self):
        job,parents,result=self.data();new=result['channels'][3]
        bad=copy.deepcopy(new);bad['refinements'].pop()
        with self.assertRaises(AssertionError):verify_refinements(job,parents[3],bad,result['epsilons'])
        for record in new['refinements']:
            if record['kind']=='UPDATED_LEAF':
                record['support'][0]['upper']-=.001;break
        with self.assertRaises(AssertionError):verify_refinements(job,parents[3],new,result['epsilons'])


if __name__=='__main__':unittest.main()
