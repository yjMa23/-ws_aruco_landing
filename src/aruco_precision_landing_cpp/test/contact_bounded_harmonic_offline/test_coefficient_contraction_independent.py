import copy,unittest
import numpy as np
from lifted_enclosure import solve
from state_rotation_enclosure import predict as parent_predict
from coefficient_contraction import predict
from verify_coefficient_contraction import verify_channel


class IndependentContractionTest(unittest.TestCase):
    def data(self):
        times=np.linspace(0.,1.,8).tolist();values=[.03*np.sin(.7*t)for t in times]
        job=dict(times=times,values=[values]*5,noise=[.01]*5,origin=1.)
        bases=[solve(times,values,.01,i,1.,max_depth=1)for i in range(5)]
        parent=parent_predict(job,bases);result=predict(job,bases,parent['channels'],parent['epsilons'])
        self.assertTrue(result['complete']);return job,bases,parent,result
    def test_all_channels_independently_verify(self):
        job,bases,parent,result=self.data()
        for base,previous,child in zip(bases,parent['channels'],result['channels']):verify_channel(job,base,previous,child,parent['epsilons'],{})
    def test_missing_frequency_leaf_rejected(self):
        job,bases,parent,result=self.data();child=copy.deepcopy(result['channels'][2]);child['refinements'].pop()
        with self.assertRaises(AssertionError):verify_channel(job,bases[2],parent['channels'][2],child,parent['epsilons'],{})
    def test_forged_coefficient_cap_and_support_rejected(self):
        job,bases,parent,result=self.data();original=result['channels'][2]
        child=copy.deepcopy(original);record=next(r for r in child['refinements']if r['kind']=='CONTRACTED_LEAF');record['caps'][0]*=.5
        with self.assertRaises(AssertionError):verify_channel(job,bases[2],parent['channels'][2],child,parent['epsilons'],{})
        child=copy.deepcopy(original);record=next(r for r in child['refinements']if r['kind']=='CONTRACTED_LEAF');record['support'][0]['upper']-=.001
        with self.assertRaises(AssertionError):verify_channel(job,bases[2],parent['channels'][2],child,parent['epsilons'],{})


if __name__=='__main__':unittest.main()
