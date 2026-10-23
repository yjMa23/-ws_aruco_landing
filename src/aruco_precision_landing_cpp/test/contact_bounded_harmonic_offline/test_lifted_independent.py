"""The independent reader must reject tighter bounds and incomplete frequency cover."""
import copy,unittest
import numpy as np
from lifted_enclosure import solve
from verify_lifted_enclosure import verify_channel


class IndependentLiftedTest(unittest.TestCase):
    def setUp(self):
        times=np.linspace(0.,1.,8).tolist();values=[.03*np.sin(.7*t)for t in times]
        self.job=dict(times=times,values=[values]*5,noise=[.01]*5,origin=1.)
    def test_exact_pruned_channel(self):
        values=[2000.]*8;job=copy.deepcopy(self.job);job['values'][2]=values
        result=solve(job['times'],values,.01,2,1.)
        verify_channel(job,result)
        result['nodes'][0]['lower']+=1000.
        with self.assertRaises(AssertionError):verify_channel(job,result)
    def test_valid_full_cover_and_tightened_support_rejected(self):
        job=copy.deepcopy(self.job);job['noise'][2]=100.
        result=solve(job['times'],job['values'][2],100.,2,1.)
        verify_channel(job,result)
        result['nodes'][result['leaves'][0]]['support'][0]['upper']-=.01
        with self.assertRaises(AssertionError):verify_channel(job,result)
    def test_missing_branch_and_changed_frequency_radius_rejected(self):
        job=copy.deepcopy(self.job);job['noise'][2]=100.
        result=solve(job['times'],job['values'][2],100.,2,1.)
        bad=copy.deepcopy(result);bad['nodes'].pop()
        with self.assertRaises(AssertionError):verify_channel(job,bad)
        result['nodes'][0]['radius']*=.5
        with self.assertRaises(AssertionError):verify_channel(job,result)


if __name__=='__main__':unittest.main()
