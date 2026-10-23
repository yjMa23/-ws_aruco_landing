"""Mathematical containment checks independent of the development profiles."""
from fractions import Fraction as F
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
from scipy.optimize import linprog
from lifted_enclosure import EnclosureFailure, geometry, lifted_basis, lp, matrix, remainder, solve


class LiftedEnclosureTest(unittest.TestCase):
    def test_frequency_boundaries_and_all_time_derivatives(self):
        interval=(.7,.71);w,delta=geometry(interval);amplitude=.3
        for frequency in [interval[0],w,interval[1]]:
            c,d=.18,.24;difference=frequency-w
            coefficient=np.array([.1,.02,c,d,c*difference,d*difference])
            for s in [-15.,-.1,0.,2.,16.]:
                for j in range(3):
                    truth=(c*np.sin(frequency*s+j*np.pi/2)+d*np.cos(frequency*s+j*np.pi/2))*frequency**j
                    truth+=.1+.02*s if j==0 else .02 if j==1 else 0.
                    lifted=lifted_basis(s,w,j)@coefficient
                    self.assertLessEqual(abs(truth-lifted),float(remainder(s,delta,amplitude,j))+2e-14)

    def test_measurement_outer_polytope_contains_boundary_frequency(self):
        times=np.linspace(0.,4.,30).tolist();frequency=.71;reference=2.;c,d=.18,.24
        values=[.1+.02*(t-reference)+c*np.sin(frequency*(t-reference))+d*np.cos(frequency*(t-reference)) for t in times]
        a,b,box=matrix(times,values,.001,reference,(.7,.71),2);w,_=geometry((.7,.71))
        beta=[.1,.02,c,d,c*(frequency-w),d*(frequency-w)]
        self.assertLessEqual(max(a@beta-b),0.)
        self.assertTrue(all(abs(v)<=B for v,B in zip(beta,box)))

    def test_continuous_cover_and_true_future_inside(self):
        times=np.linspace(0.,1.,12).tolist();values=[.05*np.sin(.73*t+.2) for t in times]
        result=solve(times,values,.01,2,1.,max_depth=2)
        self.assertTrue(result['complete'])
        leaves=[result['nodes'][i]['interval'] for i in result['leaves']]
        self.assertEqual(leaves[0][0],.1);self.assertEqual(leaves[-1][1],3.)
        self.assertTrue(all(a[1]==b[0] for a,b in zip(leaves,leaves[1:])))
        for k,tau in enumerate([.05,.25,1.]):
            for j in range(3):
                true=.05*.73**j*np.sin(.73*(1.+tau)+.2+j*np.pi/2)
                self.assertLessEqual(result['lower'][j][k],true)
                self.assertGreaterEqual(result['upper'][j][k],true)

    def test_empty_class_and_resource_exhaustion_remain_explicit(self):
        times=[0.,.1,.2,.3]
        empty=solve(times,[2000.]*4,.01,2,.3)
        self.assertFalse(empty['complete']);self.assertEqual(empty['reason'],'EMPTY_MODEL_CLASS')
        incomplete=solve(times,[0.]*4,.01,2,.3,max_nodes=1)
        self.assertFalse(incomplete['complete']);self.assertEqual(incomplete['reason'],'BUDGET_EXHAUSTED')
        self.assertEqual(len(incomplete['frontier']),2)

    def test_causality_and_invalid_contract(self):
        for times,origin in [([0.,.1,.2,.3],.2),([0.,.1,.1,.2],.2),([0.,1.,2.,31.],31.)]:
            with self.assertRaises(ValueError):solve(times,[0.]*4,.01,2,origin)
        with self.assertRaises(ValueError):solve([0.,.1,.2,.3],[0.]*4,float('nan'),2,.3)
        with self.assertRaises(ValueError):solve([0.,.1,.2,.3],[0.]*4,.01,2,.3,horizons=(.1,))

    def test_operational_failure_keeps_lp_and_prefix(self):
        failure=SimpleNamespace(success=False,status=4,message='injected')
        with patch('lifted_enclosure.linprog',return_value=failure):
            with self.assertRaises(EnclosureFailure) as caught:solve([0.,.1,.2,.3],[0.]*4,.01,2,.3)
        record=caught.exception.details
        self.assertEqual(record['nodes'],[]);self.assertEqual(record['interval'],(.1,3.))
        self.assertEqual(np.shape(record['A_ub']),(8,7));self.assertEqual(record['status'],4)

    def test_single_predeclared_ipm_candidate_after_notset(self):
        a=np.array([[1.],[-1.]]);b=np.array([1.,0.]);objective=np.array([1.]);bounds=[(-2.,2.)]
        success=linprog(objective,A_ub=a,b_ub=b,bounds=bounds,method='highs-ipm')
        failure=SimpleNamespace(success=False,status=4,message='injected NOTSET');events=[]
        with patch('lifted_enclosure.linprog',side_effect=[failure,success])as solver:
            self.assertTrue(lp(objective,a,b,bounds,'support',events).success)
        self.assertEqual(solver.call_count,2)
        self.assertEqual([call.kwargs['method']for call in solver.call_args_list],['highs-ds','highs-ipm'])
        self.assertEqual(events[0]['first_status'],4);self.assertEqual(events[0]['replacement_status'],0)

    def test_infeasible_status_is_not_retried_or_used_as_exclusion(self):
        failure=SimpleNamespace(success=False,status=2,message='infeasible')
        with patch('lifted_enclosure.linprog',return_value=failure)as solver:
            with self.assertRaises(EnclosureFailure):solve([0.,.1,.2,.3],[0.]*4,.01,2,.3)
        self.assertEqual(solver.call_count,1)


if __name__=='__main__':unittest.main()
