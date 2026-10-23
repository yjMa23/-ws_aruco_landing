import unittest
import copy
from unittest.mock import patch
from fractions import Fraction as F
import numpy as np
from scipy.spatial.transform import Rotation
from local_enclosure import I,EnclosureFailure,amplitude_cap,combined_direction,curve_values,derivative_rows,local_faces,refined_matrix,refine_axis,rotation_motion
from retained_halfspace import matrix,specification,solve_axis


class LocalEnclosure(unittest.TestCase):
    def test_local_mccormick_closed_vertices_exact_after_rounding(self):
        ranges=[[-.031,.067],[-.21,.13]];gamma=.725;a,b=local_faces(ranges,gamma)
        for c in ranges[0]:
            for d in ranges[1]:
                for v in [-1,1]:
                    p=list(map(F,[0.,0.,c,d,0.,0.,v]));p[4]=F(gamma)*p[2]*p[6];p[5]=F(gamma)*p[3]*p[6]
                    self.assertTrue(all(sum((F(x)*y for x,y in zip(row,p)),F(0))<=F(rhs)for row,rhs in zip(a,b)))

    def test_cap_and_scales_and_contradiction_fallback(self):
        history={'times':[1000.+i*.1 for i in range(8)],'values':[0.]*8,'errors':[.026]*8};sp=specification(history,2,(1.,1.4));ranges=[[-.03,.02],[-.04,.02]];cap=amplitude_cap(1.,ranges);self.assertGreaterEqual(F(cap)**2,F(.03)**2+F(.04)**2)
        _,_,used,fallback=refined_matrix(history,sp,ranges);self.assertFalse(fallback);self.assertEqual(used['scale'],sp['scale']);self.assertEqual(used['amplitude'],cap)
        a,b,used,fallback=refined_matrix(history,sp,[[.2,-.2],[-1.,1.]]);aa,bb=matrix(history,sp);self.assertTrue(fallback);np.testing.assert_array_equal(a,aa);np.testing.assert_array_equal(b,bb)

    def test_joint_direction_derivatives_and_invalid_query(self):
        history={'times':[1000.,1001.],'values':[0.,0.],'errors':[.026,.026]};sp=specification(history,2,(1.,1.4));q,pad=derivative_rows(sp,1001.)
        for j in range(3):
            weight=np.eye(3)[j];actual,p,offset=combined_direction(sp,1001.,.05,weight);np.testing.assert_allclose(actual,q[j,0],atol=1e-14,rtol=0);self.assertGreater(p,0.)
        with self.assertRaises(ValueError):combined_direction(sp,1001.,1.1,[1.,0.,0.])

    def test_reference_analytic_derivatives(self):
        c={'reference':1000.,'offset':2.,'frequency':1.2,'harmonic':True,'coefficients':[.2,.1,.3,-.2]};h=1e-5;t=1001.;values=curve_values(c,[t-h,t,t+h]);self.assertLess(abs((values[2,0]-values[0,0])/(2*h)-values[1,1]),1e-8);self.assertLess(abs((values[2,1]-values[0,1])/(2*h)-values[1,2]),1e-8)

    def test_rotation_omega_alpha_consistency(self):
        value=np.array([[0.,0.,0.]]*3+[[.2,.1,.03],[.1,-.2,.04],[-.15,.25,-.02]]);h=1e-5;left=value.copy();right=value.copy();left[:,0]-=value[:,1]*h;right[:,0]+=value[:,1]*h;left[:,1]-=value[:,2]*h;right[:,1]+=value[:,2]*h
        r,w,a=rotation_motion(value);rl,wl,_=rotation_motion(left);rr,wr,_=rotation_motion(right);np.testing.assert_allclose(Rotation.from_matrix(rr@rl.T).as_rotvec()/(2*h),w,atol=1e-9,rtol=0);np.testing.assert_allclose((wr-wl)/(2*h),a,atol=1e-9,rtol=0)

    def test_affine_full_derivatives_and_operational_failure_kept(self):
        history={'times':[1000.+i*.1 for i in range(8)],'values':[.2*i for i in range(8)],'errors':[.01]*8};old=solve_axis(history,0,history['times'][-1]);result=refine_axis(history,old,history['times'][-1]);self.assertTrue(result['complete']);self.assertEqual(np.shape(result['lower']),(3,3));self.assertEqual(len(result['nodes'][0]['support']),9)
        with patch('local_enclosure.lp',side_effect=EnclosureFailure({'stage':'unit','message':'synthetic failure'})):
            result=refine_axis(history,old,history['times'][-1]);self.assertFalse(result['complete']);self.assertEqual(result['reason'],'OPERATIONAL_FAILURE');self.assertEqual(result['current_parent_leaf'],0)

    def test_invalid_and_future_history_rejected(self):
        h={'times':[1000.+i*.1 for i in range(4)],'values':[0.]*4,'errors':[.01]*4};old=solve_axis(h,0,1000.3)
        for key,value in [('times',[1000.,1000.,1000.2,1000.3]),('times',[1000.,1000.1,1000.2,1000.4]),('values',[0.,0.,float('nan'),0.]),('errors',[.01,.01,0.,.01]),('values',[0.])]:
            bad=copy.deepcopy(h);bad[key]=value
            with self.assertRaises(ValueError):refine_axis(bad,old,1000.3)
        bad=copy.deepcopy(old);bad['leaves']*=2
        with self.assertRaises(ValueError):refine_axis(h,bad,1000.3)

    def test_joint_value_rate_acceleration_contains_true_function(self):
        h={'times':[1000.,1001.],'values':[0.,0.],'errors':[.026,.026]};sp=specification(h,2,(1.,1.4));weights=np.array([.3,-.4,.2]);q,pad,offset=combined_direction(sp,1001.,.25,weights)
        for delta in [-sp['radius'],0.,sp['radius']]:
            coefficients=np.array([.2,-.1,.03,-.04]);curve=dict(reference=sp['reference'],offset=sp['offset'],frequency=sp['frequency']+delta,harmonic=True,coefficients=coefficients);u=np.r_[coefficients,coefficients[2]*delta,coefficients[3]*delta,delta]/np.array(sp['scale']);truth=float(curve_values(curve,[1001.25])[0]@weights);self.assertLessEqual(abs(truth-float(offset.midpoint())-q@u),pad)


if __name__=='__main__':unittest.main()
