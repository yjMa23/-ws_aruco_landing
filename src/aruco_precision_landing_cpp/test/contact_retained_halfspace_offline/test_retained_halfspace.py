import math,unittest
from fractions import Fraction as F
import numpy as np
from scipy.spatial.transform import Rotation
from retained_halfspace import AMPLITUDE,DRIFT,TAUS,bound,coupled_caps,histories,matrix,specification,solve_axis,ideal_points


class RetainedHalfspace(unittest.TestCase):
    def test_closed_vertex_product_normalization_is_exact(self):
        h={'times':[1000.,1001.],'values':[0.,0.],'errors':[.01,.01]};s=specification(h,4,(1.,1.4))
        self.assertEqual(F(s['scale'][4])*F(s.get('product_factor',1.)),F(AMPLITUDE[4])*F(s['radius']))
        a,b=coupled_caps(s['product_factor'])
        for c in [-1.,1.]:
            for v in [-1.,1.]:
                u=[0.,0.,c,0.,c*v*s['product_factor'],0.,v]
                self.assertTrue(all(sum((F(x)*F(y)for x,y in zip(row,u)),F(0))<=F(rhs)for row,rhs in zip(a,b)))

    def test_invalid_resources_and_channel(self):
        h={'times':[0.,.1,.2,.3],'values':[0.]*4,'errors':[.01]*4}
        for axis,n,d in [(6,1,1),(0,8192,1),(0,1,16),(0,1.5,1)]:
            with self.assertRaises(ValueError):solve_axis(h,axis,.3,max_nodes=n,max_depth=d)
        with self.assertRaises(ValueError):solve_axis(dict(h,errors=[0.]*4),0,.3)

    def test_shared_frequency_product_and_circle_caps(self):
        a,b=coupled_caps()
        for phi in np.linspace(-math.pi,math.pi,17):
            c,d=np.cos(phi),np.sin(phi)
            for v in np.linspace(-1,1,9):
                u=np.array([0,0,c,d,c*v,d*v,v]);self.assertTrue(np.all(a@u<=b+2e-15))
        bad=np.array([0,0,1,0,-1,0,1]);self.assertTrue(np.any(a@bad>b))

    def test_reference_change_nonzero_drift_and_continuous_frequency(self):
        t=np.linspace(1000.05,1002.05,31);ref=(t[0]+t[-1])/2;w0=1.2
        for w in [1.,w0,1.4]:
            amplitude=.7;phase=.4;drift=.6;values=2+drift*(t-t[0])+amplitude*np.sin(w*(t-t[0])+phase);h={'times':t.tolist(),'values':values.tolist(),'errors':[.026]*len(t)};s=specification(h,2,(1.,1.4));a,b=matrix(h,s);angle=w*(ref-t[0])+phase;c=amplitude*math.cos(angle);d=amplitude*math.sin(angle);a0=2+drift*(ref-t[0])+amplitude*math.sin(angle)-values[0];physical=[a0,drift,c,d,c*(w-s['frequency']),d*(w-s['frequency']),w-s['frequency']];u=np.array(physical)/s['scale'];self.assertTrue(np.all(abs(u)<=1));self.assertTrue(np.all(a@u<=b+1e-13))

    def test_exact_bound_keeps_stationarity_residual(self):
        a=np.array([[1.,0.]]);b=np.array([.25]);q=np.array([1.,2.]);self.assertEqual(bound(a,b,[1.,1.],[[0,1.]],q),F(9,4))
        with self.assertRaises(ValueError):bound(a,b,[1.,1.],[[0,-1.]],q)

    def test_affine_support_and_more_data_never_excludes_truth(self):
        times=[1000.+i*.1 for i in range(25)];truth=lambda t:1.+.2*(t-1000.);h={'times':times,'values':[truth(t)for t in times],'errors':[.01]*len(times)};r=solve_axis(h,0,times[-1]);self.assertTrue(r['complete']);self.assertEqual(len(r['nodes']),1)
        for k,tau in enumerate(TAUS):self.assertLessEqual(r['lower'][k],truth(times[-1]+tau));self.assertGreaterEqual(r['upper'][k],truth(times[-1]+tau))

    def test_budget_retains_frontier(self):
        h={'times':[1000.+i*.1 for i in range(25)],'values':[0.]*25,'errors':[.026]*25};r=solve_axis(h,2,h['times'][-1],max_nodes=1);self.assertFalse(r['complete']);self.assertEqual(r['reason'],'BUDGET_EXHAUSTED');self.assertEqual(len(r['frontier']),2)
        with self.assertRaises(ValueError):solve_axis(h,2,999.)

    def test_yaw_only_recapture_preserves_other_history(self):
        raw=[]
        for i in range(50):
            t=1000.+i*.05+(2. if i>=25 else 0.);row={'time_s':str(t),'available':'1'}
            row.update({'rel_p'+k:str(v)for k,v in zip('xyz',[0.,0.,5.])});row.update({'uav_p'+k:'0'for k in 'xyz'});row.update({'uav_v'+k:'0'for k in 'xyz'});q=(Rotation.from_euler('x',math.pi)*Rotation.from_euler('ZXY',[.2,.1,-.1])).as_quat();row.update({k:str(v)for k,v in zip(['qx','qy','qz','qw'],q)});raw.append(row)
        result=histories(raw);self.assertEqual(result['generation'],1);self.assertEqual([len(x['times'])for x in result['axes']],[50,50,50,25,50,50]);self.assertTrue(result['ready'])
        with self.assertRaises(ValueError):histories(raw+[raw[-1]])

    def test_point_budget_is_not_a_full_state_or_extended_task(self):
        channels=[{'complete':True,'lower':[0.,0.,0.],'upper':[.0001,.0001,.0001]}for _ in range(6)];points=ideal_points(channels,1030.)
        self.assertEqual(len(points),3);self.assertTrue(all(not x['inside_original_task']and not x['ideal_point_sufficient']for x in points));self.assertTrue(all('velocity'not in x for x in points))


if __name__=='__main__':unittest.main()
