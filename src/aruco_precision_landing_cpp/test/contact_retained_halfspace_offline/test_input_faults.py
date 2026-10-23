import copy,math,unittest
from retained_halfspace import histories,solve_axis


def observation(t=1000.):
    row={'time_s':str(t),'available':'1','qw':'0','qx':'1','qy':'0','qz':'0'}
    row.update({'rel_p'+k:str(v)for k,v in zip('xyz',[0.,0.,5.])});row.update({'uav_p'+k:'0'for k in 'xyz'});row.update({'uav_v'+k:'0'for k in 'xyz'});return row


class InputFaults(unittest.TestCase):
    def test_nan_inf_bad_quaternion_and_chart_refused(self):
        for key,value in [('time_s','nan'),('rel_pz','inf'),('uav_vx','nan'),('qw','nan'),('qx','2'),('available','2')]:
            bad=observation();bad[key]=value
            with self.assertRaises(ValueError):histories([bad])
        bad=observation();bad.update(qw=str(math.cos((math.pi+.4)/2)),qx=str(math.sin((math.pi+.4)/2)))
        with self.assertRaises(ValueError):histories([bad])

    def test_original_noise_halfwidth_and_history_budget_preserved(self):
        h=histories([observation()]);self.assertFalse(h['ready']);self.assertGreaterEqual(h['axes'][2]['errors'][0],math.sqrt(3)*.015)
        with self.assertRaises(ValueError):histories([observation(),observation(1031.)])
        with self.assertRaises(ValueError):histories([dict(observation(),available='0')])

    def test_solver_malformed_history_refused(self):
        h={'times':[1000.,1000.1,1000.2,1000.3],'values':[0.]*4,'errors':[.01]*4}
        cases=[dict(h,values=[0.]),dict(h,values=[0.,float('nan'),0.,0.]),dict(h,errors=[.01,float('inf'),.01,.01])]
        for bad in cases:
            with self.assertRaises(ValueError):solve_axis(bad,0,1000.3)
        for origin in [float('nan'),float('inf'),1031.]:
            with self.assertRaises(ValueError):solve_axis(copy.deepcopy(h),0,origin)


if __name__=='__main__':unittest.main()
