import copy,unittest
from fractions import Fraction as F
from realizability import inspect
from retained_halfspace import specification
from verify_realizability import check_record


class Independent(unittest.TestCase):
    def test_feasible_witness_and_corrupted_point_relation_curve_rejected(self):
        times=[1000.+i*.1 for i in range(8)];history={'times':times,'values':[0.]*len(times),'errors':[.026]*len(times)};sp=specification(history,2,(1.,1.4));sp['interval']=[1.,1.4];job={'origin':times[-1],'first_time':times[0],'first_body':[0.,0.,0.],'first_velocity':[0.,0.,0.]};raw=[{'time_s':str(t),'rel_pz':'0','uav_pz':'0'}for t in times];record=dict(inspect(history,sp,job,raw,1.),spec=sp);check_record(record,job,raw)
        for part in ['point','relation','curve']:
            bad=copy.deepcopy(record)
            if part=='point':bad['point'][0]='2'
            elif part=='relation':bad['relationships']['e_product_residual_normalized']=str(F(bad['relationships']['e_product_residual_normalized'])+1)
            else:bad['future_curve_interval'][1]=-1000000.
            with self.assertRaises(AssertionError):check_record(bad,job,raw)


if __name__=='__main__':unittest.main()
