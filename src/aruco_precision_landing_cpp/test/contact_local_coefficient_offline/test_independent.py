import copy,importlib.util,math
from pathlib import Path
import unittest
from local_enclosure import refine_axis,forecasts
loader=importlib.util.spec_from_file_location('local_independent',Path(__file__).with_name('verify_development.py'));reader=importlib.util.module_from_spec(loader);loader.loader.exec_module(reader)


class Independent(unittest.TestCase):
    def fixture(self):
        # An isolated leaf exercises the reader, never a full-frequency source claim.
        times=[1000.+i*.25 for i in range(16)];reference=(times[0]+times[-1])/2;values=[.01*(t-reference)+.02*math.sin(1.2*(t-reference))+.03*(math.cos(1.2*(t-reference))-1)for t in times];history={'times':times,'values':values,'errors':[.001]*len(times)};spec=reader.parent.specifications(history,2,[1.1999,1.2001]);old={'complete':True,'origin':times[-1],'nodes':[{'spec':spec,'kind':'OUTER_LEAF'}],'leaves':[0],'frontier':[]};result=refine_axis(history,old,times[-1]);self.assertTrue(result['complete']);self.assertLess(result['nodes'][0]['cap'],1.);return history,old,result,times[-1]

    def test_reader_exact_duals_and_all_derivative_fields(self):
        history,old,result,origin=self.fixture();proof=reader.verify_axis(history,old,result,origin,{});self.assertEqual(proof['exact_certificates'],23);axes=[copy.deepcopy(result)for _ in range(6)];points=forecasts(axes,origin);reader.verify_forecasts(axes,origin,points)

    def test_reader_rejects_changed_range_cap_dual_and_derivative(self):
        history,old,result,origin=self.fixture();bad_cases=[]
        bad=copy.deepcopy(result);bad['nodes'][0]['ranges'][0][0]+=.01;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['nodes'][0]['cap']/=2;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['nodes'][0]['coefficients'][0]['dual'][0][0][1]=-1.;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['nodes'][0]['support'][4]['upper']-=1.;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['mean'][1][0]+=.01;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['parent_leaves']=[];bad_cases.append(bad)
        for bad in bad_cases:
            with self.assertRaises(AssertionError):reader.verify_axis(history,old,bad,origin,{})

    def test_reader_rejects_understated_state_ball_and_motion(self):
        _,_,result,origin=self.fixture();axes=[copy.deepcopy(result)for _ in range(6)];points=forecasts(axes,origin)
        bad=copy.deepcopy(points);bad[0]['conservative_state_balls'][1]=0.
        with self.assertRaises(AssertionError):reader.verify_forecasts(axes,origin,bad)
        bad=copy.deepcopy(points);bad[0]['mean_alpha_coasting_axes'][0]+=.01
        with self.assertRaises(AssertionError):reader.verify_forecasts(axes,origin,bad)


if __name__=='__main__':unittest.main()
