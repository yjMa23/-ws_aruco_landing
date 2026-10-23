import copy,unittest
from fractions import Fraction as F
from joint_continuous import predict
from test_joint_continuous import fixture
from verify_continuous import bounds,iv,verify_payload


class Independent(unittest.TestCase):
    def test_iv_rational_conversion_contains_long_exact_endpoints(self):
        for value in [F(1,3),F(2**1000+7,2**1325+3),-F(2**1000+7,2**1325+3)]:
            lo,hi=bounds(iv(value));self.assertLessEqual(lo,value);self.assertGreaterEqual(hi,value)

    def test_full_reader_general_yaw_and_tampered_outputs(self):
        snapshot=fixture();curve=snapshot['axes'][3]['curve'];curve['coefficients']=[.7,.1,0.,0.]
        for k,tau in enumerate([.05,.25,1.]):
            for j,mean in enumerate([.7+.1*(1.+tau),.1,0.]):snapshot['axes'][3]['lower'][j][k]=mean-.0001;snapshot['axes'][3]['upper'][j][k]=mean+.0001
        result=predict(snapshot);verify_payload(snapshot,result);bad_cases=[]
        bad=copy.deepcopy(result);bad['cells'][0]['axis_error'][0][0][0]=str(F(bad['cells'][0]['axis_error'][0][0][0])+F(1,1000));bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['cells'][0]['ideal_gap_budget_m']=0.;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['cells'][0]['bounds'][0]=0.;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['derivative_caps'][0]['4']='1';bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['forecast'][0]['native_mean_value_d1_d2'][0][0]+=.01;bad_cases.append(bad)
        bad=copy.deepcopy(result);bad['forecast'][0]['native_mean_value_d1_d2'].pop();bad_cases.append(bad)
        for bad in bad_cases:
            with self.assertRaises(AssertionError):verify_payload(snapshot,bad)


if __name__=='__main__':unittest.main()
