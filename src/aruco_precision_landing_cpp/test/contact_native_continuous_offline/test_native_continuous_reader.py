import copy,json,lzma,math,os,unittest
from fractions import Fraction as F
from pathlib import Path
from continuous_io import directed,load
from verify_native_continuous import check_fixture,verify_case

class NativeContinuousReader(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        run=Path(os.environ['NATIVE_CONTINUOUS_RUN']);cls.row=load(run/'inputs/fixtures.json')[0]
        with lzma.open(run/'native_raw.jsonl.xz','rt')as f:cls.result=json.loads(f.readline())

    def test_directed_long_rational_and_exact_binary(self):
        for exact in [F(1,3),-F(1,3),F(2**150+1,2**155+7),F(.05),F(0)]:
            lo,hi=directed(exact,-1),directed(exact,1)
            self.assertLessEqual(F(lo),exact);self.assertGreaterEqual(F(hi),exact)
            if F(lo)!=exact:self.assertGreater(F(math.nextafter(lo,math.inf)),exact)
            if F(hi)!=exact:self.assertLess(F(math.nextafter(hi,-math.inf)),exact)

    def test_original_complete_case_and_underbound_rejected(self):
        verify_case(self.row,self.result);bad=copy.deepcopy(self.result)
        bad['cells'][0]['error'][2][0][0]=bad['cells'][0]['error'][2][0][1]
        with self.assertRaises(AssertionError):verify_case(self.row,bad)

    def test_input_cap_underbound_rejected(self):
        bad=copy.deepcopy(self.row);bad['cap'][2][0]=-1.
        with self.assertRaises(AssertionError):check_fixture(bad)

    def test_missing_closed_endpoint_rejected(self):
        bad=copy.deepcopy(self.result);bad['cells'][50]['left']+=.0001
        with self.assertRaises(AssertionError):verify_case(self.row,bad)

    def test_reduced_ball_rejected(self):
        bad=copy.deepcopy(self.result);bad['cells'][0]['balls'][0]=0.
        with self.assertRaises(AssertionError):verify_case(self.row,bad)

if __name__=='__main__':unittest.main()
