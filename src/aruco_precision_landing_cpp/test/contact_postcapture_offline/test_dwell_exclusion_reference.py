"""连续否定证据的独立Decimal边界检查，无真实接触或成功资格。"""
import csv,math,tempfile,unittest
from pathlib import Path
from test_postcapture_reference import verify_dwell_points

class DwellExclusionReference(unittest.TestCase):
    def check_points(self,points,end,upper):
        with tempfile.TemporaryDirectory()as directory:
            path=Path(directory)/'points.csv'
            with path.open('w')as f:
                writer=csv.writer(f);writer.writerow(['time_s','quiet'])
                writer.writerows((t,-1 if q is None else int(q))for t,q in points)
            return verify_dwell_points(path,points,0.,end,dict(continuous_dwell_upper_s=upper,continuous_dwell_excluded=upper<.1,continuous_dwell_qualified=False))

    def test_internal_violation_and_unknown(self):
        result=self.check_points([(0.,False),(.0505,False),(.1,True)],.1,math.nextafter(.0505,math.inf))
        self.assertTrue(result['continuous_dwell_excluded'])
        result=self.check_points([(0.,True),(.05,None),(.11,True)],.11,math.nextafter(.11,math.inf))
        self.assertFalse(result['continuous_dwell_excluded'])

    def test_equal_target_is_unresolved_and_underestimated_bound_rejected(self):
        result=self.check_points([(0.,False),(.1,False)],.1,math.nextafter(.1,math.inf))
        self.assertFalse(result['continuous_dwell_excluded'])
        with self.assertRaises(AssertionError):
            self.check_points([(0.,False),(.0505,False),(.1,True)],.1,math.nextafter(.0505,-math.inf))

if __name__=='__main__':
    unittest.main()
