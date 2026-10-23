import copy,unittest
from fractions import Fraction as F
from native_gap_math_reference import gap_reference,contain,bounds
from verify_native_gap_results import check_selected
class Independent(unittest.TestCase):
    def test_interval_gap_and_tampering(self):
        values=[.02,-.01,-.202,0.,0.,.01,1.,0.,0.,0.,14.715,0.,0.,0.,14.715,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,1.,0.,0.,0.,0.,0.,.0001,.0001,.0001,.0001,.05,.0001,.0001,.0001,5.,20.,3.,4.,2.,5.,3.,1.,.001,.001,.0001,0.,0.,0.,0.,-.01,.01,-.01,.01,-.0001,.0001,0.,0.,0.,0.,0.,0.]
        self.assertEqual(len(values),66);gap,_,_=gap_reference(values);outer=[[float(bounds(x)[0])-1e-12,float(bounds(x)[1])+1e-12]for x in gap];contain(outer,gap);bad=copy.deepcopy(outer);bad[0]=[.005,.005]
        with self.assertRaises(AssertionError):contain(bad,gap)
    def test_other_constraint_tampering_rejected(self):
        row={'path':[0.]*39,'base_path':[0.]*39,'nominal_path':[1.]*39,'terminal':[0.]*42,'base_terminal':[0.]*42,'nominal_terminal':[1.]*42,'gap':[[0.,.01]]*4,'feasible':False,'resolved':False};check_selected(row);row['terminal'][38]=.001
        with self.assertRaises(AssertionError):check_selected(row)
if __name__=='__main__':unittest.main()
