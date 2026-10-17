import unittest
import numpy as np
from joint_calibration_math import freeze_bounds,test_episode,SCENES
class JointMath(unittest.TestCase):
 def fixture(self):return [dict(scene=s,seed=i+1000*k,score=i/10,role='calibration',support_gate_pass=True)for k,s in enumerate(SCENES)for i in range(1,100)],dict(development_scales_by_scene={s:np.ones((21,4)).tolist()for s in SCENES})
 def test_exact_rank99_and_global_union(self):
  rows,p=self.fixture();p['development_scales_by_scene']['combined']=(2*np.ones((21,4))).tolist();q=freeze_bounds(rows,p);self.assertEqual(q['rank'],99);self.assertEqual(q['quantiles']['static'],9.9);self.assertEqual(q['global_bounds'][20][3],19.8)
 def test_role_missing_duplicate_and_support_rejected(self):
  for mode in range(4):
   rows,p=self.fixture()
   if mode==0:rows.pop()
   if mode==1:rows[1]['seed']=rows[0]['seed']
   if mode==2:rows[0]['role']='test'
   if mode==3:rows[0]['support_gate_pass']=False
   with self.assertRaises(ValueError):freeze_bounds(rows,p)
 def test_joint_failure_one_coordinate_not_mean_coverage(self):
  result=dict(maxima=np.ones((21,4)).tolist(),support_gate_pass=True);b=np.ones((21,4));self.assertTrue(test_episode(result,b)['joint_inside']);result['maxima'][20][3]=np.nextafter(1.,2.);q=test_episode(result,b);self.assertFalse(q['joint_inside']);self.assertEqual(q['violating_indices'],[[20,3]])
 def test_nonfinite_scales_and_bounds_rejected(self):
  rows,p=self.fixture();p['development_scales_by_scene']['static'][0][0]=0
  with self.assertRaises(ValueError):freeze_bounds(rows,p)
  with self.assertRaises(ValueError):test_episode(dict(maxima=np.full((21,4),np.nan).tolist(),support_gate_pass=True),np.ones((21,4)))
if __name__=='__main__':unittest.main()
