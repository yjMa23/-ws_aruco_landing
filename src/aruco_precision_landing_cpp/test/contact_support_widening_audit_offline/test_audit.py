"""Exact basis/whole-row/metadata rejection tests; never invokes an LP."""
import copy
from fractions import Fraction as F
import json
import lzma
import os
from pathlib import Path
import unittest
from unittest.mock import patch
import audit as a


def cube(n):
 return {'problem':{'columns':n,'a':[float(j==k)for j in range(n)for k in range(n)],'b':[.5]*n}}


def row(n):
 return {'q':[1.]*n,'rows':list(range(n)),'weights':[1.]*n}


class ExactBasis(unittest.TestCase):
 def test_full_rank2and7_exact_kkt(self):
  for n in(2,7):
   x=a.basis(cube(n),row(n));self.assertTrue(x['available']);self.assertTrue(x['strict_kkt']);self.assertEqual(x['violating_rows'],[]);self.assertEqual(x['max_positive_violation'],'0');self.assertEqual(x['exact_multipliers'],['1']*n)
 def test_numeric1e9_is_not_strict_full_row_feasibility(self):
  for n in(2,7):
   p=cube(n);p['problem']['a'] += [1.]*n;p['problem']['b'].append(n*.5-1e-10);x=a.basis(p,row(n));self.assertFalse(x['strict_primal_feasible']);self.assertFalse(x['strict_kkt']);self.assertEqual(x['violating_rows'],[n]);self.assertLess(F(x['max_positive_violation']),F(1e-9))
 def test_negative_exact_dual_is_not_clipped_for_kkt(self):
  for n in(2,7):
   r=row(n);r['q'][0]=-1.;r['weights'][0]=0.;x=a.basis(cube(n),r);self.assertTrue(x['strict_primal_feasible']);self.assertFalse(x['exact_dual_nonnegative']);self.assertEqual(x['negative_multiplier_positions'],[0]);self.assertFalse(x['strict_kkt']);self.assertEqual(x['exact_multipliers'][0],'-1')
 def test_original_unitbox_faces_are_in_full_check(self):
  for n in(2,7):
   p=cube(n);p['problem']['b'][0]=2.;x=a.basis(p,row(n));self.assertFalse(x['strict_kkt']);self.assertIn(n,x['violating_rows']);self.assertEqual(x['max_positive_violation'],'1')
 def test_missing_and_singular_basis_are_unknown(self):
  p=cube(2);r=row(2);r['rows']=r['rows'][:1];r['weights']=r['weights'][:1];x=a.basis(p,r);self.assertIsNone(x['strict_kkt']);self.assertEqual(x['reason'],'not_n_recorded_rows')
  p['problem']['a']=[1.,0.,1.,0.];x=a.basis(p,row(2));self.assertIsNone(x['strict_kkt']);self.assertEqual(x['reason'],'exact_rank_deficient')
 def test_duplicate_negative_outside_rows_reject(self):
  for ids in([0,0],[-1,0],[0,6]):
   with self.assertRaises(ValueError):a.basis(cube(2),{**row(2),'rows':ids})
 def test_nonfinite_shapes_and_boolean_reject(self):
  for value in(float('nan'),float('inf'),True):
   p=cube(2);p['problem']['a'][0]=value
   with self.assertRaises(ValueError):a.problem(p)
  for p in({'columns':3,'a':[1.]*9,'b':[1.]*3},{'columns':2,'a':[1.],'b':[1.]}):
   with self.assertRaises(ValueError):a.problem({'problem':p})
 def test_independent80digit_solution_rejects_wrong_answer(self):
  with self.assertRaises(ValueError):a.crosscheck([[1.,0.],[0.,1.]],[.5,.5],[F(1),F(1)])


class RetainedFailures(unittest.TestCase):
 def setUp(self):
  path=Path(__file__).parent.parent/'contact_feasible_basis_primal_offline/fixtures/late_feasible_basis.json.xz';self.case=json.loads(lzma.decompress(path.read_bytes()));self.report={**self.case['report'],'comparisons':[None]*2472}
 def test_first_actual_decomposition_adds_exactly(self):
  c=self.case;x=a.difference(c['model'],c['pair'],45);self.assertEqual(sum(map(F,x['difference_components'].values()),F(0)),F(c['pair'][1]['bound'])-F(c['pair'][0]['bound']));self.assertTrue(x['closed_exactly']);self.assertEqual(x['old']['source'],'full_backend'if c['pair'][0]['used_backend']else'sparse')
 def test_wrong_rhs_or_row_cannot_use_original_certificate(self):
  c=self.case;p=copy.deepcopy(c['model']);p['problem']['b']=[v+1. for v in p['problem']['b']]
  with self.assertRaises(ValueError):a.selected(p,c['pair'][1])
  bad=copy.deepcopy(c['pair'][0]);bad['rows'][0]=-1
  with self.assertRaises(ValueError):a.selected(c['model'],bad)
 def test_wrong_identity_version_and_direction_rejected(self):
  c=self.case
  for key in('id','axis','revision'):
   p=copy.deepcopy(c['model']);p[key]+=1
   with self.assertRaises(ValueError):a.bind(p,c['pair'],45)
  bad=copy.deepcopy(c['pair']);bad[1]['q'][0]+=1.
  with self.assertRaises(ValueError):a.bind(c['model'],bad,45)
 def test_missing_records_and_null_to_zero_rejected(self):
  a.validate_previous(self.report)
  for change in('comparisons','native_total','complete_core_ms','decode_error'):
   bad=copy.deepcopy(self.report)
   if change=='comparisons':bad[change]=bad[change][:-1]
   else:bad['counts'][0][change]=0
   with self.assertRaises(ValueError):a.validate_previous(bad)
 def test_missing_or_reordered_fixed36_rejected(self):
  for ids in(list(a.BAD_IDS)[1:],list(reversed(a.BAD_IDS))):
   bad={**self.report,'quality_fail_ids':ids}
   with self.assertRaises(ValueError):a.validate_previous(bad)
 def test_no_full_source_window_or_adoption_inference(self):
  for key in('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed','observation_to_publication_ms','handover_ms','command_adoption_ms'):
   bad=copy.deepcopy(self.report);bad[key]=True if key.endswith(('pass','executed'))or key=='adoptable'else 0
   with self.assertRaises(ValueError):a.validate_previous(bad)
 def test_hash_guard_precedes_any_parse(self):
  import tempfile
  with tempfile.TemporaryDirectory()as td:
   p=Path(td)/'wrong.json';p.write_text('{}')
   with self.assertRaises(ValueError):a.hashed(p,a.REPORT_SHA)


class WholeRetainedAudit(unittest.TestCase):
 def setUp(self):
  path=Path(__file__).parent/'fixtures/retained_support_widening.json.xz';self.case=json.loads(lzma.decompress(path.read_bytes()))
 def test_first_largest_and_nonfinal_certificate_basis_recompute(self):
  for c in self.case['cases']:self.assertEqual(a.difference(c['model'],c['pair'],c['detail']['id']),c['detail'])
 def test_numeric_optimum_does_not_describe_saved_best_certificate_basis(self):
  c=max(self.case['cases'],key=lambda c:F(c['detail']['old']['basis']['max_positive_violation']));old=c['detail']['old'];self.assertEqual(old['numeric_stop'],1);self.assertTrue(old['basis']['exact_dual_nonnegative']);self.assertGreater(F(old['basis']['max_positive_violation']),F(3000));self.assertFalse(old['basis']['strict_kkt']);self.assertTrue(c['detail']['closed_exactly'])
 def test_all36_are_native_widening_not_negative_clipping(self):
  x=self.case['audit_summary'];self.assertEqual(x['count'],36);self.assertEqual(x['old_strict_KKT'],27);self.assertEqual(x['old_certificate_basis_not_strict_primal_feasible'],9);self.assertEqual(x['new_raw_negative_duals'],0);self.assertGreater(x['rhs_fraction_of_delta_range'][0],.92);self.assertTrue(x['all_new_numeric_stops4']);self.assertTrue(x['all_new_transferred'])
 def test_generic_exact_helper_never_launches_old_prototype(self):
  with patch('subprocess.Popen',side_effect=AssertionError('no native or old prototype')):
   self.assertTrue(a.basis(cube(7),row(7))['strict_kkt'])

if __name__=='__main__':unittest.main()
