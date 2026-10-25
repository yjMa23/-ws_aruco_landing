"""Functional identities and source-cost falsification; no original solver executes."""
import copy
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
import unittest
from unittest.mock import patch
import preflight as p


def cube(n):return {'problem':{'columns':n,'a':[],'b':[]}}

def support(calls,native,total,native_total):
 return dict(calls=calls,cached=0,native=native,total_ns=total,total_error_bound_ns=calls,native_field_error_bound_ns=native,native_prepare_ns=0,native_solve_ns=native_total,native_certify_ns=0,native_total_ns=native_total)

def frame():return dict(observation_to_parent_decode_ns=92502072,supports=dict(predict_current=support(180,23,30074866,15049491),predict_coefficient=support(120,24,22717904,17558998)))


class Functional(unittest.TestCase):
 def test2and7_dimensions_signed_basis_and_exact_residual(self):
  for n in(2,7):
   q=[(-1. if k%2 else 1.)*(k+1)/8 for k in range(n)];mu=[v/2 for v in q];ids=list(range(0,2*n,2));opps=[[i+1]for i in ids]
   x=p.functional(cube(n),q,ids,mu,opps);self.assertTrue(x['pointwise_identity']);self.assertEqual(F(x['functional_upper']),sum(map(abs,map(F,q))));self.assertGreaterEqual(F(x['rectified_upper']),F(x['functional_upper']))
 def test_arbitrary_candidate_map_never_assumes_exact_inverse(self):
  x=p.functional(cube(2),[.7,-.2],[0,2],[0.,0.],[[1],[3]]);self.assertEqual(F(x['functional_upper']),abs(F(.7))+abs(F(-.2)));self.assertTrue(x['C_not_recorded_and_not_inferred'])
 def test_exact_three_original_rows_complete_quartet(self):
  m={'problem':{'columns':2,'a':[1.,1.,1.,-1.,-1.,1.,-1.,-1.],'b':[.8]*4}};x=p.functional(m,[-.5,-.5],[0],[-.5],[[1,2,3]]);self.assertEqual(F(x['functional_rhs']),3*F(.8)/2);self.assertEqual(F(x['functional_residual_l1']),0)
 def test_negative_rhs_sum_is_not_clipped_or_declared_empty(self):
  m={'problem':{'columns':2,'a':[1.,0.,-1.,0.],'b':[-2.,1.]}};x=p.functional(m,[-1.,0.],[0],[-1.],[[1]]);self.assertEqual(F(x['functional_rhs']),1);self.assertEqual(x['complete_weights'],{'1':'1'})
 def test_wrong_or_nearly_opposite_rows_rejected(self):
  m={'problem':{'columns':2,'a':[1.,0.,-1.+1e-12,0.],'b':[1.,1.]}}
  with self.assertRaises(ValueError):p.functional(m,[-1.,0.],[0],[-1.],[[1]])
  for ids in([[0]],[[1,1,1]],[[-1]],[[6]]):
   with self.assertRaises(ValueError):p.functional(cube(2),[-1.,0.],[0],[-1.],ids)
 def test_nonfinite_or_invalid_shape_rejected(self):
  for x in(float('nan'),float('inf'),True):
   with self.assertRaises(ValueError):p.functional(cube(2),[x,0.],[0],[-1.],[[1]])
  for mu in([],[-1.,0.],[float('inf')]):
   with self.assertRaises(ValueError):p.functional(cube(2),[-1.,0.],[0],mu,[[1]])
 def test_repeated_original_rows_sum_as_exact_real_not_float(self):
  m={'problem':{'columns':7,'a':[v for sign in(1.,1.,1.,-1.)for v in([sign]+[0.]*6)],'b':[1.]*4}}
  x=p.functional(m,[-1.]+[0.]*6,[0,1,2],[-1e16,-1.,-1.],[[3],[3],[3]])
  self.assertEqual(F(x['complete_weights']['3']),F(10000000000000002));floating=0.
  for value in(1e16,1.,1.):floating+=value
  self.assertNotEqual(F(x['complete_weights']['3']),F(floating))
 def test_generic_functions_never_launch_producer(self):
  with patch('subprocess.Popen',side_effect=AssertionError('no LP/source')):p.functional(cube(2),[1.,-1.],[0,2],[1.,-1.],[[1],[3]])


class SourceOpportunity(unittest.TestCase):
 def test_full_native_and_chain_remain_in_counterfactual(self):
  x=p.opportunity(frame());self.assertEqual(x['native_calls'],47);self.assertEqual(x['all_non_native_support_free_nominal_ns'],72317791);self.assertEqual(x['all_non_native_support_free_optimistic_ns'],72317491);self.assertFalse(x['preparation_only_has_identified_enough_source_space']);self.assertEqual(x['current_free_nominal_ns'],62427206)
 def test_nested_native_fields_are_not_added_twice(self):
  f=frame();x=f['supports']['predict_current'];x['native_prepare_ns']=5000000;x['native_solve_ns']=9000000;x['native_certify_ns']=1000000;self.assertEqual(p.opportunity(f)['native_total_ns'],32608489)
  x['native_prepare_ns']=999999999
  with self.assertRaises(ValueError):p.opportunity(f)
 def test_floor_quantization_and_counter_tampering_rejected(self):
  for key,value in(('calls',True),('native',200),('total_ns',float('nan')),('total_error_bound_ns',0),('native_field_error_bound_ns',0)):
   f=frame();f['supports']['predict_current'][key]=value
   with self.assertRaises(ValueError):p.opportunity(f)
 def test_clock_null_or_inclusive_violation_rejected(self):
  for t in(None,-1,5000000):
   with self.assertRaises(ValueError):p.opportunity({**frame(),'observation_to_parent_decode_ns':t})


class OriginalEvidence(unittest.TestCase):
 def setUp(self):
  path=Path(__file__).parent.parent/'contact_completed_family_offline/fixtures/late_completed_family.json.xz';self.case=json.loads(lzma.decompress(path.read_bytes()))
 def test_actual_opposite_and_quartet_identities(self):
  for c in self.case['selected'].values():
   if not isinstance(c,dict)or'proof'not in c:continue
   m=c['target_model'];f=c['family'];r=c['proof'];q=c['query'];x=p.functional(m,q['q'],f['rows'],r['signed_weights'],[p.old.opposite(m,i)for i in f['rows']]);self.assertTrue(x['pointwise_identity'])
 def test_old_local_cost_failure_is_not_new_source_qualification(self):
  self.assertFalse(self.case['report']['development_pass']);self.assertGreater(self.case['timing']['core_inclusive_ms'],25.);self.assertFalse(self.case['report']['new_complete_window_executed']);self.assertIsNone(self.case['report']['observation_to_publication_ms'])


class ActualStop(unittest.TestCase):
 def setUp(self):
  path=Path(__file__).parent/'fixtures/functional_preflight_stop.json.xz';self.case=json.loads(lzma.decompress(path.read_bytes()))
 def test_actual_first_and_largest_recompute_exactly(self):
  for c in self.case['cases']:
   f=c['family'];x=p.functional(c['model'],c['query']['q'],f['rows'],c['proof']['signed_weights'],[p.old.opposite(c['model'],i)for i in f['rows']]);self.assertEqual(x,c['result']['functional'])
 def test_positive_weight_validity_is_not_quality_or_window_success(self):
  s=self.case['summary'];self.assertTrue(s['pass_exact_preflight']);self.assertEqual(s['signed_proofs'],617);self.assertEqual(s['rectified_widened'],566);self.assertGreater(s['rectified_max_widening'],1.);self.assertGreater(s['rectified_max_improvement'],-1e-9);self.assertEqual(s['decision'],'STOP_PREPARATION_ONLY_NO_IDENTIFIED_SOURCE_GAIN')
  for k in('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(s[k])
  for k in('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(s[k])
 def test_existing_preparations_do_not_eliminate_native_calls(self):
  s=self.case['summary'];self.assertTrue(s['cache']['row_family_prepare_already_cached']);self.assertTrue(s['cache']['slot_inverse_already_cached']);self.assertFalse(s['opportunity']['preparation_only_has_identified_enough_source_space']);self.assertGreater(s['opportunity']['all_non_native_support_free_optimistic_ns'],50000000)
 def test_physical_units_are_separate_and_empty_channels_stay_null(self):
  rows=[c['result']for c in self.case['cases']];units=p.per_axis(rows)
  self.assertEqual(units[2]['unit'],'m');self.assertEqual(units[4]['unit'],'rad');self.assertIsNone(units[0]['maximum_widening']);self.assertEqual(units[0]['signed_proofs'],0);self.assertGreater(units[4]['maximum_widening'],1.)
 def test_scope_remains_original_full_P_and_no_new_producer(self):
  s=self.case['summary'];self.assertEqual(s['models'],275);self.assertEqual(s['original_physical_rows'],105486);self.assertEqual(s['groups'],24);self.assertTrue(s['no_new_LP_or_source']);self.assertTrue(s['new_runtime_C_not_constructed']);self.assertTrue(self.case['not_runtime_discovery_input'])

if __name__=='__main__':unittest.main()
