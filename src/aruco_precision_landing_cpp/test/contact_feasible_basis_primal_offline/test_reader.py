"""Reader rejection tests; synthetic only, never executes the fixed native experiment."""
import copy
import unittest
import read_pair as r
class Reader(unittest.TestCase):
 def test_exact_full_rhs_residual(self):
  x=r.proof([[1.,0.]],[.5],[1.,1.],[1.],1.5);self.assertEqual(x['residual_l1'],'1')
 def test_optimistic_bound_rejected(self):
  with self.assertRaises(ValueError):r.proof([[1.,0.]],[.5],[1.,1.],[1.],1.499999)
 def test_negative_and_nonfinite_rejected(self):
  for w in(-1.,float('nan'),float('inf')):
   with self.assertRaises(ValueError):r.proof([[1.]],[.5],[1.],[w],2.)
 def test_current_rhs_is_used(self):
  with self.assertRaises(ValueError):r.proof([[1.]],[.75],[1.],[1.],.5)
 def test_parent_clock_and_all_cost_gates(self):
  t=dict(all_output_flush_included=True,complete_core_ms=25.);p=dict(exit=0,failure=None,parent_through_fsync_ms=450.);self.assertTrue(r.clocks(t,p))
  for k in('complete_core_ms','all_output_flush_included'):
   bad=copy.deepcopy(t);bad[k]=25.1 if k=='complete_core_ms'else False
   if k=='complete_core_ms':self.assertFalse(r.clocks(bad,p))
   else:
    with self.assertRaises(ValueError):r.clocks(bad,p)
  for x in(None,-1.,24.):
   with self.assertRaises(ValueError):r.clocks(t,{**p,'parent_through_fsync_ms':x})
 def test_coefficient_direction_and_final_P_label(self):
  m={'spec':{'scale':[1.]*7,'harmonic':True}};v={'q':[0.,0.,-1.,0.,0.,0.,0.],'slot':18,'kind':'coefficient_final_P'};r.direction(m,v)
  for bad in({**v,'kind':'current'},{**v,'q':[1.]*7},{**v,'slot':22}):
   with self.assertRaises(ValueError):r.direction(m,bad)

class FailurePrefix(unittest.TestCase):
 def test_truncated_stream_is_reported_not_dropped(self):
  import tempfile
  from pathlib import Path
  with tempfile.TemporaryDirectory()as td:
   p=Path(td)/'raw.cpj';p.write_bytes(b'CPJCB001\x00')
   rows,error,offset=r.read_stream(p);self.assertEqual(rows,[]);self.assertIsNotNone(error);self.assertEqual(offset,9)
 def test_failed_backend_keeps_box_and_failed_bound_null(self):
  m={'problem':{'columns':2,'a':[1.,0.],'b':[.5]}};x={'q':[1.,1.],'rows':[],'weights':[],'sparse_bound':2.,'bound':2.,'backend_attempted':True,'used_backend':False,'backend':{'valid':False,'bound':None}}
  r.certificate(m,x);x['backend']['bound']=1.
  with self.assertRaises(ValueError):r.certificate(m,x)
 def test_cpu_kill_cannot_have_success_clock(self):
  with self.assertRaises(ValueError):r.clocks(dict(all_output_flush_included=True,complete_core_ms=1.),dict(exit=-9,failure=None,parent_through_fsync_ms=2.))

class ActualStopped(unittest.TestCase):
 def setUp(self):
  import json,lzma
  from pathlib import Path
  self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_feasible_basis.json.xz').read_bytes()))
 def test_first_real_quality_counterexample_stays_failed(self):
  x=self.case;self.assertEqual(x['comparison']['id'],45);self.assertFalse(x['comparison']['quality']);self.assertGreater(x['comparison']['delta'],1e-9)
  for mode in(0,1):self.assertEqual(r.certificate(x['model'],x['pair'][mode]),x['proofs'][mode])
 def test_timeout_prefix_and_null_full_baseline_are_preserved(self):
  x=self.case['report'];self.assertFalse(x['complete_pair']);self.assertFalse(x['pass_math']);self.assertTrue(x['pass_all_emitted_complete_certificates']);self.assertEqual(x['counts'][0]['exit'],-9);self.assertEqual(x['counts'][0]['complete_query_records'],2472);self.assertEqual(x['counts'][0]['decode_error'],'truncated payload');self.assertIsNone(x['counts'][0]['native_total']);self.assertIsNone(x['counts'][0]['complete_core_ms']);self.assertIsNone(x['native_half_gate']);self.assertIsNone(x['quality_full_pair_gate'])
 def test_completed_candidate_cannot_override_cost_or_quality(self):
  x=self.case['report'];self.assertEqual(x['counts'][1]['complete_query_records'],2738);self.assertEqual(x['counts'][1]['native_total'],513);self.assertEqual(x['counts'][1]['transferred'],2097);self.assertGreater(x['counts'][1]['complete_core_ms'],25.);self.assertGreater(x['counts'][1]['complete_parent_ms'],450.);self.assertGreater(x['paired_launcher_total_ms'],450.);self.assertEqual(len(x['quality_fail_ids']),36);self.assertFalse(x['development_pass'])
 def test_source_clocks_and_windows_remain_unexecuted(self):
  x=self.case['report']
  for k in('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(x[k])
  for k in('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(x[k])
 def test_stopped_cli_refuses_original_experiment(self):
  import subprocess
  from pathlib import Path
  p=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP',p.stderr);self.assertEqual(p.stdout,b'')

if __name__=='__main__':unittest.main()
