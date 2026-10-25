"""Diagnostic schemas cannot become a source gate or hide original numerical changes."""
import copy,unittest
import read_cost as r

def frame():
    stages={k:dict(calls=0,wall_ns=0,thread_cpu_ns=0,exceptions=0)for k in r.STAGES};supports={k:dict.fromkeys(r.FIELDS,0)for k in r.KINDS}
    d=dict(valid=True,source_gate_pass=False,phase='after_original_computed_before_owner_frame_emit',stages=stages,supports=supports,owner_frame_emit_after_snapshot_ns=None,unclassified_builder_prime_support_ns=None)
    return dict(record='owner_frame',id=193,generation=0,scheduled_ns=0,received_ns=1,computed_ns=100,value=dict(complete=False,H_s=0,calls=0,cached=0,backend_calls=0),causal_cost_diagnostic=d)

class Reader(unittest.TestCase):
    def test_empty_measurement_is_not_free_unmeasured_work(self):
        d=r.validate(frame());self.assertEqual(d['unclassified_worker_ns'],99);self.assertIsNone(d['owner_frame_output_after_snapshot_ns'])
    def test_negative_nonfinite_bool_and_overflow_intervals_reject(self):
        for x in (-1,float('nan'),float('inf'),True,1<<64):
            e=frame();e['causal_cost_diagnostic']['stages']['result_json'].update(calls=1,wall_ns=x)
            with self.assertRaises(ValueError):r.validate(e)
    def test_missing_category_and_invalid_flag_reject(self):
        e=frame();del e['causal_cost_diagnostic']['supports']['predict_current']
        with self.assertRaises(ValueError):r.validate(e)
        e=frame();e['causal_cost_diagnostic']['valid']=False
        with self.assertRaises(ValueError):r.validate(e)
    def test_original_counter_mismatch_is_not_masked(self):
        e=frame();e['value']['calls']=1
        with self.assertRaises(ValueError):r.validate(e)
    def test_more_measured_work_than_frame_or_fake_native_rejects(self):
        e=frame();e['causal_cost_diagnostic']['stages']['result_json'].update(calls=1,wall_ns=100)
        with self.assertRaises(ValueError):r.validate(e)
        e=frame();e['causal_cost_diagnostic']['supports']['predict_current']['native_total_ns']=1
        with self.assertRaises(ValueError):r.validate(e)
    def test_wrong_quantization_error_bound_rejects(self):
        e=frame();e['causal_cost_diagnostic']['supports']['predict_current']['total_error_bound_ns']=1
        with self.assertRaises(ValueError):r.validate(e)
    def test_no_source_success_or_zero_for_unmeasured_output(self):
        for key,value in [('source_gate_pass',True),('owner_frame_emit_after_snapshot_ns',0),('unclassified_builder_prime_support_ns',0)]:
            e=frame();e['causal_cost_diagnostic'][key]=value
            with self.assertRaises(ValueError):r.validate(e)
    def test_only_new_diagnostic_namespace_is_removed(self):
        old=frame();old.pop('causal_cost_diagnostic');new=frame();self.assertEqual(r.semantic(old,False),r.semantic(new,True));new['value']['H_s']=.1;self.assertNotEqual(r.semantic(old,False),r.semantic(new,True))
    def test_physical_clock_revision_and_bound_changes_remain_visible(self):
        old=frame();old.pop('causal_cost_diagnostic');old['value'].update(observed=1009.65,revision=7,bound=.2)
        for key in ('observed','revision','bound'):
            new=copy.deepcopy(old);new['causal_cost_diagnostic']=frame()['causal_cost_diagnostic'];new['value'][key]+=1;self.assertNotEqual(r.semantic(old,False),r.semantic(new,True))
    def test_measurement_on_wrong_record_or_baseline_is_not_accepted(self):
        e=frame();e['record']='event'
        with self.assertRaises(ValueError):r.semantic(e,True)
        with self.assertRaises(ValueError):r.semantic(frame(),False)

class RetainedDiagnostic(unittest.TestCase):
    def setUp(self):
        import json,lzma
        from pathlib import Path
        self.d=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/support_work_dominates.json.xz').read_bytes()))
    def test_math_and_coverage_are_not_source_or_task_qualification(self):
        d=self.d;self.assertTrue(d['all_original_math_bits_equal']);self.assertEqual(d['records'],47657);self.assertEqual(d['models'],275)
        for k in ('full_offline_goal_pass','source_gate_pass','adoptable','new_complete_window_executed'):self.assertFalse(d[k])
        for k in ('handover_ms','command_adoption_ms'):self.assertIsNone(d[k])
    def test_all_slow_frames_initialization_and_native_categories_remain(self):
        d=self.d;self.assertEqual(d['owner_frames'],3012);self.assertEqual(d['initialization_steps'],1929);self.assertEqual(d['slow_computed_count'],362);self.assertEqual(d['slow_parent_decode_count'],367);self.assertEqual(len(d['slow_publication_ids']),22);self.assertEqual(d['current_native193'],165);self.assertEqual(d['coefficient_native193'],125);self.assertEqual(d['coefficient_native_without_cap_event193'],1)
    def test_logging_and_allocation_alone_cannot_override_full_budget(self):
        d=self.d['opportunity'];self.assertGreater(d['current_plus_coefficient_ns'],50_000_000);self.assertGreater(d['all_measured_logging_and_post_snapshot_parent_free_ns'],50_000_000);self.assertTrue(d['not_50ms_qualification'])
    def test_nested_emit_is_not_added_twice_and_measurement_is_not_old_source(self):
        d=self.d;critical=d['cost']['critical193'];self.assertGreater(critical['callback_ms'],critical['event_emit_nested_ms']);self.assertAlmostEqual(critical['begin_ms']+critical['worker_ms']+critical['post_snapshot_to_parent_ms'],critical['full_decode_ms']);self.assertTrue(d['cost']['not_a_performance_qualification']);self.assertTrue(d['measurement_code_cpp_unchanged_after_model_run'])
    def test_completed_diagnostic_cli_is_locked(self):
        import subprocess
        from pathlib import Path
        p=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP',p.stderr)

if __name__=='__main__':unittest.main()
