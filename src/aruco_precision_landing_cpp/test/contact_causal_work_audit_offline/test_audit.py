"""Reject incomplete or fictional causal work before reading retained source streams."""
import copy,unittest
from audit import timeline,counts,require,unexecuted,publications_match

class Audit(unittest.TestCase):
    def setUp(self):
        self.worker=dict(id=193,scheduled_ns=0,received_ns=2,computed_ns=30)
        self.receipt=dict(id=193,received_ns=40,decoded_ns=50,taken_ns=60)
        self.send=dict(id=193,scheduled_ns=0,started_ns=1,completed_ns=3)
        self.pub=dict(id=193,scheduled_ns=0,prepared_ns=49_000_000,flushed_ns=50_000_000)
    def row(self):return timeline(self.worker,self.receipt,self.send,self.pub,['same']*4)
    def test_send_to_all_may_finish_after_first_worker_receives(self):
        self.assertEqual(self.row()['stages_ns'],[1,1,28,10,10,10])
    def test_49_and_50_ms_are_distinct_and_strict(self):
        self.receipt['decoded_ns']=49_000_000;self.receipt['taken_ns']=50_000_000
        self.assertTrue(self.row()['decoded_by_49ms']);self.assertTrue(self.row()['decoded_by_50ms'])
        self.receipt['decoded_ns']+=1;self.assertFalse(self.row()['decoded_by_49ms']);self.assertTrue(self.row()['decoded_by_50ms'])
        self.receipt['taken_ns']=self.receipt['decoded_ns']=50_000_001;self.assertFalse(self.row()['decoded_by_50ms'])
    def test_h0_publication_may_precede_late_data_without_qualifying_it(self):
        self.receipt.update(received_ns=90_000_000,decoded_ns=95_000_000,taken_ns=96_000_000)
        self.assertFalse(self.row()['decoded_by_50ms'])
    def test_nonfinite_or_bool_or_float_timestamps_reject(self):
        for value in (float('nan'),float('inf'),True,1.0):
            self.worker['computed_ns']=value
            with self.assertRaises(ValueError):self.row()
    def test_negative_stage_rejects(self):
        self.worker['computed_ns']=1
        with self.assertRaises(ValueError):self.row()
    def test_wrong_frame_or_scheduled_clock_rejects(self):
        self.receipt['id']=192
        with self.assertRaises(ValueError):self.row()
        self.receipt['id']=193;self.pub['scheduled_ns']=1
        with self.assertRaises(ValueError):self.row()
    def test_missing_clock_is_not_zero(self):
        del self.worker['computed_ns']
        with self.assertRaises((KeyError,ValueError)):self.row()
    def test_cross_run_costs_cannot_form_one_measured_pipeline(self):
        with self.assertRaises(ValueError):timeline(self.worker,self.receipt,self.send,self.pub,['same','other','same','same'])
    def test_logged_and_unlogged_counts_close_without_false_current_lp_label(self):
        d=counts(dict(calls=2738,backend_calls=290,cached=100),dict(calls=992,backend_calls=124,cached=50))
        self.assertEqual(d['unlogged_calls'],1746);self.assertEqual(d['unlogged_backend_calls'],166);self.assertIsNone(d['current_only_backend_calls'])
    def test_negative_or_overspecified_or_noninteger_counts_reject(self):
        for total,cap in [(dict(calls=1,backend_calls=2,cached=0),dict(calls=0,backend_calls=0,cached=0)),(dict(calls=1,backend_calls=0,cached=0),dict(calls=2,backend_calls=0,cached=0)),(dict(calls=True,backend_calls=0,cached=0),dict(calls=0,backend_calls=0,cached=0))]:
            with self.assertRaises(ValueError):counts(total,cap)
    def test_unexecuted_stays_null(self):
        d={k:None for k in ('query_start_ns','query_complete_ns','merge_complete_ns','global_groups')};unexecuted(d)
        for k in d:
            bad=copy.deepcopy(d);bad[k]=0
            with self.assertRaises(ValueError):unexecuted(bad)
    def test_unknown_costs_do_not_become_zero_or_measured_savings(self):
        require(None is None,'unknown');d=counts(dict(calls=6,backend_calls=0,cached=0),dict(calls=0,backend_calls=0,cached=0));self.assertIsNone(d['current_only_backend_calls']);self.assertNotIn('saved_ms',d)
    def test_publication_payload_precedes_flush_annotation(self):
        before=dict(id=193,prepared_ns=10,H_s=0);publications_match([before],[dict(before,flushed_ns=11)])
    def test_publication_fields_and_only_one_post_flush_annotation_are_required(self):
        before=dict(id=193,prepared_ns=10,H_s=0)
        for after in (dict(before,flushed_ns=9),dict(before,flushed_ns=11,H_s=1),dict(before,flushed_ns=11,extra=1),dict(before)):
            with self.assertRaises(ValueError):publications_match([before],[after])
    def test_publication_missing_last_frame_is_not_accepted(self):
        with self.assertRaises(ValueError):publications_match([], [dict(id=193,prepared_ns=10,flushed_ns=11)])

class RetainedDecision(unittest.TestCase):
    def setUp(self):
        import lzma,json
        from pathlib import Path
        self.d=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/cost_still_unknown.json.xz').read_bytes()))
    def test_complete_audit_cannot_qualify_late_source(self):
        d=self.d;self.assertTrue(d['audit_pass']);self.assertEqual(d['records'],47657);self.assertEqual(d['models'],275);self.assertEqual(d['owner_frame_count'],3012);self.assertEqual(d['last193_decoded_latency_ns'],95515614);self.assertFalse(d['source_gate_pass']);self.assertFalse(d['adoptable']);self.assertFalse(d['full_offline_goal_pass'])
    def test_no_initialization_or_slow_sample_is_removed(self):
        d=self.d;self.assertEqual(d['all_initialization_steps'],1929);self.assertEqual(d['late_worker_computed'],286);self.assertEqual(d['late_parent_decoded'],295);self.assertEqual(len(d['source_clocks']['publication_over_50ms']),16)
    def test_missing_stage_cost_is_unknown_not_free(self):
        d=self.d;self.assertTrue(all(v is None for v in d['unknown_costs'].values()));self.assertIsNone(d['counts193']['current_only_backend_calls']);self.assertIsNone(d['observation_to_publication_ms']);self.assertFalse(d['new_queries_executed']);self.assertFalse(d['new_complete_window_executed'])
    def test_exact_current_and_coefficient_call_classification_preserves_unknown_native_split(self):
        d=self.d['query_dependency'];self.assertEqual(d['current_calls'],1650);self.assertEqual(d['coefficient_calls'],1088);self.assertEqual(d['coefficient_calls_without_cap_change'],96);self.assertIsNone(d['current_only_native_calls_all_owners']);critical=next(o for o in d['per_owner']if(o['axis'],o['owner'])==(4,2));self.assertTrue(critical['all_coefficient_calls_logged']);self.assertEqual(critical['current_only_native_calls'],34);self.assertIsNone(critical['current_only_support_ns'])
    def test_ancillary_hash_gap_is_not_rewritten_as_historical_identity(self):
        d=self.d['historical_ancillary_inventory_gap'];self.assertEqual(set(d['first_fixed_before_this_audit']),{'receipts.jsonl','publications.jsonl'});self.assertTrue(d['not_claimed_as_20261024_recorded_hashes'])

if __name__=='__main__':unittest.main()
