"""Additional same-case parameters and proposed conjunction tests; no mission execution."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
import evaluate_full_static as full


class ProposedFullReaderTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.case = Path(self.temp.name)
        self.saved = dict(schema='COMPILED_PINNED_PX4_NATIVE_DEFAULTS_V1', thrust_scale_n=29.43,
            parameters={key:dict(default=float(np.float32(value))) for key,value in full.NATIVE_DEFAULTS.items()})
        self.save()

    def save(self):
        (self.case/'native_parameters.json').write_text(json.dumps(self.saved,allow_nan=False)+'\n')

    def stages(self):
        return {key:dict(status='PASS',case_identity='a'*64) for key in
            ['source','nmpc','capture','physical','continuous','upstream','proposed_approach','source_usage']}

    def test_compiled_float32_export_is_bound_to_exact_original_defaults(self):
        parameters,report=full.check_native_parameters(self.case)
        self.assertEqual(parameters,self.saved['parameters']);self.assertEqual(report['parameters'],24)
        self.assertEqual(report['sha256'],full.sha(self.case/'native_parameters.json'))
        self.assertTrue(report['compiled_float32_defaults_match_original_pinned_contract'])
        self.assertNotEqual(parameters['MPC_XY_P']['default'],.95)

    def test_changed_missing_extra_boolean_or_legacy_parameter_exports_fail_closed(self):
        changes=[lambda v:v.update(schema='OTHER'),lambda v:v.update(thrust_scale_n=30.),
            lambda v:v['parameters'].pop('MC_YAW_P'),lambda v:v['parameters'].update(EXTRA={'default':1}),
            lambda v:v['parameters']['MPC_Z_P'].update(default=True),
            lambda v:v['parameters']['MPC_XY_P'].update(default=.95),
            lambda v:v['parameters']['MPC_THR_HOVER'].update(default=.51),
            lambda v:v['parameters']['MPC_Z_P'].update(source='unbound')]
        original=copy.deepcopy(self.saved)
        for change in changes:
            with self.subTest(change=change):
                self.saved=copy.deepcopy(original);change(self.saved);self.save()
                with self.assertRaises(full.Rejected):full.check_native_parameters(self.case)

    def test_same_case_raw_identity_includes_actual_native_parameter_bytes(self):
        first=full.case_identity(self.case,required=False)
        self.assertEqual([row['name'] for row in first['members']],['native_parameters.json'])
        self.saved['parameters']['MPC_Z_P']['default']=2.;self.save()
        second=full.case_identity(self.case,required=False)
        self.assertNotEqual(first['case_identity'],second['case_identity'])
        (self.case/'native_parameters.json').unlink()
        with self.assertRaises(full.Rejected):full.check_native_parameters(self.case)

    def test_old_six_passes_without_new_stage_are_insufficient(self):
        stages=self.stages();stages.pop('proposed_approach')
        self.assertFalse(full.combine('a'*64,stages)['offline_static_functional_pass'])

    def test_new_stage_conjoins_all_old_gates_and_does_not_claim_strict(self):
        stages=self.stages();result=full.combine('a'*64,stages)
        self.assertTrue(result['offline_static_functional_pass'])
        self.assertFalse(result['qualified_adoption']);self.assertFalse(result['strict_timing_run_complete'])
        for gate in stages:
            with self.subTest(gate=gate):
                broken=copy.deepcopy(stages);broken[gate]['status']='FAIL'
                self.assertFalse(full.combine('a'*64,broken)['offline_static_functional_pass'])
        stages['proposed_approach']['case_identity']='b'*64
        self.assertFalse(full.combine('a'*64,stages)['offline_static_functional_pass'])

    def test_full_source_is_required_before_additional_causal_audit(self):
        with patch.object(full.proposed_approach_audit,'audit_approach_events') as audit:
            with self.assertRaisesRegex(full.Rejected,'COMPLETE_SOURCE_MATHEMATICS'):
                full.verify_proposed_approach(self.case,{},[],{},'FAIL')
            audit.assert_not_called()

    def test_entry_policy_requires_summary_identity_and_cannot_downgrade(self):
        for summary in [{}, {'entry_information_policy':'legacy'}, {'entry_information_policy':True}]:
            with self.assertRaises(full.Rejected):full.entry_policy_data({},summary)
        selected=full.entry_policy_data({'physical':[1.]},
            {'entry_information_policy':'observed_entry_information_v1'})
        self.assertEqual(selected['entry_information_policy'],'observed_entry_information_v1')
        with self.assertRaises(full.Rejected):
            full.entry_policy_data({'entry_information_policy':'other'},
                {'entry_information_policy':'observed_entry_information_v1'})

    def test_additional_stage_calls_shared_auditor_with_case_parameters_and_publications(self):
        data={'physical':[1.]};events=[{'kind':'example'}];publications={101:{'sequence':100}}
        report=dict(status='PASS_PROPOSED_CAUSAL_AUDIT_ONLY',full_offline_functional_pass=False)
        with patch.object(full.proposed_approach_audit,'audit_approach_events',return_value=report) as audit:
            result=full.verify_proposed_approach(self.case,data,events,publications,'PASS')
        audit.assert_called_once_with(self.case,data,events,publications,self.saved['parameters'],None)
        self.assertEqual(result['status'],'PASS');self.assertFalse(result['full_offline_functional_pass'])
        with patch.object(full.proposed_approach_audit,'audit_approach_events',return_value={'status':'PASS'}):
            with self.assertRaisesRegex(full.Rejected,'SEQUENCE_AUDIT_NOT_PASSED'):
                full.verify_proposed_approach(self.case,data,events,publications,'PASS')

    def test_new_policy_requires_independent_handover_conjunction(self):
        data={'physical':[1.],'entry_information_policy':'observed_entry_information_v1'}
        events=[{'kind':'example'}];publications={};frames=[{'tick':3}]
        report=dict(status='PASS_PROPOSED_CAUSAL_AUDIT_ONLY',full_offline_functional_pass=False)
        import early_handover_audit
        with patch.object(full.proposed_approach_audit,'audit_approach_events',return_value=report), \
             patch.object(early_handover_audit,'audit_early_handover',side_effect=early_handover_audit.Rejected('HANDOVER_MISSING_REQUEST')) as audit:
            with self.assertRaisesRegex(ValueError,'HANDOVER_MISSING_REQUEST'):
                full.verify_proposed_approach(self.case,data,events,publications,'PASS',frames)
        audit.assert_called_once_with(data,events,frames,publications,None)

    def test_new_policy_success_keeps_handover_component_separate_from_landing(self):
        data={'physical':[1.],'entry_information_policy':'observed_entry_information_v1'}
        events=[];publications={};frames=[]
        report=dict(status='PASS_PROPOSED_CAUSAL_AUDIT_ONLY',full_offline_functional_pass=False)
        component=dict(status='PASS_EARLY_HANDOVER_CAUSAL_COMPONENT_ONLY',full_functional_pass=False,terminal_adoptions=0)
        import early_handover_audit
        with patch.object(full.proposed_approach_audit,'audit_approach_events',return_value=report), \
             patch.object(early_handover_audit,'audit_early_handover',return_value=component):
            result=full.verify_proposed_approach(self.case,data,events,publications,'PASS',frames)
        self.assertEqual(result['entry_handover'],component)
        self.assertFalse(result['entry_handover']['full_functional_pass'])

    def test_new_audit_rejection_is_recorded_while_original_chain_still_executes(self):
        manifest=dict(case_identity='a'*64,members=[])
        data={};summary={'capture_Tc':-1.,'stop':'NO_CAPTURE'}
        mission={'entry_information_policy':'observed_entry_information_v1',
            'forecast_continuity_policy':'certified_forecast_continuity_v1'}
        values={'command.json':{},'process_result.json':{},'runner_result.json':{'source_request_count':1},
            full.NAME+'_contact_input.json':data,full.NAME+'_contact_summary.json':summary,
            full.NAME+'_summary.json':mission}
        (self.case/'process_result.json').write_text('{}')
        with patch.object(full,'case_identity',return_value=manifest),patch.object(full,'persist_identity'),\
             patch.object(full,'read',side_effect=lambda p:values[Path(p).name]),\
             patch.object(full,'records',side_effect=lambda p:iter([{}] if Path(p).name=='source_frames.jsonl' else [])),\
             patch.object(full,'check_original_contract'),patch.object(full,'verify_sources',return_value=({},dict(status='PASS'))),\
             patch.object(full,'verify_upstream',return_value=dict(status='PASS')),\
             patch.object(full.source_usage_audit,'audit_source_usage',
                 side_effect=full.source_usage_audit.Rejected('BAD_SOURCE_USE')) as source_use,\
             patch.object(full,'verify_proposed_approach',side_effect=full.proposed_approach_audit.Rejected('BAD_P_SEQUENCE')),\
             patch.object(full,'causal_controls',return_value=({}, {}, {}, [])) as causal,\
             patch.object(full,'replay_physics',return_value=(dict(status='PASS'),{},{})) as physical,\
             patch.object(full,'check_sensor_frames',return_value={}),\
             patch.object(full,'verify_nmpc',return_value=dict(status='PASS')) as nmpc:
            result=full.evaluate(self.case)
        self.assertEqual(result['stages']['source_usage']['reason'],'BAD_SOURCE_USE')
        source_use.assert_called_once_with(
            {'forecast_continuity_policy':mission['forecast_continuity_policy'],
             'postcapture_cache_tail_policy':None},summary,[],[{}],{})
        self.assertEqual(result['stages']['proposed_approach']['status'],'FAIL')
        self.assertIn('BAD_P_SEQUENCE',result['stages']['proposed_approach']['reason'])
        causal.assert_called_once();physical.assert_called_once();nmpc.assert_called_once()
        self.assertFalse(result['offline_static_functional_pass'])


if __name__=='__main__':unittest.main()
