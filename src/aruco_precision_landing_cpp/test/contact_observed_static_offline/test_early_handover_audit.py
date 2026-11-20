"""Finite causal checks only; saved real APIs are composed, never a Source receipt or mission."""
import copy
import json
from pathlib import Path
import unittest
from early_handover_audit import Rejected, audit_early_handover

HERE = Path(__file__).resolve().parent


class HandshakeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reference = json.loads((HERE/'fixtures/handover_reference.json').read_text())
        assert cls.reference['scope'] == 'COMPOSED_REAL_API_COMPONENT_DATA_NOT_SOURCE_OR_MISSION'

    def make(self):
        return copy.deepcopy(self.reference['arguments'])

    def audit(self, args):
        return audit_early_handover(**args)

    def kind(self, args, name):
        return next(v for v in args['events'] if v['kind'] == name)

    def test_positive_saved_real_calls_bind_current_second_witness(self):
        r = self.audit(self.make())
        self.assertEqual(r['requests'], 1)
        self.assertEqual(r['terminal_adoptions'], 1)
        self.assertFalse(r['full_functional_pass'])

    def wire_endpoints(self,args):
        for event in args['events']:
            if event['kind']=='OBSERVED_ENDPOINT_RESULTS':
                for row in event['endpoints']:
                    row['eligible']=int(row['eligible'])
                    if row['status'] is not None:row['solver']=int(row['solver'])
        return args

    def test_actual_ostream_integer_endpoints_preserve_saved_handover_source_types(self):
        try:result=self.audit(self.wire_endpoints(self.make()))
        except Rejected as error:self.fail('Actual ostream integer wire was rejected: '+str(error))
        self.assertEqual(result['requests'],1)
        self.assertEqual(result['terminal_adoptions'],1)
        self.assertFalse(result['full_functional_pass'])

    def test_only_endpoint_wire_fields_allow_integer_truth_not_feedback_flags(self):
        for field in ['eligible','solver']:
            for bad in [False,0,2,1.0,'1',None]:
                a=self.make();row=next(e for e in a['events'] if e['kind']=='OBSERVED_ENDPOINT_RESULTS')['endpoints'][0]
                row[field]=bad
                with self.subTest(field=field,bad=bad),self.assertRaises(Rejected):self.audit(a)
        a=self.wire_endpoints(self.make())
        flags=self.kind(a,'BODY_RATES_FEEDBACK')['feedback']['control']
        names=[key for key in flags if key.startswith('flag_')]
        self.assertEqual(len(names),13)
        for name in names:
            bad=self.wire_endpoints(self.make());value=self.kind(bad,'BODY_RATES_FEEDBACK')['feedback']['control']
            value[name]=int(value[name])
            with self.subTest(flag=name),self.assertRaisesRegex(Rejected,'RAW_BODY_RATE_FLAGS'):self.audit(bad)

    def test_integer_first_bound_still_requires_the_original_request(self):
        a=self.wire_endpoints(self.make())
        authority={'EARLY_HANDOVER_REQUEST','BODY_REQUEST_ACCEPTED','BODY_RATES_FEEDBACK','HANDOVER_HOLD'}
        a['events']=[e for e in a['events'] if e['kind'] not in authority and
                     not(e['kind']=='ADOPT' and e['producer']=='TERMINAL')]
        with self.assertRaisesRegex(Rejected,'FIRST_BOUND_WITHOUT_REQUEST'):self.audit(a)

    def test_checker_does_not_modify_case_inputs(self):
        a=self.make();before=copy.deepcopy(a);self.audit(a);self.assertEqual(a,before)

    def test_missing_new_policy_cannot_downgrade(self):
        a = self.make();a['data'].pop('entry_information_policy')
        with self.assertRaises(Rejected):self.audit(a)

    def test_delete_each_authority_record(self):
        for kind in ['EARLY_HANDOVER_REQUEST','BODY_REQUEST_ACCEPTED','BODY_RATES_FEEDBACK','HANDOVER_HOLD']:
            a = self.make();a['events'] = [v for v in a['events'] if v['kind'] != kind]
            with self.subTest(kind=kind),self.assertRaises(Rejected):self.audit(a)

    def test_duplicate_initial_authority_does_not_replace_anchor(self):
        for kind in ['EARLY_HANDOVER_REQUEST','BODY_REQUEST_ACCEPTED','BODY_RATES_FEEDBACK','HANDOVER_HOLD']:
            a = self.make();v = self.kind(a, kind);a['events'].insert(a['events'].index(v), copy.deepcopy(v))
            with self.subTest(kind=kind),self.assertRaises(Rejected):self.audit(a)

    def test_actual_request_and_local_acceptance_are_not_confirmation(self):
        changes = [('EARLY_HANDOVER_REQUEST','owner_after',4),('BODY_REQUEST_ACCEPTED','owner_after',4),
                   ('BODY_REQUEST_ACCEPTED','feedback_yet',True),('BODY_REQUEST_ACCEPTED','request_result',1),
                   ('BODY_REQUEST_ACCEPTED','accepted',False),('EARLY_HANDOVER_REQUEST','terminal_output_eligible',True)]
        for kind,key,value in changes:
            a = self.make();self.kind(a,kind)[key] = value
            with self.subTest(kind=kind,key=key),self.assertRaises(Rejected):self.audit(a)

    def test_clock_epoch_generation_and_next_cycle_are_bound(self):
        for kind,key in [('EARLY_HANDOVER_REQUEST','epoch'),('BODY_REQUEST_ACCEPTED','epoch'),('BODY_RATES_FEEDBACK','epoch')]:
            a=self.make();self.kind(a,kind)['clock'][key] += 1
            with self.subTest(kind=kind,key=key),self.assertRaises(Rejected):self.audit(a)
        for kind in ['BODY_REQUEST_ACCEPTED','BODY_RATES_FEEDBACK','HANDOVER_HOLD']:
            a=self.make();self.kind(a,kind)['request_generation'] += 1
            with self.subTest(kind=kind),self.assertRaises(Rejected):self.audit(a)
        for key in ['time','cycle']:
            a=self.make();self.kind(a,'BODY_RATES_FEEDBACK')[key] -= 1
            with self.subTest(key=key),self.assertRaises(Rejected):self.audit(a)
        a=self.make();self.kind(a,'BODY_RATES_FEEDBACK')['clock']['event_sequence']=self.kind(a,'EARLY_HANDOVER_REQUEST')['clock']['event_sequence']
        with self.assertRaises(Rejected):self.audit(a)

    def test_same_cycle_or_pre_request_feedback_is_rejected(self):
        for part in ['status','control']:
            for key in ['sample_time_s','receive_sequence']:
                a=self.make();r=self.kind(a,'EARLY_HANDOVER_REQUEST');t=self.kind(a,'BODY_RATES_FEEDBACK')['feedback'][part]['timing']
                t[key] = r['time'] if key=='sample_time_s' else r['clock']['event_sequence']
                with self.subTest(part=part,key=key),self.assertRaises(Rejected):self.audit(a)
        a=self.make();f=self.kind(a,'BODY_RATES_FEEDBACK');r=self.kind(a,'EARLY_HANDOVER_REQUEST')
        f['time']=f['clock']['now_s']=r['time']+.001;f['cycle']=r['cycle']
        with self.assertRaises(Rejected):self.audit(a)

    def test_raw_status_and_all_flags_are_authoritative(self):
        a=self.make();f=self.kind(a,'BODY_RATES_FEEDBACK')
        mutations=[('status','message_version',0),('status','nav_state',0),('status','arming_state',1),('status','failsafe',True),
                   ('control','message_version',4),('control','message_version',False)]
        mutations += [('control',k,not v) for k,v in f['feedback']['control'].items() if k.startswith('flag_')]
        for part,key,value in mutations:
            a=self.make();self.kind(a,'BODY_RATES_FEEDBACK')['feedback'][part][key]=value
            with self.subTest(part=part,key=key),self.assertRaises(Rejected):self.audit(a)

    def test_invalid_raw_feedback_timing_is_rejected(self):
        for part in ['status','control']:
            for key,value in [('valid',False),('source',''),('epoch',0),('sample_time_s',float('nan')),('receive_time_s',float('inf'))]:
                a=self.make();self.kind(a,'BODY_RATES_FEEDBACK')['feedback'][part]['timing'][key]=value
                with self.subTest(part=part,key=key),self.assertRaises(Rejected):self.audit(a)
        a=self.make();f=self.kind(a,'BODY_RATES_FEEDBACK');f['feedback']['status']['timing']['receive_time_s']=f['time']+.1
        with self.assertRaises(Rejected):self.audit(a)

    def test_hold_and_cache_are_bound_without_borrowed_path_permission(self):
        for key in ['cache','old','state']:
            a=self.make();self.kind(a,'HANDOVER_HOLD')[key][0] += .01
            with self.subTest(key=key),self.assertRaises(Rejected):self.audit(a)
        for key,value in [('end',1028.025),('Source_or_Proposed_path_qualified',True),('adoption_sequence',999),('producer','TERMINAL')]:
            a=self.make();self.kind(a,'HANDOVER_HOLD')[key]=value
            with self.subTest(key=key),self.assertRaises(Rejected):self.audit(a)
        a=self.make();self.kind(a,'BODY_RATES_FEEDBACK')['cache'][0] += .01
        with self.assertRaises(Rejected):self.audit(a)

    def test_hidden_adoption_or_first_bound_control_used_early_is_rejected(self):
        a=self.make();adopts=[v for v in a['events'] if v['kind']=='ADOPT'];late=copy.deepcopy(adopts[-1])
        r=self.kind(a,'EARLY_HANDOVER_REQUEST');late['time']=r['time']+.01
        a['events'].insert(a['events'].index(self.kind(a,'HANDOVER_HOLD')),late)
        with self.assertRaises(Rejected):self.audit(a)
        a=self.make();adopts=[v for v in a['events'] if v['kind']=='ADOPT'];adopts[-1]['time']=self.kind(a,'EARLY_HANDOVER_REQUEST')['time']
        with self.assertRaises(Rejected):self.audit(a)

    def test_second_bound_is_current_distinct_tick_same_T_and_actual_control(self):
        for key,value in [('selected_time',1028.6),('state',0),('owner',4),('time',1028.)]:
            a=self.make();[v for v in a['events'] if v['kind']=='PLAN'][-1][key]=value
            with self.subTest(key=key),self.assertRaises(Rejected):self.audit(a)
        a=self.make();[v for v in a['events'] if v['kind']=='PLAN'][-1]['new_command'][0] += .01
        with self.assertRaises(Rejected):self.audit(a)
        a=self.make();[v for v in a['events'] if v['kind']=='OBSERVED_ENDPOINT_RESULTS'][-1]['endpoints'][0]['status']=3
        with self.assertRaises(Rejected):self.audit(a)
        a=self.make();a['publications'][1]['origin_s'] -= .05
        with self.assertRaises(Rejected):self.audit(a)

    def test_soft_cancel_cannot_be_followed_by_terminal_adoption(self):
        a=self.make();r=self.kind(a,'EARLY_HANDOVER_REQUEST')
        a['events'].insert(-2,dict(kind='EARLY_HANDOVER_CANCEL',time=r['time']+.05,cycle=r['cycle']+1,reason='SAFE_ABORT_NOT_RECOVERY',task_state=3))
        with self.assertRaises(Rejected):self.audit(a)

    def test_accepted_only_is_pending_and_never_claims_functional_pass(self):
        a=self.make();r=self.kind(a,'EARLY_HANDOVER_REQUEST')
        a['events']=[v for v in a['events'] if v['kind']!='BODY_RATES_FEEDBACK' and not (v['kind'] in ['PLAN','OBSERVED_ENDPOINT_RESULTS','ADOPT'] and v.get('time',0)>r['time'])]
        a['frames']=a['frames'][:1];a['publications']=a['publications'][:1]
        result=self.audit(a);self.assertEqual(result['terminal_adoptions'],0);self.assertEqual(result['pending_requests'],1)
        self.assertFalse(result['full_functional_pass'])

    def test_hard_recovery_closes_pending_without_changing_original_recovery_protocol(self):
        a=self.make();r=self.kind(a,'EARLY_HANDOVER_REQUEST')
        a['events']=[v for v in a['events'] if not (v['kind'] in ['PLAN','OBSERVED_ENDPOINT_RESULTS','ADOPT'] and v.get('time',0)>r['time'])]
        a['events'].append(dict(kind='RECOVERY_BEGIN',time=1028.05))
        result=self.audit(a);self.assertEqual(result['pending_requests'],0);self.assertEqual(result['closed_without_command'],1)

    def test_later_valid_feedback_is_not_a_duplicate_first_confirmation(self):
        a=self.make();first=copy.deepcopy(self.kind(a,'BODY_RATES_FEEDBACK'));last=[v for v in a['events'] if v['kind']=='ADOPT'][-1]
        first.update(time=1028.1,cycle=first['cycle']+1,owner_before=5,owner_after=5,terminal_output_eligible=True,
                     cache=copy.deepcopy(last['u']),old=copy.deepcopy(last['previous']),cache_time=last['time'],adoption_sequence=last['sequence'],producer='TERMINAL')
        first['clock'].update(now_s=first['time'],event_sequence=first['clock']['event_sequence']+10)
        for part in ['status','control']:
            first['feedback'][part]['timing'].update(sample_time_s=first['time']-.001,receive_time_s=first['time'],receive_sequence=first['clock']['event_sequence'])
        frame=copy.deepcopy(a['frames'][-1]);frame.update(tick=first['cycle'],origin=first['time'],plant_state=copy.deepcopy(first['state']),actual_previous=copy.deepcopy(last['u']))
        a['frames'].append(frame);a['events'].append(first)
        self.assertEqual(self.audit(a)['feedback_records'],2)

    def test_cycle_grid_comparison_does_not_require_different_float_expressions_equal(self):
        a=self.make();old=self.kind(a,'EARLY_HANDOVER_REQUEST')['time']
        begin=1000.+.05*101;end=1000.+.05*102;target=begin+.55
        self.assertNotEqual(begin+.05,end)
        for event in a['events']:
            kind=event['kind']
            if kind=='BODY_REQUEST_ACCEPTED':event['time']=begin+.001
            else:event['time']=end if event['time']>old else begin
            if 'cycle' in event:event['cycle']=102 if event['cycle']==561 else 101
            if 'clock' in event:event['clock']['now_s']=event['time']
            if 'cache_time' in event:event['cache_time']=begin
            if kind=='HANDOVER_HOLD':event['end']=end
            if 'pending_T' in event:event['pending_T']=target
            if 'selected_time' in event:event['selected_time']=target
            if kind=='OBSERVED_ENDPOINT_RESULTS':event['endpoints'][0]['time']=target
            if kind=='BODY_RATES_FEEDBACK':
                for part in ['status','control']:
                    event['feedback'][part]['timing'].update(sample_time_s=end-.001,receive_time_s=end)
        for i,frame in enumerate(a['frames']):frame.update(tick=101+i,origin=begin if i==0 else end)
        for i,pub in enumerate(a['publications']):pub.update(sequence=101+i,origin_s=begin if i==0 else end,observation_time_s=begin if i==0 else end)
        a['data']['initial_cache_time']=begin-.05
        self.audit(a)


class IndependentReviewRegressionTest(unittest.TestCase):
    setUpClass = classmethod(HandshakeTest.setUpClass.__func__)
    make, audit, kind = HandshakeTest.make, HandshakeTest.audit, HandshakeTest.kind

    def test_enum_and_generation_bool_cannot_represent_cpp_metadata(self):
        for kind in ['EARLY_HANDOVER_REQUEST','BODY_REQUEST_ACCEPTED','BODY_RATES_FEEDBACK','HANDOVER_HOLD']:
            fields=['task_generation','request_generation']
            if kind!='HANDOVER_HOLD':fields+=['observed_mode','request_result']
            for key in fields:
                a=self.make();self.kind(a,kind)[key]=True
                with self.subTest(kind=kind,key=key),self.assertRaises(Rejected):self.audit(a)

    def test_first_plan_owner_matches_the_already_successful_real_request(self):
        for owner in [2,True,3.0]:
            a=self.make();[e for e in a['events'] if e['kind']=='PLAN'][0]['owner']=owner
            with self.subTest(owner=owner),self.assertRaises(Rejected):self.audit(a)

    def test_consumed_window_enums_require_cpp_integer_types(self):
        for which,key,value in [(0,'state',False),(1,'state',True),(1,'owner',5.0)]:
            a=self.make();[e for e in a['events'] if e['kind']=='PLAN'][which][key]=value
            with self.subTest(which=which,key=key),self.assertRaises(Rejected):self.audit(a)

    def test_original_hold_end_updates_old_to_cache(self):
        a=json.loads((HERE/'fixtures/old_control_regression_input.json').read_text())
        result=self.audit(a);self.assertEqual(result['terminal_adoptions'],1)

    def test_api_clock_subset_cannot_roll_back_after_recovery(self):
        a=json.loads((HERE/'fixtures/api_clock_subset_forgery_input.json').read_text())
        with self.assertRaises(Rejected):self.audit(a)

    def continuation_case(self):
        """Compose saved real API records with actual old9 Source identities; no mission/proof claim."""
        from test_source_usage_audit import ACTUAL_RECEIPTS
        import source_usage_audit as usage
        a=self.make();begin=1000.+.05*406;following=1000.+.05*407;target=begin+.55
        for event in a['events']:
            kind=event['kind'];old=event['time']
            event['time']=begin+.001 if kind=='BODY_REQUEST_ACCEPTED' else following if old>1028.001 else begin
            if 'cycle' in event:event['cycle']=event['cycle']-560+406
            if 'clock' in event:event['clock']['now_s']=event['time']
            if 'cache_time' in event:event['cache_time']=begin
            if 'pending_T' in event:event['pending_T']=target
            if 'selected_time' in event:event['selected_time']=target
            if kind=='HANDOVER_HOLD':event['end']=following
            if kind=='OBSERVED_ENDPOINT_RESULTS':event['endpoints'][0]['time']=target
            if kind=='PLAN':event.update(offered_times=[target],attempts=1,generation=event.get('task_generation',1),generation_at_request=1)
            if kind=='BODY_RATES_FEEDBACK':
                for part in ['status','control']:
                    event['feedback'][part]['timing'].update(sample_time_s=following-.001,receive_time_s=following)
        a['data']['initial_cache_time']=begin-.05
        a['publications']=[]
        for i,frame in enumerate(a['frames']):
            frame.update(tick=406+i,origin=begin if i==0 else following,
                axis_generation=[0,0,0,1,0,0],zero_compute_delay_assumption=True,observation=dict(available=True),
                body_velocity_omega=frame['actual_previous'][1:])
            p=copy.deepcopy(ACTUAL_RECEIPTS[i]);p['forecast']=[dict(tau=k/200.) for k in range(201)];a['publications'].append(p)
        first=copy.deepcopy(self.kind(a,'BODY_RATES_FEEDBACK'));last=[v for v in a['events'] if v['kind']=='ADOPT'][-1]
        stamp=1000.+.05*408
        first.update(time=stamp,cycle=408,owner_before=5,owner_after=5,terminal_output_eligible=True,
            cache=copy.deepcopy(last['u']),old=copy.deepcopy(last['previous']),cache_time=last['time'],adoption_sequence=last['sequence'],producer='TERMINAL')
        first['clock'].update(now_s=stamp,event_sequence=first['clock']['event_sequence']+10)
        for part in ['status','control']:
            first['feedback'][part]['timing'].update(sample_time_s=stamp-.001,receive_time_s=stamp,receive_sequence=first['clock']['event_sequence'])
        frame=copy.deepcopy(a['frames'][-1]);frame.update(tick=408,origin=stamp,ready=False,observation=dict(available=False),
            plant_state=copy.deepcopy(first['state']),actual_previous=copy.deepcopy(last['u']),body_velocity_omega=last['u'][1:])
        a['frames'].append(frame);a['events'].append(first)
        plan=copy.deepcopy([e for e in a['events'] if e['kind']=='PLAN'][-1]);plan.update(cycle=408,time=stamp)
        a['events'] += [plan,dict(kind='OBSERVED_ENDPOINT_RESULTS',time=stamp,endpoints=[dict(time=target,status=5,eligible=True,solver=True)]),
            dict(kind='ADOPT',time=stamp,sequence=last['sequence']+1,producer='TERMINAL',previous=last['u'],u=last['u'])]
        for frame in a['frames']:
            cycle=frame['tick'];source=cycle if cycle<408 else 407;p=next(p for p in a['publications'] if p['sequence']==source)
            before=next(i for i,e in enumerate(a['events']) if e['kind']=='PLAN' and e['cycle']==cycle)
            prior=[e for e in a['events'][:before] if e['kind']=='ADOPT'][-1]
            use=dict(kind='SOURCE_USE',schema=usage.SCHEMA,forecast_profile='CERTIFIED_HORIZON',phase='WINDOW' if cycle<408 else 'COMMIT',
                role='FRESH_WINDOW' if cycle<408 else 'PINNED_COMMIT',current_tick=cycle,time=frame['origin'],source_tick=source,packet_sequence=source+1,
                epoch=p['epoch'],observation_time=p['observation_time_s'],origin_time=p['origin_s'],publish_time=p['origin_s'],receive_time=p['origin_s'],
                artifact_hash=p['artifact_sha256'],proof_prefix_hash=p['proof_prefix_sha256'],axis_generations=p['axis_generation'],task_generation=1,
                source_grid=dict(base_time_s=1000.,source_tick=source,current_tick=cycle),initial_dense_index=10*(cycle-source),initial_coarse_index=cycle-source,
                required_interval=dict(begin=frame['origin'],end=target),actual_state=copy.deepcopy(frame['plant_state']),actual_previous=copy.deepcopy(frame['actual_previous']),
                measured_omega=copy.deepcopy(frame['body_velocity_omega']),actual_cache_time=prior['time'])
            a['events'].insert(before,use)
        report=usage.audit_source_usage(a['data'],dict(forecast_continuity_policy=usage.POLICY),a['events'],a['frames'],a['publications'])
        return a,report

    def test_later_COMMIT_can_use_only_the_independently_audited_actual_pin(self):
        a,report=self.continuation_case()
        with self.assertRaisesRegex(Rejected,'CURRENT_VERIFIED_SOURCE'):self.audit(a)
        self.assertEqual(audit_early_handover(**a,source_usage=report)['terminal_adoptions'],2)
        for invalid in [True,dict(report)]:
            with self.assertRaisesRegex(Rejected,'UNAUDITED_SOURCE_USE_REPORT'):
                audit_early_handover(**a,source_usage=invalid)

    def test_explicit_continuity_policy_cannot_downgrade_to_legacy_without_usage(self):
        a=self.make();a['data']['forecast_continuity_policy']='certified_forecast_continuity_v1'
        with self.assertRaisesRegex(Rejected,'REQUIRED_SOURCE_USE_REPORT'):self.audit(a)


if __name__ == '__main__':unittest.main()
