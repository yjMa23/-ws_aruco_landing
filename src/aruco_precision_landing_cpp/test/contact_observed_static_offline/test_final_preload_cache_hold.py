"""Original archived finite hold geometry and synthetic evidence-wire regressions."""
import copy
import gzip
import json
import tempfile
from pathlib import Path
import unittest

import evaluate_full_static as full
import observed_normal_slew_reference as normal
import source_usage_audit as usage


class FinalPreloadCacheTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path=Path(__file__).with_name('fixtures')/'final_preload_cache_hold.json.gz'
        with gzip.open(path,'rt') as stream:
            cls.fixture=json.load(stream)

    def setUp(self):
        f=copy.deepcopy(self.fixture);a=f['audit'];r=f['receipt'];self.prior=f['previous'];self.audit=a
        self.policy='bounded_final_preload_cache_hold_v1'
        self.data=dict(time_origin=1000.,epoch=r['epoch'],physical=self.prior['physical'],
                       postcapture_cache_tail_policy=self.policy)
        self.summary=dict(capture_Tc=1025.,end_time=1026.)
        self.frames={k:dict(tick=k,origin=1000.+.05*k,ready=k==499,failed=False,
                           axis_generation=r['axis_generation'],observation=dict(available=k==499),
                           zero_compute_delay_assumption=True) for k in range(499,520)}
        self.frames[519].update(plant_state=a['state'],body_velocity_omega=a['omega'],actual_previous=a['cache'])
        self.pubs={499:r};state=a['state']+a['omega']
        begin=dict(kind='FINAL_PRELOAD_CACHE_HOLD',schema='observed_final_preload_cache_hold_event_v1',
                   policy=self.policy,time=a['time'],end=a['end'],hold_s=.05,capture_Tc=1025.,
                   cycle=519,source_sequence=500,source_point=200,source_origin=a['source_origin'],
                   source_identity=a['source_identity'],cache_time=a['cache_time'],adoption_sequence=11,
                   producer='POSTCAPTURE_NORMAL_FEEDBACK',owner=1,task_generation=7,cache=a['cache'],old=a['cache'],
                   state=a['state'],omega=a['omega'],new_adoption=False,source_future_claim=False,valid=True,
                   audit=a,strict_cache_hold_gate=None)
        self.events=[dict(kind='POSTCAPTURE_POSITION_ACK',time=1025.02,capture_Tc=1025.,fixed_end=1026.,owner=1,generation=7),
                     dict(self.prior,kind='OBSERVED_NORMAL_SLEW_MPC'),
                     dict(kind='POSTCAPTURE_FEEDBACK_CONTROL',time=1025.9,hold_s=.05,governed=a['cache']),
                     dict(kind='ADOPT',time=1025.9,sequence=11,producer=begin['producer'],u=a['cache']),begin,
                     dict(kind='ACTUAL_HOLD_BEGIN',stage=2,time=a['time'],end=1026.,adoption=11,
                          cache_time=a['cache_time'],u=a['cache'],previous=a['cache']),
                     dict(kind='ACTUAL_HOLD_END',stage=2,time=1026.,adoption=11),
                     dict(kind='FINAL_PRELOAD_CACHE_HOLD_FINISH',time=1026.,cycle=519,cache_time=a['cache_time'],
                          adoption_sequence=11,producer=begin['producer'],owner=1,task_generation=7,stopped=False,
                          cache=a['cache'],old=a['cache'],state=a['state'],omega=a['omega'])]
        self.states={1025.95:(1025.95,state),1026.:(1026.,state)}

    def test_existing_source_and_cache_are_audited_without_future_claim(self):
        proof=normal.audit_final_cache_hold(self.audit,self.prior)
        self.assertTrue(proof['pass_'])
        self.assertFalse(proof['source_future_claim'])
        self.assertFalse(proof['full_functional_pass'])

    def test_original_measured_preload_retains_its_audit_without_authorizing_final_hold(self):
        self.prior['continuation_witness_scope']='MEASURED_MODEL_EXIT_PRELOAD_REQUEST_ONLY'
        self.prior.pop('damping_end_s')
        self.assertTrue(normal.audit_evidence(self.prior)['pass_'])
        with self.assertRaises(AssertionError):
            normal.audit_final_cache_hold(self.audit,self.prior)

    def test_measured_damping_requires_original_four_foot_footprint(self):
        path = Path(__file__).with_name('fixtures')/'measured_normal_damping_request.json.gz'
        with gzip.open(path, 'rt') as stream:
            event = json.load(stream)
        self.assertTrue(normal.audit_evidence(event)['pass_'])
        identity = event['source_identity']
        _, (deck, deck_rate) = normal.mean_state(identity['world_mean_pva'],
            normal.scalar(event['time'])-normal.scalar(identity['packet']['origin']))
        # 平移沿甲板切向，抵消 deck 法向变化对阻尼速度的影响。
        speed_shift = sum(deck_rate[k][2]*2*deck[k][0] for k in range(3))
        for k in range(3):
            event['state'][k] += float(2*deck[k][0])
            event['state'][k+3] -= float(speed_shift*deck[k][2])
        with self.assertRaisesRegex(AssertionError, 'UNSAFE_MEASURED_FOOTPRINT_OR_GAP'):
            normal.audit_evidence(event)

    def test_measured_preload_rejects_penetration_beyond_original_band(self):
        identity = self.prior['source_identity']
        _, (deck, _) = normal.mean_state(identity['world_mean_pva'],
            normal.scalar(self.prior['time'])-normal.scalar(identity['packet']['origin']))
        for k in range(3):
            self.prior['state'][k] -= float(.02*deck[k][2])
        with self.assertRaisesRegex(AssertionError, 'UNSAFE_MEASURED_FOOTPRINT_OR_GAP'):
            normal.audit_evidence(self.prior)

    def test_measured_preload_accepts_penetration_within_original_band(self):
        event = self.prior
        identity = event['source_identity']
        origin = identity['packet']['origin']
        mean = identity['world_mean_pva']
        _, (deck, _) = normal.mean_state(mean, normal.scalar(event['time'])-normal.scalar(origin))
        gap = min(normal.projection(event['state'], event['physical'], mean, origin,
            event['time'], event['holds'], normal.scalar(0), foot)[0] for foot in range(4))
        shift = -normal.scalar(.0015)-gap
        for k in range(3):
            event['state'][k] += float(shift*deck[k][2])
        self.assertTrue(normal.audit_evidence(event)['pass_'])

    def test_final_cache_rejects_penetration_beyond_its_original_band(self):
        audit = self.audit
        identity = audit['source_identity']
        origin = identity['packet']['origin']
        _, (deck, _) = normal.mean_state(identity['world_mean_pva'],
            normal.scalar(audit['time'])-normal.scalar(origin))
        shift = -.0015-min(point[2] for point in audit['feet'])
        for k in range(3):
            audit['state'][k] += float(shift*deck[k][2])
        for point in audit['feet']:
            point[2] += shift
        with self.assertRaisesRegex(AssertionError, 'UNSAFE_MEASURED_FOOTPRINT_OR_GAP'):
            normal.audit_final_cache_hold(audit, self.prior)

    def test_explicit_hold_keeps_its_actual_control_and_requires_both_13d_states(self):
        partial=usage.audit_final_cache_holds(self.data,self.summary,self.events,self.frames,self.pubs)
        self.assertEqual(partial['state_bindings_pending'],1)
        audited=usage.audit_final_cache_holds(self.data,self.summary,self.events,self.frames,self.pubs,self.states)
        self.assertEqual(audited['count'],1)
        self.assertEqual(audited['state_bindings_pending'],0)
        self.assertFalse(audited['full_functional_pass'])
        with self.assertRaises(usage.Rejected):
            usage.audit_final_cache_holds(self.data,self.summary,self.events,self.frames,self.pubs,{1025.95:self.states[1025.95]})
        with self.assertRaises(usage.Rejected):
            usage.cache_hold_for_cycle(dict(identity_pass=True,cache_holds=audited['holds']),519)

    def rejection_event(self):
        audit={key:self.audit[key] for key in
               ('schema','time','capture','end','hold','cache_time','new_adoption','source_future_claim')}
        audit.update(valid=False,reason='NO_SETTLED_PRELOAD_HISTORY')
        return dict(kind='FINAL_PRELOAD_CACHE_HOLD_REJECTED',time=audit['time'],audit=audit)

    def test_rejected_hold_cannot_coexist_with_accepted_begin_or_finish(self):
        for index in (4,5,len(self.events)):
            with self.subTest(index=index),self.assertRaisesRegex(usage.Rejected,'CONFLICTING_FINAL_CACHE_HOLD'):
                events=self.events[:index]+[self.rejection_event()]+self.events[index:]
                usage.audit_final_cache_holds(self.data,self.summary,events,self.frames,self.pubs,self.states)

    def test_rejection_binds_last_hold_stop_and_no_later_actuation(self):
        rejected=self.rejection_event()
        previous,halt=(copy.deepcopy(event) for event in self.events[5:7])
        previous.update(time=1025.9,end=1025.95)
        halt.update(time=1025.95)
        summary=dict(self.summary,end_time=1025.95,stop=rejected['audit']['reason'])
        events=self.events[:4]+[previous,halt,rejected,dict(kind='CONTROL_PERIOD')]
        def audit(data=self.data,summary=summary,events=events):
            return usage.audit_final_cache_holds(data,summary,events,self.frames,self.pubs)
        result=audit()
        self.assertEqual(result['count'],0)
        self.assertEqual(result['rejection'],dict(time=1025.95,reason=summary['stop'],hold_stage=2,adoption_sequence=11))
        self.assertFalse(result['full_functional_pass'])
        for fault in ('policy','summary_end','summary_stop','previous_hold_end','adopt','begin','end','repeat'):
            data,seal,records=copy.deepcopy((self.data,summary,events))
            if fault=='policy':data.pop('postcapture_cache_tail_policy')
            elif fault=='summary_end':seal['end_time']=1026.
            elif fault=='summary_stop':seal['stop']='POSTCAPTURE_SURROGATE_COMPLETE'
            elif fault=='previous_hold_end':records[5]['time']=1025.9
            elif fault=='repeat':records.append(rejected)
            else:records.append(dict(kind=dict(adopt='ADOPT',begin='ACTUAL_HOLD_BEGIN',end='ACTUAL_HOLD_END')[fault]))
            with self.subTest(fault=fault),self.assertRaises(usage.Rejected):
                audit(data,seal,records)

    def test_rejection_contact_steps_and_runner_end_are_bound(self):
        rejected=dict(time=1025.95,reason='NO_SETTLED_PRELOAD_HISTORY',hold_stage=2,adoption_sequence=11)
        runner=dict(model_time=rejected['time'],stop=rejected['reason'],first_blocker=rejected['reason'])
        mission=dict(stop=rejected['reason'])
        summary=dict(actual_steps=1)
        step=dict(a=1025.949,b=1025.95,ok=True,failure='',hold_stage=2,adoption=11)
        with tempfile.TemporaryDirectory() as directory:
            case=Path(directory);trace=case/(full.NAME+'_contact_steps.jsonl')
            def audit(rows,runner=runner,mission=mission,summary=summary,origin=step['a']):
                trace.write_text(''.join(json.dumps(row)+'\n' for row in rows))
                full.audit_cache_hold_rejection_trace(case,rejected,summary,runner,mission,origin)
            audit([step])
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_PHYSICAL_TRACE'):
                audit([dict(step,a=1000.,b=1000.001,hold_stage=1,adoption=10),step],
                      summary=dict(actual_steps=2),origin=1000.)
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_PHYSICAL_TRACE'):
                audit([step],origin=1000.)
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_PHYSICAL_TRACE'):
                audit([dict(step,a=1025.94)],origin=1025.94)
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_PHYSICAL_TRACE'):
                audit([step,dict(step,a=1025.95,b=1025.951)])
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_PHYSICAL_END'):
                audit([dict(step,adoption=12)])
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_SUMMARY_IDENTITY'):
                audit([step],dict(runner,model_time=1026.))
            with self.assertRaisesRegex(full.Rejected,'FINAL_CACHE_REJECTION_SUMMARY_IDENTITY'):
                audit([step],mission=dict(stop='POSTCAPTURE_SURROGATE_COMPLETE'))

    def test_public_source_audit_issues_the_hold_lookup_and_keeps_physics_pending(self):
        # A synthetic, empty WINDOW establishes the generation for this Source-use unit.
        frame=self.frames[499];receipt=self.pubs[499];time=frame['origin'];state=self.audit['state']
        omega=self.audit['omega'];cache=self.audit['cache'];cache_time=time-.05
        frame.update(plant_state=state,body_velocity_omega=omega,actual_previous=cache)
        data=dict(self.data,forecast_continuity_policy=usage.POLICY,initial_control=cache,initial_cache_time=cache_time)
        events=[dict(kind='SOURCE_USE',schema=usage.SCHEMA,forecast_profile='CERTIFIED_HORIZON',phase='WINDOW',
                     role='FRESH_WINDOW',current_tick=499,time=time,source_tick=499,packet_sequence=500,
                     epoch=receipt['epoch'],observation_time=time,origin_time=time,publish_time=time,receive_time=time,
                     artifact_hash=receipt['artifact_sha256'],proof_prefix_hash=receipt['proof_prefix_sha256'],
                     axis_generations=receipt['axis_generation'],task_generation=6,
                     source_grid=dict(base_time_s=1000.,source_tick=499,current_tick=499),
                     initial_dense_index=0,initial_coarse_index=0,required_interval=dict(begin=time,end=time),
                     actual_state=state,measured_omega=omega,actual_previous=cache,actual_cache_time=cache_time),
                dict(kind='PLAN',cycle=499,time=time,state=0,offered_times=[],attempts=0,new_command=None,
                     reason='no contact-feasible opportunity',generation_at_request=6,generation=7)]+self.events
        pending=usage.audit_source_usage(data,self.summary,events,self.frames,self.pubs)
        self.assertEqual(pending['status'],'PASS_PRE_PHYSICS_SOURCE_USAGE_BINDING')
        self.assertEqual(usage.cache_hold_for_cycle(pending,519),self.events[4])
        qualified=usage.audit_source_usage(data,self.summary,events,self.frames,self.pubs,self.states)
        self.assertEqual(qualified['status'],'PASS')
        self.assertFalse(qualified['full_functional_pass'])

    def test_bypasses_reject(self):
        for fault in ('policy','time','actual_hold_end','new_adopt','age','failed_source','reset',
                      'fake_h0','generation','point','strict','source_future','source_use','finish_state','foot','damping'):
            with self.subTest(fault=fault):
                data=copy.deepcopy(self.data);events=copy.deepcopy(self.events);frames=copy.deepcopy(self.frames)
                hold=events[4]
                if fault=='policy': data.pop('postcapture_cache_tail_policy')
                elif fault=='time': hold['time']-=.001
                elif fault=='actual_hold_end': events[6]['time']-=.001
                elif fault=='new_adopt': events.insert(6,dict(kind='ADOPT',time=1025.97))
                elif fault=='age': hold['audit']['cache_age_at_end_s']+=.001
                elif fault=='failed_source': frames[510]['failed']=True
                elif fault=='reset': frames[515]['axis_generation']=[5]*6
                elif fault=='fake_h0': frames[519]['observation']['available']=True
                elif fault=='generation': hold['task_generation']+=1
                elif fault=='point': hold['source_point']=190
                elif fault=='strict': events.insert(0,dict(kind='STRICT_START'))
                elif fault=='source_future': hold['source_future_claim']=True
                elif fault=='source_use': events.insert(6,dict(kind='SOURCE_USE',time=1025.95))
                elif fault=='finish_state': events[-1]['state'][0]+=.001
                elif fault=='foot': hold['audit']['feet'][0][2]-=.001
                else: events[1]['damping_end_s']=1025.95
                with self.assertRaises((usage.Rejected,AssertionError,KeyError,ValueError)):
                    usage.audit_final_cache_holds(data,self.summary,events,frames,self.pubs,self.states)

    def test_same_case_summary_is_the_only_policy_source(self):
        self.assertIsNone(full.cache_tail_policy_data({}, {})['postcapture_cache_tail_policy'])
        self.assertEqual(full.cache_tail_policy_data({},self.data)['postcapture_cache_tail_policy'],self.policy)
        for data,summary in [(self.data,{}),({},dict(postcapture_cache_tail_policy='other'))]:
            with self.assertRaises(full.Rejected):
                full.cache_tail_policy_data(data,summary)


if __name__=='__main__':
    unittest.main()
