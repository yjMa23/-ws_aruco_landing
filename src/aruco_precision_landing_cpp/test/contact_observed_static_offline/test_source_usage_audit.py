"""Finite original-clock/identity checks; no Source, solver or mission qualification."""
import copy
from fractions import Fraction as F
import math
import unittest
try:
    import source_usage_audit as audit
except ImportError:
    audit=None


class ClockAuditTest(unittest.TestCase):
    def test_actual_one_ulp_alias_requires_original_clock_enclosure(self):
        self.assertIsNotNone(audit,'Source usage audit is missing')
        origin=1000.+.05*101;actual=1000.+.05*102
        self.assertNotEqual(origin+.05,actual)
        self.assertTrue(audit.time_covered(origin,.05,actual,1.))
        self.assertFalse(audit.time_covered(origin,.05,actual+.000001,1.))

    def test_outward_clock_never_extends_old_H(self):
        self.assertIsNotNone(audit,'Source usage audit is missing')
        for tick in [463,468,473,478]:
            origin=1000.+.05*tick;actual=1000.+.05*(tick+20)
            self.assertGreater(F(actual)-F(origin),1)
            self.assertFalse(audit.time_covered(origin,1.,actual,1.))
        self.assertFalse(audit.time_covered(1005.,.5,1005.5,math.nextafter(.5,0.)))

    def test_malformed_clock_cannot_be_a_certificate(self):
        self.assertIsNotNone(audit,'Source usage audit is missing')
        for args in [(1005.,True,1005.,1.),(1005.,0.,float('nan'),1.),(1005.,0.,1005.,0.)]:
            self.assertFalse(audit.time_covered(*args))




# Actual old9 receipt identity/clock subsets and five actual saved source-frame measurements.
# Event composition below is a finite protocol fixture, never a Source/landing claim.
ACTUAL_FRAMES=[{'tick': 406, 'origin': 1020.3, 'ready': True, 'failed': False, 'axis_generation': [0, 0, 0, 1, 0, 0], 'plant_state': [0.02608866950108983, -0.0052029026523378406, -0.4767044530676009, -0.002444552683856937, -0.002503614648518167, -0.1800510310023123, 0.9999977367395164, 0.0006557931361396256, 0.0020239670033273794, -2.962610218184346e-06], 'actual_previous': [16.331215429902077, 0.012533186003565788, 0.006038381718099117, 5.633110049529932e-07], 'body_velocity_omega': [0.012533186003565788, 0.006038381718099117, 5.633110049529932e-07], 'zero_compute_delay_assumption': True, 'observation': {'available': True}}, {'tick': 407, 'origin': 1020.35, 'ready': True, 'failed': False, 'axis_generation': [0, 0, 0, 1, 0, 0], 'plant_state': [0.025912697771986605, -0.005308387806281017, -0.48686974167431935, -0.004582302509537975, -0.0016740527040140405, -0.2265604966142867, 0.9999976902273179, 0.0008889650137418262, 0.001956852425862469, -3.1332224343491743e-06], 'actual_previous': [16.110430998802183, 0.009326877072453499, -0.002684550127014518, 1.3813340046908706e-05], 'body_velocity_omega': [0.009326877072453499, -0.002684550127014518, 1.3813340046908706e-05], 'zero_compute_delay_assumption': True, 'observation': {'available': True}}, {'tick': 408, 'origin': 1020.4, 'ready': False, 'failed': False, 'axis_generation': [0, 0, 0, 1, 0, 0], 'plant_state': [0.025635718126511938, -0.005365906479419409, -0.49923572935402905, -0.006413087018490084, -0.0005759669920486534, -0.26807919423370785, 0.999998208042772, 0.001175010385533327, 0.001484336106811603, -2.8567744318093904e-06], 'actual_previous': [15.960690237879753, 0.011441808193922043, -0.01890060491859913, 5.024992424296215e-05], 'body_velocity_omega': [0.011441808193922043, -0.01890060491859913, 5.024992424296215e-05], 'zero_compute_delay_assumption': True, 'observation': {'available': False}}, {'tick': 409, 'origin': 1020.45, 'ready': False, 'failed': False, 'axis_generation': [0, 0, 0, 1, 0, 0], 'plant_state': [0.02527950450313229, -0.005362242468345987, -0.5135025705758233, -0.0077673421312673485, 0.000754870975810407, -0.3025945483528916, 0.9999984757933852, 0.001359825422356999, 0.0010951161000384655, -2.5406245506183237e-06], 'actual_previous': [15.750564111471176, 0.007392601575702429, -0.015568752773106098, 4.191261177766137e-05], 'body_velocity_omega': [0.007392601575702429, -0.015568752773106098, 4.191261177766137e-05], 'zero_compute_delay_assumption': True, 'observation': {'available': False}}, {'tick': 410, 'origin': 1020.5, 'ready': True, 'failed': False, 'axis_generation': [0, 0, 0, 1, 0, 0], 'plant_state': [0.02486558339574058, -0.005288264154419809, -0.529342375156557, -0.008732322376937888, 0.0022233347722101886, -0.33099768723568646, 0.9999986271473896, 0.0014700960662529525, 0.0007645364754035436, -2.2067800397880963e-06], 'actual_previous': [15.567183734178544, 0.004410829860717058, -0.013223142363131046, 3.6165365600027144e-05], 'body_velocity_omega': [0.004410829860717058, -0.013223142363131046, 3.6165365600027144e-05], 'zero_compute_delay_assumption': True, 'observation': {'available': True}}]
ACTUAL_RECEIPTS=[{'epoch': 20260923, 'sequence': 406, 'origin_s': 1020.3, 'observation_time_s': 1020.3, 'axis_generation': [0, 0, 0, 1, 0, 0], 'artifact_sha256': 'e9704b29b23a06f06ba7ea58b528fabe2ea14a8798532542a6b624ac9256dd6c', 'proof_prefix_sha256': 'c5f3ce6f565c7d77f2c27f2297e388d98f7f441ac2842f766a1d3edb594f04af', 'trusted_horizon_s': 1.0, 'coverage_interval_s': [0.0, 1.0], 'verified': True, 'validated': True, 'deterministic_source_verified': True}, {'epoch': 20260923, 'sequence': 407, 'origin_s': 1020.35, 'observation_time_s': 1020.35, 'axis_generation': [0, 0, 0, 1, 0, 0], 'artifact_sha256': '516825f72fa218139bde39310c96ad5cdf0d6f0743f4621347dfcd63695c4490', 'proof_prefix_sha256': 'd673ffff0809eb9ce6a6bc6a944b1dc1eac01e0ca63e132027e3d2e51bd0e346', 'trusted_horizon_s': 1.0, 'coverage_interval_s': [0.0, 1.0], 'verified': True, 'validated': True, 'deterministic_source_verified': True}, {'epoch': 20260923, 'sequence': 410, 'origin_s': 1020.5, 'observation_time_s': 1020.5, 'axis_generation': [0, 0, 0, 1, 0, 0], 'artifact_sha256': '1639709345ae58e169a894ed902631420e1f977c7e71aa780a48fb6fd6201aba', 'proof_prefix_sha256': '1c94ca0b80550e00b591be8e810f0540ea7814d089d1c8942d50cfb793131325', 'trusted_horizon_s': 1.0, 'coverage_interval_s': [0.0, 1.0], 'verified': True, 'validated': True, 'deterministic_source_verified': True}]


def make_usage_case(post=True):
    frames={f['tick']:copy.deepcopy(f) for f in ACTUAL_FRAMES}
    pubs={p['sequence']+1:copy.deepcopy(p) for p in ACTUAL_RECEIPTS}
    for p in pubs.values():p['forecast']=[dict(tau=k/200.) for k in range(201)]
    data=dict(epoch=20260923,time_origin=1000.,initial_control=frames[406]['actual_previous'],initial_cache_time=1000.+.05*405)
    summary=dict(forecast_continuity_policy=audit.POLICY,capture_Tc=1000.+.05*410)
    Tc=summary['capture_Tc'];events=[];cache_time=data['initial_cache_time'];cache=data['initial_control']
    def use(tick,source,phase,end,point=None,stamp=None,generation=1):
        f=frames[tick];p=pubs[source+1];point=10*(tick-source) if point is None else point
        return dict(kind='SOURCE_USE',schema=audit.SCHEMA,forecast_profile='CERTIFIED_HORIZON',
            phase=phase,role=dict(WINDOW='FRESH_WINDOW',COMMIT='PINNED_COMMIT',POSTCAPTURE='LATEST_POSTCAPTURE')[phase],
            current_tick=tick,time=f['origin'] if stamp is None else stamp,source_tick=source,packet_sequence=source+1,
            epoch=p['epoch'],observation_time=p['observation_time_s'],origin_time=p['origin_s'],publish_time=p['origin_s'],receive_time=p['origin_s'],
            artifact_hash=p['artifact_sha256'],proof_prefix_hash=p['proof_prefix_sha256'],axis_generations=p['axis_generation'],task_generation=generation,
            source_grid=dict(base_time_s=1000.,source_tick=source,current_tick=tick),initial_dense_index=point,initial_coarse_index=point//10,
            required_interval=dict(begin=f['origin'] if stamp is None else stamp,end=end),actual_state=copy.deepcopy(f['plant_state']),
            actual_previous=copy.deepcopy(cache),measured_omega=copy.deepcopy(f['body_velocity_omega']),actual_cache_time=cache_time)
    for tick in range(406,411):
        stamp=frames[tick]['origin'];phase='WINDOW' if tick<408 else 'COMMIT'
        events.append(use(tick,tick if tick<408 else 407,phase,Tc if stamp<Tc else stamp))
        boundary=tick==410
        events.append(dict(kind='PLAN',cycle=tick,time=stamp,state=2 if boundary else 0 if tick==406 else 1,
            selected_time=None if boundary else Tc,offered_times=[] if boundary else [Tc],attempts=0 if boundary else 1,
            generation_at_request=1,generation=2 if boundary else 1,
            new_command=None if boundary or tick==406 else frames[tick+1]['actual_previous'],
            reason='fixed contact time exhausted without touchdown qualification' if boundary else 'bound'))
        if not boundary:events.append(dict(kind='OBSERVED_ENDPOINT_RESULTS',time=stamp,endpoints=[dict(time=Tc,status=5,eligible=True,solver=True)]))
        if tick==406:events.append(dict(kind='EARLY_HANDOVER_REQUEST',cycle=tick,time=stamp,pending_T=Tc,task_generation=1))
        if tick<410:
            next_cache=frames[tick+1]['actual_previous']
            events.append(dict(kind='ADOPT',time=stamp,producer='NATIVE_POSITION' if tick==406 else 'TERMINAL',u=next_cache,previous=cache,sequence=tick))
            cache=next_cache;cache_time=stamp
    states={}
    if post:
        stamp=Tc+.020
        events.append(dict(kind='POSTCAPTURE_POSITION_ACK',time=stamp,capture_Tc=Tc,generation=2))
        events.append(use(410,410,'POSTCAPTURE',max(stamp+.03,Tc+.9),point=4,stamp=stamp,generation=2))
        events.append(dict(kind='POSTCAPTURE_FEEDBACK_CONTROL',time=stamp,hold_s=.03))
        states[round(stamp,9)]=(stamp,frames[410]['plant_state']+frames[410]['body_velocity_omega'])
    return dict(data=data,summary=summary,events=events,frames=frames,publications=pubs,states=states)


class SourceUseAuditTest(unittest.TestCase):
    def test_actual_ostream_integer_endpoint_fields_accept_the_complete_source_use_fixture(self):
        a=make_usage_case()
        for event in a['events']:
            if event['kind']=='OBSERVED_ENDPOINT_RESULTS':
                for row in event['endpoints']:
                    row['eligible']=int(row['eligible'])
                    if row['status'] is not None:row['solver']=int(row['solver'])
        try:report=audit.audit_source_usage(**a)
        except audit.Rejected as error:self.fail('Actual ostream integer wire was rejected: '+str(error))
        self.assertEqual(report['status'],'PASS')

    def test_endpoint_wire_affirmations_reject_float_string_and_other_integer_values(self):
        for field in ['eligible','solver']:
            for bad in [False,0,2,1.0,'1',None]:
                a=make_usage_case();row=next(e for e in a['events'] if e['kind']=='OBSERVED_ENDPOINT_RESULTS')['endpoints'][0]
                row[field]=bad
                with self.subTest(field=field,bad=bad),self.assertRaisesRegex(audit.Rejected,'REAL_BOUND_CONFIRMATION'):
                    audit.audit_source_usage(**a)

    def test_capture_exhaustion_binds_request_generation_before_original_reset(self):
        a=make_usage_case()
        for event in a['events']:
            if event['kind']=='PLAN':
                event['generation_at_request']=1
                event['new_command']=None
                event['reason']='fixed contact time exhausted without touchdown qualification' if event['cycle']==410 else 'bound'
                if event['cycle']==410:event['generation']=2
        self.assertEqual(audit.audit_source_usage(**a)['status'],'PASS')

    def test_empty_wait_reset_is_not_a_bound_or_adoption(self):
        use=dict(phase='WINDOW',task_generation=4,time=1005.)
        plan=dict(generation_at_request=4,generation=5,state=0,attempts=0,offered_times=[],new_command=None,
                  reason='no contact-feasible opportunity')
        audit._request_generation(use,plan,None)
        for key,value in [('generation',4),('generation',6),('attempts',1),('offered_times',[1005.5]),
                          ('new_command',[14.,0.,0.,0.]),('reason','bound'),('generation_at_request',True)]:
            with self.subTest(key=key),self.assertRaises(audit.Rejected):
                audit._request_generation(use,dict(plan,**{key:value}),None)

    def test_request_generation_missing_rewritten_or_unexplained_reset_rejected(self):
        for key,value in [('generation_at_request',2),('generation',3),('reason','bound'),('attempts',1),
                          ('new_command',[14.,0.,0.,0.]),('offered_times',[1020.5])]:
            a=make_usage_case();plan=next(e for e in a['events'] if e['kind']=='PLAN' and e['cycle']==410)
            plan[key]=value
            with self.subTest(key=key),self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)
        for key in ('generation_at_request','generation'):
            a=make_usage_case();next(e for e in a['events'] if e['kind']=='PLAN').pop(key)
            with self.subTest(missing=key),self.assertRaisesRegex(audit.Rejected,'MALFORMED_REQUIRED_EVIDENCE'):
                audit.audit_source_usage(**a)
        a=make_usage_case();next(e for e in a['events'] if e['kind']=='POSTCAPTURE_POSITION_ACK')['generation']=3
        with self.assertRaisesRegex(audit.Rejected,'POSITION_ACK_TASK_GENERATION'):audit.audit_source_usage(**a)
        a=make_usage_case(post=False);next(e for e in a['events'] if e['kind']=='PLAN' and e['cycle']==410)['generation']=1
        with self.assertRaisesRegex(audit.Rejected,'UNEXPLAINED_TASK_GENERATION_RESET'):audit.audit_source_usage(**a)

    def test_distinct_fresh_pair_then_original_second_pin_through_two_real_H0_slots(self):
        a=make_usage_case();r=audit.audit_source_usage(**a)
        self.assertEqual(r['status'],'PASS');self.assertEqual(len(r['uses']),6)
        for tick in [408,409,410]:self.assertEqual(audit.used_source_for_cycle(r,tick,'COMMIT')['source_tick'],407)
        self.assertEqual(audit.used_source_for_cycle(r,410,'POSTCAPTURE')['source_tick'],410)
        with self.assertRaises(audit.Rejected):audit.used_source_for_cycle(r,410)
        with self.assertRaises(audit.Rejected):audit.used_source_for_cycle(dict(r),408)

    def test_postcapture_is_explicitly_pending_until_parent_physical_state_binding(self):
        a=make_usage_case();a['states']=None;r=audit.audit_source_usage(**a)
        self.assertEqual(r['status'],'PASS_PRE_PHYSICS_SOURCE_USAGE_BINDING');self.assertEqual(r['postcapture_state_bindings_pending'],1)
        a=make_usage_case();a['states'][round(a['events'][-1]['time'],9)][1][2]+=.001
        with self.assertRaisesRegex(audit.Rejected,'POSTCAPTURE_ACTUAL_STATE'):audit.audit_source_usage(**a)

    def test_actual_parent_numpy_state13_is_accepted_but_its_contamination_is_not(self):
        import numpy as np
        a=make_usage_case();key=next(iter(a['states']));stamp,state=a['states'][key]
        a['states'][key]=(stamp,np.asarray(state,float))
        self.assertEqual(audit.audit_source_usage(**a)['status'],'PASS')
        a['states'][key][1][2]+=.001
        with self.assertRaisesRegex(audit.Rejected,'POSTCAPTURE_ACTUAL_STATE'):audit.audit_source_usage(**a)

    def test_each_identity_clock_grid_and_index_is_bound_to_the_actual_used_receipt(self):
        changes=[lambda e:e.update(source_tick=408),lambda e:e.update(packet_sequence=407),
            lambda e:e.update(origin_time=e['time']),lambda e:e.update(receive_time=e['time']),
            lambda e:e.update(artifact_hash='0'*64),lambda e:e.update(proof_prefix_hash='f'*64),
            lambda e:e['source_grid'].update(base_time_s=1000.0000000001),
            lambda e:e.update(initial_dense_index=10),lambda e:e.update(initial_coarse_index=0),
            lambda e:e.update(task_generation=2),lambda e:e.update(epoch=True),
            lambda e:e['axis_generations'].__setitem__(0,False)]
        for change in changes:
            a=make_usage_case();e=next(e for e in a['events'] if e['kind']=='SOURCE_USE' and e['current_tick']==409);change(e)
            with self.subTest(change=changes.index(change)),self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)

    def test_current_actual_state_previous_IMU_and_creation_time_cannot_be_self_attested(self):
        for field in ['actual_state','actual_previous','measured_omega','actual_cache_time']:
            a=make_usage_case();e=next(e for e in a['events'] if e['kind']=='SOURCE_USE' and e['current_tick']==408)
            if isinstance(e[field],list):e[field][0]+=.001
            else:e[field]=math.nextafter(e[field],math.inf)
            with self.subTest(field=field),self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)

    def test_actual_first_TERMINAL_ADOPT_and_two_fresh_real_Bounds_are_both_required(self):
        for kind in ['ADOPT','EARLY_HANDOVER_REQUEST','OBSERVED_ENDPOINT_RESULTS']:
            a=make_usage_case();
            if kind=='ADOPT':a['events']=[e for e in a['events'] if not(e['kind']==kind and e.get('producer')=='TERMINAL' and e['time']==1000.+.05*407)]
            else:a['events']=[e for e in a['events'] if not(e['kind']==kind and e['time']==1000.+.05*406)]
            with self.subTest(kind=kind),self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)
        a=make_usage_case();e=next(e for e in a['events'] if e['kind']=='SOURCE_USE' and e['current_tick']==407)
        e['phase']='COMMIT';e['role']='PINNED_COMMIT'
        with self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)

    def test_failed_new_Source_missing_proof_axis_reset_and_fake_H0_do_not_reuse_old(self):
        for change in [lambda a:a['frames'][408].update(failed=True),lambda a:a['publications'].pop(411),
                       lambda a:a['frames'][408]['axis_generation'].__setitem__(3,2),
                       lambda a:a['frames'][408]['observation'].update(available=True)]:
            a=make_usage_case();change(a)
            with self.subTest(change=change),self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)

    def test_a_present_but_failed_newer_proof_cannot_be_masked_by_terminal_pin(self):
        a=make_usage_case();a['publications'][411]['verified']=False
        with self.assertRaisesRegex(audit.Rejected,'FAILED_OR_INCOMPLETE_NEW_PROOF'):audit.audit_source_usage(**a)

    def test_postcapture_must_use_latest_and_cover_fixed_Tc_plus_point9(self):
        a=make_usage_case();e=next(e for e in a['events'] if e['kind']=='SOURCE_USE' and e['phase']=='POSTCAPTURE')
        e['required_interval']['end']=e['time']+.03
        with self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)
        a=make_usage_case();a['publications'][411]['trusted_horizon_s']=.5
        with self.assertRaisesRegex(audit.Rejected,'FULL_REQUIRED_OLD_HORIZON'):audit.audit_source_usage(**a)

    def test_reset_and_source_use_omission_cannot_preserve_pin(self):
        a=make_usage_case();i=next(i for i,e in enumerate(a['events']) if e['kind']=='SOURCE_USE' and e['current_tick']==408)
        a['events'].insert(i,dict(kind='RECOVERY_BEGIN',time=a['events'][i]['time']))
        with self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)
        a=make_usage_case();a['events']=[e for e in a['events'] if not(e['kind']=='SOURCE_USE' and e['current_tick']==409)]
        with self.assertRaises(audit.Rejected):audit.audit_source_usage(**a)


if __name__=='__main__':unittest.main()
