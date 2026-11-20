"""Local causal windows only; not a new physical/full-mission case."""
import copy
import csv
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
import proposed_approach_reference as core
import proposed_approach_audit as audit_module
from proposed_approach_audit import (audit_approach_events,recovery_governed,entry_information_reference,
    audit_information_math,audit_information_search,audit_entry_policy,entry_pending_before,audit_entry_scheduling,ENTRY_POLICY)
HERE=Path(__file__).resolve().parent

class CacheCreationPairAuditTest(unittest.TestCase):
    def event(self,tick):
        cache=1000.+.05*(tick-1);following=1000.+.05*(tick+1);gap=following-cache
        return dict(tick=tick,cache_creation_pair=dict(actual_cache_time_s=cache,next_model_time_s=following,
            maximum_creation_gap_s=.10,creation_gap_s=gap,valid=gap<=.10)),cache

    def check(self,event,cache):
        self.assertTrue(hasattr(audit_module,'audit_cache_creation_pair'),'independent cache-pair verifier is missing')
        return audit_module.audit_cache_creation_pair(event,cache,1000.)

    def test_original_binary64_grid_391_552_defer_while_560_passes(self):
        for tick,wanted in [(391,False),(552,False),(560,True)]:
            event,cache=self.event(tick)
            with self.subTest(tick=tick):self.assertEqual(self.check(event,cache),wanted)

    def test_missing_pair_or_forged_actual_cache_grid_gap_limit_or_bool_is_rejected(self):
        event,cache=self.event(391)
        changes=[lambda e:e.pop('cache_creation_pair'),
                 lambda e:e['cache_creation_pair'].update(actual_cache_time_s=math.nextafter(cache,math.inf)),
                 lambda e:e['cache_creation_pair'].update(next_model_time_s=(1000.+.05*391)+.05),
                 lambda e:e['cache_creation_pair'].update(creation_gap_s=.1),
                 lambda e:e['cache_creation_pair'].update(maximum_creation_gap_s=.100000000001),
                 lambda e:e['cache_creation_pair'].update(valid=True),
                 lambda e:e['cache_creation_pair'].update(valid=0),
                 lambda e:e['cache_creation_pair'].update(maximum_creation_gap_s=True)]
        for change in changes:
            bad=copy.deepcopy(event);change(bad)
            with self.subTest(change=changes.index(change)),self.assertRaises(core.Rejected):self.check(bad,cache)

def make_row(event,integral,params,step,reset=0):
    b,s=event['body'],event['setpoint']
    row=dict(group='unit_local',step=step,time=event['now'],reset=reset,dt=.05,scale=29.43,yaw=s['yaw'],yawspeed=float('nan'))
    for keys,values in [('px py pz',b['position']),('vx vy vz',b['velocity']),('ax ay az',b['acceleration']),('qw qx qy qz',b['q_wxyz']),('spx spy spz',s['position']),('svx svy svz',s['velocity']),('sax say saz',s['acceleration'])]:
        row.update(zip(keys.split(),[float('nan') if x is None else x for x in values]))
    if reset:integral[:]=0
    out=core.native.controller(row,integral,params)
    for keys,values in zip(['ovx ovy ovz','oax oay oaz','tx ty tz','dqw dqx dqy dqz','wx wy wz'],out[:5]):row.update(zip(keys.split(),[float(x) for x in values]))
    row.update(T=float(out[5]),body_tz=float(out[6]));return row

def observed(e,f,fresh=True):
    # Original saved frame100 estimator record, separate from self-reported instant input.
    return dict(kind='OBSERVED_INPUT',time=e['now'],cycle=e['tick'],epoch=20260923,sequence=101 if fresh else 0,valid=int(fresh),H=1 if fresh else 0,visual_fresh=int(fresh),quality_age=0. if fresh else .05,
        estimate=dict(p=[-.002827120435822961,-.0022939505264051524,-.004606095866301809],v=[-.005528195754580919,-.008667493944474679,-.0067486916801696994],time=1005.,cv_age=0. if fresh else .05),body_p=e['body']['position'],body_v=e['body']['velocity'],position_sp=copy.deepcopy(e['setpoint']['position']),velocity_sp=copy.deepcopy(e['setpoint']['velocity']))

class SequenceAuditTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture,_=core.load_fixture()
        records=[json.loads(s) for s in (HERE/'fixtures/proposed_approach_trial_records.jsonl').read_text().splitlines()]
        cls.saved=next(e for e in records if not e['native_cold_start'])
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.case=Path(self.temp.name)
        f=copy.deepcopy(self.fixture);self.params=f['native_parameters']['parameters'];self.frame=f['source_frame']
        self.trial=copy.deepcopy(self.saved);self.trial.update(kind='PROPOSED_APPROACH',mode='QUALIFIED_APPROACH');self.trial['adoption'].update(before_sequence=101,sequence=102)
        self.rows=list(csv.DictReader(io.StringIO(f['native_csv'])))[:100];self.events=[];cache=np.array([14.715,0,0,0.]);self.integral=np.zeros(3,dtype=np.float32)
        for index,row in enumerate(self.rows):
            core.native.controller(row,self.integral,self.params);raw=[float(row[k]) for k in ['T','wx','wy','wz']];final=core.actual.governed(cache,raw,float(row['dt'])).tolist()
            self.events.extend([dict(kind='POSITION_ACTUATOR_CONTROL',time=float(row['time']),confirmed=True,hold_s=float(row['dt']),previous=cache.tolist(),requested=raw,governed=final),dict(kind='ADOPT',time=float(row['time']),sequence=index+2,producer='NATIVE_POSITION',previous=cache.tolist(),u=final)]);cache=np.array(final)
        core.close(cache,self.frame['actual_previous'],0.)
        row=make_row(self.trial,self.integral,self.params,100)
        row.update(zip(['T','wx','wy','wz'],self.trial['requested']))  # actual saved C++ output; Python retains original float tolerance
        self.rows.append(row)
        self.events.extend([observed(self.trial,self.frame),dict(kind='POSITION_ACTUATOR_CONTROL',time=1005.,confirmed=True,hold_s=.05,previous=cache.tolist(),requested=copy.deepcopy(self.trial['projected']),governed=self.trial['governed']),dict(kind='ADOPT',time=1005.,sequence=102,producer='NATIVE_POSITION',previous=cache.tolist(),u=self.trial['governed']),self.trial])
        self.frames=[self.frame];self.publications={101:f['receipt']};self.data=dict(initial_control=[14.715,0,0,0],physical=f['physical'])
    def audit(self):
        with (self.case/'method_3_scene_0_native.csv').open('w',newline='') as s:
            w=csv.DictWriter(s,fieldnames=list(self.rows[0]));w.writeheader();w.writerows(self.rows)
        (self.case/'source_frames.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in self.frames))
        return audit_approach_events(self.case,self.data,self.events,self.publications,self.params)
    def hold(self,reset=0):
        e=copy.deepcopy(self.trial);e.update(now=1005.05,tick=101,admitted=False,committed=False,mode='UNQUALIFIED_POSITION_HOLD',reason='UNQUALIFIED_POSITION_HOLD',permission_stage='SOURCE',source_identity=None,reference_before=copy.deepcopy(self.trial['reference_after']),reference_after=copy.deepcopy(self.trial['reference_after']),reference_trial=None)
        e['adoption']=dict(accepted=False,before_sequence=102,sequence=102,actual_time=None,control=self.trial['governed']);e['setpoint']=dict(position=self.trial['setpoint']['position'],velocity=[None]*3,acceleration=[None]*3,yaw=0.);e['previous']=self.trial['governed']
        frame=copy.deepcopy(self.frame);frame.update(tick=101,origin=e['now'],ready=False,failed=False,actual_previous=e['previous']);frame['observation'].update(tick=101,sequence=101,time_s=e['now'],available=False,values=None,errors=None,quaternion_wxyz=None)
        state=np.array(frame['plant_state']);rot=core.roll.point.rotate(state[6:10]);arm=-np.array(self.data['physical'][8:11]);old=np.array(e['previous']);omega=old[1:]
        e['body']['velocity']=(state[3:6]+rot@np.cross(omega,arm)).tolist()
        e['body']['acceleration']=(np.array([0.,0.,self.data['physical'][1]])-old[0]/self.data['physical'][0]*rot[:,2]+rot@np.cross(omega,np.cross(omega,arm))).tolist()
        frame['observation'].update(body_position_ned=e['body']['position'],body_velocity_ned=e['body']['velocity']);self.frames.append(frame)
        row=make_row(e,self.integral,self.params,len(self.rows),reset);raw=[float(row[k]) for k in ['T','wx','wy','wz']];final=core.actual.governed(e['previous'],raw,.05).tolist();self.rows.append(row)
        self.events.extend([observed(e,frame,False),dict(kind='POSITION_ACTUATOR_CONTROL',time=e['now'],confirmed=True,hold_s=.05,previous=e['previous'],requested=raw,governed=final),dict(kind='ADOPT',time=e['now'],sequence=103,producer='NATIVE_POSITION',previous=e['previous'],u=final),e]);return e
    def reject_with_actual_hold(self,stage,reason):
        e=self.trial;e.update(admitted=False,committed=False,permission_stage=stage,reason=reason)
        e['reference_after']=copy.deepcopy(e['reference_before']);e['adoption'].update(accepted=False,before_sequence=101,sequence=101,actual_time=None)
        prior=self.rows[99]
        hold=copy.deepcopy(e);hold['setpoint']=dict(position=[float(prior[k]) for k in ['spx','spy','spz']],velocity=[None]*3,acceleration=[None]*3,yaw=float(prior['yaw']))
        integral=np.zeros(3,dtype=np.float32)
        for row in self.rows[:100]:core.native.controller(row,integral,self.params)
        row=make_row(hold,integral,self.params,100);self.rows[-1]=row;self.integral=integral
        raw=[float(row[k]) for k in ['T','wx','wy','wz']];actor=self.events[-3];actor['requested']=raw;actor['governed']=core.actual.governed(actor['previous'],raw,.05).tolist();self.events[-2]['u']=actor['governed']
        return e
    def test_qualified_xy_and_mask_are_bound_to_original_baseline(self):
        obs=next(x for x in self.events if x['kind']=='OBSERVED_INPUT')
        original=copy.deepcopy(obs)
        self.audit()
        for field,axis,value in [('position_sp',0,.02),('position_sp',1,-.03),('velocity_sp',0,.04),('velocity_sp',1,None)]:
            with self.subTest(field=field,axis=axis):
                obs.clear();obs.update(copy.deepcopy(original))
                obs[field][axis]=value if value!=original[field][axis] else .123
                with self.assertRaisesRegex(core.Rejected,'PROPOSED_BASELINE_XY'):
                    self.audit()
        obs.clear();obs.update(original)

    def test_real_instant_failure_discards_candidate_and_advances_only_fallback(self):
        e=self.reject_with_actual_hold('INSTANT','PROPOSED_INSTANTANEOUS_GATE')
        next(x for x in self.events if x['kind']=='OBSERVED_INPUT')['visual_fresh']=False
        e['instant']['input']['visual_fresh']=False;e['instant'].update(satisfied=False,reject_reasons=1)
        r=self.audit();self.assertEqual(r['committed_trials'],0);self.assertFalse(r['reference_after']['initialized']);np.testing.assert_array_equal(r['native_integral_after'],self.integral)
        e['instant']['reject_reasons']=0
        with self.assertRaisesRegex(core.Rejected,'INSTANT_REJECT_MASK'):self.audit()
    def test_claimed_coverage_failure_with_positive_math_is_rejected(self):
        self.reject_with_actual_hold('COVERAGE','PROPOSED_COMPLETE_PATH: fake')
        with self.assertRaises(core.Rejected):self.audit()
    def test_independent_negative_complete_coverage_uses_original_math(self):
        e=self.reject_with_actual_hold('COVERAGE','PROPOSED_COMPLETE_PATH: path rejected')
        # Unit-only geometric counterexample: all native/Source data stay real; an extremely narrow
        # synthetic deck independently violates the original footprint gate. This is not run config.
        self.data['physical'][29]=.01;e['input90'][37+29]=.01
        row=np.asarray(e['input90']);receipt=self.fixture['receipt'];roll=core.roll;now=e['now']
        nodes=[np.r_[v['p'],v['v'],v['q_wxyz'],roll.point.rotate(v['q_wxyz']).T@v['omega_ned'],np.zeros(6)] for v in receipt['forecast']]
        mapping=roll.basis.case(row,nodes=nodes,index=0,origin=now,tau=[v['tau'] for v in receipt['forecast']]);mapping['motion']=row[86:90]
        for target,value in zip(mapping['points'],receipt['forecast']):target[20:24]=value['balls']
        req=dict(packet=mapping,initial=roll.coverage.use(0,now,now,row),holds=[[now+.05,*e['governed'],.001,.0001]],points=[(now+j/200.,j) for j in range(11)],terminal_begin=now+.05)
        plan=roll.rollout(req);path,terminal,cells=roll.coverage.reference(plan)
        payload=e['coverage']['payload'];payload[0]=path.tolist();payload[1]=terminal.tolist()
        for block,cell in zip(payload[2],cells):block[:39]=cell[0].tolist()
        e['coverage'].update(path_feasible=roll.coverage.resolution(path),terminal_feasible=roll.coverage.resolution(terminal))
        self.assertFalse(e['coverage']['path_feasible']);r=self.audit();self.assertEqual(r['trials'][0]['audit']['status'],'ORIGINAL_FULL_PATH_INDEPENDENTLY_REJECTED');self.assertEqual(r['committed_trials'],0)
    def test_first_h0_uses_original_bootstrap_target_without_cold_trial(self):
        original=self.rows[0];e=copy.deepcopy(self.trial);e.update(now=1000.,tick=0,admitted=False,committed=False,mode='UNQUALIFIED_POSITION_HOLD',reason='UNQUALIFIED_POSITION_HOLD',permission_stage='SOURCE',source_identity=None)
        e['reference_after']=copy.deepcopy(e['reference_before']);e['previous']=self.data['initial_control'];e['adoption']=dict(accepted=False,before_sequence=1,sequence=1,actual_time=None,control=e['previous'])
        for part,keys in [('position','px py pz'),('velocity','vx vy vz'),('acceleration','ax ay az'),('q_wxyz','qw qx qy qz')]:e['body'][part]=[float(original[k]) for k in keys.split()]
        e['setpoint']=dict(position=[float(original[k]) for k in ['spx','spy','spz']],velocity=[None]*3,acceleration=[None]*3,yaw=0.)
        frame=copy.deepcopy(self.frame);rot=core.roll.point.rotate(e['body']['q_wxyz']);arm=-np.array(self.data['physical'][8:11]);frame.update(tick=0,origin=1000.,ready=False,actual_previous=e['previous'],plant_state=np.r_[np.array(e['body']['position'])-rot@arm,e['body']['velocity'],e['body']['q_wxyz']].tolist(),observation=copy.deepcopy(self.fixture['observation_prefix'][0]))
        row=make_row(e,np.zeros(3,dtype=np.float32),self.params,0);raw=[float(row[k]) for k in ['T','wx','wy','wz']];final=core.actual.governed(e['previous'],raw,.05).tolist();obs=observed(e,frame);obs['position_sp']=e['setpoint']['position'];obs.update(valid=0,sequence=0)
        self.rows=[row];self.frames=[frame];self.publications={};self.events=[obs,dict(kind='POSITION_ACTUATOR_CONTROL',time=1000.,confirmed=True,hold_s=.05,previous=e['previous'],requested=raw,governed=final),dict(kind='ADOPT',time=1000.,sequence=2,producer='NATIVE_POSITION',previous=e['previous'],u=final),e]
        self.assertEqual(self.audit()['h0_holds'],1)
    def bootstrap_window(self):
        original=copy.deepcopy(self.rows[0]);e=copy.deepcopy(self.trial);e.update(now=1000.,tick=0,admitted=False,committed=False,mode='UNQUALIFIED_ORIGINAL_BOOTSTRAP',reason='UNQUALIFIED_ORIGINAL_BOOTSTRAP',permission_stage='BOOTSTRAP',source_identity=None,reference_trial=None)
        e['reference_after']=copy.deepcopy(e['reference_before']);e['previous']=self.data['initial_control'];e['adoption']=dict(accepted=False,before_sequence=1,sequence=1,actual_time=None,control=e['previous'])
        for part,keys in [('position','px py pz'),('velocity','vx vy vz'),('acceleration','ax ay az'),('q_wxyz','qw qx qy qz')]:e['body'][part]=[float(original[k]) for k in keys.split()]
        rot=core.roll.point.rotate(e['body']['q_wxyz']);arm=-np.array(self.data['physical'][8:11]);frame=copy.deepcopy(self.frame);frame.update(tick=0,origin=1000.,ready=False,actual_previous=e['previous'],plant_state=np.r_[np.array(e['body']['position'])-rot@arm,e['body']['velocity'],e['body']['q_wxyz']].tolist(),observation=copy.deepcopy(self.fixture['observation_prefix'][0]))
        raw=[float(original[k]) for k in ['T','wx','wy','wz']];final=core.actual.governed(e['previous'],raw,.05).tolist();obs=observed(e,frame);obs.update(valid=0,sequence=0,position_sp=[float(original[k]) for k in ['spx','spy','spz']],velocity_sp=[None if math.isnan(float(original[k])) else float(original[k]) for k in ['svx','svy','svz']])
        self.rows=[original];self.frames=[frame];self.publications={};self.data['time_origin']=1000.;self.events=[obs,dict(kind='POSITION_ACTUATOR_CONTROL',time=1000.,confirmed=True,hold_s=.05,previous=e['previous'],requested=raw,governed=final),dict(kind='ADOPT',time=1000.,sequence=2,producer='NATIVE_POSITION',previous=e['previous'],u=final),e];return e
    def test_all_hundred_original_bootstrap_rows_then_real_non_cold_p(self):
        events=[];frames=[];physical=np.array(self.data['physical']);arm=-physical[8:11]
        for index,row in enumerate(self.rows[:100]):
            actor,adoption=copy.deepcopy(self.events[2*index:2*index+2]);previous=np.array(actor['previous']);q=np.array([float(row[k]) for k in ['qw','qx','qy','qz']]);rot=core.roll.point.rotate(q)
            body={part:[float(row[k]) for k in keys.split()] for part,keys in [('position','px py pz'),('velocity','vx vy vz'),('acceleration','ax ay az'),('q_wxyz','qw qx qy qz')]}
            frame=dict(tick=index,origin=float(row['time']),ready=False,failed=False,actual_previous=previous.tolist(),plant_state=np.r_[np.array(body['position'])-rot@arm,np.array(body['velocity'])-rot@np.cross(previous[1:],arm),q].tolist(),observation=copy.deepcopy(self.fixture['observation_prefix'][index]));frames.append(frame)
            obs=dict(kind='OBSERVED_INPUT',time=float(row['time']),cycle=index,position_sp=[float(row[k]) for k in ['spx','spy','spz']],velocity_sp=[None if math.isnan(float(row[k])) else float(row[k]) for k in ['svx','svy','svz']])
            e=dict(kind='PROPOSED_APPROACH',schema=self.trial['schema'],now=float(row['time']),tick=index,mode='UNQUALIFIED_ORIGINAL_BOOTSTRAP',permission_stage='BOOTSTRAP',reason='UNQUALIFIED_ORIGINAL_BOOTSTRAP',native_cold_start=False,source_identity=None,previous=previous.tolist(),body=body,reference_before=dict(initialized=False,height_reference_m=0.),reference_after=dict(initialized=False,height_reference_m=0.),reference_trial=None,admitted=False,committed=False,adoption=dict(accepted=False,before_sequence=index+1,sequence=index+1,actual_time=None))
            events.extend([obs,actor,adoption,e])
        self.events=events+self.events[-4:];self.frames=frames+self.frames;self.data['time_origin']=1000.
        result=self.audit();self.assertEqual(result['bootstrap_rows'],100);self.assertEqual(result['native_rows'],101);self.assertEqual(result['committed_trials'],1);np.testing.assert_array_equal(result['native_integral_after'],self.integral)
    def test_original_bootstrap_retains_original_observed_position_and_velocity(self):
        e=self.bootstrap_window();result=self.audit();self.assertEqual(result['bootstrap_rows'],1);self.assertFalse(result['reference_after']['initialized'])
        self.rows[0]['svx']=.1
        with self.assertRaisesRegex(core.Rejected,'BOOTSTRAP_ORIGINAL_SP'):self.audit()
    def test_bootstrap_cannot_initialize_reference_or_resume_after_proposed_start(self):
        e=self.bootstrap_window();e['reference_after']=dict(initialized=True,height_reference_m=5.)
        with self.assertRaisesRegex(core.Rejected,'BOOTSTRAP_REFERENCE'):self.audit()
        self.setUp();e=self.hold();e.update(mode='UNQUALIFIED_ORIGINAL_BOOTSTRAP',permission_stage='BOOTSTRAP',reason='UNQUALIFIED_ORIGINAL_BOOTSTRAP')
        with self.assertRaisesRegex(core.Rejected,'BOOTSTRAP_AFTER_PROPOSED_STARTED'):self.audit()
    def test_late_adoption_failure_needs_separate_clock_evidence_and_discards_copy(self):
        e=self.reject_with_actual_hold('ADOPTION','PROPOSED_COMPLETE_50MS_PATH');e['admitted']=True;e['adoption']['actual_time']=1005.001;e['commit_rejection']=dict(actual_time=1005.001)
        with self.assertRaisesRegex(core.Rejected,'UNPROVEN_ADOPTION_FAILURE'):self.audit()
        self.events.append(dict(kind='PROPOSED_APPROACH_REJECT',time=1005.001,tick=100,candidate_now=1005.,actual_time=1005.001,reason='STALE_EXECUTION_TIME'))
        result=self.audit();self.assertEqual(result['committed_trials'],0);np.testing.assert_array_equal(result['native_integral_after'],self.integral)
    def test_real_history_late_record_once(self):
        r=self.audit();self.assertEqual(r['native_rows'],101);self.assertEqual(r['committed_trials'],1);np.testing.assert_array_equal(r['native_integral_after'],self.integral);self.assertFalse(r['full_offline_functional_pass'])
    def test_h0_hold_no_ref_commit_and_once_actual_native(self):
        self.hold();r=self.audit();self.assertEqual(r['h0_holds'],1);np.testing.assert_array_equal(r['native_integral_after'],self.integral)
    def test_recovery_governor_replays_real_native_row_and_reset_once(self):
        self.hold(reset=1);self.events.pop();actor=self.events[-2];actor['kind']='RECOVERY_CONTROL';actor['feedback_confirmed']=actor.pop('confirmed');actor['native_requested']=actor.pop('requested');self.events[-1]['producer']='RECOVERY_GOVERNOR'
        result=self.audit();self.assertEqual(result['native_rows'],102);self.assertEqual(result['recovery_native_rows'],1);self.assertEqual(result['native_resets'],1);self.assertEqual(result['reference_after'],self.trial['reference_after']);np.testing.assert_array_equal(result['native_integral_after'],self.integral)
        actor['native_requested'][0]+=.01
        with self.assertRaises(core.Rejected):self.audit()
    def test_recovery_uses_actual_harness_inward_slew_correction(self):
        got=recovery_governed([14.715,.05,0,0],[30.,1.5,0,0],.05)
        self.assertEqual(got[1],np.nextafter(.2,.05))  # actual harness uses bounded_actual_position_control
    def test_recovery_forbids_same_tick_p_trial(self):
        self.hold();actor=self.events[-3];actor['kind']='RECOVERY_CONTROL';actor['feedback_confirmed']=actor.pop('confirmed');actor['native_requested']=actor.pop('requested');self.events[-2]['producer']='RECOVERY_GOVERNOR'
        with self.assertRaisesRegex(core.Rejected,'PROPOSED_TRIAL_DURING_RECOVERY'):self.audit()
    def test_actual_csv_reset(self):
        self.hold(reset=1);r=self.audit();self.assertEqual(r['native_resets'],1);np.testing.assert_array_equal(r['native_integral_after'],self.integral)
    def test_main_forbids_cold(self):
        self.trial['native_cold_start']=True
        with self.assertRaisesRegex(core.Rejected,'MAIN_NATIVE_COLD_START_FORBIDDEN'):self.audit()
    def test_full_case_cannot_silently_omit_bootstrap_p_decisions(self):
        self.data['time_origin']=1000.
        with self.assertRaisesRegex(core.Rejected,'MISSING_INITIAL_PROPOSED_DECISION'):self.audit()
    def test_duplicate_tick(self):
        self.events.append(copy.deepcopy(self.trial))
        with self.assertRaisesRegex(core.Rejected,'DUPLICATE_PROPOSED'):self.audit()
    def test_h0_ref_ff_target_pollution(self):
        for change in ['reference','ff','target']:
            with self.subTest(change=change):
                self.setUp();e=self.hold()
                if change=='reference':e['reference_after']=dict(initialized=True,height_reference_m=2.)
                elif change=='ff':self.rows[-1]['svz']=0.
                else:self.rows[-1]['spz']+=.1
                with self.assertRaises(core.Rejected):self.audit()
    def test_gate_not_trusted(self):
        next(e for e in self.events if e['kind']=='OBSERVED_INPUT')['estimate']['p'][0]+=1.
        with self.assertRaises(core.Rejected):self.audit()
    def test_source_raw_actor_cell_pollution(self):
        for change in ['source','raw','actor','cell','cell_value']:
            with self.subTest(change=change):
                self.setUp()
                if change=='source':self.publications={}
                elif change=='raw':self.rows[-1]['T']+=.01
                elif change=='actor':self.events[-3]['requested'][0]+=.01
                elif change=='cell':self.trial['coverage']['payload'][2].pop()
                else:self.trial['coverage']['payload'][2][2][0]+=.1
                with self.assertRaises(core.Rejected):self.audit()
    def test_unproven_failure_and_premature_entry(self):
        self.events.append(dict(kind='PROPOSED_APPROACH_ENTRY',time=1005.,tick=100,adoption_sequence=102))
        with self.assertRaisesRegex(core.Rejected,'ENTRY_WITHOUT_PREVIOUS_COMMITTED_REACHED'):self.audit()
        self.events.pop();self.trial.update(admitted=False,committed=False,permission_stage='NATIVE',reason='PROPOSED_NATIVE');self.trial['reference_after']=self.trial['reference_before'];self.trial['adoption']['accepted']=False
        with self.assertRaisesRegex(core.Rejected,'UNPROVEN_FAILURE_STAGE'):self.audit()

    def test_unknown_entry_policy_cannot_silently_use_legacy(self):
        self.data['entry_information_policy']='observed_entry_information_v999'
        with self.assertRaisesRegex(core.Rejected,'ENTRY_INFORMATION_POLICY'):self.audit()

    def test_unknown_information_record_is_not_ignored(self):
        self.data['entry_information_policy']='observed_entry_information_v1'
        self.events.append(dict(kind='ENTRY_INFORMATION',schema='observed_entry_information_v999',
                                now=1005.,time=1005.,tick=100,cycle=100))
        with self.assertRaisesRegex(core.Rejected,'ENTRY_INFORMATION_SCHEMA'):self.audit()

    def test_new_source_frame_cannot_drop_policy_to_legacy(self):
        self.frame['physical_refinement_requested']=False
        with self.assertRaisesRegex(core.Rejected,'ENTRY_INFORMATION_POLICY_MISSING'):self.audit()
        self.data['entry_information_policy']=ENTRY_POLICY
        self.audit()

class EntryInformationAuditTest(unittest.TestCase):
    """KnownSynthetic local policy data; no issued Source receipt, solver or actual ADOPT is claimed."""
    @classmethod
    def setUpClass(cls):
        cls.fixture=json.loads((HERE/'fixtures/entry_information_reference.json').read_text())
        assert cls.fixture['scope']=='KNOWN_SYNTHETIC_NUMERIC_INFORMATION_FIXTURE_NOT_SOURCE_RECEIPT'

    def make(self,index=1,rest=False,tick=None):
        f=self.fixture;p=f['profiles'][index];now=p['origin'] if tick is None else 1000.+.05*tick
        tick=round((now-1000.)/.05) if tick is None else tick
        receipt=dict(origin_s=now,observation_time_s=now,epoch=f['epoch'],sequence=tick,
            artifact_sha256='a'*64,proof_prefix_sha256='b'*64,trusted_horizon_s=1.,
            forecast=copy.deepcopy(p['forecast']),deck_motion=dict(zip(
                ['speed_mps','acceleration_mps2','angular_speed_radps','angular_acceleration_radps2'],p['deck_motion'])))
        state=copy.deepcopy(f['state']);previous=copy.deepcopy(f['previous'])
        if rest:
            point=receipt['forecast'][0];rd=core.roll.point.rotate(point['q_wxyz'])
            qb=core.roll.point.multiply(np.array(point['q_wxyz']),np.array([0.,1.,0.,0.]))
            rb=core.roll.point.rotate(qb);physical=np.array(f['physical33'])
            state=np.r_[point['p']-rb@(physical[11:14]-physical[8:11]),np.zeros(3),qb].tolist()
            previous=[physical[0]*physical[1],0.,0.,0.]
        reference=entry_information_reference(receipt,state,previous,f['physical33'])
        frame=dict(tick=tick,origin=now,ready=True,failed=False,plant_state=state,actual_previous=previous,
                   physical_refinement_requested=True,observation=dict(body_position_ned=[0.]*3,body_velocity_ned=[0.]*3))
        event=dict(kind='ENTRY_INFORMATION',schema=ENTRY_POLICY,scope='INFORMATION_POLICY_ONLY_NOT_WITNESS',
            now=now,time=now,tick=tick,cycle=tick,source_identity={key:receipt[key] for key in
             ['epoch','sequence','origin_s','observation_time_s','artifact_sha256','proof_prefix_sha256']},
            source_valid=True,reason='INFORMATION_DEFERRED',initial_execution=dict(current_thrust_error_n=0.,
             previous_thrust_error_n=.001,previous_rate_error_radps=.0001,uav=[.0001]*4,uav_motion=[5.,20.,3.,4.],
             held_thrust_error_n=.001,held_rate_error_radps=.0001),
            current_quality_values=reference['current_quality_values'],current39_nonnegative=reference['current39_nonnegative'],
            held_next_state=reference['held_next_state'],offers20=reference['offers'],
            information_ready=any(r['policy_eligible'] for r in reference['offers']),entered_before=False,
            phase=0,pending_T=None,old_offset=0,effective_offset=0)
        cache=now-.05;following=1000.+.05*(tick+1);gap=following-cache
        event['cache_creation_pair']=dict(actual_cache_time_s=cache,next_model_time_s=following,
            maximum_creation_gap_s=.10,creation_gap_s=gap,valid=gap<=.10)
        for row in event['offers20']:
            row.update(h=row['N']/20.,policy_applied=True,search_eligible=row['policy_eligible'],reason='INFORMATION_DEFERRED')
            if row['nextscreen'] is not None:row['nextscreen'].update(remaining_steps=row['N']-1,reason='unit numeric policy')
        event['eligible_times']=[r['T'] for r in event['offers20'] if r['policy_eligible']]
        event['ordered_times']=list(reversed(event['eligible_times']))
        anchor=dict(tick=tick-1,time=now-.05,hold_end_s=now,epoch=f['epoch'],adoption_sequence=7,control=previous)
        event.update(anchor=copy.deepcopy(anchor),anchor_valid=True)
        obs=dict(kind='OBSERVED_INPUT',time=now,cycle=tick,valid=True,sequence=tick+1,epoch=f['epoch'],
                 body_p=[0.]*3,body_v=[0.]*3,source_endpoints=[r['T'] for r in event['offers20']])
        adoption=dict(kind='ADOPT',time=anchor['time'],sequence=7,u=previous)
        entry=dict(kind='PROPOSED_APPROACH_ENTRY',time=now,tick=tick,adoption_sequence=7)
        return event,receipt,frame,obs,anchor,adoption,entry

    def causal(self,bundle,events=None,entry=True,frames=None,continuity=False):
        event,receipt,frame,obs,anchor,adoption,entered=bundle
        if events is None:events=[adoption,event]+([entered] if entry else [])
        data=dict(physical=self.fixture['physical33'],epoch=self.fixture['epoch'],time_origin=1000.)
        if continuity:data['forecast_continuity_policy']='certified_forecast_continuity_v1'
        return audit_entry_policy(data,events,
            {frame['tick']:frame} if frames is None else frames,{obs['time']:obs},{receipt['sequence']+1:receipt},
            [anchor],entered if entry else None)

    def test_new_continuity_policy_requires_first_confirmation_grid(self):
        with self.assertRaisesRegex(core.Rejected,'ENTRY_FIRST_CONFIRMATION_GRID'):
            self.causal(self.make(),continuity=True)

    def with_clock_grid(self,bundle,explicit=True):
        e=bundle[0];tick=e['tick'];grid=dict(base_time_s=1000.,source_tick=tick,current_tick=tick)
        e['observed_clock_grid']=grid if explicit else None
        e['first_confirmation_clock_grid_valid']=explicit and e['source_valid']
        for row in e['offers20']:
            n=row['N'];following=1000.+.05*(tick+1)
            row.update(T_next=following+(n-1)/20.,T_actual=1000.+.05*(tick+n) if explicit else None)
            pair=bool(explicit and e['source_valid'] and n>1 and row['T']==row['T_next']==row['T_actual'])
            row['first_confirmation_clock_pair']=pair
            row['policy_eligible']=row['policy_eligible'] and (not explicit or pair)
            row['search_eligible']=row['policy_eligible']
        e['information_ready']=any(row['policy_eligible'] for row in e['offers20'])
        e['eligible_times']=[r['T'] for r in e['offers20'] if r['policy_eligible']]
        e['ordered_times']=list(reversed(e['eligible_times']))
        return bundle

    def test_current_next_and_actual_must_match_exactly_without_ulp_tolerance(self):
        b=self.with_clock_grid(self.make());self.causal(b,continuity=True)
        row=b[0]['offers20'][10]
        self.assertTrue(row['first_confirmation_clock_pair'])
        self.assertEqual(row['T'],1028.55)
        b=self.make(tick=101);e=b[0]
        # This numeric fixture is retimed only to isolate the clock algebra, not a Source or trajectory.
        e['cache_creation_pair'].update(actual_cache_time_s=e['now'],
            creation_gap_s=e['cache_creation_pair']['next_model_time_s']-e['now'],valid=True)
        self.assertTrue(e['offers20'][10]['policy_eligible'])
        self.with_clock_grid(b);row=e['offers20'][10]
        self.assertNotEqual(row['T'],row['T_next'])
        self.assertFalse(row['first_confirmation_clock_pair'])
        self.assertFalse(e['information_ready'])
        audit_information_math(e,b[1],b[2],self.fixture['physical33'],e['now'],require_clock_grid=True)
        pending=row['T'];e.update(pending_T=pending)
        for offer in e['offers20']:offer.update(policy_applied=False,search_eligible=offer['tail_budget'])
        e['eligible_times']=[r['T'] for r in e['offers20'] if r['tail_budget']]
        e['ordered_times']=list(reversed(e['eligible_times']))
        audit_information_search(e,pending,0)
        e.update(pending_T=None,phase=1);audit_information_search(e,None,1)

    def test_clock_grid_identity_and_each_exact_reported_scalar_are_independently_checked(self):
        changes=[lambda e:e.update(observed_clock_grid=None),
            lambda e:e['observed_clock_grid'].update(source_tick=True),
            lambda e:e['observed_clock_grid'].update(current_tick=559),
            lambda e:e['observed_clock_grid'].update(base_time_s=math.nextafter(1000.,math.inf)),
            lambda e:e.update(first_confirmation_clock_grid_valid=False),
            lambda e:e['offers20'][10].update(T_next=math.nextafter(e['offers20'][10]['T_next'],math.inf)),
            lambda e:e['offers20'][10].update(T_actual=math.nextafter(e['offers20'][10]['T_actual'],math.inf)),
            lambda e:e['offers20'][10].update(first_confirmation_clock_pair=1),
            lambda e:e['offers20'][0].update(first_confirmation_clock_pair=True),
            lambda e:e['offers20'][10].pop('T_next')]
        for change in changes:
            b=self.with_clock_grid(self.make());change(b[0])
            with self.subTest(change=changes.index(change)),self.assertRaises(core.Rejected):
                self.causal(b,continuity=True)
        b=self.with_clock_grid(self.make());b[1]['sequence']-=1
        with self.assertRaises(core.Rejected):
            audit_information_math(b[0],b[1],b[2],self.fixture['physical33'],b[0]['now']-.05,require_clock_grid=True)

    def test_null_legacy_grid_preserves_policy_but_never_claims_a_clock_pair(self):
        b=self.with_clock_grid(self.make(),explicit=False);self.causal(b)
        self.assertTrue(b[0]['offers20'][10]['policy_eligible'])
        self.assertFalse(any(r['first_confirmation_clock_pair'] for r in b[0]['offers20']))
        with self.assertRaisesRegex(core.Rejected,'ENTRY_FIRST_CONFIRMATION_GRID'):
            self.causal(b,continuity=True)

    def test_invalid_source_keeps_actual_grid_metadata_without_claiming_validity(self):
        b=self.make();e,r,f,obs,*_=b;f['ready']=False;obs['valid']=False
        e.update(source_valid=False,source_identity=None,current_quality_values=None,current39_nonnegative=False,
                 held_next_state=None,information_ready=False,eligible_times=[],ordered_times=[])
        for row in e['offers20']:
            row.update(reference_quality_values=None,quality_pass=False,execution_radii=None,source_radii=None,
                       reference_state=None,reference_control=None,nextscreen=None,policy_eligible=False,search_eligible=False)
        self.with_clock_grid(b);self.causal(b,entry=False,continuity=True)
        self.assertFalse(e['first_confirmation_clock_grid_valid'])
        e['first_confirmation_clock_grid_valid']=True
        with self.assertRaisesRegex(core.Rejected,'ENTRY_FIRST_CONFIRMATION_GRID_VALID'):
            self.causal(b,entry=False,continuity=True)

    def test_valid_source_rollout_deferral_requires_independent_failure_and_no_claims(self):
        reasons=[
            ('INFORMATION_DEFERRED: endpoint prediction rejected: ; full uncertain interval exceeds trusted coverage',463),
            ('INFORMATION_DEFERRED: whole-cell UAV motion envelope inconsistent with ZOH physics/balls',560)]
        for reason,tick in reasons:
            with self.subTest(tick=tick):
                bundle=self.make(tick=tick);e,r,f,*_=bundle
                if tick==560:
                    f.update(plant_state=[0.,0.,-.3,0.,0.,.9,1.,0.,0.,0.],actual_previous=[25.87,0.,0.,0.])
                reference=entry_information_reference(r,f['plant_state'],f['actual_previous'],self.fixture['physical33'])
                for key in ('current_quality_values','current39_nonnegative','held_next_state'):
                    e[key]=reference[key]
                e.update(reason=reason,information_ready=False,eligible_times=[],ordered_times=[])
                for row in e['offers20']:
                    row.update(reference_quality_values=None,execution_radii=None,source_radii=None,
                        reference_state=None,reference_control=None,nextscreen=None,quality_pass=False,
                        policy_eligible=False,search_eligible=False)
                def audit(value):
                    return audit_information_math(value,r,f,self.fixture['physical33'],e['now']-.05)
                audit(e)
                audit_information_search(e,None,0)
                for change in (lambda v:v.update(information_ready=True),
                    lambda v:v['offers20'][0].update(policy_eligible=True),
                    lambda v:v['offers20'][0].update(quality_pass=True),
                    lambda v:v['offers20'][0].update(reference_control=[0.]*4),
                    lambda v:v.update(reason='INFORMATION_DEFERRED: unknown')):
                    forged=copy.deepcopy(e);change(forged)
                    with self.assertRaises(core.Rejected):audit(forged)
                forged=copy.deepcopy(e);forged['offers20'][0]['search_eligible']=True
                with self.assertRaisesRegex(core.Rejected,'ENTRY_SEARCH_ELIGIBILITY'):
                    audit_information_search(forged,None,0)
        e,r,f,*_=self.make()
        e.update(reason=reasons[0][0],information_ready=False)
        for row in e['offers20']:row['reference_quality_values']=None
        with self.assertRaises(core.Rejected):
            audit_information_math(e,r,f,self.fixture['physical33'],e['now']-.05)

    def test_original_numeric_fixture_current39_and_reference_policy(self):
        for index,wanted in [(0,[]),(1,[11])]:
            event,receipt,frame,*_=self.make(index)
            audit_information_math(event,receipt,frame,self.fixture['physical33'],event['now']-.05)
            self.assertEqual([r['N'] for r in event['offers20'] if r['policy_eligible']],wanted)
            self.assertAlmostEqual(min(event['current_quality_values']),.499662585914135,delta=1e-12)
        event,receipt,frame,*_=self.make(rest=True)
        self.assertLess(min(event['current_quality_values']),0.)
        self.assertFalse(event['information_ready'])
        self.assertTrue(any(r['quality_pass'] for r in event['offers20']))
        audit_information_math(event,receipt,frame,self.fixture['physical33'],event['now']-.05)

    def test_release_cap_rebuilds_screens_and_requires_declared_current_source(self):
        e,r,f,*_=self.make()
        physical=self.fixture['physical33']
        maximum=physical[0]*physical[1]
        cache=e['now']-.05
        def audit(terminal_release=True,receipt=r):
            return audit_information_math(e,receipt,f,physical,cache,terminal_release=terminal_release)
        with self.assertRaisesRegex(core.Rejected,'MISSING_TERMINAL_THRUST_POLICY'):audit()
        e['terminal_thrust_upper_n']=maximum+.001
        with self.assertRaises(core.Rejected):audit()
        e['terminal_thrust_upper_n']=maximum
        with self.assertRaisesRegex(core.Rejected,'UNDECLARED_TERMINAL_THRUST_POLICY'):audit(False)
        with self.assertRaisesRegex(core.Rejected,'CAP_WITHOUT_CURRENT_SOURCE'):audit(receipt=None)
        with self.assertRaises(core.Rejected):audit()
        capped=entry_information_reference(r,f['plant_state'],f['actual_previous'],physical,True)
        self.assertTrue(any(actual['nextscreen']!=expected['nextscreen']
                            for actual,expected in zip(e['offers20'],capped['offers']) if actual['N']>1))
        for row,expected in zip(e['offers20'],capped['offers']):
            if row['nextscreen'] is not None:row['nextscreen'].update(expected['nextscreen'])
            row['policy_eligible']=expected['policy_eligible'] and e['cache_creation_pair']['valid']
        e['information_ready']=any(row['policy_eligible'] for row in e['offers20'])
        self.assertIsNone(audit()['rollout_deferral'])

    def test_producer_quality_radii_reference_and_screen_are_all_compared(self):
        mutations=[lambda e:e.update(current39_nonnegative=False),
            lambda e:e['current_quality_values'].__setitem__(0,-1.),
            lambda e:e['held_next_state'].__setitem__(2,e['held_next_state'][2]+.001),
            lambda e:e['offers20'][10].update(quality_pass=False),
            lambda e:e['offers20'][10]['reference_quality_values'].__setitem__(0,.5),
            lambda e:e['offers20'][10]['execution_radii'].__setitem__(0,0.),
            lambda e:e['offers20'][10]['source_radii'].__setitem__(3,0.),
            lambda e:e['offers20'][10]['reference_control'].__setitem__(1,.1),
            lambda e:e['offers20'][10]['nextscreen'].update(vertical_not_excluded=False)]
        for change in mutations:
            with self.subTest(change=mutations.index(change)):
                e,r,f,*_=self.make();change(e)
                with self.assertRaises(core.Rejected):audit_information_math(e,r,f,self.fixture['physical33'],e['now']-.05)

    def test_tail_grid_all20_and_original_error_configuration(self):
        for change in [lambda e:e['offers20'].pop(),lambda e:e['offers20'][0].update(N=2),
                       lambda e:e['offers20'][0].update(tail_budget=False),
                       lambda e:e['initial_execution'].update(current_thrust_error_n=.001)]:
            e,r,f,*_=self.make();change(e)
            with self.assertRaises(core.Rejected):audit_information_math(e,r,f,self.fixture['physical33'],e['now']-.05)
        e,r,f,*_=self.make();r['forecast'][10]['tau']+=1e-12
        with self.assertRaisesRegex(core.Rejected,'ENTRY_ORIGINAL_SOURCE_GRID'):
            audit_information_math(e,r,f,self.fixture['physical33'],e['now']-.05)

    def test_tail_boundary_is_1029_without_shortening_the_tail(self):
        e,r,f,*_=self.make();r['origin_s']=1028.5
        value=entry_information_reference(r,f['plant_state'],f['actual_previous'],self.fixture['physical33'])
        self.assertEqual([row['N'] for row in value['offers'] if row['tail_budget']],list(range(1,11)))
        self.assertFalse(value['offers'][0]['policy_eligible'])

    def test_first_A_S_I_enters_and_cannot_wait_or_enter_with_false_information(self):
        self.causal(self.make())
        with self.assertRaisesRegex(core.Rejected,'MISSING_FIRST_A_S_I_ENTRY'):self.causal(self.make(),entry=False)
        with self.assertRaisesRegex(core.Rejected,'ENTRY_NOT_FIRST_A_S_I'):self.causal(self.make(0))
        b=self.make();b[-1]['time']+=.05
        with self.assertRaisesRegex(core.Rejected,'ENTRY_NOT_FIRST_A_S_I'):self.causal(b)

    def test_actual_adjacent_anchor_is_not_first_reached_or_just_same_control(self):
        b=self.make();b[0]['anchor']['time']-=.05
        with self.assertRaisesRegex(core.Rejected,'ENTRY_COMMIT_ANCHOR'):self.causal(b)
        b=self.make();events=[b[-2],dict(kind='ADOPT',time=b[0]['now']-.01,sequence=8,u=b[-2]['u']),b[0],b[-1]]
        with self.assertRaisesRegex(core.Rejected,'ENTRY_ADJACENT_ACTUAL_ANCHOR'):self.causal(b,events=events)

    def test_source_identity_missing_or_old_cannot_become_S(self):
        b=self.make();b[0]['source_identity']['sequence']-=1
        with self.assertRaises(core.Rejected):self.causal(b)
        b=self.make();b[1]['observation_time_s']-=.05
        with self.assertRaisesRegex(core.Rejected,'ENTRY_CURRENT_VERIFIED_SOURCE'):self.causal(b)

    def test_floor_information_and_refinement_requests_cannot_be_omitted_or_early(self):
        b=self.make()
        with self.assertRaisesRegex(core.Rejected,'MISSING_FLOOR_ENTRY_INFORMATION'):
            self.causal(b,events=[b[-2]],entry=False)
        b=self.make();b[2]['physical_refinement_requested']=False
        with self.assertRaisesRegex(core.Rejected,'ENTRY_REFINEMENT_REQUEST_CAUSALITY'):self.causal(b)
        b=self.make();prior=copy.deepcopy(b[2]);prior.update(tick=b[4]['tick'],origin=b[4]['time'])
        with self.assertRaisesRegex(core.Rejected,'ENTRY_REFINEMENT_BEFORE_FLOOR_COMMIT'):
            self.causal(b,frames={prior['tick']:prior,b[2]['tick']:b[2]})
        b=self.make();following=copy.deepcopy(b[2]);following.update(tick=b[2]['tick']+1,origin=b[2]['origin']+.05)
        with self.assertRaisesRegex(core.Rejected,'MISSING_FLOOR_ENTRY_INFORMATION'):
            self.causal(b,frames={b[2]['tick']:b[2],following['tick']:following})

    def test_pending_bypasses_quality_but_not_tail_and_keeps_full_pool_rotation(self):
        e,*_=self.make(rest=True);pending=e['offers20'][10]['T'];e.update(pending_T=pending,old_offset=7)
        for row in e['offers20']:row.update(policy_applied=False,search_eligible=row['tail_budget'])
        e['eligible_times']=[r['T'] for r in e['offers20'] if r['tail_budget']]
        reverse=[r['T'] for r in reversed(e['offers20'])];e['ordered_times']=reverse[7:]+reverse[:7]
        e['effective_offset']=7;audit_information_search(e,pending,0)
        e['eligible_times'].remove(pending)
        with self.assertRaises(core.Rejected):audit_information_search(e,pending,0)
        e,*_=self.make();e['effective_offset']=1
        with self.assertRaisesRegex(core.Rejected,'ENTRY_EFFECTIVE_OFFSET'):audit_information_search(e,None,0)

    def test_false_cache_pair_defers_soft_policy_without_dropping_real_pending_or_COMMIT(self):
        e,r,f,*_=self.make();cache=e['now']-.15
        e['cache_creation_pair'].update(actual_cache_time_s=cache,
            creation_gap_s=e['cache_creation_pair']['next_model_time_s']-cache,valid=False)
        e.update(information_ready=False,eligible_times=[],ordered_times=[],reason='TIME_CONTRACT_DEFERRED')
        for row in e['offers20']:
            row.update(policy_eligible=False,search_eligible=False,reason='TIME_CONTRACT_DEFERRED')
        try:audit_information_math(e,r,f,self.fixture['physical33'],cache)
        except core.Rejected as error:self.fail('Correct time-deferred numeric policy must be accepted: '+str(error))
        self.assertTrue(e['current39_nonnegative'])
        self.assertTrue(any(row['quality_pass'] for row in e['offers20']))
        pending=e['offers20'][10]['T'];e['pending_T']=pending
        for row in e['offers20']:row.update(policy_applied=False,search_eligible=row['tail_budget'])
        e['eligible_times']=[row['T'] for row in e['offers20'] if row['tail_budget']]
        e['ordered_times']=list(reversed(e['eligible_times']))
        audit_information_search(e,pending,0)
        e.update(pending_T=None,phase=1)
        audit_information_search(e,None,1)

    def test_cache_pair_is_bound_to_last_actual_ADOPT_even_when_forgery_fits_tolerance(self):
        b=self.make();e=b[0];pair=e['cache_creation_pair']
        pair['actual_cache_time_s']=math.nextafter(pair['actual_cache_time_s'],math.inf)
        pair['creation_gap_s']=pair['next_model_time_s']-pair['actual_cache_time_s']
        pair['valid']=pair['creation_gap_s']<=pair['maximum_creation_gap_s']
        with self.assertRaisesRegex(core.Rejected,'ENTRY_CACHE_CREATION_PAIR: actual_cache_time_s'):
            self.causal(b)

    def test_pending_requires_original_bound_result_not_a_new_boolean(self):
        events=[dict(kind='PLAN',time=1028.,state=0,selected_time=1028.55),
                dict(kind='OBSERVED_ENDPOINT_RESULTS',time=1028.,endpoints=[dict(time=1028.55,status=3,eligible=True,solver=True)])]
        with self.assertRaisesRegex(core.Rejected,'ENTRY_PENDING_WITHOUT_REAL_BOUND'):entry_pending_before(events,2)
        events[1]['endpoints'][0]['status']=5
        self.assertEqual(entry_pending_before(events,2),(1028.55,0))
        events[1]['endpoints'][0]['solver']=False
        with self.assertRaisesRegex(core.Rejected,'ENTRY_PENDING_WITHOUT_REAL_BOUND'):entry_pending_before(events,2)
        events[1]['endpoints'][0]['solver']=True
        events.append(dict(kind='EARLY_HANDOVER_CANCEL',reason='SAFE_ABORT_NOT_RECOVERY',task_state=3))
        self.assertEqual(entry_pending_before(events,3),(None,3))
        events.append(dict(kind='PLAN',time=1028.05,state=0,selected_time=None))
        self.assertEqual(entry_pending_before(events,4),(None,3))
        self.assertEqual(entry_pending_before([dict(kind='PLAN',state=1,selected_time=1028.55)],1),(None,1))

    def test_full_cursor_cannot_be_reset_even_when_filtered_order_is_unchanged(self):
        b=self.make();b[0]['old_offset']=8
        with self.assertRaisesRegex(core.Rejected,'ENTRY_FULL_CURSOR'):self.causal(b)

    def test_invalid_source_empty_execution_stays_deferred_without_fake_numbers(self):
        b=self.make();e,r,f,obs,*_=b;f['ready']=False;obs['valid']=False
        e.update(source_valid=False,source_identity=None,current_quality_values=None,current39_nonnegative=False,
                 held_next_state=None,information_ready=False,eligible_times=[],ordered_times=[])
        e['initial_execution'].update(uav=[0.]*4,uav_motion=[0.]*4,held_thrust_error_n=0.,held_rate_error_radps=0.)
        for row in e['offers20']:
            row.update(reference_quality_values=None,quality_pass=False,execution_radii=None,source_radii=None,
                       reference_state=None,reference_control=None,nextscreen=None,policy_eligible=False,search_eligible=False)
        self.causal(b,entry=False)
        original=copy.deepcopy(e['offers20']);e['offers20']=[];obs['source_endpoints']=[]
        self.causal(b,entry=False)
        e['offers20']=original;obs['source_endpoints']=[r['T'] for r in original]
        e['offers20'][10]['reference_quality_values']=[1.]*42
        with self.assertRaisesRegex(core.Rejected,'ENTRY_INVALID_SOURCE_MATH'):self.causal(b,entry=False)

    def test_actual_filtered_attempt_updates_full_cursor_not_effective_offset(self):
        e,*_=self.make();times=[r['T'] for r in e['offers20']];T=e['eligible_times'][0]
        plan=dict(kind='PLAN',time=e['now'],cycle=e['tick'],state=0,selected_time=None,
                  offered_times=e['eligible_times'],prefer_longest_horizon=True,attempts=1)
        endpoint=dict(kind='OBSERVED_ENDPOINT_RESULTS',time=e['now'],endpoints=[
            dict(time=t,eligible=t==T,status=3 if t==T else None,solver=t==T) for t in times])
        account=dict(kind='SEARCH_ACCOUNTING',time=e['now'],budget=2,offset=0,attempted_times=[T],
                     endpoints=[dict(time=t) for t in times])
        following=copy.deepcopy(e);following.update(time=e['now']+.05,now=e['now']+.05,tick=e['tick']+1,old_offset=10)
        events=[e,plan,endpoint,account,following]
        audit_entry_scheduling(events)
        following['old_offset']=0
        with self.assertRaisesRegex(core.Rejected,'ENTRY_FULL_CURSOR'):audit_entry_scheduling(events)

    def test_certified_search_freezes_cursor_and_uses_pinned_commit_until_exhaustion(self):
        from test_source_usage_audit import make_usage_case
        from source_usage_audit import audit_source_usage

        inputs=make_usage_case(post=False);publications=inputs['publications'];events=[];cursor=0
        for event in inputs['events']:
            if event['kind']=='OBSERVED_ENDPOINT_RESULTS':continue
            if event['kind']!='PLAN':
                events.append(event)
                continue
            tick=event['cycle'];now=event['time'];commit=tick>=408
            receipt=publications[408 if commit else tick+1]
            times=[receipt['origin_s']+p['tau'] for p in receipt['forecast'][10::10]]
            tried=event['offered_times'];event['prefer_longest_horizon']=True
            fresh_times=[now+n/20. for n in range(1,21)] if commit else times
            events.extend([
                dict(kind='ENTRY_INFORMATION',time=now,phase=int(commit),old_offset=cursor,
                     effective_offset=cursor if commit else 0,offers20=[dict(T=t) for t in fresh_times],
                     ordered_times=fresh_times if commit else tried,eligible_times=fresh_times if commit else tried),
                event,
                dict(kind='OBSERVED_ENDPOINT_RESULTS',time=now,endpoints=[
                    dict(time=t,eligible=int(t in tried),solver=int(t in tried),status=5 if t in tried else None)
                    for t in times]),
                dict(kind='SEARCH_ACCOUNTING',time=now,budget=2,offset=0,attempted_times=tried,
                     endpoints=[dict(time=t) for t in times])])
            if tick==406:cursor=(20-times.index(tried[0]))%20
        inputs['events']=events
        usage=audit_source_usage(**inputs)
        audit_entry_scheduling(events, publications, usage, certified=True)
        with self.assertRaisesRegex(core.Rejected,'UNAUDITED_COMMIT'):
            audit_entry_scheduling(events, publications, dict(usage), certified=True)
        with self.assertRaisesRegex(core.Rejected,'ENTRY_PINNED_ACCOUNTING_RECEIPT'):
            audit_entry_scheduling(events, publications | {408:publications[407]}, usage, certified=True)
        tick_time={tick:inputs['frames'][tick]['origin'] for tick in (406,408,410)}
        mutations=[
            ('ENTRY_PENDING_WITHOUT_REAL_BOUND',406,'OBSERVED_ENDPOINT_RESULTS',
             lambda e:next(r for r in e['endpoints'] if r['status']==5).update(solver=1.0)),
            ('ENTRY_FULL_CURSOR',408,'ENTRY_INFORMATION',lambda e:e.update(old_offset=0)),
            ('ENTRY_FILTERED_WINDOW_INPUT',408,'PLAN',lambda e:e.update(offered_times=[1020.55])),
            ('ENTRY_SEARCH_ALL20_ACCOUNTING',408,'SEARCH_ACCOUNTING',lambda e:e['endpoints'][0].update(time=1020.55)),
            ('ENTRY_ORIGINAL_SEARCH_BUDGET_OFFSET',408,'SEARCH_ACCOUNTING',lambda e:e.update(offset=1)),
            ('ENTRY_COMMIT_EXHAUSTION',410,'PLAN',lambda e:e.update(state=1))]
        for reason,tick,kind,change in mutations:
            with self.subTest(reason=reason):
                altered=copy.deepcopy(events)
                change(next(e for e in altered if e['kind']==kind and e['time']==tick_time[tick]))
                with self.assertRaisesRegex(core.Rejected,reason):
                    audit_entry_scheduling(altered, publications, usage, certified=True)


if __name__=='__main__':unittest.main()
