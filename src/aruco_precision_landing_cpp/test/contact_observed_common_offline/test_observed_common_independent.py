#!/usr/bin/env python3
"""Independent actual plant/native/39-42 evaluation and source/approach audit; GT only evaluation."""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np
import yaml
from test_observed_common_source_independent import rows, key, vector, rotation
from importlib.util import module_from_spec, spec_from_file_location


def module(name, path):
    spec = spec_from_file_location(name, path); obj = module_from_spec(spec); spec.loader.exec_module(obj); return obj


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()


def approach_audit(events, periods, packet, coarse, parameters):
    opened=False; since=None; reasons=collections.Counter(); masks=collections.Counter(); states=collections.Counter()
    maxima=collections.defaultdict(float); open_ticks=good_ticks=invalid=fresh_count=0; first_open=None
    final_ref=None
    for row, period in zip(events, periods):
        p=packet[row['sequence']-1]; m=coarse[row['sequence']-1]
        assert row['cycle']==period['cycle'] if 'cycle' in period else row['time']==period['time']
        state=period['legacy_before']; states[str(state)]+=1
        if state==0:opened=False;since=None;continue
        age=row['quality_age']; valid=bool(row['valid']); fresh=bool(row['visual_fresh']);fresh_count+=fresh;invalid+=not valid
        mask=0
        if not fresh:mask|=1
        if age is None or age<0 or age>parameters['landing_window.max_visual_age_s']:mask|=2
        if not valid:mask|=4|8
        prefix='exit_' if opened else 'enter_'
        if valid:
            pp=vector(m,'p');vv=vector(m,'v');body=np.array(row['body_p']);bodyv=np.array(row['body_v'])
            e=np.linalg.norm(pp[:2]-body[:2]);speed=np.linalg.norm(vv[:2]-bodyv[:2]);height=pp[2]-body[2]
            rd=rotation(np.array([float(m[k]) for k in ('qw','qx','qy','qz')]))
            tilt=math.acos(float(np.clip(-rd[2,2],-1,1)))
            maxima['horizontal_error_m']=max(maxima['horizontal_error_m'],float(e));maxima['relative_speed_mps']=max(maxima['relative_speed_mps'],float(speed))
            maxima['tilt_deg']=max(maxima['tilt_deg'],tilt*180/math.pi)
            if e>parameters['landing_window.'+prefix+'horizontal_error_m']:mask|=16
            if speed>parameters['landing_window.'+prefix+'relative_speed_mps']:mask|=32
            if age is None or age>parameters['landing_window.max_visual_age_s'] or tilt>parameters['landing_window.'+prefix+'max_tilt_deg']*math.pi/180:mask|=64
            if not parameters['landing_window.minimum_relative_height_m']<=height<=parameters['landing_window.maximum_relative_height_m']:mask|=128
            if period['legacy_after']==2:
                final_ref=float(pp[2]+.1*vv[2]-row['position_sp'][2])
        else:mask|=16|32|64|128
        if mask:
            opened=False;since=None;masks[str(mask)]+=1
            for bit,label in ((1,'visual_unavailable'),(2,'visual_age'),(4,'estimate_invalid'),(8,'prediction_invalid'),(16,'horizontal_error'),(32,'relative_speed'),(64,'tilt_or_attitude_age'),(128,'relative_height')):
                reasons[label]+=bool(mask&bit)
        else:
            good_ticks+=1
            if since is None:since=row['time']
            if row['time']-since>=parameters['landing_window.required_duration_s']:opened=True
        if opened:
            open_ticks+=1
            if first_open is None:first_open=row['time']
        # The actual recorded first descend transition independently matches the original duration gate.
        if state==1 and period['legacy_after']==2:assert opened
    return {'state_dwell_ticks':dict(states),'estimated_invalid_ticks':invalid,'visual_fresh_ticks':fresh_count,
            'window_reject_reason_counts':dict(reasons),'window_reject_masks':dict(masks),'conditions_satisfied_ticks':good_ticks,
            'window_open_ticks':open_ticks,'first_window_open_time':first_open,'last_inferred_height_reference_m':final_ref,
            'max_observed_inputs':dict(maxima),'diagnostic_scope':'Independent original-window predicates on recorded feedback; not new C++ diagnostic instrumentation',
            'terminal_stage_reached':any(p['legacy_after']==3 for p in periods)}


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--cases',type=Path,required=True);parser.add_argument('--export',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--observed-nominal',action='store_true',help='Replay only the five explicit observed nominal method3 tasks')
    args=parser.parse_args();tests=Path(__file__).resolve().parents[1]
    common=module('observed_independent_common',tests/'contact_common_mission_offline/test_common_mission_reference.py')
    bridge=module('observed_independent_bridge',tests/'contact_baseline_offline/test_baseline_bridge_reference.py')
    point=module('observed_independent_point',tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    native=module('observed_independent_native',tests/'contact_native_offline/test_native_float_reference.py')
    vertical=module('observed_independent_vertical',tests/'contact_baseline_vertical_offline/test_vertical_task_reference.py')
    yaml_parameters=next(iter(yaml.safe_load((tests.parent/'config/px4_aruco_landing.yaml').read_text()).values()))['ros__parameters']
    assert not yaml_parameters['descent.enabled'] and not yaml_parameters['final_descent.enabled']
    for name in ('common/baseline/vertical_headers/frozen_vertical_profiles.json','common/baseline/baseline/baseline_headers/frozen_source_profiles.json'):
        assert all(yaml_parameters[k]==v for k,v in json.loads((args.build/name).read_text())['source_parameters'].items())
    native_parameters=json.loads((args.build/'common/baseline/baseline/native/native_headers/native_default_parameters.json').read_text())['parameters']
    packets={};coarse={}
    for row in rows(args.export/'packets.csv'):packets.setdefault(row['episode'],[]).append(row)
    for row in rows(args.export/'coarse.csv'):coarse.setdefault(row['episode'],{}).setdefault(int(row['tick']),row)
    identities=list(packets);assert len(identities)==5
    errors=collections.defaultdict(float);totals=collections.Counter();episodes=[];all_periods=[];all_plans=[]
    initial=np.r_[.04,-.025,-5.,np.zeros(3),bridge.qm(np.array([math.cos(.005/2),math.sin(.005/2),0,0]),np.array([math.cos(-.007/2),0,math.sin(-.007/2),0]))]
    file_sha={}
    for scene,identity in enumerate(identities):
        cfg=vertical.configuration(scene)
        for method in ([3] if args.observed_nominal else range(4)):
            name=f'method_{method}_scene_{scene}';summary=common.read(args.cases/(name+'_summary.json'))
            assert summary['scene']==scene and summary['method']==method and summary['source_epoch']==scene+1
            expected_purpose='OFFLINE_OBSERVED_NOMINAL' if args.observed_nominal else 'OFFLINE_SIMULATION_JOINT'
            assert summary['prediction_purpose']==expected_purpose and summary['derived_proof_sha256']=='bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b'
            if args.observed_nominal:assert summary['statistical_prediction_set_used'] is False
            assert not summary['actual_touchdown'] and summary['landing_success'] is None and summary['real_H_s']==0
            physical=np.array(summary['physical33']);assert len(physical)==33 and physical[0]==1.5 and physical[1]==9.81
            events=list(common.records(args.cases/(name+'_events.jsonl')))
            input_rows=[e for e in events if e['kind']=='OBSERVED_INPUT'];periods=[e for e in events if e['kind']=='CONTROL_PERIOD'];plans=[e for e in events if e['kind']=='PLAN']
            adopted=[e for e in events if e['kind']=='ADOPT'];by_adoption={e['sequence']:e for e in adopted}
            assert len(input_rows)==len(periods)==600 and len(plans)==summary['plans']==0
            assert summary['terminal_commands']==summary['recovery_commands']==0 and len(adopted)==summary['native_commands']==600
            assert summary['stop']=='BUDGET_EXPIRED' and summary['end_time']==1030.
            assert not list(args.cases.glob(name+'_tick_*_request.json'))
            for e in input_rows:
                tick=e['cycle'];p=packets[identity][tick];m=coarse[identity][tick]
                assert e['time']==float(p['origin_time_s']) and e['sequence']==int(p['sequence']) and e['epoch']==int(p['epoch'])
                valid=bool(int(p['valid']));accepted=bool(int(p['accepted']))
                assert e['valid']==valid and e['H']==float(p['H_s']) and e['points']==(201 if accepted else 21 if valid else 0) and e['nodes']==(21 if valid else 0)
                assert e['observation_time']==float(p['observation_time_s']) and len(e['source_endpoints'])==20
                common.close(e['source_endpoints'],[e['time']+.05*k for k in range(1,21)],0.)
                if valid:
                    common.close(e['estimate']['p'],vector(m,'p'),0.);common.close(e['estimate']['v'],vector(m,'v'),0.)
                    assert e['estimate']['time']==e['time'] and e['estimate']['cv_age']==0.
                else:assert e['estimate'] is None
            audit=approach_audit(input_rows,periods,packets[identity],coarse[identity],yaml_parameters)
            assert not audit['terminal_stage_reached']
            x=initial.copy();common.close(summary['initial'],initial,1e-12);time=1000.;states={round(time,7):x.copy()};used=collections.Counter()
            path_min=terminal_min=gap_min=math.inf;path_bad=terminal_bad=samples=0
            maxima={k:np.zeros(n) for k,n in [('abs_normal',4),('tangent',4),('abs_ep',3),('abs_ev',3),('abs_eR',3),('abs_ew',3),('smooth',3)]}
            for index,e in enumerate(adopted):
                assert e['sequence']==index+2 and e['producer']=='NATIVE_POSITION'
                common.close(e['previous'],[14.715,0,0,0] if index==0 else adopted[index-1]['u'],0.)
            for row in common.records(args.cases/(name+'_steps.jsonl')):
                common.close(row['a'],time);common.close(row['x'],x);event=by_adoption[row['adoption']]
                common.close(row['u'],event['u'],0.);common.close(row['cache_time'],event['time'],0.)
                assert row['producer']=='NATIVE_POSITION' and row['kind']=='NORMAL_ZOH' and 0<row['b']-row['a']<=.005+1e-10
                common.close(row['old'],event['previous'],0.)
                y=bridge.step(x,np.array(row['u']),row['b']-row['a']);errors['plant']=max(errors['plant'],common.close(y,row['next']))
                errors['metrics']=max(errors['metrics'],common.metric_reference(point,np.array(row['next']),np.array(row['u']),np.array(row['old']),cfg,row['b']-1000.,physical,row['metrics']))
                m=row['metrics'];assert min(m['gap'])>0;path_min=min(path_min,min(m['path']));terminal_min=min(terminal_min,min(m['terminal']));gap_min=min(gap_min,min(m['gap']))
                path_bad+=min(m['path'])<-1e-8;terminal_bad+=min(m['terminal'])<-1e-8
                for k in maxima:
                    value=np.array(m[k[4:] if k.startswith('abs_') else k]);maxima[k]=np.maximum(maxima[k],np.abs(value) if k.startswith('abs_') else value)
                x=y;time=row['b'];samples+=1;used[event['sequence']]+=1;states[round(time,7)]=np.array(row['next'])
            common.close(x,summary['actual']);common.close(time,summary['end_time']);assert samples==summary['samples']
            common.close(adopted[-1]['u'],summary['last_control'],0.);assert not (args.cases/(name+'_boundary_trial.json')).exists()
            errors['metrics']=max(errors['metrics'],common.metric_reference(point,np.array(summary['actual']),np.array(summary['last_control']),np.array(summary['last_control']),cfg,time-1000.,physical,summary['metrics']))
            integral=np.zeros(3,dtype=np.float32);native_rows=list(rows(args.cases/(name+'_native.csv')))
            for row in native_rows:
                t=float(row['time']);state=states[round(t,7)];event=next(e for e in adopted if e['time']==t);old=np.array(event['previous']);R=bridge.rotation(state[6:]);r=-physical[8:11];w=old[1:]
                expected=[state[:3]+R@r,state[3:6]+R@np.cross(w,r),[0.,0.,physical[1]]-old[0]/physical[0]*R[:,2]+R@np.cross(w,np.cross(w,r))]
                for a,fields in zip(expected,['px py pz','vx vy vz','ax ay az']):errors['body_point']=max(errors['body_point'],common.close(a,bridge.vec(row,fields),1e-12))
                common.close(state[6:],bridge.vec(row,'qw qx qy qz'),1e-12);assert float(row['scale'])==29.43
                if int(row['reset']):integral[:]=0
                expected=native.controller(row,integral,native_parameters);saved=[native.vec(row,f) for f in ['ovx ovy ovz','oax oay oaz','tx ty tz','dqw dqx dqy dqz','wx wy wz']]+[float(row['T']),np.float32(row['body_tz'])]
                if np.dot(expected[3],saved[3])<0:saved[3]=-saved[3]
                for a,b in zip(expected,saved):
                    a,b=np.asarray(a,dtype=float),np.asarray(b,dtype=float);assert np.array_equal(np.isnan(a),np.isnan(b));mask=np.isfinite(a)
                    if mask.any():errors['native_float']=max(errors['native_float'],common.close(a[mask],b[mask],5e-5))
                common.close(np.r_[float(row['T']),bridge.vec(row,'wx wy wz')],event['u'],0.)
            totals.update(actual_steps=samples,adopted_native_commands=len(adopted),source_frames=len(input_rows),path_violating_samples=path_bad,terminal_rejecting_samples=terminal_bad)
            all_periods.extend(e['elapsed'] for e in periods);all_plans.extend(e['elapsed'] for e in plans)
            episodes.append({'scene':scene,'method':method,'source_identity':identity,'duration_s':time-1000.,'stop':summary['stop'],'failure_class':'MISSION_BUDGET_BEFORE_TEST_HEIGHT','actual_steps':samples,'native_adoptions':len(adopted),'terminal_adoptions':0,'planning_calls':0,'recovery_adoptions':0,'approach':audit,'min_path':path_min,'min_terminal':terminal_min,'min_actual_foot_gap_m':gap_min,'path_violating_samples':path_bad,'terminal_rejecting_samples':terminal_bad,'max_actual_metrics':{k:v.tolist() for k,v in maxima.items()},'complete_period_s':common.statistics([e['elapsed'] for e in periods]),'actual_touchdown':False,'landing_success':None})
            print(name,'INDEPENDENT_REPLAY_PASS',samples,flush=True)
    expected_episodes=5 if args.observed_nominal else 20
    assert len(episodes)==expected_episodes and totals['source_frames']==expected_episodes*600
    for p in sorted(args.cases.iterdir()):
        if p.is_file():file_sha[p.name]=sha(p)
    result={'pass':True,'meaning':'Independent source/native/plant/constraint trace integrity; all observed nominal tasks retain original budget failures' if args.observed_nominal else 'Independent source/native/plant/constraint trace integrity; all original 20 mission budget failures retained','episodes':episodes,'counts':dict(totals),'max_reference_errors':dict(errors),'complete_period_s':common.statistics(all_periods),'window_api_s':common.statistics(all_plans),'failure_classes':{'MISSION_BUDGET_BEFORE_TEST_HEIGHT':expected_episodes},'observed_nominal_purpose':args.observed_nominal,'source_joint_statistical_domain':'Canonical simulation exact image-time odometry only','source_consumed_through_baseline_approach':True,'actual_window_or_terminal_stage_exercised':False,'runtime':False,'execution_residual_qualified':False,'real_H_s':0,'wcet_qualified':False,'landing_success':None,'GOAL_achieved':False,'cases_sha256':file_sha,'independent_script_sha256':sha(Path(__file__))}
    with args.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('episodes','cases_sha256')},indent=2))


if __name__=='__main__':main()
