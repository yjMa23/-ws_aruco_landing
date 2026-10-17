"""Independent actual adoption, continuous ZOH/point/native-float and recovery task audit."""
import argparse,csv,importlib.util,json,math,sys
from pathlib import Path
import numpy as np

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m

def rows(path):return [json.loads(s) for s in path.read_text().splitlines()]
def close(a,b,budget=1e-10):
    error=float(np.max(np.abs(np.asarray(a)-np.asarray(b))));assert error<=budget,(error,budget);return error

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--build',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--frozen',type=Path,required=True);a=parser.parse_args();assert not a.output.exists()
    tests=Path(__file__).resolve().parents[1];protocol=module('protocol_reference',tests/'contact_window_offline/test_window_protocol_reference.py');point=protocol.point;basis=protocol.basis
    native=module('native_reference',tests/'contact_native_offline/test_native_float_reference.py')
    cases=a.build/'recovery_cases';s=json.loads((cases/'summary.json').read_text());p=np.array(s['physical']);cfg={'motion':0,'origin_ned_m':[0,0,0],'translation_velocity_ned_mps':[0,0,0],'heave_roll_pitch_amplitude_frequency_phase':[0]*9}
    tr=rows(cases/'trajectory.jsonl');events=rows(cases/'events.jsonl');task=rows(cases/'task.jsonl');adopts=[v for v in events if v['kind']=='ADOPT'];owner=rows(cases/'owner_transitions.jsonl')
    assert all(owner[j]['sequence']<owner[j+1]['sequence'] for j in range(len(owner)-1));assert all(v['epoch']==20260923 for v in owner)
    assert s['gap_modeled'] and not s['runtime'] and s['real_H_s']==0 and not s['actual_touchdown'] and s['landing_success'] is None
    old_root=tests.parents[2]/'build/contact_window_protocol_20261011/standalone_final/protocol_cases'
    original=json.loads((old_root/'source_recovery_recovery_handshake.json').read_text())
    original_error=close(s['failure_state'],original['initial_checkpoint']);assert original['failure_time']==1000.2
    failure=next(v for v in task if v['cycle']==4);assert failure['command'] is None and not failure['evidence'] and failure['state']==2
    assert failure['generation']>failure['generation_before'] and failure['direct_plant_advances']==0
    fail_event=next(v for v in events if v['kind']=='SOURCE_FAILURE_NO_DIRECT_ADVANCE');assert fail_event['time']==1000.2 and not fail_event['eligible']
    request=next(v for v in events if v['kind']=='POSITION_REQUEST');feedback=next(v for v in events if v['kind']=='POSITION_FEEDBACK')
    assert request['time']==1000.202 and not request['confirmed'];assert feedback['time']==1000.21 and feedback['confirmed'] and feedback['state']==2
    first_native=next(v for v in adopts if v['producer']=='NATIVE_POSITION');assert first_native['time']==1000.22
    assert original['feedback_sample_time']<feedback['time']<first_native['time'];assert not any(v['time']<1000.22 and v['producer']=='NATIVE_POSITION' for v in adopts)
    old_control=np.array(s['failure_control']);last_terminal=next(v for v in adopts if v['time']==1000.15);close(last_terminal['u'],old_control)
    x=np.array(s['initial']);now=1000.;pm=im=math.inf;max_error=point_error=native_error=0.;violations=0;contact_samples=0;gap_duration=0;gap_path=gap_interval=math.inf
    for row in tr:
        assert abs(row['time']-now)<=1e-10;max_error=max(max_error,close(row['x'],x));u=np.array(row['u']);previous=np.array(row['previous']);dt=row['dt'];assert 0<dt<=.005+1e-14
        active=[v for v in adopts if v['time']<=row['time']]
        if active:
            adoption=active[-1];assert row['producer']==adoption['producer'] and row['adoption_time']==adoption['time'];close(u,adoption['u'])
        else:assert row['producer']=='APPROACH' and row['adoption_time']==1000
        deck=point.synthetic_deck(cfg,row['time']-1000);path,term,data=point.nominal(np.r_[x,u,previous,deck,p]);y=basis.rk4(x,u,p,dt);bound=protocol.interval(x,y,u,p,cfg,row['time']-1000,dt)
        max_error=max(max_error,close(row['path'],path),close(row['terminal'],term),close(row['interval'],bound),close(row['gap'],data[0][:4,2]),close(row['next'],y),close(basis.exact(x,u,p,dt),y))
        pm=min(pm,float(path.min()));im=min(im,float(bound.min()));violations+=int(path.min()<-1e-8);contact_samples+=int(np.min(row['gap'])<=0)
        if row['kind']=='GAP_HELD_ADOPTED_TERMINAL':
            assert 1000.2<=row['time']<1000.22 and row['producer']=='TERMINAL' and row['adoption_time']==1000.15;close(u,old_control)
            gap_duration+=dt;gap_path=min(gap_path,float(path.min()));gap_interval=min(gap_interval,float(bound.min()))
        x=y;now=row['time']+dt
    max_error=max(max_error,close(x,s['final']),close(now,s['end_time']),close(pm,s['path_min']),close(im,s['interval_min']))
    assert len(tr)==s['steps'] and abs(gap_duration-.02)<=1e-12 and s['failed_direct_advances']==0 and contact_samples==0
    gap=[v for v in tr if v['kind']=='GAP_HELD_ADOPTED_TERMINAL'];max_error=max(max_error,close(gap[0]['x'],s['failure_state']),close(gap[-1]['next'],s['gap_end']))
    # Native inputs independently reconstruct B from current COM and actual last applied rate/thrust.
    parameters=json.loads((a.build/'recovery/native/native_headers/native_default_parameters.json').read_text())['parameters'];I=np.zeros(3,dtype=np.float32)
    native_rows=list(csv.DictReader((cases/'native.csv').open()));native_adopts=[v for v in adopts if v['producer']=='NATIVE_POSITION'];assert len(native_rows)==len(native_adopts)==s['native_commands']
    for k,(d,adopt) in enumerate(zip(native_rows,native_adopts)):
        row=next(v for v in tr if v['time']==adopt['time']);state=np.array(row['x']);old=np.array(adopt['previous']);R=point.rotate(state[6:]);r=-p[8:11];w=old[1:]
        expected=[state[:3]+R@r,state[3:6]+R@np.cross(w,r),np.array([0,0,p[1]])-old[0]/p[0]*R[:,2]+R@np.cross(w,np.cross(w,r))]
        # CSV preserves double inputs; native.vec intentionally casts float, so compare point using raw CSV doubles.
        actual=[np.array([float(d[n]) for n in names.split()]) for names in ['px py pz','vx vy vz','ax ay az']]
        point_error=max(point_error,max(close(v,z,1e-12) for v,z in zip(expected,actual)));close(state[6:],[float(d[n]) for n in ['qw','qx','qy','qz']])
        assert int(d['step'])==k and float(d['scale'])==29.43 and np.array_equal([float(d[n]) for n in ['spx','spy','spz']],[0,0,float(np.float32(-.38))])
        expected_native=native.controller(d,I,parameters);actual_native=[native.vec(d,'ovx ovy ovz'),native.vec(d,'oax oay oaz'),native.vec(d,'tx ty tz'),native.vec(d,'dqw dqx dqy dqz'),native.vec(d,'wx wy wz'),float(d['T']),np.float32(d['body_tz'])]
        if np.dot(expected_native[3],actual_native[3])<0:actual_native[3]=-actual_native[3]
        for v,z in zip(expected_native,actual_native):
            v=np.asarray(v,dtype=float);z=np.asarray(z,dtype=float);assert np.array_equal(np.isnan(v),np.isnan(z));mask=np.isfinite(v)
            if np.any(mask):native_error=max(native_error,close(v[mask],z[mask],5e-5))
        close(adopt['u'],[float(d['T']),*[float(d[n]) for n in ['wx','wy','wz']]])
    api=[];sequence=0;replanned_commands=0;rejections=[]
    for call in task:
        k=call['cycle'];time=call['time'];assert abs(time-(1000+.05*k))<1e-10 and call['input_time']==time
        assert call['elapsed_s']<=call['complete_wall_s']<=1 and call['direct_plant_advances']==0;api.append(call['complete_wall_s'])
        source=json.loads((cases/f'tick_{k}_source.json').read_text());assert source['origin']==time and source['generation']==call['generation_before'];assert source['tail_ood']==(k==4)
        pp=np.array(source['points']);assert pp.shape==(201,19) and np.array_equal(pp[:,15:],np.full((201,4),.0001))
        results=[]
        if k>4 and call['attempts']:
            for v in call['attempts']:
                assert v['status'] in (3,4,5)
                if v['status']!=5:rejections.append({'time':time,**v})
        for path in sorted(cases.glob(f'tick_{k}_attempt_*_request.json')):
            req=json.loads(path.read_text())['request'];assert req['request_sequence']>sequence;sequence=req['request_sequence'];assert req['request_time_s']==time and req['known_synthetic']
            close(req['x0'],call['x']);close(req['previous_control'],call['previous']);res_path=Path(str(path).replace('_request.json','_result.json'))
            if res_path.exists():results.append(json.loads(res_path.read_text()))
        if call['command'] is not None:
            assert call['evidence'] and call['state']==1;valid=[v for v in results if v['candidate'] is not None];assert len(valid)==1
            assert valid[0]['raw']==0 and valid[0]['semantic']=='VALIDATED_CANDIDATE';close(call['command'],valid[0]['candidate']['u'][0]);close(next(v for v in adopts if v['time']==time)['u'],call['command'])
            if k>4:replanned_commands+=1
    recovered=s['recovery_end'] is not None
    if recovered:
        ack=next(v for v in events if v['kind']=='ACTUAL_RECOVERY_ACK');assert s['ack_time']==ack['time'] and ack['state']==0
        assert 1000.2<s['recovery_end']<=ack['time']<1001 and s['replanned_T']<1002
        endpoint=next(v for v in tr if abs(v['time']+v['dt']-s['recovery_end'])<1e-12)['next'];assert s['failure_state'][2]-endpoint[2]>=.05 and endpoint[5]<0
        after=[v for v in task if v['time']>ack['time']];assert after and all(v['generation_before']>failure['generation_before'] for v in after)
    for name in ['missing_feedback','manual_abort']:
        assert json.loads((cases/(name+'.json')).read_text())=={'state':3,'commands':0,'plant_advances':0}
    enddeck=point.synthetic_deck(cfg,now-1000);_,_,m=point.nominal(np.r_[x,np.array(tr[-1]['u']),np.array(tr[-1]['u']),enddeck,p])
    rho,bs,vel,arms,angle,angular,ep,h,mass,inv=m;vn=vel[-1,2];approach=(math.hypot(vn,p[32])-vn)/2;separating=(math.hypot(vn,p[32])+vn)/2
    first=np.array(first_native['u']);delta=first-old_control
    old_reference=point.multiply(np.array(failure['reference']),point.axis_quaternion(.02*old_control[1:]));new_reference=np.array([float(native_rows[0][n]) for n in ['dqw','dqx','dqy','dqz']]);new_reference/=np.linalg.norm(new_reference)
    dq=point.multiply(old_reference*np.r_[1.,-np.ones(3)],new_reference);reference_jump=2*math.atan2(np.linalg.norm(dq[1:]),abs(dq[0]))
    result={'first_native_reference_jump_rad':reference_jump,'owner_synthetic_025rad_reference_gate_pass':reference_jump<=.25,'pass':violations==0 and im>0 and recovered,'independent_math_pass':True,'original_failure_checkpoint_error':original_error,'trajectory_steps':len(tr),'native_records':len(native_rows),'max_plant_metric_error':max_error,'max_point_error':point_error,'max_native_float_error':native_error,'path_violating_samples':violations,'path_min':pm,'interval_min':im,'recovered':recovered,'replanned_commands':replanned_commands,'recommit_acceptance_pass':replanned_commands>0,'replan_rejections':rejections,'duration_s':s['end_time']-1000,'gap':{'duration_s':gap_duration,'old_command_age_at_native_adoption_s':1000.22-last_terminal['time'],'com_position_change_m':(np.array(s['gap_end'][:3])-np.array(s['failure_state'][:3])).tolist(),'com_velocity_change_mps':(np.array(s['gap_end'][3:6])-np.array(s['failure_state'][3:6])).tolist(),'min_path':gap_path,'min_interval':gap_interval,'risk':'old terminal output remains physically active after terminal eligibility revoked; independent software hold assumption, not measured PX4 adoption'},'first_native_delta_u':delta.tolist(),'first_native_3N_015radps_slew_pass':bool(np.all(np.abs(delta)<=np.r_[3,.15,.15,.15]+1e-8)),'complete_api_s':{'count':len(api),'mean':float(np.mean(api)),'p95':float(np.quantile(api,.95)),'max':max(api),'50ms_misses':sum(v>.05 for v in api)},'actual_final_precontact':{'ep_deck_m':ep.tolist(),'ev_deck_mps':vel[-1].tolist(),'attitude_error_rad':float(angle),'relative_angular_speed_radps':float(angular),'foot_gaps_m':rho[:4,2].tolist(),'normal_speed_mps':vel[:4,2].tolist(),'tangential_speed_mps':np.linalg.norm(vel[:4,:2],axis=1).tolist(),'smooth_impulse_ns':float((1+p[31])*mass*approach),'smooth_energy_j':float(.5*mass*approach**2),'smooth_separation_mps':float(separating+p[31]*approach)},'actual_touchdown':False,'landing_success':None,'runtime':False,'real_H_s':0,'goal_achieved':False,'native_original_double_fail_preserved':True}
    result['frozen_and_formula']=audit_reservation(a,point)
    result['complete_fixed_T_pass']=abs(s['end_time']-s['replanned_T'])<=1e-10 and min(s['final_terminal'])>=-1e-8 and all(v['state']!=2 for v in task if s['ack_time']<v['time']<s['replanned_T'])
    result['pass']=result['pass'] and result['recommit_acceptance_pass'] and result['complete_fixed_T_pass']
    with a.output.open('x') as out:json.dump(result,out,indent=2);out.write('\n')
    print(json.dumps(result));raise SystemExit(not result['pass'])
def emit_fixture():
    p=argparse.ArgumentParser();p.add_argument('--emit-fixture',action='store_true');p.add_argument('--frozen',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    text='#include <array>\n#include <cstdint>\nstruct FrozenRequest {int cycle; std::uint64_t sequence; std::array<double,10> x; std::array<double,4> u;};\ninline const std::array<FrozenRequest,10> frozen_requests{{\n'
    for k in range(19,29):
        q=json.loads((a.frozen/f'tick_{k}_attempt_0_request.json').read_text())['request'];assert q['fixed_terminal_time_s']==1001.95 and q['known_synthetic']
        text+='{'+str(k)+','+str(q['request_sequence'])+', {'+','.join(repr(v) for v in q['x0'])+'}, {'+','.join(repr(v) for v in q['previous_control'])+'}},\n'
    text+='}};\n'
    if a.output.exists():assert a.output.read_text()==text,'refuse differing fixture overwrite'
    else:a.output.write_text(text)

def audit_reservation(a,point):
    cases=a.build/'recovery_cases';bound=0;attempts=0;seed_records=0
    for k in range(19,29):
        name=f'frozen_{k}';req=json.loads((cases/(name+'_attempt_0_request.json')).read_text())['request'];original=json.loads((a.frozen/f'tick_{k}_attempt_0_request.json').read_text())['request']
        assert req==original,(k,'original request changed')
        source=json.loads((cases/(name+'_source.json')).read_text());assert source==json.loads((a.frozen/f'tick_{k}_source.json').read_text()),(k,'source changed')
        result=json.loads((cases/(name+'_attempt_0_result.json')).read_text());coverage=json.loads((cases/(name+'_coverage.json')).read_text())
        assert result['raw']==0 and result['candidate'] is not None and result['semantic']=='VALIDATED_CANDIDATE' and result['kkt_max']<=1e-7
        assert min(coverage['path'])>1e-9 and min(coverage['terminal'])>1e-9 and coverage['commands']==coverage['plant_advances']==0
        assert any('constraint_lower_bounds' in v for v in result['attempts']);attempts+=len(result['attempts']);bound+=1
        for index,attempt in enumerate(result['attempts']):
            if 'constraint_lower_bounds' not in attempt:continue
            bounds=attempt['constraint_lower_bounds'];assert np.min(bounds['path'])>=0 and np.min(bounds['terminal'])>=0
            if attempt['initialization_mode']=='SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL':
                assert index>0 and result['attempts'][index-1]['raw']==0
                assert all(np.all(np.array(v)==0) for field in ('pi','lam') for v in attempt['initial'][field]),'same-request seed retained dual'
                close(attempt['initial']['u'],result['attempts'][index-1]['final_iterate']['u'],0)
                old=np.array(req['x0']);previous=np.array(req['previous_control']);physics=np.array(req['physical33'])
                zoh=module('seed_rk4_reference',Path(__file__).resolve().parents[1]/'contact_approach_offline/test_contact_approach_reference.py')
                for j,u in enumerate(attempt['initial']['u']):
                    close(attempt['initial']['z'][j],np.r_[old,previous],1e-10);old=zoh.rk4(old,np.array(u),physics,.05);previous=np.array(u)
                close(attempt['initial']['z'][-1],np.r_[old,previous],1e-10);seed_records+=1
    req=json.loads((cases/'formula_request.json').read_text())['request'];sol=json.loads((cases/'formula_result.json').read_text())['candidate'];formula=json.loads((cases/'formula.json').read_text());p=np.array(req['physical33']);nominal=[]
    for k,u in enumerate(sol['u']):nominal.append(point.nominal(np.r_[sol['z'][k][:10],u,sol['z'][k][10:],req['deck_nodes'][k],p])[0])
    terminal=point.nominal(np.r_[sol['z'][-1][:10],sol['z'][-1][10:],sol['z'][-1][10:],req['deck_nodes'][-1],p])[1]
    minimum=np.array(formula['cell_lower']).reshape(20,10,39).min(axis=1)
    expected=np.maximum(0,np.array(nominal)-minimum+1e-7);et=np.maximum(0,terminal-np.array(formula['terminal_lower'])+1e-7)
    for indices in (slice(0,20),slice(36,39)):
        expected[0,indices]=np.where(minimum[0,indices]>1e-7,0.,expected[0,indices])
    error=max(close(formula['path_bounds'],expected,1e-9),close(formula['terminal_bounds'],et,1e-9))
    restored=json.loads((cases/'restored_zero_bounds.json').read_text());assert restored['candidate'] is not None and not restored['warm_start_accepted'] and all('constraint_lower_bounds' not in v for v in restored['attempts'])
    return {'validated_same_request_primal_records':seed_records,'original_requests_identical':bound,'original_sources_identical':bound,'actual_solver_attempts':attempts,'independent_reservation_formula_error':error,'restored_original_zero_bounds':True}

if __name__=='__main__':
    if '--emit-fixture' in sys.argv:emit_fixture()
    else:main()
