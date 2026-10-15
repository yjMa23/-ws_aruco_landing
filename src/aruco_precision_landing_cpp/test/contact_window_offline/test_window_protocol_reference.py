"""Independent finite-window task lineage and actual plant; explicit synthetic offline only."""
import argparse, importlib.util, json, math
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location('independent_protocol_basis',Path(__file__).resolve().parent/'test_window_trace_reference.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
basis,point=base.basis,base.point

def close(a,b,budget=1e-10):
    return base.close(a,b,budget)

def interval(left,right,u,p,cfg,t,dt):
    """Second derivative norm bound for the stated ZOH cell, numerical budget unchanged."""
    motion=cfg['motion'];a=cfg['heave_roll_pitch_amplitude_frequency_phase'];ar,wr,ap,wp=abs(a[3]),abs(a[4]),abs(a[6]),abs(a[7])
    vd=np.linalg.norm(cfg['translation_velocity_ned_mps']) if motion in (1,4) else 0.
    ah=abs(a[0]) if motion in (2,4) else 0.;wh=abs(a[1]);vd+=ah*wh;ad=ah*wh*wh
    if motion not in (3,4):ar=ap=0.
    od=math.hypot(ar*wr,ap*wp);alpha=math.hypot(math.hypot(ar*wr*wr,ap*wp*wp),ar*wr*ap*wp)
    ag=p[1]+u[0]/p[0];ob=np.linalg.norm(u[1:]);dl=point.synthetic_deck(cfg,t);dr=point.synthetic_deck(cfg,t+dt)
    arms=p[17:29].reshape(4,3)-p[8:11];out=[]
    for arm in arms:
        r=left[:3]+point.rotate(left[6:])@arm-dl[:3];rl=point.rotate(dl[6:10]).T@r
        rr=point.rotate(dr[6:10]).T@(right[:3]+point.rotate(right[6:])@arm-dr[:3])
        vr=np.linalg.norm(left[3:6])+ag*dt+vd+ob*np.linalg.norm(arm)
        m=(alpha+od*od)*(np.linalg.norm(r)+vr*dt)+2*od*vr+ag+ob*ob*np.linalg.norm(arm)+ad
        l,w=p[29:31];ends=lambda rho:[rho[2],l-rho[0],l+rho[0],w-rho[1],w+rho[1]]
        out.extend(np.minimum(ends(rl),ends(rr))-m*dt*dt/8-1e-10)
    return np.array(out)

def main():
    p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    names=[f'finite_{i}' for i in range(5)]+['empty_wait','omitted','manual','source_recovery','exhausted']
    episodes=[];times=[];solves=[];max_error=0.;samples=0;terminal_total=0;recover_total=0;zero_events=0;candidate_states=0
    for name in names:
        s=json.loads((a.cases/f'{name}_summary.json').read_text());rows=[json.loads(v) for v in (a.cases/f'{name}_trace.jsonl').read_text().splitlines()]
        assert not s['actual_touchdown'] and s['landing_success'] is None and s['actual_contact_inside'] is None and s['actual_contact_outside'] is None
        assert not s['runtime_qualified'] and s['real_H_s']==0 and not s['handover_gap_modeled']
        p=np.array(s['physical']);d=s['deck_config'];cfg={'motion':d[0],'origin_ned_m':d[1],'translation_velocity_ned_mps':d[2],'heave_roll_pitch_amplitude_frequency_phase':d[3:]}
        previous_state=None;previous_control=None;last_sequence=0;executed=commands=recover=0;pm=im=math.inf;task_rows=0;ended=False
        for row in rows:
            x=np.array(row['x_before']);old=np.array(row['previous']);now=row['time'];k=row['cycle']
            if previous_state is not None:max_error=max(max_error,close(x,previous_state),close(old,previous_control))
            if row['kind']=='TASK':
                assert not ended;assert k==task_rows and now==1000+.05*k;task_rows+=1
                assert row['elapsed_s']<=row['complete_wall_s']<=1;times.append(row['complete_wall_s'])
                packet=json.loads((a.cases/f'{name}_tick_{k}_source.json').read_text());points=np.array(packet['points'])
                assert packet['origin']==now and packet['sequence']==k+1 and points.shape==(201,19)
                assert np.array_equal(points[:,15:],np.full((201,4),.0001))
                if row['state_before']==1 and row['attempts']:assert len(row['attempts'])==1 and row['attempts'][0]['T']==1001
                if name.startswith('finite_') or name in ('manual','source_recovery','exhausted'):
                    if k==0:
                        assert len(row['attempts'])==2 and row['attempts'][0]['status'] in (2,3,4)
                        assert row['attempts'][1]['T']==1001 and row['attempts'][1]['status']==5
                        assert row['state']==0 and row['T']==1001
                    if k==1:
                        assert 1001 in row['offered'] and len(row['attempts'])==1
                        assert row['attempts'][0]['T']==1001 and row['attempts'][0]['status']==5
                        assert row['state']==1 and row['T']==1001
                    if 2<=k<20 and name not in ('manual','source_recovery') or name in ('manual','source_recovery') and 2<=k<4:
                        assert row['offered'][0]!=1001 and row['T']==1001
                for j,attempt in enumerate(row['attempts']):
                    req=json.loads((a.cases/f'{name}_tick_{k}_attempt_{j}_request.json').read_text())['request']
                    assert attempt['sequence']==req['request_sequence'] and attempt['sequence']>last_sequence;last_sequence=attempt['sequence']
                    assert req['request_time_s']==now and req['source_time_s']==packet['origin'] and req['fixed_terminal_time_s']==attempt['T']
                    assert req['epoch']==req['expected_epoch']==20260923 and req['known_synthetic'] and req['provenance']==packet['id']
                    assert np.array_equal(req['x0'],x) and np.array_equal(req['previous_control'],old) and np.array_equal(req['physical33'],p)
                    n=req['active_steps'];assert req['epoch_origin_s']+req['node_times_s'][n]==attempt['T']
                    for node in range(n+1):
                        wire=req['epoch_origin_s']+req['node_times_s'][node];ix=np.flatnonzero(points[:,0]==wire);assert len(ix)==1
                        v=points[ix[0]];dd=np.array(req['deck_nodes'][node]);assert np.array_equal(v[2:8],dd[:6]) and np.array_equal(v[8:12],dd[6:10])
                        max_error=max(max_error,close(v[12:15],point.rotate(dd[6:10])@dd[10:13]))
                    rp=a.cases/f'{name}_tick_{k}_attempt_{j}_result.json'
                    if rp.exists():
                        result=json.loads(rp.read_text());solves.append(result['elapsed_s']);assert result['elapsed_s']<=1
                        if row['command'] is None:assert result['candidate'] is None
                if row['command'] is not None:
                    assert row['state']==1 and row['mode']==2 and row['eligible'] and row['owner']==5 and row['owner_before'] in (4,5)
                    assert row['plant_kind']=='TERMINAL' and result['semantic']=='VALIDATED_CANDIDATE' and result['raw']==0 and result['kkt_max']<=1e-7
                    assert np.array_equal(row['command'],result['candidate']['u'][0]) and n==20-k
                    assert np.min(row['path_lower'])>0 and np.min(row['terminal_lower'])>0
                    y=x.copy()
                    for node,u in enumerate(result['candidate']['u']):
                        dt=req['node_times_s'][node+1]-req['node_times_s'][node];y=basis.exact(y,np.array(u),p,dt)
                        max_error=max(max_error,close(y,result['candidate']['z'][node+1][:10],1e-8));candidate_states+=1
                    commands+=1;terminal_total+=1
                elif row['plant_kind']=='NONE':
                    assert row['state'] in (2,3) and not row['eligible'] and row['x_after'] is None and 'applied' not in row
                    if name in ('empty_wait','omitted'):assert k==10 and row['state']==2
                    if name=='manual':assert k==4 and row['state']==3
                    if name=='source_recovery':assert k==4 and row['state']==2 and packet['tail_ood'] and row['generation']>row['generation_before']
                    if name=='exhausted':assert k==20 and row['state']==2 and not row['attempts']
                    ended=True;zero_events+=1;continue
                else:
                    assert row['plant_kind']=='INDEPENDENT_APPROACH_HOLD' and row['mode']==1 and not row['eligible']
                    assert np.array_equal(row['applied'],old)
            else:
                assert name=='source_recovery' and ended and row['kind']=='RECOVERY_CHECKPOINT'
                assert now==1000.22+.05*k and k==recover and row['mode']==1 and not row['eligible'] and row['command'] is None
                assert row['plant_kind']=='INDEPENDENT_RECOVERY_PD' and row['target_z']==-.35
                expected=np.r_[p[0]*(p[1]+4*(x[2]+.35)+3*x[5]),np.zeros(3)]
                max_error=max(max_error,close(expected,row['applied']));assert 0<=expected[0]<=30
                recover+=1;recover_total+=1
            u=np.array(row['applied']);y=x.copy();path_min=interval_min=math.inf
            for j in range(10):
                t=now-1000+.005*j;deck=point.synthetic_deck(cfg,t)
                path,_,_=point.nominal(np.r_[y,u,old,deck,p]);path_min=min(path_min,float(path.min()));samples+=1
                z=basis.rk4(y,u,p,.005);bounds=interval(y,z,u,p,cfg,t,.005);interval_min=min(interval_min,float(bounds.min()));y=z
            max_error=max(max_error,close(y,row['x_after']),close(basis.exact(x,u,p,.05),row['x_after']),close(path_min,row['path_min']),close(interval_min,row['interval_min']))
            assert path_min>=-1e-8 and interval_min>0
            pm=min(pm,path_min);im=min(im,interval_min);previous_state=y;previous_control=u;executed+=1
        assert executed==s['executed'] and commands==s['terminal_commands'] and recover==s['recovery_steps']
        if name.startswith('finite_') or name=='exhausted':assert executed==20 and commands==18 and recover==0
        elif name in ('empty_wait','omitted'):assert executed==10 and commands==0
        elif name=='manual':assert executed==4 and commands==2
        else:
            assert executed==24 and commands==2 and recover==20
            h=json.loads((a.cases/f'{name}_recovery_handshake.json').read_text());assert not h['handover_gap_modeled']
            assert h['failure_time']<h['request_time']<h['feedback_sample_time']<=h['feedback_receive_time']<h['ack_time']<h['motion_start']
            max_error=max(max_error,close(h['initial_checkpoint'],rows[4]['x_before']),close(h['initial_checkpoint'],rows[5]['x_before']))
            assert h['initial_checkpoint'][2]-s['actual_state'][2]>=.05
            events=h['owner_transitions'];assert all(events[i]['sequence']<events[i+1]['sequence'] for i in range(len(events)-1))
            assert all(t['epoch']==20260923 for t in events)
            requested=[t for t in events if t['time']==h['request_time'] and t['intent']==2 and t['accepted']]
            confirmed=[t for t in events if t['time']==h['feedback_receive_time'] and 'confirmed' in t['reason'] and t['mode']==1 and t['accepted']]
            ack=[t for t in events if t['time']==h['ack_time'] and t['to']==1 and 'acknowledged' in t['reason'] and t['accepted']]
            assert requested and confirmed and ack and requested[0]['sequence']<confirmed[0]['sequence']<ack[0]['sequence']
            assert not any(t['eligible'] for t in events if t['time']>=h['failure_time'] and t['to']==6)
        if name=='omitted':
            r=json.loads((a.cases/'omitted_missed_audit_request.json').read_text())['request'];v=json.loads((a.cases/'omitted_missed_audit_result.json').read_text())
            assert np.array_equal(r['x0'],rows[0]['x_before']) and np.array_equal(r['previous_control'],rows[0]['previous'])
            assert r['fixed_terminal_time_s']==1001 and r['request_time_s']==1000 and v['semantic']=='VALIDATED_CANDIDATE' and v['raw']==0
            assert s['missed_feasible_list_omission']==1 and rows[0]['offered']==[] and rows[0]['command'] is None
            cov=json.loads((a.cases/'omitted_missed_coverage.json').read_text());assert cov['status']==5 and np.min(cov['path_lower'])>0 and np.min(cov['terminal_lower'])>0
        else:assert s['missed_feasible_list_omission']==0
        x=np.array(s['actual_state']);max_error=max(max_error,close(x,previous_state))
        deck=point.synthetic_deck(cfg,s['last_time']-1000);path,term,data=point.nominal(np.r_[x,previous_control,previous_control,deck,p]);actual=s['actual'];pm=min(pm,float(path.min()))
        rho,bs,vel,arms,angle,angular,ep,h,mass,inverse=data
        max_error=max(max_error,close(path,actual['path']),close(term,actual['terminal']),close(pm,s['path_min']),close(im,s['interval_min']),
                      close(rho[:4,2],actual['gap']),close(vel[:4,2],actual['normal_speed']),close(np.linalg.norm(vel[:4,:2],axis=1),actual['tangential_speed']),
                      close(ep,actual['ep']),close(bs[4]-np.cross(deck[10:13],p[14:17]),actual['ev']),close(angle,np.linalg.norm(actual['eR'])),close(angular,np.linalg.norm(actual['ew'])))
        vn=vel[4,2];ap=(math.hypot(vn,p[32])-vn)/2;sep=(math.hypot(vn,p[32])+vn)/2
        max_error=max(max_error,close([(1+p[31])*mass*ap,.5*mass*ap*ap,sep+p[31]*ap],actual['smooth']),
                      close([(1+p[31])*mass*max(0,-vn),.5*mass*max(0,-vn)**2,max(0,vn)+p[31]*max(0,-vn)],actual['raw']))
        if name.startswith('finite_') or name=='exhausted':assert term.min()>=-1e-8 and np.min(actual['gap'])>0 and s['last_time']==1001
        episodes.append({'name':name,'executed':executed,'terminal_commands':commands,'recovery_steps':recover,'actual_path_min':pm,'numerical_geometry_interval_min_m':im,
                         'actual_terminal_min':float(term.min()),'actual_gap_m':actual['gap'],'touchdown_measured':False,'handover_gap_modeled':False,'missed_feasible_list_omission':s['missed_feasible_list_omission']})
    stats=lambda xs:{'count':len(xs),'mean':float(np.mean(xs)),'p95':float(np.percentile(xs,95)),'p99':float(np.percentile(xs,99)),'max':max(xs)}
    out={'pass':True,'scope':'OFFLINE_MULTI_OPPORTUNITY_FINITE_WAIT_PRECONTACT_AND_RECOVERY_CHECKPOINT','real_H_s':0,'runtime_qualified':False,'formal_qualified':False,'actual_touchdowns':0,
         'handover_gap_modeled':False,'actual_samples':samples,'terminal_commands':terminal_total,'recovery_commands':recover_total,'zero_advance_stop_events':zero_events,
         'candidate_state_checks':candidate_states,'max_independent_error':max_error,'complete_tick_s':stats(times),'complete_tick_50ms_misses':sum(t>.05 for t in times),'solve_s':stats(solves),'episodes':episodes}
    with a.output.open('x') as f:json.dump(out,f,indent=2);f.write('\n')
    print(json.dumps({k:v for k,v in out.items() if k!='episodes'}))
if __name__=='__main__':main()
