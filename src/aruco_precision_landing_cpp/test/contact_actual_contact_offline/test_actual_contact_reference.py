"""独立重算实际cache身份、13维连续物理、首触/反弹/驻留和完整周期；不调用被测程序。"""
import argparse,collections,csv,hashlib,importlib.util,json,math
from pathlib import Path
import numpy as np

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m

def records(p):
    with p.open()as f:
        for line in f:yield json.loads(line)

def close(a,b,budget=1e-10):
    a=np.asarray(a,float);b=np.asarray(b,float);assert a.shape==b.shape and np.isfinite(a).all()and np.isfinite(b).all()
    e=float(np.max(np.abs(a-b)));assert e<=budget,(e,budget);return e

def governed(previous,requested,dt):
    a=np.asarray(previous,float);v=np.asarray(requested,float);assert 0<dt<=.05
    delta=np.array([3.,.15,.15,.15])*(dt/.05)
    v=np.clip(v,np.maximum([0.,-1.5,-1.5,-1.5],a-delta),np.minimum([30.,1.5,1.5,1.5],a+delta))
    for j in range(4):
        if abs(v[j]-a[j])>delta[j]:v[j]=np.nextafter(v[j],a[j])
    assert np.all(np.abs(v-a)<=delta)
    return v

def statistics(values):
    a=np.asarray(values,float)*1000
    return dict(count=len(a),mean_ms=float(a.mean())if len(a)else None,p95_ms=float(np.quantile(a,.95))if len(a)else None,p99_ms=float(np.quantile(a,.99))if len(a)else None,max_ms=float(a.max())if len(a)else None,miss_50ms=int(np.sum(a>50)))

def sampled_original_window_accepted(capture,first,settled):
    """独立零时间误差原窗采样规则；不代表连续驻留或完整着陆资格。"""
    return bool(capture is not None and all(math.isfinite(t) and t>=0 for t in [capture,first,settled]) and first==capture and settled>=first)

def measured_geometry_near_contact(feet,speeds,half_x,half_y):
    """独立测量几何门；非法返回None，不得作为预载触发或接触确认。"""
    p=np.asarray(feet,float);v=np.asarray(speeds,float)
    if p.shape!=(4,3)or v.shape!=(4,3)or not np.isfinite(p).all()or not np.isfinite(v).all():return None
    if not math.isfinite(half_x)or not math.isfinite(half_y)or half_x<=0 or half_y<=0:return None
    return bool(np.all(p[:,2]>=0)&np.all(p[:,2]<=.002)&np.all(v[:,2]<=0)&np.all(abs(p[:,0])<=half_x)&np.all(abs(p[:,1])<=half_y))

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--case',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();assert not a.output.exists()
    ref=module('original_independent_postcapture',Path(__file__).resolve().parents[1]/'contact_postcapture_offline/test_postcapture_reference.py')
    name='method_3_scene_0';data=json.loads((a.case/(name+'_contact_input.json')).read_text());summary=json.loads((a.case/(name+'_contact_summary.json')).read_text());common=json.loads((a.case/(name+'_summary.json')).read_text())
    restore=json.loads((a.case/'restore_receipt.json').read_text());assert restore['all_files_actually_written_fsynced_reread']and restore['full_dataset_simultaneously_restored']
    p=np.array(data['physical']);c=np.array(data['contact']);motion=data['motion'];origin=data['time_origin'];x=np.array(data['initial']);initial=x.copy()
    assert data['macro_dt']==.001 and data['continuation_s']==1 and data['force_bias_n']==.1
    frequency=data['normal_frequency_radps']
    policy=data['continuation_policy'];assert policy in ['STATIC_NORMAL_FEEDBACK','GEOMETRIC_PRELOAD_CONTINUATION','NORMAL_REACHABLE_SLEW_MPC']
    normal_audit=None;pending_normal=None
    if policy=='NORMAL_REACHABLE_SLEW_MPC':
        assert frequency is None and data['normal_target_rule']=='FIRST_EXPLICIT_SLEW_WITNESS_IN_FROZEN_WINDOW'and data['normal_terminal_velocity_mps']==-.005
        normal_ref=module('independent_normal_slew',Path(__file__).resolve().parents[1]/'contact_normal_slew_mpc_offline/normal_slew_reference.py')
        normal_audit=normal_ref.Auditor(p,summary['capture_Tc'],ref.rotation,governed)
    else:assert math.isfinite(frequency)and frequency>0
    preload_latched=False;preload_trigger=None
    assert data['epoch']>0 and data['landing_success']is None and summary['landing_success']is None
    cache=np.array(data['initial_control']);old=np.array(data['initial_previous']);cache_time=data['initial_cache_time'];adoption=data['initial_adoption'];physical_time=origin;stages={};stage=0;producer='';position=None;plan=None;api=[];adopted=collections.Counter();ack=None;feedback=None;measurements={}
    for e in records(a.case/(name+'_events.jsonl')):
        kind=e['kind']
        if kind=='PLAN':plan=e
        elif kind=='POSITION_ACTUATOR_CONTROL':
            assert e['confirmed'];close(e['previous'],cache,0.);close(governed(cache,e['requested'],e['hold_s']),e['governed'],0.);position=e
        elif kind=='NORMAL_SLEW_REQUEST':
            assert normal_audit is not None and pending_normal is None;pending_normal=e
        elif kind=='POSTCAPTURE_FEEDBACK_CONTROL':
            assert e['confirmed']and abs(e['source_time']-e['time'])<1e-10;close(e['previous'],cache,0.)
            source=json.loads((a.case/('common_scene_0_tick_'+str(e['source_sequence']-1)+'.json')).read_text());point=source['points'][e['source_point']]
            assert source['origin']==e['source_origin'];close(point[0],e['source_time'],1e-10);close(point[2:5],e['deck_p'],0.);close(point[5:8],e['deck_v'],0.);close(point[8:12],e['deck_q'],0.)
            d=ref.rotation(np.array(e['deck_q']));close(d.T@point[12:15],e['deck_omega'],1e-12);assert not np.any(e['deck_v'])and not np.any(e['deck_omega']);close(d[:,2],[0,0,-1],0.)
            measured=np.array(e['measured']);r=ref.rotation(measured[6:10]);arm=p[11:14]-p[8:11]
            rho=d.T@(measured[:3]+r@arm-e['deck_p']);velocity=d.T@(measured[3:6]+r@np.cross(measured[10:],arm)-e['deck_v'])
            alignment=d[:,2]@r[:,2];assert alignment<-.5
            if normal_audit is not None:
                assert pending_normal is not None;normal_audit.verify(pending_normal,e);pending_normal=None
            else:
                thrust=p[0]*(p[1]*d[2,2]+frequency*frequency*rho[2]+2*frequency*velocity[2]+.1/p[0])/alignment;assert thrust>0
                if policy=='GEOMETRIC_PRELOAD_CONTINUATION':
                    arms=p[17:29].reshape(4,3)-p[8:11]
                    feet=np.array([d.T@(measured[:3]+r@arm-e['deck_p'])for arm in arms])
                    speeds=np.array([d.T@(measured[3:6]+r@np.cross(measured[10:],arm)-e['deck_v'])for arm in arms])
                    assert np.isfinite(feet).all()and np.isfinite(speeds).all()
                    near=measured_geometry_near_contact(feet,speeds,p[29],p[30]);assert near is not None
                    if not preload_latched and near:preload_trigger=e['time']
                    preload_latched=preload_latched or near;assert bool(e['preload_latched'])==preload_latched
                    if preload_latched:thrust=(p[0]*p[1]*d[2,2]+.1)/alignment
                    assert math.isfinite(thrust)and thrust>0
                close([thrust,0,0,0],e['requested'],2e-10);close(governed(cache,e['requested'],e['hold_s']),e['governed'],0.)
            measurements[e['time']]=measured;feedback=e
        elif kind=='ADOPT':
            close(e['previous'],cache,0.);assert e['sequence']==adoption+1 and abs(e['time']-physical_time)<1e-10
            if e['producer']=='TERMINAL':assert plan is not None;close(e['u'],plan['new_command'],0.)
            elif e['producer']=='NATIVE_POSITION':assert position is not None and position['time']==e['time'];close(e['u'],position['governed'],0.)
            elif e['producer']=='POSTCAPTURE_FORCE_BIAS':
                assert ack is not None;hold=.03 if adopted[e['producer']]==0 else .05;close(e['u'],governed(cache,[p[0]*p[1]-.1,0,0,0],hold),0.)
            elif e['producer']=='POSTCAPTURE_NORMAL_FEEDBACK':
                assert ack is not None and feedback is not None and feedback['time']==e['time'];close(e['u'],feedback['governed'],0.)
            else:raise AssertionError(e['producer'])
            old=cache.copy();cache=np.array(e['u']);adoption=e['sequence'];cache_time=e['time'];producer=e['producer'];adopted[producer]+=1
        elif kind=='ACTUAL_HOLD_BEGIN':
            assert e['stage']==stage+1 and abs(e['time']-physical_time)<1e-10 and e['end']>=e['time'];stage+=1
            assert e['adoption']==adoption and e['cache_time']==cache_time;close(e['u'],cache,0.);close(e['previous'],old,0.)
            stages[stage]=dict(a=e['time'],b=e['end'],u=cache.copy(),old=old.copy(),adoption=adoption,cache_time=cache_time,producer=producer)
        elif kind=='ACTUAL_HOLD_END':
            assert e['stage']==stage and e['adoption']==adoption and abs(e['time']-stages[stage]['b'])<1e-10
            physical_time=e['time'];old=cache.copy()
        elif kind=='POSTCAPTURE_POSITION_ACK':
            assert ack is None and e['capture_Tc']==summary['capture_Tc'] and e['fixed_end']==e['capture_Tc']+1 and abs(e['time']-e['capture_Tc']-.020)<1e-10;ack=e
        elif kind=='CONTROL_PERIOD':api.append(e)
    assert pending_normal is None
    assert ack is not None and adopted['TERMINAL']==common['terminal_commands']>0 and (adopted['POSTCAPTURE_FORCE_BIAS']+adopted['POSTCAPTURE_NORMAL_FEEDBACK'])==summary['continuation_commands']>0
    assert abs(physical_time-summary['end_time'])<1e-10 and summary['end_time']==summary['capture_Tc']+1
    maxima=dict(state=0.,force=0.,algebra=0.,integral=0.,event=0.,energy=0.,linear=0.,angular=0.,local_ratio=0.)
    cumulative=np.zeros(13);jump=np.zeros(3);work=0.;first=-1.;contacted=False;dwell=0.;settled=-1.;rebound=False;n=post_count=path_negative=terminal_negative=0;minimum_gap=math.inf;time=origin
    dwell_points=[(0.,False)]
    def checkpoint(t,state):
        e=ref.evaluate(state,u,old,p,c,motion,t,True);dwell_points.append((t,ref.quiet_sample(e,True,p)))
    initial_energy=ref.evaluate(x,np.array(data['initial_control']),np.array(data['initial_previous']),p,c,motion,0.,False,False)['energy']
    for row in records(a.case/(name+'_contact_steps.jsonl')):
        point_count=len(dwell_points)
        assert row['ok']and not row['failure'];assert abs(row['a']-time)<1e-10 and row['b']>row['a'];dt=row['b']-row['a'];assert dt<=.001+1e-12
        h=stages[row['hold_stage']];assert h['a']-1e-10<=row['a']<row['b']<=h['b']+1e-10
        for key in ['adoption','cache_time','producer']:assert row[key]==h[key]
        u=np.array(row['u']);old=np.array(row['old']);close(u,h['u'],0.);close(old,h['old'],0.);assert row['cache_time']<=row['a']and row['pre_contacted']==contacted
        maxima['state']=max(maxima['state'],close(row['before_rate_adoption'],x,2e-9));j=np.zeros(3);w=0.
        if row['a']in measurements:maxima['state']=max(maxima['state'],close(measurements.pop(row['a']),x,2e-9))
        if not contacted:
            j=ref.rotation(x[6:10])@ref.inertia(p)@(u[1:]-x[10:]);w=.5*(u[1:]@ref.inertia(p)@u[1:]-x[10:]@ref.inertia(p)@x[10:]);x[10:]=u[1:]
        close(j,row['ideal_jump_impulse'],1e-10);close(w,row['ideal_jump_work'],1e-10);jump+=j;work+=w;maxima['state']=max(maxima['state'],close(x,row['x'],2e-9));t=row['a']-origin
        if row['first']:
            assert not contacted;tau,event=ref.first_event(x,u,old,p,c,motion,t,dt);assert tau is not None
            maxima['event']=max(maxima['event'],close(t+tau,row['event_time'],1e-10));maxima['state']=max(maxima['state'],close(event,row['event_x'],2e-9));close(tau,row['pre_dt'],1e-10)
            ev=ref.evaluate(event,u,old,p,c,motion,t+tau,True);foot=int(np.argmin(ev['rho'][:,2]));assert foot==row['event_foot']and abs(ev['rho'][foot,2])<1e-10 and ev['vrel'][foot,2]<0
            delta=ref.pre_integral(x,event,u,old,p,c,motion,t,tau);y,after,elapsed=ref.recorded_post(event,u,old,p,c,motion,t+tau,row['post_dt'],maxima,checkpoint);close(elapsed,dt-tau,1e-10);delta+=after;first=origin+t+tau;contacted=True
        elif contacted:
            y,delta,elapsed=ref.recorded_post(x,u,old,p,c,motion,t,row['post_dt'],maxima,checkpoint);close(elapsed,dt,1e-12)
        else:
            assert not row['post_dt'];y=ref.free_step(x,u,p,dt);delta=ref.pre_integral(x,y,u,old,p,c,motion,t,dt);close(row['pre_dt'],dt,1e-12)
            for fraction in [.25,.5,.75,1.]:
                q=ref.free_step(x,u,p,dt*fraction);assert ref.evaluate(q,u,old,p,c,motion,t+dt*fraction,False,False)['rho'][:,2].min()>0
        assert bool(row['next_contacted'])==contacted;maxima['state']=max(maxima['state'],close(y,row['next'],2e-9));maxima['integral']=max(maxima['integral'],close(delta,row['integral'],2e-8));cumulative+=delta
        e=ref.evaluate(y,u,old,p,c,motion,row['b']-origin,contacted)
        for key,value in e.items():
            err=close(value,row['eval'][key],2e-6);target='force'if key in ['forces','fn']else'algebra';maxima[target]=max(maxima[target],err)
        assert e['fn'].min()>=0 and e['power'][12]>=-1e-10
        for f in range(4):
            normal=ref.deck(motion,row['b']-origin)[2][:,2];tangent=e['forces'][f]-normal*e['fn'][f];assert np.linalg.norm(tangent)<=c[2]*e['fn'][f]+1e-12
            assert tangent@(ref.deck(motion,row['b']-origin)[2]@np.r_[e['vrel'][f,:2],0.])<=1e-12
        maxima['energy']=max(maxima['energy'],abs(e['energy']-initial_energy-cumulative[10]-cumulative[11]+cumulative[12]-work))
        maxima['linear']=max(maxima['linear'],float(np.max(np.abs(p[0]*(y[3:6]-initial[3:6])-cumulative[4:7]))))
        maxima['angular']=max(maxima['angular'],float(np.max(np.abs(ref.rotation(y[6:10])@ref.inertia(p)@y[10:]-ref.rotation(initial[6:10])@ref.inertia(p)@initial[10:]-cumulative[7:10]-jump))))
        quiet=ref.quiet_sample(e,contacted,p);assert quiet is not None
        if len(dwell_points)==point_count:dwell_points.append((row['b']-origin,quiet))
        assert 0<=row['pre_dt']<=dt
        assert not row['first'] or row['next_contacted']
        assert row['first'] or row['pre_dt']==(0. if row['next_contacted'] else dt)
        contact_seconds=dt-row['pre_dt']
        dwell=dwell+contact_seconds if quiet else 0.
        if settled<0 and dwell>=.10-1e-12:settled=row['b']
        rebound|=contacted and e['fn'].sum()==0 and e['rho'][:,2].min()>1e-7 and e['vrel'][:,2].max()>0
        post_count+=int(contacted);minimum_gap=min(minimum_gap,float(e['rho'][:,2].min()));path_negative+=int(e['path'].min()<0);terminal_negative+=int(e['terminal'].min()<0);x=y;time=row['b'];n+=1
        if n%1000==0:print('INDEPENDENT_ACTUAL_STEPS',n,flush=True)
    assert not measurements
    close(x,summary['final'],2e-9);close(cumulative,summary['integral'],2e-8);close(jump,summary['ideal_jump_impulse'],1e-10);close(work,summary['ideal_jump_work'],1e-10)
    assert n==summary['actual_steps']and abs(first-summary['first_contact'])<=1e-10 and bool(summary['rebound'])==bool(rebound)and bool(summary['settled'])==(settled>=0)
    assert abs(settled-summary['settled_at'])<=1e-10 and bool(summary['original_window_inside'])==(first==summary['capture_Tc'])
    assert maxima['energy']<=.001 and maxima['linear']<=2e-9 and maxima['angular']<=2e-5 and maxima['local_ratio']<=1.
    periods=list(csv.DictReader((a.case/(name+'_contact_cycle_timing.csv')).open()));assert len(periods)==len(api)
    timing={}
    for i,(row,event)in enumerate(zip(periods,api)):
        assert int(row['cycle'])==i and float(row['now'])==event['time']and float(row['whole_s'])>=event['elapsed']
    for label,predicate in [('all',lambda r:True),('pre_continuation',lambda r:r['continuation']=='0'),('continuation',lambda r:r['continuation']=='1'),('postcontact',lambda r:r['contacted']=='1')]:
        indices=[i for i,r in enumerate(periods)if predicate(r)];timing[label]=dict(controller_API=statistics([api[i]['elapsed']for i in indices]),through_actual_plant=statistics([float(periods[i]['whole_s'])for i in indices]))
    exclusion=ref.verify_dwell_points(a.case/(name+'_dwell_points.csv'),dwell_points,0.,summary['end_time']-origin,summary)
    accepted=sampled_original_window_accepted(summary['capture_Tc'],first,settled)
    assert accepted==bool(summary['sampled_contact_acceptance']) and not summary['continuous_dwell_qualified']
    result=dict(pass_=True,mathematical_replay_pass=True,contact_acceptance=accepted,sampled_contact_acceptance=accepted,continuous_dwell_qualified=False,scope='Same known-synthetic static/FULL actual mission; independent full-restored mathematical replay, not unseen controller or runtime qualification',actual_steps=n,postcontact_steps=post_count,first_contact=first,rebound=bool(rebound),settled=settled>=0,settled_at=settled,minimum_foot_gap_m=minimum_gap,raw_path_negative_steps=path_negative,raw_terminal_negative_steps=terminal_negative,adopted_commands=dict(adopted),maxima=maxima,timing=timing,landing_success=None,original_window_inside=bool(first==summary['capture_Tc']),GOAL='ACTIVE',independent_math_sha256=hashlib.sha256(Path(ref.__file__).read_bytes()).hexdigest(),reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    result['continuous_dwell_exclusion']=exclusion
    if normal_audit is not None:result['normal_slew_independent']=normal_audit.summary()
    result.update(continuation_policy=policy,normal_frequency_radps=frequency,preload_trigger_time=preload_trigger,preload_latched=preload_latched)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
if __name__=='__main__':main()
