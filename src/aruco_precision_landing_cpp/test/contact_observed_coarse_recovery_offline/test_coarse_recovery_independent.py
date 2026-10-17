"""Replay development source, original envelopes, adopted controls and actual states without C++ calls."""
import argparse,csv,hashlib,importlib.util,json,math,copy
from pathlib import Path
import numpy as np
import yaml

def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def records(path):
    with path.open() as f:
        for line in f:yield json.loads(line)
def close(a,b,tolerance=1e-10):
    a=np.asarray(a,float);b=np.asarray(b,float);assert a.shape==b.shape and np.isfinite(a).all() and np.isfinite(b).all();error=float(np.abs(a-b).max());assert error<=tolerance,(error,tolerance);return error
def projected(old,requested):
    low=np.array([0.,-1.5,-1.5,-1.5]);high=np.array([30.,1.5,1.5,1.5]);delta=np.array([3.,.15,.15,.15]);radius=np.array([.001,.0001,.0001,.0001]);reserve=1e-6*np.array([30.,1.5,1.5,1.5])
    return np.clip(requested,np.maximum(low+radius+reserve,old-delta+2*radius+reserve),np.minimum(high-radius-reserve,old+delta-2*radius-reserve))
def statistics(v):
    a=np.array(v);return {'count':len(v),'mean_ms':float(a.mean()*1000),'p95_ms':float(np.quantile(a,.95)*1000),'p99_ms':float(np.quantile(a,.99)*1000),'max_ms':float(a.max()*1000),'miss_50ms':int(np.sum(a>.05))}


def coarse_reference(a,events,metrics,packets,selected,point):
    """Independent ECEF conversion, causal GNSS intake, mode and native-target equations."""
    cfg=next(iter(yaml.safe_load((Path(__file__).resolve().parents[2]/'config/px4_aruco_landing.yaml').read_text()).values()))['ros__parameters']
    sensor=next(iter(yaml.safe_load((Path(__file__).resolve().parents[3]/'moving_deck_sim/config/gnss_noisy.yaml').read_text()).values()))['ros__parameters']
    def ecef(lat,lon,h):
        lat,lon=np.deg2rad([lat,lon]);e2=(1/298.257223563)*(2-1/298.257223563);n=6378137/math.sqrt(1-e2*math.sin(lat)**2)
        return np.array([(n+h)*math.cos(lat)*math.cos(lon),(n+h)*math.cos(lat)*math.sin(lon),(n*(1-e2)+h)*math.sin(lat)])
    lat,lon=np.deg2rad([sensor['world_origin.latitude_deg'],sensor['world_origin.longitude_deg']]);rotation=np.array([[-math.sin(lon),math.cos(lon),0],[-math.sin(lat)*math.cos(lon),-math.sin(lat)*math.sin(lon),math.cos(lat)],[math.cos(lat)*math.cos(lon),math.cos(lat)*math.sin(lon),math.sin(lat)]])
    origin=ecef(sensor['world_origin.latitude_deg'],sensor['world_origin.longitude_deg'],sensor['world_origin.elevation_m'])
    raw=[]
    for row in csv.DictReader(a.gnss.open()):
        if int(row['scene'])!=a.scene:continue
        enu=rotation@(ecef(*[float(row[k])for k in ['latitude_deg','longitude_deg','altitude_m']])-origin)
        raw.append(dict(sample=float(row['sample_s']),release=float(row['release_s']),p=enu[[1,0,2]]*[1,1,-1],v=np.array([float(row[k])for k in ['vn','ve','vu']])*[1,1,-1]))
    assert len(raw)==150
    ages={};last=None;current_mean={}
    for row in csv.DictReader((a.export/'coarse.csv').open()):
        if row['episode']!=selected[a.scene]['episode']:continue
        tick=int(row['tick'])
        if tick in ages:continue
        now=float(row['origin_time_s']);status=int(row['update_status'])
        if 0<=status<=2:last=now
        ages[tick]=float(row['observation_age_s'])if row['valid']=='1'else None if last is None else now-last
        if row['valid']=='1':current_mean[tick]=np.array([float(row[k])for k in ['px','py','pz','vx','vy','vz']])
    records_coarse=list(records(a.actual/f'scene_{a.scene}_coarse.jsonl'));assert len(records_coarse)==len(events)
    cursor=accepted=rejected=entries=reentries=0;last_g=None;stable=None;mode=0;handover=None;zref=ceiling=0.;last_target=np.zeros(3);last_input=np.zeros(2);had_visual=False;certificate_end=None;targets={};maximum_geo=0.;prior_native_target=None
    native_by_tick={}
    for nr in csv.DictReader((a.actual/f'scene_{a.scene}_native.csv').open()):native_by_tick.setdefault(int(nr['step']),[]).append(nr)
    for event,c in zip(events,records_coarse):
        tick=event['tick'];now=event['now'];assert c['tick']==tick and c['now']==now
        while cursor<len(raw)and raw[cursor]['release']<=now:
            row=raw[cursor];cursor+=1
            stale=last_g is not None and row['release']-last_g['release']>cfg['gnss_fix_timeout_s']
            if now-row['sample']>cfg['gnss_fix_timeout_s']or(last_g is not None and not stale and np.linalg.norm(row['p'][:2]-last_g['p'][:2])>cfg['max_gnss_jump_m']):rejected+=1;continue
            if last_g is None or stale:stable=row['release']
            last_g=row;accepted+=1
        fresh_g=last_g is not None and 0<=now-last_g['sample']<=cfg['gnss_fix_timeout_s']and 0<=now-last_g['release']<=cfg['gnss_fix_timeout_s']
        ready=fresh_g and now-stable>=cfg['gnss_stable_duration_s']
        assert(c['consumed'],c['accepted'],c['rejected'])==(cursor,accepted,rejected)
        assert c['gnss_ready']==bool(ready)
        if fresh_g:
            maximum_geo=max(maximum_geo,close(c['gnss'],np.r_[last_g['p'],last_g['v']],1e-8));assert c['last_sample']==last_g['sample']and c['last_release']==last_g['release']
        else:assert c['gnss']is None
        x=np.array(event['x']);physical=np.array(metrics['physical33']);body=x[:3]-point.rotate(x[6:])@physical[8:11]
        source_ok=packets[selected[a.scene]['episode'],tick]['accepted']=='1';cache_ok=certificate_end is not None and event['end']<=certificate_end;released=False
        def enter():
            nonlocal mode,zref,ceiling,handover,entries
            mode=1;zref=body[2];ceiling=min(zref,-cfg['rendezvous_altitude_m']);handover=None;entries+=1
        if mode==0 and had_visual and not source_ok and(not cache_ok or ages[tick]is not None and ages[tick]>cfg['visual_loss_short_timeout_s']):enter()
        if mode in(1,2):
            if not ready:mode=3
            elif not source_ok or np.linalg.norm(current_mean[tick][:2]-last_g['p'][:2])>cfg['handover_max_horizontal_difference_m']:mode=1;handover=None
            else:
                if mode==1:mode=2;handover=now
                if now-handover>=cfg['visual_handover_duration_s']and abs(body[2]-ceiling)<=cfg['search_z_threshold']and np.linalg.norm(body[:2]-current_mean[tick][:2])<=cfg['landing_window.enter_horizontal_error_m']:mode=0;released=True;reentries+=1
        visual_adopted=event['adopted']and event['kind']=='QUALIFIED_APPROACH'
        if not visual_adopted and had_visual and mode==0 and not cache_ok:enter()
        if mode in(1,2):
            assert ready and event['kind']in('COARSE_RECOVERY','VISUAL_REACQUIRE')and event['adopted']
            desired=last_g['p'][:2];velocity=last_g['v'][:2]
            if mode==2:
                alpha=np.clip((now-handover)/cfg['visual_handover_duration_s'],0,1);desired=(1-alpha)*desired+alpha*current_mean[tick][:2];velocity=(1-alpha)*velocity+alpha*current_mean[tick][3:5]
            before=np.array(c['previous_target']);last_input=before.copy()
            if prior_native_target is not None:assert np.array_equal(np.float32(before),np.float32(prior_native_target))
            delta=desired-before;length=np.linalg.norm(delta);cap=min(cfg['max_target_step_m'],cfg['max_rendezvous_speed_mps']*.05);xy=desired if length<=cap else before+delta*(cap/length)
            previous_z=zref;zref=max(ceiling,zref-.05*cfg['descent.recovery_rate_mps']);last_target=np.float32(np.r_[xy,zref]).astype(float)
            assert np.array_equal(np.float32(last_target),np.float32(c['target']));targets[tick]=np.float32(np.r_[last_target,velocity,(zref-previous_z)/.05,0.,0.,0.,0.,0.]).astype(float)
            certificate_end=None
        elif mode==0 and visual_adopted:
            assert source_ok;certificate_end=event['expiry'];had_visual=True
        elif mode==3:assert not event['advance']and event['stop']=='COARSE_GNSS_UNAVAILABLE'
        if event['adopted']:prior_native_target=np.array([float(native_by_tick[tick][-1][k])for k in ['spx','spy']])
        assert c['mode']==mode and(c['entries'],c['reentries'])==(entries,reentries)and bool(c['released_visual'])==released
        close(np.float32(c['target']),last_target,1e-10);close(c['previous_target'],last_input,1e-10);close([c['z_reference'],c['ceiling_z']],[zref,ceiling],1e-10)
    assert metrics['coarse_entries']==entries and metrics['visual_reentries']==reentries
    return targets,dict(pass_=True,entries=entries,reentries=reentries,coarse_commands=len(targets),maximum_independent_geodetic_difference=maximum_geo,measurement_rows=150,qualified_GNSS_terminal_forecasts=0)

def main():
    p=argparse.ArgumentParser();p.add_argument('--gnss',type=Path,required=True);p.add_argument('--scene',type=int,choices=range(5),required=True);p.add_argument('--native-config',type=Path,required=True);p.add_argument('--export',type=Path,required=True);p.add_argument('--actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
    tests=Path(__file__).resolve().parents[1];roll=module('observed_approach_rollout',tests/'contact_rollout_offline/test_contact_rollout_reference.py');point=roll.point
    vertical=module('observed_approach_vertical',tests/'contact_baseline_vertical_offline/test_vertical_task_reference.py')
    native=module('observed_approach_native',tests/'contact_native_offline/test_native_float_reference.py')
    params=json.loads(a.native_config.read_text())['parameters']
    selected=list(csv.DictReader((a.export/'selected.csv').open()));packets={(r['episode'],int(r['tick'])):r for r in csv.DictReader((a.export/'packets.csv').open())};dense={}
    for r in csv.DictReader((a.export/'dense.csv').open()):
        if r['episode']!=selected[a.scene]['episode']:continue
        dense.setdefault((r['episode'],int(r['tick'])),[]).append(r)
    means=margins=steps_count=cells_count=attempt_count=invalid_count=full_negative=0;timing=[];by_scene=[];maximum_plant=maximum_metric=maximum_native=0.;certificate_h0=0
    for scene in [a.scene]:
        print('independent scene',scene,flush=True)
        events=list(records(a.actual/f'scene_{scene}_events.jsonl'));metrics=json.loads((a.actual/f'scene_{scene}_metrics.json').read_text());attempts={};plans={}
        assert len(events)==metrics['periods'] and metrics['landing_success'] is None and metrics['terminal_commands']==0
        coarse_targets,coarse_report=coarse_reference(a,events,metrics,packets,selected,point)
        for attempt in records(a.actual/f'scene_{scene}_attempts.jsonl'):
            tick=attempt['tick'];assert tick not in attempts;attempts[tick]=attempt;attempt_count+=1;key=selected[scene]['episode'],tick;assert attempt['episode']==key[0] and packets[key]['accepted']=='1';source=dense[key];assert len(source)==201
            row=np.array(attempt['input90']);assert np.array_equal(row[70:74],[.0001]*4) and np.array_equal(row[78:81],[.001,.001,.0001]);assert np.array_equal(row[82:],[5.,20.,3.,4.,2.,5.,3.,1.])
            close(projected(row[14:18],np.array(attempt['native'])),attempt['projected'],1e-12);assert np.array_equal(row[10:14],attempt['projected'])
            nodes=[];points=[];tau=[]
            for r in source:
                t=float(r['tau_s']);tau.append(t);m=np.array([float(r[k]) for k in ('px','py','pz','vx','vy','vz','qw','qx','qy','qz')]);w=np.array([float(r[k]) for k in ('wx','wy','wz')]);nodes.append(np.r_[m,point.rotate(m[6:]).T@w,np.zeros(6)]);points.append(np.r_[t,m[:6],[float(r[k]) for k in ('ax','ay','az')],m[6:],w,[float(r[k]) for k in ('alphax','alphay','alphaz')],[float(r[k]) for k in ('position_m','velocity_mps','orientation_rad','angular_velocity_radps')],15])
            now=attempt['now'];packet=roll.basis.case(row,nodes=nodes,index=0,origin=now,tau=tau);packet['points']=points;packet['motion']=[2,5,3,1]
            mapped=roll.basis.expected(dict(packet,use=[0,now,now,now,now,0.,0.],row=row));close(mapped,row,1e-12)
            request={'packet':packet,'initial':roll.coverage.use(0,now,now,row),'points':[(now+t,k) for k,t in enumerate(tau)],'holds':[[now+tau[-1],*attempt['projected'],.001,.0001]],'terminal_begin':now+tau[-1]}
            full=attempt['full']
            if not full['valid']:
                assert full['payload'] is None and attempt['prefix_cells']==0;invalid_count+=1;continue
            def verify(request,result,label):
                payload=result['payload'];n=len(payload[2]);flat=np.r_[0,1,result['path_feasible'],result['terminal_feasible'],0,0,n,payload[0],payload[1],np.array(payload[2]).ravel()]
                plan,blocks=roll.compare(request,flat,(scene,tick,label));return plan,blocks
            plan,blocks=verify(request,full,'full');cells_count+=len(blocks)
            first=next((k for k,v in enumerate(blocks) if not roll.coverage.resolution(v[:39])),len(blocks));prefix=10*(first//10);assert prefix==attempt['prefix_cells']
            full_negative+=not bool(full['path_feasible'])
            if prefix:
                shorter=copy.deepcopy(request);shorter['points']=shorter['points'][:prefix+1];shorter['holds'][0][0]=shorter['points'][-1][0];shorter['terminal_begin']=shorter['points'][-1][0]
                chosen,chosen_blocks=verify(shorter,attempt['selected'],'selected');assert attempt['selected']['path_feasible'];plans[tick]=chosen
        x=np.array(metrics['initial']);assert np.array_equal(x[:6],[.04,-.025,-5.,0.,0.,0.]);old=np.array([14.715,0.,0.,0.]);cache=old.copy();adoption=1;previous_end=1000.;certificate=None;had_qualified=False;native_integral=np.zeros(3,dtype=np.float32)
        native_rows={}
        for r in csv.DictReader((a.actual/f'scene_{scene}_native.csv').open()):native_rows.setdefault(int(r['step']),[]).append(r)
        actual_rows=iter(records(a.actual/f'scene_{scene}_steps.jsonl'));step=next(actual_rows,None);negative_path=negative_terminal=0;scene_steps=0;bootstrap=adopted=cached=0
        for tick,event in enumerate(events):
            assert event['tick']==tick;assert abs(event['now']-previous_end)<=1e-10;key=selected[scene]['episode'],tick;assert bool(event['source_accepted'])==(packets[key]['accepted']=='1');close(event['x'],x)
            timing.append(event['elapsed_s']);assert not event['advance'] or event['elapsed_s']<=.05
            trials=[]
            for index,nr in enumerate(native_rows.get(tick,[])):
                trial=native_integral.copy();got=native.controller(nr,trial,params);expected=[native.vec(nr,n)for n in('ovx ovy ovz','oax oay oaz','tx ty tz','dqw dqx dqy dqz','wx wy wz')]+[float(nr['T']),float(nr['body_tz'])]
                err=max(float(np.max(np.abs(np.asarray(v)-w)))for v,w in zip(got,expected));maximum_native=max(maximum_native,err);assert err<=5e-5
                trials.append(trial);raw=np.array([float(nr[k])for k in('T','wx','wy','wz')])
                physical=np.array(metrics['physical33']);rot=point.rotate(x[6:]);offset=-physical[8:11];bp=x[:3]+rot@offset;bv=x[3:6]+rot@np.cross(cache[1:],offset);ba=np.array([0,0,physical[1]])-cache[0]/physical[0]*rot[:,2]+rot@np.cross(cache[1:],np.cross(cache[1:],offset))
                for fields,value in[('px py pz',bp),('vx vy vz',bv),('ax ay az',ba),('qw qx qy qz',x[6:])]:close([float(nr[k])for k in fields.split()],value)
                if tick in attempts and index==0:close(raw,attempts[tick]['native'],1e-12)
                else:
                    assert tick in coarse_targets
                    close([float(nr[k])for k in('spx','spy','spz','svx','svy','svz','sax','say','saz','yaw','yawspeed')],coarse_targets[tick],1e-10)
                if event['adopted']and index==len(native_rows[tick])-1:close(projected(cache,raw),event['u'],1e-12)
            if event['adopted']:
                assert event['advance']and trials;old=cache.copy();cache=np.array(event['u']);adoption+=1;native_integral=trials[-1]
                if event['kind']=='QUALIFIED_APPROACH':
                    assert tick in plans;certificate=plans[tick];assert event['certificate_tick']==tick and event['expiry']==certificate['end'];close(cache,attempts[tick]['projected'],1e-12);adopted+=1;had_qualified=True
                else:assert tick in coarse_targets and event['certificate_tick']==-1 and event['expiry']==0;certificate=None
            assert event['adoption']==adoption;close(event['u'],cache);close(event['old'],old)
            if not event['advance']:
                assert tick==len(events)-1 and not (step and step['tick']==tick);break
            if event['kind']=='UNQUALIFIED_BOOTSTRAP':
                assert not had_qualified and event['end']<=1002.;bootstrap+=1
            elif event['kind']not in('COARSE_RECOVERY','VISUAL_REACQUIRE'):
                assert certificate and event['end']<=certificate['end'];cell=next(c for c in certificate['cells'] if abs(c['left']['use'][2]-event['now'])<=1e-10);r=cell['left']['row'];close(cache,r[10:14]);close(old,r[14:18]);assert np.linalg.norm(x[:3]-r[:3])<=r[70] and np.linalg.norm(x[3:6]-r[3:6])<=r[71];dq=point.multiply(r[6:10]*[1,-1,-1,-1],x[6:]);assert 2*math.atan2(np.linalg.norm(dq[1:]),abs(dq[0]))<=r[72]
                if event['kind']=='CERTIFIED_CACHE':assert not event['adopted'];cached+=1;certificate_h0+=not event['source_accepted']
            while step and step['tick']==tick:
                close(step['x'],x);assert abs(step['a']-previous_end)<=1e-10;assert step['b']>step['a'];close(step['u'],cache);close(step['old'],old);assert step['adoption']==adoption
                y=roll.coverage.exact(x,cache,np.array(metrics['physical33']),step['b']-step['a']);maximum_plant=max(maximum_plant,close(y,step['next']))
                deck=point.synthetic_deck(vertical.configuration(scene),step['b']-1000.);pm,tm,data=point.nominal(np.r_[step['next'],cache,old,deck,metrics['physical33']]);maximum_metric=max(maximum_metric,close(pm,step['path'],1e-9+2e-12*np.max(np.abs(pm))),close(tm,step['terminal'],1e-9+2e-12*np.max(np.abs(tm))),close(data[0][:4,2],step['gap']))
                negative_path+=int(np.any(pm<0));negative_terminal+=int(np.any(tm<0));x=np.array(step['next']);previous_end=step['b'];steps_count+=1;scene_steps+=1;step=next(actual_rows,None)
        assert step is None;close(x,metrics['final']);assert scene_steps==metrics['actual_steps'] and adopted==metrics['adopted_commands'] and cached==metrics['certified_cache_periods'] and bootstrap==metrics['unqualified_bootstrap_periods'];assert abs(previous_end-metrics['end_time'])<=1e-10
        by_scene.append({'scene':scene,'stop':metrics['stop'],'end_time':metrics['end_time'],'height_reference':metrics['height_reference'],'actual_steps':scene_steps,'adopted_commands':adopted,'certified_cache_periods':cached,'bootstrap_periods':bootstrap,'actual_path_negative_steps':negative_path,'actual_terminal_negative_steps':negative_terminal})
    out={'pass':True,'coarse_replay':coarse_report,'scope':'development observed recovery only; no terminal/landing/probability qualification','scenes':by_scene,'actual_steps':steps_count,'actual_requests':attempt_count,'invalid_full_rollouts':invalid_count,'negative_full_rollouts_preserved':full_negative,'independent_full_cells':cells_count,'strict_decimal_cells':roll.coverage.DECIMAL_CELLS,'maximum_envelope_difference':roll.coverage.MAX_ERROR,'maximum_rollout_mean_difference':roll.MAX_MEAN_ERROR,'maximum_rollout_radius_difference':roll.MAX_RADIUS_ERROR,'maximum_actual_plant_difference':maximum_plant,'maximum_actual_metric_difference':maximum_metric,'maximum_native_float_difference':maximum_native,'actual_coarse_commands':len(coarse_targets),'certified_H0_cache_periods':certificate_h0,'complete_control_API_timing':statistics(timing),'upstream_generation_included':False,'terminal_commands':0,'landing_success':None,'real_H_s':0,'runtime':False,'execution_residual_qualified':False}
    with a.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(out),flush=True)
if __name__=='__main__':main()
