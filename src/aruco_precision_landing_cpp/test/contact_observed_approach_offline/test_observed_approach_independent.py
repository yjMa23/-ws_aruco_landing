"""Replay development source, original envelopes, adopted controls and actual states without C++ calls."""
import argparse,csv,hashlib,importlib.util,json,math,copy
from pathlib import Path
import numpy as np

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

def main():
    p=argparse.ArgumentParser();p.add_argument('--export',type=Path,required=True);p.add_argument('--actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
    tests=Path(__file__).resolve().parents[1];roll=module('observed_approach_rollout',tests/'contact_rollout_offline/test_contact_rollout_reference.py');point=roll.point
    vertical=module('observed_approach_vertical',tests/'contact_baseline_vertical_offline/test_vertical_task_reference.py')
    native=module('observed_approach_native',tests/'contact_native_offline/test_native_float_reference.py')
    params=json.loads((a.actual.parent/'observed/common/baseline/baseline/native/native_headers/native_default_parameters.json').read_text())['parameters']
    selected=list(csv.DictReader((a.export/'selected.csv').open()));packets={(r['episode'],int(r['tick'])):r for r in csv.DictReader((a.export/'packets.csv').open())};dense={}
    for r in csv.DictReader((a.export/'dense.csv').open()):dense.setdefault((r['episode'],int(r['tick'])),[]).append(r)
    means=margins=steps_count=cells_count=attempt_count=invalid_count=full_negative=0;timing=[];by_scene=[];maximum_plant=maximum_metric=maximum_native=0.;certificate_h0=0
    for scene in range(5):
        print('independent scene',scene,flush=True)
        events=list(records(a.actual/f'scene_{scene}_events.jsonl'));metrics=json.loads((a.actual/f'scene_{scene}_metrics.json').read_text());attempts={};plans={}
        assert len(events)==metrics['periods'] and metrics['landing_success'] is None and metrics['terminal_commands']==0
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
        native_rows={int(r['step']):r for r in csv.DictReader((a.actual/f'scene_{scene}_native.csv').open())}
        actual_rows=iter(records(a.actual/f'scene_{scene}_steps.jsonl'));step=next(actual_rows,None);negative_path=negative_terminal=0;scene_steps=0;bootstrap=adopted=cached=0
        for tick,event in enumerate(events):
            assert event['tick']==tick;assert abs(event['now']-previous_end)<=1e-10;key=selected[scene]['episode'],tick;assert bool(event['source_accepted'])==(packets[key]['accepted']=='1');close(event['x'],x)
            timing.append(event['elapsed_s']);assert not event['advance'] or event['elapsed_s']<=.05
            if tick in native_rows:
                nr=native_rows[tick];trial=native_integral.copy();got=native.controller(nr,trial,params);expected=[native.vec(nr,n) for n in ('ovx ovy ovz','oax oay oaz','tx ty tz','dqw dqx dqy dqz','wx wy wz')]+[float(nr['T']),float(nr['body_tz'])]
                err=max(float(np.max(np.abs(np.asarray(v)-w))) for v,w in zip(got,expected));maximum_native=max(maximum_native,err);assert err<=5e-5
                close([float(nr[k]) for k in ('T','wx','wy','wz')],attempts[tick]['native'],1e-12)
            if event['adopted']:
                assert event['advance'] and tick in plans;certificate=plans[tick];assert event['certificate_tick']==tick and event['expiry']==certificate['end'];old=cache.copy();cache=np.array(attempts[tick]['projected']);adoption+=1;adopted+=1;had_qualified=True;native_integral=trial
            assert event['adoption']==adoption;close(event['u'],cache);close(event['old'],old)
            if not event['advance']:
                assert tick==len(events)-1 and not (step and step['tick']==tick);break
            if event['kind']=='UNQUALIFIED_BOOTSTRAP':
                assert not had_qualified and event['end']<=1002.;bootstrap+=1
            else:
                assert certificate and event['end']<=certificate['end'];cell=next(c for c in certificate['cells'] if abs(c['left']['use'][2]-event['now'])<=1e-10);r=cell['left']['row'];close(cache,r[10:14]);close(old,r[14:18]);assert np.linalg.norm(x[:3]-r[:3])<=r[70] and np.linalg.norm(x[3:6]-r[3:6])<=r[71];dq=point.multiply(r[6:10]*[1,-1,-1,-1],x[6:]);assert 2*math.atan2(np.linalg.norm(dq[1:]),abs(dq[0]))<=r[72]
                if event['kind']=='CERTIFIED_CACHE':assert not event['adopted'];cached+=1;certificate_h0+=not event['source_accepted']
            while step and step['tick']==tick:
                close(step['x'],x);assert abs(step['a']-previous_end)<=1e-10;assert step['b']>step['a'];close(step['u'],cache);close(step['old'],old);assert step['adoption']==adoption
                y=roll.coverage.exact(x,cache,np.array(metrics['physical33']),step['b']-step['a']);maximum_plant=max(maximum_plant,close(y,step['next']))
                deck=point.synthetic_deck(vertical.configuration(scene),step['b']-1000.);pm,tm,data=point.nominal(np.r_[step['next'],cache,old,deck,metrics['physical33']]);maximum_metric=max(maximum_metric,close(pm,step['path'],1e-9+2e-12*np.max(np.abs(pm))),close(tm,step['terminal'],1e-9+2e-12*np.max(np.abs(tm))),close(data[0][:4,2],step['gap']))
                negative_path+=int(np.any(pm<0));negative_terminal+=int(np.any(tm<0));x=np.array(step['next']);previous_end=step['b'];steps_count+=1;scene_steps+=1;step=next(actual_rows,None)
        assert step is None;close(x,metrics['final']);assert scene_steps==metrics['actual_steps'] and adopted==metrics['adopted_commands'] and cached==metrics['certified_cache_periods'] and bootstrap==metrics['unqualified_bootstrap_periods'];assert abs(previous_end-metrics['end_time'])<=1e-10
        by_scene.append({'scene':scene,'stop':metrics['stop'],'end_time':metrics['end_time'],'height_reference':metrics['height_reference'],'actual_steps':scene_steps,'adopted_commands':adopted,'certified_cache_periods':cached,'bootstrap_periods':bootstrap,'actual_path_negative_steps':negative_path,'actual_terminal_negative_steps':negative_terminal})
    out={'pass':True,'scope':'development actual precontact approach only; no terminal/landing/probability qualification','scenes':by_scene,'actual_steps':steps_count,'actual_requests':attempt_count,'invalid_full_rollouts':invalid_count,'negative_full_rollouts_preserved':full_negative,'independent_full_cells':cells_count,'strict_decimal_cells':roll.coverage.DECIMAL_CELLS,'maximum_envelope_difference':roll.coverage.MAX_ERROR,'maximum_rollout_mean_difference':roll.MAX_MEAN_ERROR,'maximum_rollout_radius_difference':roll.MAX_RADIUS_ERROR,'maximum_actual_plant_difference':maximum_plant,'maximum_actual_metric_difference':maximum_metric,'maximum_native_float_difference':maximum_native,'certified_H0_cache_periods':certificate_h0,'complete_control_API_timing':statistics(timing),'upstream_generation_included':False,'terminal_commands':0,'landing_success':None,'real_H_s':0,'runtime':False,'execution_residual_qualified':False}
    with a.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(out),flush=True)
if __name__=='__main__':main()
