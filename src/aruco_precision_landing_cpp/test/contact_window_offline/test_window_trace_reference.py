"""Independent JSON/task lineage, analytic plant and contact evaluation; offline synthetic only."""
import argparse, hashlib, importlib.util, json, math
from pathlib import Path
import numpy as np
basis_path=Path(__file__).resolve().parents[1]/'contact_approach_offline/test_contact_approach_reference.py'
spec=importlib.util.spec_from_file_location('independent_contact_task_plant',basis_path)
basis=importlib.util.module_from_spec(spec);spec.loader.exec_module(basis)
point=basis.point

def close(a,b,budget=1e-10):
    error=float(np.max(np.abs(np.asarray(a)-np.asarray(b))));assert error<=budget,error;return error

def main():
    p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    episodes=[];solve_times=[];tick_times=[];complete_times=[];max_error=0.;samples=0;command_requests=0;failed_advances=0
    for id in range(6):
        stem=f'task_{id}';summary=json.loads((args.cases/(stem+'_summary.json')).read_text())
        rows=[json.loads(line) for line in (args.cases/(stem+'_trace.jsonl')).read_text().splitlines()]
        assert summary['actual_touchdown'] is False and summary['runtime_qualified'] is False and summary['real_H_s']==0
        physical=np.array(summary['physical']);cfg=summary['deck_config']
        deckcfg={'motion':cfg[0],'origin_ned_m':cfg[1],'translation_velocity_ned_mps':cfg[2],
                 'heave_roll_pitch_amplitude_frequency_phase':cfg[3:]}
        path_min=math.inf;commands=0;executed=0;previous_state=None;last_sequence=0
        for k,row in enumerate(rows):
            assert row['cycle']==k and row['time']==1000+.05*k
            assert row['elapsed_s']<=1 and row['T'] in (None,1001)
            tick_times.append(row['elapsed_s']);complete_times.append(row['complete_wall_s']);assert row['complete_wall_s']<=1 and row['complete_wall_s']>=row['elapsed_s'];x=np.array(row['x_before']);old=np.array(row['previous'])
            if previous_state is not None:max_error=max(max_error,close(x,previous_state))
            source=json.loads((args.cases/f'{stem}_cycle_{k}_source.json').read_text());points=np.array(source['points'])
            assert source['sequence']==k+1 and source['generation']==1 and source['origin']==row['time']
            assert np.array_equal(points[:,15:],np.full((201,4),.0001))
            for j,attempt in enumerate(row['attempts']):
                req=json.loads((args.cases/f'{stem}_cycle_{k}_attempt_{j}_request.json').read_text())['request']
                assert req['request_sequence']==attempt['sequence'] and attempt['sequence']>last_sequence;last_sequence=attempt['sequence']
                assert req['fixed_terminal_time_s']==1001 and req['source_time_s']==source['origin']
                assert req['request_time_s']==row['time'] and req['provenance']==source['id']
                assert req['epoch']==req['expected_epoch']==20260923 and req['known_synthetic']
                assert np.array_equal(req['x0'],x) and np.array_equal(req['previous_control'],old)
                n=req['active_steps'];assert n==20-k
                for node in range(n+1):
                    wire=req['epoch_origin_s']+req['node_times_s'][node];matches=np.flatnonzero(points[:,0]==wire)
                    assert len(matches)==1;v=points[matches[0]];d=np.array(req['deck_nodes'][node])
                    assert np.array_equal(v[2:8],d[:6]) and np.array_equal(v[8:12],d[6:10])
                    max_error=max(max_error,close(v[12:15],point.rotate(d[6:10])@d[10:13]))
                rp=args.cases/f'{stem}_cycle_{k}_attempt_{j}_result.json'
                if rp.exists():
                    result=json.loads(rp.read_text());solve_times.append(result['elapsed_s'])
                    assert result['elapsed_s']<=1
                    if row['command'] is None:assert result['candidate'] is None
                elif id!=5:raise AssertionError('missing backend result')
            if row['command'] is not None:
                assert row['state']==1 and row['owner_before'] in (4,5) and row['owner']==5
                assert row['eligible'] and row['mode']==2 and row['intent']==0
                assert k>=2 and row['plant_kind']=='TERMINAL'
                assert result['semantic']=='VALIDATED_CANDIDATE' and result['raw']==0 and result['kkt_max']<=1e-7
                assert result['active_steps']==n and result['fixed_terminal_time_s']==1001
                u=np.array(result['candidate']['u'][0]);assert np.array_equal(u,row['command'])
                assert np.all(np.array(row['path_lower'])>0) and np.all(np.array(row['terminal_lower'])>0)
                y=x.copy()
                for node,command in enumerate(result['candidate']['u']):
                    dt=req['node_times_s'][node+1]-req['node_times_s'][node]
                    y=basis.exact(y,np.array(command),physical,dt)
                    max_error=max(max_error,close(y,np.array(result['candidate']['z'][node+1][:10]),1e-8))
                commands+=1;command_requests+=1
            elif row['plant_kind']=='INDEPENDENT_APPROACH_HOLD':
                assert k<2 and row['state'] in (0,1) and row['mode']==1
                assert row['attempts'][-1]['status']==5
                assert np.array_equal(row['applied'],old)
            else:
                assert row['plant_kind']=='NONE' and row['x_after'] is None
                assert row['command'] is None and not row['eligible']
                assert id==5 and row['attempts'][0]['status']==2
                failed_advances+=int(row['x_after'] is not None);continue
            u=np.array(row['applied']);current=x.copy()
            for sample in range(10):
                deck=point.synthetic_deck(deckcfg,.05*k+.005*sample)
                path,_,_=point.nominal(np.r_[current,u,old,deck,physical]);path_min=min(path_min,float(path.min()));samples+=1
                current=basis.rk4(current,u,physical,.005)
            max_error=max(max_error,close(current,np.array(row['x_after'])))
            analytic=basis.exact(x,u,physical,.05);max_error=max(max_error,close(analytic,np.array(row['x_after'])))
            previous_state=current;executed+=1
        assert executed==summary['executed'] and commands==summary['terminal_commands']
        actual=np.array(summary['actual_state']);last=np.array(rows[-1].get('applied',rows[-1]['previous']))
        if previous_state is not None:max_error=max(max_error,close(actual,previous_state))
        deck=point.synthetic_deck(deckcfg,.05*executed)
        pp,tt,data=point.nominal(np.r_[actual,last,last,deck,physical]);path_min=min(path_min,float(pp.min()))
        max_error=max(max_error,close(pp,summary['actual_path']),close(tt,summary['actual_terminal']))
        max_error=max(max_error,close(path_min,summary['actual_path_min']))
        rho,bs,vel,arms,angle,angular,ep,h,mass,inverse=data
        max_error=max(max_error,close(rho[:4,2],summary['actual_gap']),close(vel[:4,2],summary['normal_speed']),
                      close(np.linalg.norm(vel[:4,:2],axis=1),summary['tangential_speed']),close(ep,summary['position_error']),
                      close(bs[4]-np.cross(deck[10:13],physical[14:17]),summary['velocity_error']),close(angle,np.linalg.norm(summary['attitude_error'])),
                      close(angular,np.linalg.norm(summary['angular_error'])))
        vn=vel[4,2];ap=(math.hypot(vn,physical[32])-vn)/2;sep=(math.hypot(vn,physical[32])+vn)/2;e=physical[31]
        max_error=max(max_error,close([(1+e)*mass*ap,.5*mass*ap*ap,sep+e*ap],summary['smooth_impact']),
                      close([(1+e)*mass*max(0,-vn),.5*mass*max(0,-vn)**2,max(0,vn)+e*max(0,-vn)],summary['raw_impact']))
        if id<5:
            assert summary['completed'] and executed==20 and commands==18
            assert path_min>=-1e-8 and min(tt)>=-1e-8 and np.min(summary['actual_gap'])>0
        else:assert not summary['completed'] and executed==commands==0
        episodes.append({'scene':id,'completed_precontact':summary['completed'],'executed':executed,'terminal_commands':commands,
                         'actual_gap':summary['actual_gap'],'actual_path_min':path_min,'actual_terminal_min':float(tt.min())})
    stats=lambda xs:{'count':len(xs),'mean':float(np.mean(xs)),'p95':float(np.percentile(xs,95)),'p99':float(np.percentile(xs,99)),'max':float(max(xs))}
    output={'pass':True,'scope':'OFFLINE_KNOWN_SYNTHETIC_ACTUAL_PRECONTACT_TASK','actual_touchdown':False,
            'runtime_qualified':False,'real_H_s':0,'episodes':episodes,'actual_samples':samples,'eligible_command_requests':command_requests,
            'failed_plant_advances':failed_advances,'max_independent_error':max_error,'tick_time_s':stats(tick_times),'complete_tick_wall_s':stats(complete_times),'complete_tick_50ms_misses':sum(t>.05 for t in complete_times),'solve_time_s':stats(solve_times)}
    with args.output.open('x') as f:json.dump(output,f,indent=2);f.write('\n')
    print(json.dumps({k:v for k,v in output.items() if k!='episodes'}))
if __name__=='__main__':main()
